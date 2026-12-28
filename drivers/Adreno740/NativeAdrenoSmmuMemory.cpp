/* SPDX-License-Identifier: MIT */
#include "NativeAdrenoSmmuMemory.h"
#include <string.h>

namespace {
struct ContiguousTablePool {
    bool in_use;
    uint64_t phys_base;
    volatile uint64_t *virt_base;
    size_t capacity_pages;
    size_t used_pages;
    ArmSmmu4KTablePages ops;
};

static ContiguousTablePool g_pools[8];

static int poolAllocate(void *cookie, uint64_t *physical, volatile uint64_t **mapping) {
    auto *p = static_cast<ContiguousTablePool *>(cookie);
    if (!p || !physical || !mapping || p->used_pages >= p->capacity_pages) return 1;
    const size_t idx = p->used_pages++;
    volatile uint64_t *page = p->virt_base + idx * 512u;
    for (size_t i = 0; i < 512u; ++i) page[i] = 0;
    *physical = p->phys_base + static_cast<uint64_t>(idx) * 4096ULL;
    *mapping = page;
    return 0;
}

static volatile uint64_t *poolFind(void *cookie, uint64_t physical) {
    auto *p = static_cast<ContiguousTablePool *>(cookie);
    if (!p || (physical & 4095ULL) || physical < p->phys_base) return nullptr;
    const uint64_t delta = physical - p->phys_base;
    const size_t idx = static_cast<size_t>(delta >> 12);
    if (idx >= p->used_pages) return nullptr;
    return p->virt_base + idx * 512u;
}

static int poolOverlaps(void *cookie, uint64_t physical, uint64_t bytes) {
    auto *p = static_cast<ContiguousTablePool *>(cookie);
    if (!p || !bytes) return 0;
    const uint64_t pool_end = p->phys_base + static_cast<uint64_t>(p->capacity_pages) * 4096ULL;
    if (physical >= pool_end) return 0;
    if (bytes > UINT64_MAX - physical) return 1;
    return (physical + bytes) > p->phys_base ? 1 : 0;
}
} // namespace

static int publishTable(void *cookie,volatile uint64_t *page,size_t bytes)
{
    auto *memory=static_cast<NativeAdrenoMemory *>(cookie);
    if(!memory || !page || bytes!=4096 || ((uintptr_t)page&4095) ||
        (uintptr_t)page<(uintptr_t)memory->mapping())return 1;
    uintptr_t offset=(uintptr_t)page-(uintptr_t)memory->mapping();
    if(offset>memory->bytes() || bytes>memory->bytes()-offset)return 1;
    return memory->publishForDevice(offset,bytes,false)==kIOReturnSuccess?0:1;
}
IOReturn NativeAdrenoBindSmmuVisibility(NativeAdrenoMemory *memory,ArmSmmu4KLiveVisibility *visibility)
{
    if(!visibility)return kIOReturnBadArgument;*visibility={};
    if(!memory || memory->quarantined() || !memory->deviceReferences() || !memory->mapping() ||
        memory->spanCount()!=1 || memory->spans()[0].offset ||
        memory->spans()[0].bytes!=memory->bytes())return kIOReturnBadArgument;
    *visibility={memory,publishTable};return kIOReturnSuccess;
}
IOReturn NativeAdrenoPrepareSmmuMemory(NativeAdrenoMemory *memory,unsigned input_bits,
    unsigned output_bits,uint64_t iova,uint64_t bytes,unsigned upper,size_t budget,
    ArmSmmu4KLiveArena *arena,ArmSmmu4KLiveState *state,ArmSmmu4KLiveVisibility *visibility)
{
    if(!memory || !arena || !state || !visibility)return kIOReturnBadArgument;
    *visibility={};
    if(state->prepared || state->poisoned || memory->quarantined() || memory->deviceReferences())
        return kIOReturnBusy;
    if(!memory->mapping() || memory->spanCount()!=1 ||
        memory->spans()[0].offset || memory->spans()[0].bytes!=memory->bytes() ||
        !memory->bytes() || (memory->bytes()&4095))return kIOReturnUnsupported;
    ContiguousTablePool *pool = nullptr;
    for (auto &slot : g_pools) {
        if (!slot.in_use) { pool = &slot; break; }
    }
    if (!pool) return kIOReturnNoResources;
    pool->in_use = true;
    pool->phys_base = memory->spans()[0].physical;
    pool->virt_base = static_cast<volatile uint64_t *>(memory->mapping());
    pool->capacity_pages = memory->bytes() / 4096u;
    pool->used_pages = 1u; /* page 0 is the root table */
    for (size_t i = 0; i < 512u; ++i) pool->virt_base[i] = 0;
    pool->ops = {pool, poolAllocate, poolFind, poolOverlaps};

    *arena={{input_bits,output_bits,memory->spans()[0].physical,budget},iova,bytes,upper,
        &pool->ops,nullptr,0};
    ArmSmmu4KStatus status=ArmSmmu4KLivePrepare(arena,state);
    if(status!=ArmSmmu4KSuccess) {
        pool->in_use = false;
        return status==ArmSmmu4KCapacity?kIOReturnNoResources:kIOReturnBadArgument;
    }
    ArmSmmu4KLiveResult audit;
    status=ArmSmmu4KLiveAudit(arena,state,nullptr,0,&audit);
    if(status!=ArmSmmu4KSuccess) {state->poisoned=1;return kIOReturnIOError;}
    IOReturn result=memory->publishForDevice(0,state->tables.table_pages*4096,false);
    if(result==kIOReturnSuccess)result=memory->holdForDevice();
    if(result!=kIOReturnSuccess) {state->poisoned=1;return result;}
    return NativeAdrenoBindSmmuVisibility(memory,visibility);
}
