/* SPDX-License-Identifier: MIT */
#include "NativeAdrenoMemory.h"
/* Where a call that never returns is stuck: the free/unmap/release path stores a stage number here, the board page shows it. */
extern "C" {volatile uint32_t native_adreno_trace_stage;}
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <kern/task.h>

static bool outputWidth(unsigned bits)
{return bits==32 || bits==36 || bits==40 || bits==42 || bits==44 || bits==48;}
/* Where the last import stopped (10..19, 19 = done), and for a refused page the physical address and offset: the board log shows them. */
enum : IOReturn {kNativeAdrenoProtectionFailure=2};   /* KERN_PROTECTION_FAILURE, as prepare() reports a range that cannot be wired for writing */
extern "C" {volatile uint32_t native_adreno_pool_mib=0,native_adreno_pool_status=0;volatile uint32_t native_adreno_import_stage;volatile uint64_t native_adreno_import_fail_pa,native_adreno_import_fail_offset;}
/* f221: Multi-chunk, IOLock-guarded GPU BO pool. Each chunk is a physically contiguous block (up to 256 MiB)
 * write-combined once at boot, so every pooled user BO is 1 SMMU span with zero per-BO pmap_set_cache_attributes
 * overhead on alloc/free and zero race against NativeAdrenoUserClient's deferred retiredReaper thread. */
extern "C" {volatile uint32_t native_adreno_pool_stats[8];}
/* The pool's write-combine (writeCombinePool): bit 31 once tried, the low bits its status. */
extern "C" {volatile uint32_t native_adreno_pool_wc;volatile uint32_t native_adreno_pool_chunks=0;}   /* [0] pool MiB, [1] BOs from the pool, [2] fell back, [3] MiB in use, [4] peak MiB, [5] scattered BOs, [6] their spans, [7] import spans */
namespace {
enum : unsigned {kPoolMaxChunks=16u,kPoolExtentsPerChunk=256u};
struct PoolExtent {size_t offset,bytes;};
struct PoolChunk {
    IOBufferMemoryDescriptor *descriptor=nullptr;
    unsigned char *virt=nullptr;uint64_t physical=0;size_t bytes=0;
    PoolExtent free[kPoolExtentsPerChunk];unsigned count=0;
    bool write_combined=false;
};
struct Pool {
    IOLock *lock=nullptr;
    PoolChunk chunks[kPoolMaxChunks];
    unsigned chunk_count=0;
    size_t bytes=0,used=0,peak=0;
    bool write_combined=false;
} pool;
static inline size_t packPoolOffset(unsigned chunk,size_t offset) {return (static_cast<size_t>(chunk)<<56)|(offset&((static_cast<size_t>(1)<<56)-1));}
static inline unsigned unpackPoolChunk(size_t packed) {return static_cast<unsigned>(packed>>56);}
static inline size_t unpackPoolOffset(size_t packed) {return packed&((static_cast<size_t>(1)<<56)-1);}
bool poolTake(size_t bytes,uint64_t limit,unsigned *chunk_out,size_t *offset_out) {
    if(pool.lock)IOLockLock(pool.lock);
    int best_c=-1,best_i=-1;
    size_t best_sz=0;
    for(unsigned c=0;c<pool.chunk_count;++c) {
        const PoolChunk &ch=pool.chunks[c];
        if(ch.bytes<bytes)continue;
        for(unsigned i=0;i<ch.count;++i) {
            const PoolExtent &e=ch.free[i];
            if(e.bytes<bytes)continue;
            const uint64_t pa=ch.physical+e.offset;
            if(pa>=limit || bytes>limit-pa)continue;
            if(best_c<0 || e.bytes<best_sz) {best_c=(int)c;best_i=(int)i;best_sz=e.bytes;}
        }
    }
    if(best_c<0) {
        if(pool.lock)IOLockUnlock(pool.lock);
        return false;
    }
    PoolChunk &ch=pool.chunks[best_c];
    *chunk_out=(unsigned)best_c;
    *offset_out=ch.free[best_i].offset;
    ch.free[best_i].offset+=bytes;ch.free[best_i].bytes-=bytes;
    if(!ch.free[best_i].bytes) {
        for(unsigned i=(unsigned)best_i;i+1<ch.count;++i)ch.free[i]=ch.free[i+1];
        --ch.count;
    }
    pool.used+=bytes;if(pool.used>pool.peak)pool.peak=pool.used;
    native_adreno_pool_stats[3]=(uint32_t)(pool.used>>20);native_adreno_pool_stats[4]=(uint32_t)(pool.peak>>20);
    if(pool.lock)IOLockUnlock(pool.lock);
    return true;
}
void poolGive(unsigned chunk_idx,size_t offset,size_t bytes) {
    if(pool.lock)IOLockLock(pool.lock);
    if(chunk_idx>=pool.chunk_count) {if(pool.lock)IOLockUnlock(pool.lock);return;}
    PoolChunk &ch=pool.chunks[chunk_idx];
    unsigned at=0;while(at<ch.count && ch.free[at].offset<offset)++at;
    if(ch.count>=kPoolExtentsPerChunk) {
        pool.used=(pool.used>=bytes)?(pool.used-bytes):0;
        native_adreno_pool_stats[3]=(uint32_t)(pool.used>>20);
        if(pool.lock)IOLockUnlock(pool.lock);
        return;
    }
    for(unsigned i=ch.count;i>at;--i)ch.free[i]=ch.free[i-1];
    ch.free[at]={offset,bytes};++ch.count;
    if(at+1<ch.count && ch.free[at].offset+ch.free[at].bytes==ch.free[at+1].offset) {
        ch.free[at].bytes+=ch.free[at+1].bytes;
        for(unsigned i=at+1;i+1<ch.count;++i)ch.free[i]=ch.free[i+1];
        --ch.count;
    }
    if(at && ch.free[at-1].offset+ch.free[at-1].bytes==ch.free[at].offset) {
        ch.free[at-1].bytes+=ch.free[at].bytes;
        for(unsigned i=at;i+1<ch.count;++i)ch.free[i]=ch.free[i+1];
        --ch.count;
    }
    pool.used=(pool.used>=bytes)?(pool.used-bytes):0;
    native_adreno_pool_stats[3]=(uint32_t)(pool.used>>20);
    if(pool.lock)IOLockUnlock(pool.lock);
}
}
size_t NativeAdrenoMemory::poolBytes() {return pool.bytes;}
uint64_t NativeAdrenoMemory::poolPhysical() {return pool.chunk_count?pool.chunks[0].physical:0;}
uint32_t NativeAdrenoMemory::poolChunkCount() {return pool.chunk_count;}
bool NativeAdrenoMemory::overlapsPool(uint64_t physical,size_t bytes) {
    if(!bytes || !pool.chunk_count)return false;
    for(unsigned c=0;c<pool.chunk_count;++c) {
        const uint64_t b=pool.chunks[c].physical;
        const size_t s=pool.chunks[c].bytes;
        if(physical<b ? (bytes>b-physical) : (s>physical-b))return true;
    }
    return false;
}
/* int-152: a user BO's pages changed attribute one pmap_set_cache_attributes call at a time (each walks the page's mappings, flushes the
 * TLB and cleans the page), on allocation and again on release, under the connection lock: 3 ms a BO on average and 90-130 ms for a
 * surface-sized one, while every other GPU call of every client waited. The pool is the BOs' own block and nothing else maps it, so
 * its pages take the attribute once here and keep it while the pool lives. */
IOReturn NativeAdrenoMemory::writeCombinePool()
{
    if(!pool.chunk_count || !pool.bytes)return kIOReturnNotReady;
    if(pool.write_combined)return kIOReturnSuccess;
    for(unsigned c=0;c<pool.chunk_count;++c) {
        PoolChunk &ch=pool.chunks[c];
        if(ch.write_combined)continue;
        IOReturn status=NativeAdrenoMaintainOwnedPages(ch.virt,ch.bytes,NativeAdrenoCleanInvalidate);
        if(status)return status;
        const NativeAdrenoPhysicalSpan span={0,ch.physical,ch.bytes};
        status=NativeAdrenoSetPagesCacheMode(&span,1,true);
        if(status)return status;
        ch.write_combined=true;
    }
    pool.write_combined=true;return kIOReturnSuccess;
}
IOReturn NativeAdrenoMemory::reservePool(unsigned bits,size_t target_bytes)
{
    if(pool.chunk_count)return kIOReturnBusy;
    if(!target_bytes || (target_bytes&4095) || !outputWidth(bits))return kIOReturnBadArgument;
    NativeAdrenoCpuState cpu{};
    IOReturn status=NativeAdrenoQueryCpu4K(&cpu);if(status!=kIOReturnSuccess)return status;
    if(!pool.lock) {
        pool.lock=IOLockAlloc();
        if(!pool.lock)return kIOReturnNoMemory;
    }
    const uint64_t limit=UINT64_C(1)<<bits;
    size_t max_chunk=256u*1024u*1024u;
    const size_t min_chunk=target_bytes<(16u*1024u*1024u)?target_bytes:(16u*1024u*1024u);
    while(pool.bytes<target_bytes && pool.chunk_count<kPoolMaxChunks) {
        const size_t rem=target_bytes-pool.bytes;
        size_t try_sz=(rem<max_chunk?rem:max_chunk)&~size_t(4095);
        if(!try_sz)break;
        bool added=false;
        while(try_sz>=min_chunk || (rem<min_chunk && try_sz==rem)) {
            IOBufferMemoryDescriptor *descriptor=IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task,
                static_cast<IOOptionBits>(kIODirectionInOut)|static_cast<IOOptionBits>(kIOMemoryMapperNone)|kIOMemoryPhysicallyContiguous,
                try_sz,(limit-1)&~UINT64_C(4095));
            if(descriptor) {
                IOReturn ps=descriptor->prepare();
                if(ps==kIOReturnSuccess) {
                    IOByteCount length=0,tail=0;
                    const addr64_t first=descriptor->getPhysicalSegment(0,&length,kIOMemoryMapperNone);
                    const addr64_t last=descriptor->getPhysicalSegment(try_sz-4096,&tail,kIOMemoryMapperNone);
                    unsigned char *virt=static_cast<unsigned char *>(descriptor->getBytesNoCopy());
                    if(first && !(first&4095) && virt && !((uintptr_t)virt&4095) && last==first+try_sz-4096 &&
                       first<limit && try_sz<=limit-first && descriptor->getLength()==try_sz) {
                        PoolChunk &ch=pool.chunks[pool.chunk_count++];
                        ch.descriptor=descriptor;ch.virt=virt;ch.physical=first;ch.bytes=try_sz;
                        ch.free[0]={0,try_sz};ch.count=1;ch.write_combined=false;
                        pool.bytes+=try_sz;
                        max_chunk=try_sz;
                        added=true;
                        break;
                    }
                    (void)descriptor->complete();
                }
                descriptor->release();
            }
            if(try_sz<=min_chunk)break;
            try_sz=(try_sz>>1)&~size_t(4095);
        }
        if(!added)break;
    }
    pool.used=pool.peak=0;
    native_adreno_pool_stats[0]=(uint32_t)(pool.bytes>>20);
    native_adreno_pool_chunks=pool.chunk_count;
    return pool.chunk_count?kIOReturnSuccess:kIOReturnNoMemory;
}
IOReturn NativeAdrenoMemory::allocate(size_t bytes,unsigned bits,bool contiguous,size_t budget,bool pooled)
{
    if(descriptor_ || spans_ || quarantined_)return kIOReturnBusy;
    if(!bytes || (bytes&4095) || !outputWidth(bits) || !budget || budget>256u*1024u*1024u)
        return kIOReturnBadArgument;
    if(bytes>budget)return kIOReturnNoResources;
    NativeAdrenoCpuState cpu{};
    IOReturn status=NativeAdrenoQueryCpu4K(&cpu);if(status!=kIOReturnSuccess)return status;
    uint64_t limit=UINT64_C(1)<<bits;
    if(pooled && pool.chunk_count && bytes<=pool.bytes) {
        unsigned chunk_idx=0;size_t offset=0;
        if(poolTake(bytes,limit,&chunk_idx,&offset)) {
            const PoolChunk &ch=pool.chunks[chunk_idx];
            const uint64_t physical=ch.physical+offset;
            spans_=IONewData(NativeAdrenoPhysicalSpan,1);
            if(!spans_) {poolGive(chunk_idx,offset,bytes);return kIOReturnNoMemory;}
            span_capacity_=1;span_count_=1;spans_[0]={0,physical,bytes};
            mapping_=ch.virt+offset;bytes_=bytes;pooled_=true;pool_offset_=packPoolOffset(chunk_idx,offset);prepared_=true;
            bzero(mapping_,bytes);
            /* Through a write-combined pool's own mapping the zeros go to DRAM; the barrier completes them. */
            if(ch.write_combined)__asm__ volatile("dsb sy":::"memory");
            else status=NativeAdrenoMaintainOwnedPages(mapping_,bytes,NativeAdrenoClean);
            if(status!=kIOReturnSuccess) {(void)release();return status;}
            __atomic_fetch_add(&native_adreno_pool_stats[1],1u,__ATOMIC_RELAXED);
            return kIOReturnSuccess;
        }
        __atomic_fetch_add(&native_adreno_pool_stats[2],1u,__ATOMIC_RELAXED);
    }
    IOOptionBits options=static_cast<IOOptionBits>(kIODirectionInOut)|static_cast<IOOptionBits>(kIOMemoryMapperNone);
    if(contiguous)options|=kIOMemoryPhysicallyContiguous;
    descriptor_=IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task,options,bytes,(limit-1)&~UINT64_C(4095));
    if(!descriptor_)return kIOReturnNoMemory;
    status=descriptor_->prepare();
    if(status!=kIOReturnSuccess) {descriptor_->release();descriptor_=nullptr;return status;}
    prepared_=true;bytes_=bytes;mapping_=descriptor_->getBytesNoCopy();
    status=kIOReturnUnsupported;
    if(!mapping_ || ((uintptr_t)mapping_&4095) || bytes>UINTPTR_MAX-(uintptr_t)mapping_ ||
        descriptor_->getLength()!=bytes)goto failed;
    span_capacity_=bytes/4096;
    spans_=IONewData(NativeAdrenoPhysicalSpan,span_capacity_);
    if(!spans_) {status=kIOReturnNoMemory;goto failed;}
    for(size_t offset=0;offset<bytes;offset+=4096) {
        IOByteCount length=0;
        addr64_t physical=descriptor_->getPhysicalSegment(offset,&length,kIOMemoryMapperNone);
        if(!physical || (physical&4095) || length<4096 || physical>=limit || 4096>limit-physical)
            {status=kIOReturnUnsupported;goto failed;}
        if(contiguous && offset && physical!=spans_[0].physical+offset)
            {status=kIOReturnUnsupported;goto failed;}
        if(span_count_ && physical==spans_[span_count_-1].physical+spans_[span_count_-1].bytes)
            spans_[span_count_-1].bytes+=4096;
        else spans_[span_count_++]={offset,physical,4096};
    }
    bzero(mapping_,bytes);
    status=NativeAdrenoMaintainOwnedPages(mapping_,bytes,NativeAdrenoClean);
    if(status!=kIOReturnSuccess)goto failed;
    native_adreno_pool_stats[5]=native_adreno_pool_stats[5]+1;native_adreno_pool_stats[6]=native_adreno_pool_stats[6]+(uint32_t)span_count_;
    return kIOReturnSuccess;
failed:
    /* release() deliberately retains descriptor/metadata if complete fails.
     * Preserve the allocation's original failure instead of reporting cleanup
     * as success. No object has been exposed to a GPU or userspace yet. */
    (void)release();return status;
}
/* An import holds the pages through a memory entry of its own (kIOMemoryPersistent), which references the VM object: the owner may unmap
 * its range while the GPU still uses it (Core Animation frees an image's Shmem once its no-copy buffer is released, before the runtime frees
 * the import), and the object then lives on until the import completes instead of being torn down under a wired UPL (int-233..235: the render
 * thread stuck in vm_deallocate). A range no memory entry can be made of is imported as before; [0] counts the persistent imports, [1] those. */
extern "C" {volatile uint32_t native_adreno_import_persistent[2];}
static IOMemoryDescriptor *importRange(uint64_t address,size_t bytes,IODirection direction,void *task)
{
    const IOOptionBits options=static_cast<IOOptionBits>(direction)|static_cast<IOOptionBits>(kIOMemoryMapperNone);
    IOMemoryDescriptor *range=IOMemoryDescriptor::withAddressRange(address,bytes,options|kIOMemoryPersistent,static_cast<task_t>(task));
    if(range) {native_adreno_import_persistent[0]=native_adreno_import_persistent[0]+1;return range;}
    range=IOMemoryDescriptor::withAddressRange(address,bytes,options,static_cast<task_t>(task));
    if(range)native_adreno_import_persistent[1]=native_adreno_import_persistent[1]+1;
    return range;
}
IOReturn NativeAdrenoMemory::importTask(void *task,uint64_t address,size_t bytes,unsigned bits,size_t budget)
{
    native_adreno_import_stage=10;
    if(descriptor_ || imported_ || spans_ || quarantined_)return kIOReturnBusy;
    native_adreno_import_stage=11;
    if(!task || !address || (address&4095) || !bytes || (bytes&4095) || address>UINT64_MAX-bytes || !outputWidth(bits) ||
        !budget || budget>256u*1024u*1024u)return kIOReturnBadArgument;
    native_adreno_import_stage=12;
    if(bytes>budget)return kIOReturnNoResources;
    NativeAdrenoCpuState cpu{};
    native_adreno_import_stage=13;
    IOReturn status=NativeAdrenoQueryCpu4K(&cpu);if(status!=kIOReturnSuccess)return status;
    const uint64_t limit=UINT64_C(1)<<bits;
    imported_=importRange(address,bytes,kIODirectionInOut,task);
    native_adreno_import_stage=14;
    if(!imported_)return kIOReturnNoMemory;
    native_adreno_import_stage=15;
    status=imported_->prepare();
    if(status==kNativeAdrenoProtectionFailure) {
        /* Read-only memory of the owner (a mapped file, constant data): cannot be pinned for writing. Pin it for reading only; the GPU then maps it
         * read-only. Metal's no-copy buffers over such memory are only ever read by shaders. */
        imported_->release();imported_=nullptr;
        imported_=importRange(address,bytes,kIODirectionOut,task);
        if(!imported_)return kIOReturnNoMemory;
        status=imported_->prepare();
        if(status==kIOReturnSuccess)read_only_=true;
    }
    if(status!=kIOReturnSuccess) {imported_->release();imported_=nullptr;return status;}
    prepared_=true;bytes_=bytes;
    status=kIOReturnUnsupported;
    native_adreno_import_stage=16;
    if(imported_->getLength()!=bytes)goto failed;
    native_adreno_import_stage=17;
    span_capacity_=bytes/4096;
    spans_=IONewData(NativeAdrenoPhysicalSpan,span_capacity_);
    if(!spans_) {status=kIOReturnNoMemory;goto failed;}
    for(size_t offset=0;offset<bytes;offset+=4096) {
        IOByteCount length=0;
        addr64_t physical=imported_->getPhysicalSegment(offset,&length,kIOMemoryMapperNone);
        if(!physical || (physical&4095) || length<4096 || physical>=limit || 4096>limit-physical)
            {native_adreno_import_stage=18;native_adreno_import_fail_pa=physical;native_adreno_import_fail_offset=offset;
             status=kIOReturnUnsupported;goto failed;}
        if(span_count_ && physical==spans_[span_count_-1].physical+spans_[span_count_-1].bytes)
            spans_[span_count_-1].bytes+=4096;
        else spans_[span_count_++]={offset,physical,4096};
    }
    native_adreno_import_stage=19;
    native_adreno_pool_stats[7]=native_adreno_pool_stats[7]+(uint32_t)span_count_;
    return kIOReturnSuccess;
failed:
    (void)release();return status;
}
IOReturn NativeAdrenoMemory::adopt(uint64_t physical,size_t bytes,unsigned bits,size_t budget)
{
    if(descriptor_ || imported_ || map_ || spans_ || quarantined_)return kIOReturnBusy;
    if(!physical || (physical&4095) || !bytes || (bytes&4095) || physical>UINT64_MAX-bytes ||
        !outputWidth(bits) || !budget || budget>256u*1024u*1024u)return kIOReturnBadArgument;
    if(bytes>budget)return kIOReturnNoResources;
    NativeAdrenoCpuState cpu{};
    IOReturn status=NativeAdrenoQueryCpu4K(&cpu);if(status!=kIOReturnSuccess)return status;
    const uint64_t limit=UINT64_C(1)<<bits;
    if(physical>=limit || bytes>limit-physical)return kIOReturnBadArgument;
    /* The board's reserved GMU pool: IODeviceMemory::withRange wraps memory that already exists at
     * this physical address (the exact hand-off upstream sheng's GpuPowerProbe does over the
     * payloads), so nothing here ever asks the VM for pages. */
    imported_=IODeviceMemory::withRange(physical,bytes);
    if(!imported_)return kIOReturnNoMemory;
    status=imported_->prepare();
    if(status!=kIOReturnSuccess) {imported_->release();imported_=nullptr;return status;}
    prepared_=true;bytes_=bytes;
    status=kIOReturnUnsupported;
    if(imported_->getLength()!=bytes)goto failed;
    /* Write-combined, as sheng's GpuPowerProbe maps the same payload hand-off: outside the kernel's
     * DRAM the mapping is not cacheable, so DC ZVA in bzero and cache maintenance by VA are not
     * defined for it (a device-map bzero faults with an alignment abort, int-155). Zero with stores
     * and leave maintenance out: non-cacheable CPU writes are already visible to the SMMU. */
    map_=imported_->map(kIOMapAnywhere|kIOMapWriteCombineCache);
    if(!map_) {status=kIOReturnNoMemory;goto failed;}
    mapping_=reinterpret_cast<void *>(static_cast<uintptr_t>(map_->getVirtualAddress()));
    if(!mapping_ || ((uintptr_t)mapping_&4095))goto failed;
    span_capacity_=1;
    spans_=IONewData(NativeAdrenoPhysicalSpan,1);
    if(!spans_) {status=kIOReturnNoMemory;goto failed;}
    spans_[0]={0,physical,bytes};span_count_=1;
    {
        volatile uint64_t *words=static_cast<volatile uint64_t *>(mapping_);
        for(size_t at=0;at<bytes/sizeof(uint64_t);++at)words[at]=0;
    }
    native_adreno_pool_stats[7]=native_adreno_pool_stats[7]+1;
    return kIOReturnSuccess;
failed:
    (void)release();return status;
}
IOReturn NativeAdrenoMemory::makeWriteCombined()
{
    if(!(descriptor_ || pooled_) || imported_ || !prepared_ || quarantined_ || device_references_ || write_combined_ || !mapping_ || !span_count_)
        return kIOReturnNotReady;
    if(pooled_) {const unsigned c=unpackPoolChunk(pool_offset_);if(c<pool.chunk_count && pool.chunks[c].write_combined) {write_combined_=true;return kIOReturnSuccess;}}
    IOReturn status=NativeAdrenoMaintainOwnedPages(mapping_,bytes_,NativeAdrenoCleanInvalidate);
    if(status)return status;
    status=NativeAdrenoSetPagesCacheMode(spans_,span_count_,true);
    if(status)return status;
    write_combined_=true;return kIOReturnSuccess;
}
IOReturn NativeAdrenoMemory::release()
{
    native_adreno_trace_stage=30;
    if(device_references_ || quarantined_)return kIOReturnBusy;
    if(write_combined_ && pooled_) {const unsigned c=unpackPoolChunk(pool_offset_);if(c<pool.chunk_count && pool.chunks[c].write_combined)write_combined_=false;}   /* the pool's pages keep the attribute */
    if(write_combined_) {
        /* The pages go back to the VM cacheable, as they came. */
        const IOReturn status=NativeAdrenoSetPagesCacheMode(spans_,span_count_,false);
        if(status) {quarantined_=true;return status;}
        write_combined_=false;
    }
    if(imported_) {
        if(map_) {map_->release();map_=nullptr;mapping_=nullptr;}
        if(prepared_) {
            IOReturn status=imported_->complete();
            if(status!=kIOReturnSuccess) {quarantined_=true;return status;}
            prepared_=false;
        }
        imported_->release();imported_=nullptr;
    }
    if(descriptor_) {
        if(prepared_) {
            native_adreno_trace_stage=31;
            IOReturn status=descriptor_->complete();
            native_adreno_trace_stage=32;
            if(status!=kIOReturnSuccess) {quarantined_=true;return status;}
            prepared_=false;
        }
        native_adreno_trace_stage=33;
        descriptor_->release();descriptor_=nullptr;
        native_adreno_trace_stage=34;
    }
    if(pooled_) {poolGive(unpackPoolChunk(pool_offset_),unpackPoolOffset(pool_offset_),bytes_);pooled_=false;prepared_=false;pool_offset_=0;}
    if(spans_)IODeleteData(spans_,NativeAdrenoPhysicalSpan,span_capacity_);
    mapping_=nullptr;spans_=nullptr;bytes_=span_count_=span_capacity_=0;read_only_=false;
    return kIOReturnSuccess;
}
IOReturn NativeAdrenoMemory::holdForDevice()
{
    if(!backed() || !prepared_ || !span_count_ || quarantined_)return kIOReturnNotReady;
    if(device_references_==UINT32_MAX)return kIOReturnNoResources;
    ++device_references_;return kIOReturnSuccess;
}
IOReturn NativeAdrenoMemory::retireAfterQuiescence()
{
    if(!device_references_)return kIOReturnBadArgument;
    if(quarantined_)return kIOReturnNotReady;
    --device_references_;return kIOReturnSuccess;
}
IOReturn NativeAdrenoMemory::publishForDevice(size_t offset,size_t bytes,bool writes,bool include_write_combined)
{
    if(!backed() || !prepared_ || quarantined_)return kIOReturnNotReady;
    if(!bytes || ((offset|bytes)&4095) || offset>bytes_ || bytes>bytes_-offset)return kIOReturnBadArgument;
    if(imported_)return maintainImported(offset,bytes,writes?NativeAdrenoCleanInvalidate:NativeAdrenoClean);
    if(write_combined_)   /* no CPU mapping should cache these pages; if one does, reach its lines through the physical pages */
        return include_write_combined?maintainImported(offset,bytes,writes?NativeAdrenoCleanInvalidate:NativeAdrenoClean):kIOReturnSuccess;
    return NativeAdrenoMaintainOwnedPages(static_cast<unsigned char *>(mapping_)+offset,bytes,
        writes?NativeAdrenoCleanInvalidate:NativeAdrenoClean);
}
IOReturn NativeAdrenoMemory::acquireDeviceWrites(size_t offset,size_t bytes)
{
    if(!backed() || !prepared_ || quarantined_)return kIOReturnNotReady;
    if(!bytes || ((offset|bytes)&4095) || offset>bytes_ || bytes>bytes_-offset)return kIOReturnBadArgument;
    /* Imported pages may hold the owner's unrelated dirty lines next to the GPU's writes: clean as well as invalidate. */
    if(imported_)return maintainImported(offset,bytes,NativeAdrenoCleanInvalidate);
    if(write_combined_)return kIOReturnSuccess;
    return NativeAdrenoMaintainOwnedPages(static_cast<unsigned char *>(mapping_)+offset,bytes,NativeAdrenoInvalidate);
}
/* Imported pages have no kernel mapping here (and write-combined ones only a non-cacheable one); maintain each span's part of
 * [offset, offset+bytes) by physical address. */
IOReturn NativeAdrenoMemory::maintainImported(size_t offset,size_t bytes,NativeAdrenoCacheOperation op)
{
    for(size_t i=0;i<span_count_;++i) {
        const NativeAdrenoPhysicalSpan &span=spans_[i];
        const size_t begin=offset>span.offset?offset:span.offset;
        const size_t end=offset+bytes<span.offset+span.bytes?offset+bytes:span.offset+span.bytes;
        if(begin>=end)continue;
        const IOReturn status=NativeAdrenoMaintainPhysicalPages(span.physical+(begin-span.offset),end-begin,op);
        if(status)return status;
    }
    return kIOReturnSuccess;
}
