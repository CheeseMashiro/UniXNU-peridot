// SPDX-License-Identifier: BSD-2-Clause-Patent
// Default-off peridot touch bring-up: GENI SE4 SPI, Goodix Berlin-D, RPMh supplies, TLMM pins.
// `peridot-touch=<n>`: 1 power and pins, 2 clocks, 3 GENI identity and chip probe, 4 report processing.
// `peridot-touch-hz=N`, `peridot-touch-flip=N` (1 mirror x, 2 mirror y), `peridot-touch-ms=N`.
#include <IOKit/IOService.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include "SmmuTakeover.h"
#include "TouchKernelLibc.h"
#include <libkern/c++/OSSharedPtr.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>
extern "C" {
#include "GeniSpi.h"
#include "GoodixBerlin.h"
#include "TouchBoard.h"
}

extern "C" {
volatile uint32_t native_touch_seq, native_touch_count, native_touch_stage_req, native_touch_stage_done,
    native_touch_frames, native_touch_valid;
volatile int native_touch_error;
volatile int native_touch_last_x = -1, native_touch_last_y = -1;
char native_touch_id_str[96] = "init";
volatile int native_touch_xs[TB_TOUCH_SLOTS], native_touch_ys[TB_TOUCH_SLOTS], native_touch_ids[TB_TOUCH_SLOTS];
/* PERIDOT_F528_ALS_PROX_HID: Goodix Berlin hardware palm/ear flag (cmd 0x70, rep[2] & 0x10) */
volatile uint32_t native_touch_palm;
volatile uint32_t native_touch_palm_cnt;
volatile uint32_t native_touch_palm_cmd_ok;
extern volatile uint32_t native_prox_near __attribute__((weak_import));
}

namespace {

struct Region {
    OSSharedPtr<IOMemoryMap> keep;
    uintptr_t va = 0;
};

bool mapRegion(uint64_t phys, uint64_t length, Region &region)
{
    IODeviceMemory *memory = IODeviceMemory::withRange(phys, length);

    if (!memory) {
        return false;
    }
    region.keep = OSSharedPtr<IOMemoryMap>(memory->map(kIOMapAnywhere | kIOMapInhibitCache), OSNoRetain);
    memory->release();
    region.va = region.keep ? static_cast<uintptr_t>(region.keep->getVirtualAddress()) : 0;
    return region.va != 0;
}

uint32_t rd32(uintptr_t base, uint32_t reg)
{
    return *reinterpret_cast<volatile uint32_t *>(base + reg);
}

void wr32(uintptr_t base, uint32_t reg, uint32_t value)
{
    *reinterpret_cast<volatile uint32_t *>(base + reg) = value;
    __asm__ volatile("dsb sy" ::: "memory");
}

Region gGcc, gTlmm, gWrapper, gSe, gRsc, gCmdDb;
uintptr_t gcc, tlmm, se, rsc, cmd_db;
struct geni_spi gSpi;
struct goodix_berlin_chip gChip;
uint32_t gSeSourceHz, gSeClockSelect;
unsigned gFlip;
void (*gTouchSink)(void *);
void *gTouchSinkContext;

constexpr uint32_t kGccVote = TB_GCC_VOTE_ENABLE;
constexpr uint32_t kGccGpll0Enable = TB_GCC_GPLL0_ENABLE;
constexpr uint32_t kGccGpll0Mode = TB_GCC_GPLL0_MODE;
constexpr uint32_t kS4Rcg = TB_S4_RCG;

uint32_t ioRd(void *ctx, uint32_t reg) { return rd32(reinterpret_cast<uintptr_t>(ctx), reg); }
void ioWr(void *ctx, uint32_t reg, uint32_t value) { wr32(reinterpret_cast<uintptr_t>(ctx), reg, value); }
void ioDelayUs(void *, unsigned us) { IODelay(us); }

void gpioConfigure(unsigned pin, unsigned function, unsigned pull, unsigned ma, bool output)
{
    wr32(tlmm, tb_tlmm_ctl(pin), pull | function << 2 | (ma / 2 - 1) << 6 | (output ? 1u << 9 : 0));
}

void gpioSet(unsigned pin, bool high) { wr32(tlmm, tb_tlmm_ctl(pin) + 4, high ? 2 : 0); }

// ---- RPMh (RSC v3.0) -----------------------------------------------------------------------------

#define TCS_ID                  0
#define TCS(reg)                (rsc + 0xd00 + 672 * TCS_ID + (reg))
#define TCS_COMMON(reg)         (rsc + 0xd00 + (reg))
#define TCS_IRQ_ENABLE          0x00
#define TCS_IRQ_STATUS          0x04
#define TCS_IRQ_CLEAR           0x08
#define TCS_WAIT_FOR_COMPLETION 0x20
#define TCS_CONTROL             0x24
#define TCS_CONTROL_ENABLE      (1u << 16)
#define TCS_CONTROL_TRIGGER     (1u << 24)
#define TCS_CMD_ENABLE          0x2c
#define TCS_CMD_MSGID(n)        (0x34 + 24 * (n))
#define TCS_CMD_ADDR(n)         (TCS_CMD_MSGID(n) + 4)
#define TCS_CMD_DATA(n)         (TCS_CMD_MSGID(n) + 8)
#define MSGID_WRITE_4_BYTES     0x10008
#define MSGID_RESPONSE          0x100
#define VRM_VOLTAGE             0
#define VRM_ENABLE              4
#define VRM_MODE                8
#define VRM_MODE_LDO_HPM        7

struct cmd_db_slave {
    uint16_t id, header_offset, data_offset, count, version, reserved[3];
};
struct cmd_db_header {
    uint32_t version;
    uint8_t magic[4];
    struct cmd_db_slave slave[8];
    uint32_t checksum, reserved;
};
struct cmd_db_entry {
    char id[8];
    uint32_t priority[2];
    uint32_t address;
    uint16_t length, offset;
};

uint32_t rpmhAddress(const char *name)
{
    const struct cmd_db_header *db = reinterpret_cast<const struct cmd_db_header *>(cmd_db);
    const uint8_t *data = reinterpret_cast<const uint8_t *>(db + 1);
    char id[8] = {};

    if (db->magic[0] != 0xdb || db->magic[1] != 0x30 || db->magic[2] != 0x03 || db->magic[3] != 0x0c) {
        printf("peridot-touch: no command database (magic %02x %02x %02x %02x)\n", db->magic[0], db->magic[1],
            db->magic[2], db->magic[3]);
        return 0;
    }
    for (unsigned i = 0; i < 7 && name[i]; i++) {
        id[i] = name[i];
    }
    for (unsigned s = 0; s < 8; s++) {
        const struct cmd_db_slave *slave = &db->slave[s];
        const struct cmd_db_entry *entry;

        if (slave->id == 0 || (uint32_t)slave->header_offset >= TB_CMD_DB_SIZE - 0x1000 || slave->count > 512) {
            continue;
        }
        entry = reinterpret_cast<const struct cmd_db_entry *>(data + slave->header_offset);
        for (unsigned i = 0; i < slave->count; i++) {
            if (memcmp(entry[i].id, id, sizeof(id)) == 0) {
                return entry[i].address;
            }
        }
    }
    return 0;
}

bool rpmhWait(uint32_t reg, uint32_t mask, uint32_t value, const char *what)
{
    for (int i = 0; i < 2000; i++) {
        if ((rd32(TCS_COMMON(reg), 0) & mask) == value) {
            return true;
        }
        IODelay(100);
    }
    printf("peridot-touch: RPMh timeout waiting for %s (register %#x = %#x)\n", what, reg, rd32(TCS_COMMON(reg), 0));
    return false;
}

bool rpmhWrite(const uint32_t *address, const uint32_t *data, unsigned count)
{
    uint32_t irqEnable = rd32(TCS_COMMON(TCS_IRQ_ENABLE), 0);
    uint32_t irqBit = 1u << TCS_ID;
    bool done;

    wr32(TCS(TCS_CMD_ENABLE), 0, 0);
    wr32(TCS(TCS_WAIT_FOR_COMPLETION), 0, 0);
    wr32(TCS(TCS_CONTROL), 0, rd32(TCS(TCS_CONTROL), 0) & ~TCS_CONTROL_TRIGGER);
    wr32(TCS(TCS_CONTROL), 0, rd32(TCS(TCS_CONTROL), 0) & ~TCS_CONTROL_ENABLE);
    wr32(TCS_COMMON(TCS_IRQ_CLEAR), 0, irqBit);
    for (unsigned i = 0; i < count; i++) {
        wr32(TCS(TCS_CMD_MSGID(i)), 0, MSGID_WRITE_4_BYTES | MSGID_RESPONSE);
        wr32(TCS(TCS_CMD_ADDR(i)), 0, address[i]);
        wr32(TCS(TCS_CMD_DATA(i)), 0, data[i]);
    }
    wr32(TCS(TCS_WAIT_FOR_COMPLETION), 0, (1u << count) - 1);
    wr32(TCS(TCS_CMD_ENABLE), 0, (1u << count) - 1);
    wr32(TCS_COMMON(TCS_IRQ_ENABLE), 0, irqEnable | irqBit);
    wr32(TCS(TCS_CONTROL), 0, TCS_CONTROL_ENABLE);
    wr32(TCS(TCS_CONTROL), 0, TCS_CONTROL_ENABLE | TCS_CONTROL_TRIGGER);
    done = rpmhWait(TCS_IRQ_STATUS, irqBit, irqBit, "the request");
    wr32(TCS(TCS_CONTROL), 0, rd32(TCS(TCS_CONTROL), 0) & ~TCS_CONTROL_TRIGGER);
    wr32(TCS(TCS_CONTROL), 0, rd32(TCS(TCS_CONTROL), 0) & ~TCS_CONTROL_ENABLE);
    wr32(TCS(TCS_CMD_ENABLE), 0, 0);
    wr32(TCS(TCS_WAIT_FOR_COMPLETION), 0, 0);
    wr32(TCS_COMMON(TCS_IRQ_CLEAR), 0, irqBit);
    wr32(TCS_COMMON(TCS_IRQ_ENABLE), 0, irqEnable);
    return done;
}

bool regulatorOn(const char *name, uint32_t millivolts)
{
    uint32_t base = rpmhAddress(name);
    uint32_t address[3] = { base + VRM_VOLTAGE, base + VRM_ENABLE, base + VRM_MODE };
    uint32_t data[3] = { millivolts, 1, VRM_MODE_LDO_HPM };

    if (base == 0 || (base >> 16 & 0xf) != 4) {
        printf("peridot-touch: RPMh has no regulator \"%s\" (address %#x)\n", name, base);
        return false;
    }
    if (!rpmhWrite(address, data, 3)) {
        return false;
    }
    printf("peridot-touch: %s on (%u mV)\n", name, millivolts);
    return true;
}

bool rpmhMaps()
{
    if (!rsc && !mapRegion(TB_RSC_BASE, TB_RSC_SIZE, gRsc)) {
        return false;
    }
    if (!cmd_db && !mapRegion(TB_CMD_DB_BASE, TB_CMD_DB_SIZE, gCmdDb)) {
        return false;
    }
    rsc = gRsc.va;
    cmd_db = gCmdDb.va;
    return rsc != 0 && cmd_db != 0;
}

// ---- board power and clocks ---------------------------------------------------------------------

bool powerOn()
{
    gpioSet(TB_GPIO_RESET, false);
    gpioConfigure(TB_GPIO_RESET, 0, 3, 8, true);
    gpioConfigure(TB_GPIO_INT, 0, 3, 8, false);
    if (!rpmhMaps()) {
        printf("peridot-touch: cannot map the RPMh\n");
        return false;
    }
    if (!regulatorOn("ldob23", 1800)) {
        return false;
    }
    IODelay(3000);
    if (!regulatorOn("ldob13", 3300)) {
        return false;
    }
    IODelay(10000);
    gpioSet(TB_GPIO_RESET, false);
    IODelay(15000);
    gpioSet(TB_GPIO_RESET, true);
    IODelay(100000);
    return true;
}

bool clocksOn()
{
    wr32(gcc, kGccGpll0Enable, rd32(gcc, kGccGpll0Enable) | 1u);
    for (int i = 0; i < 1000 && !(rd32(gcc, kGccGpll0Mode) & (1u << 31)); i++) {
        IODelay(10);
    }
    wr32(gcc, kGccVote, rd32(gcc, kGccVote) | TB_VOTE_CORE_2X | TB_VOTE_CORE | TB_VOTE_M_AHB | TB_VOTE_S_AHB);
    if (rd32(gcc, kS4Rcg + TB_RCG_DFSR_CMD) & 1u) {
        for (uint32_t level = 0; level < TB_DFS_LEVELS; level++) {
            uint32_t cfg = rd32(gcc, kS4Rcg + TB_RCG_PERF_CFG(level));
            uint32_t m = rd32(gcc, kS4Rcg + TB_RCG_PERF_M(level));
            uint32_t n = rd32(gcc, kS4Rcg + TB_RCG_PERF_N(level));
            uint64_t hz = tb_rcg_rate(cfg, m, n);

            if (hz >= 4000000 && level < 8 && (gSeSourceHz == 0 || hz < gSeSourceHz)) {
                gSeSourceHz = static_cast<uint32_t>(hz);
                gSeClockSelect = level;
            }
        }
        if (gSeSourceHz == 0) {
            printf("peridot-touch: the SE4 DFS table has no usable rate\n");
            return false;
        }
    } else {
        wr32(gcc, kS4Rcg + TB_RCG_CFG, (rd32(gcc, kS4Rcg + TB_RCG_CFG) & ~0x371fu) | 1u);
        wr32(gcc, kS4Rcg + TB_RCG_CMD, rd32(gcc, kS4Rcg + TB_RCG_CMD) | 1u);
        for (int i = 0; i < 500 && (rd32(gcc, kS4Rcg + TB_RCG_CMD) & 1u); i++) {
            IODelay(10);
        }
        if (rd32(gcc, kS4Rcg + TB_RCG_CMD) & 1u) {
            printf("peridot-touch: the SE4 clock does not take its configuration\n");
            return false;
        }
        gSeSourceHz = 19200000;
        gSeClockSelect = 0;
    }
    wr32(gcc, kGccVote, rd32(gcc, kGccVote) | TB_VOTE_SE4);
    for (int i = 0; i < 1000; i++) {
        if (!(rd32(gcc, TB_HALT_SE4) & TB_CBCR_CLK_OFF)) {
            printf("peridot-touch: SE4 source %u Hz, DFS level %u\n", gSeSourceHz, gSeClockSelect);
            return true;
        }
        IODelay(10);
    }
    printf("peridot-touch: SE4 clock stays off (%#x), wrapper %#x %#x %#x %#x\n", rd32(gcc, TB_HALT_SE4),
        rd32(gcc, TB_HALT_CORE_2X), rd32(gcc, TB_HALT_CORE), rd32(gcc, TB_HALT_M_AHB), rd32(gcc, TB_HALT_S_AHB));
    return false;
}

// ---- SM8635 GPI/GSI DMA SPI (gpi_dma0 @ 0x00a00000, EE2, SE4, proto=1 SPI) -------------------------
// Official peridot_orig.dtb:
//   qcom,gpi-dma@a00000 { iommus = <0x129 0xb6 0x00>; qcom,iommu-dma-addr-pool = <0x100000 0x100000>;
//                         qcom,gpi-ee-offset = <0x10000>; dma-coherent; }
//   apps-smmu@15000000  { dma-coherent; qcom,use-3-lvl-tables; }

struct GpiSpiState {
    Region mmio;
    Region appsSmmu;
    IOBufferMemoryDescriptor *evDesc = nullptr;
    IOBufferMemoryDescriptor *txDesc = nullptr;
    IOBufferMemoryDescriptor *rxDesc = nullptr;
    IOBufferMemoryDescriptor *bufDesc = nullptr;
    IOBufferMemoryDescriptor *l1Desc = nullptr;
    IOBufferMemoryDescriptor *l2Desc = nullptr;
    IOBufferMemoryDescriptor *l3Desc = nullptr;
    IOBufferMemoryDescriptor *l2HiDesc = nullptr;
    IOBufferMemoryDescriptor *l3HiDesc = nullptr;
    uintptr_t evVa = 0, txVa = 0, rxVa = 0, bufVa = 0;
    uintptr_t l1Va = 0, l2Va = 0, l3Va = 0, l2HiVa = 0, l3HiVa = 0;
    uint64_t evPa = 0, txPa = 0, rxPa = 0, bufPa = 0;
    uint64_t l1Pa = 0, l2Pa = 0, l3Pa = 0, l2HiPa = 0, l3HiPa = 0;
    uint32_t smmuCbOff = 0;
    uint32_t smmuCbOffA3 = 0;
    uint32_t eeOff = 0x10000u; /* Official DTB static GPII 0 (0x10000), fallback EE2 (0x18000) */
    uint32_t eeId = 0;
    uint32_t evRpIdx = 0, evWpIdx = 63, txWpIdx = 0, rxWpIdx = 0;
    uint32_t clkDiv = 20, clkSrc = 0;
    uint32_t xferLogs = 0;
    bool ready = false;
};

GpiSpiState gGpi;

constexpr uint32_t kGpiRingSlots = 64u;
constexpr uint32_t kGpiRingBytes = kGpiRingSlots * 16u;
constexpr uint64_t kGpiEvIova  = 0x00100000ULL;
constexpr uint64_t kGpiTxIova  = 0x00101000ULL;
constexpr uint64_t kGpiRxIova  = 0x00102000ULL;
constexpr uint64_t kGpiBufIova = 0x40000000ULL; /* Official DTB qupv3_0_geni_se (SID 0xa3) DMA pool */

static inline void gpiFlushRange(uintptr_t va, size_t bytes)
{
    uintptr_t start = va & ~static_cast<uintptr_t>(63u);
    uintptr_t end   = va + bytes;
    __asm__ volatile("dsb ish" ::: "memory");
    for (uintptr_t p = start; p < end; p += 64u) {
        __asm__ volatile("dc civac, %0" :: "r"(p) : "memory");
    }
    __asm__ volatile("dsb sy" ::: "memory");
}

IOBufferMemoryDescriptor *gpiAllocPage(uint64_t &paOut, uintptr_t &vaOut)
{
    IOBufferMemoryDescriptor *d = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
        kernel_task, kIODirectionInOut | kIOMemoryPhysicallyContiguous, 4096u, 0x0000000fffffffffULL);
    if (!d) {
        return nullptr;
    }
    if (d->prepare() != kIOReturnSuccess) {
        d->release();
        return nullptr;
    }
    void *va = d->getBytesNoCopy();
    if (!va) {
        d->complete();
        d->release();
        return nullptr;
    }
    bzero(va, 4096u);
    gpiFlushRange(reinterpret_cast<uintptr_t>(va), 4096u);
    IOByteCount segLen = 0;
    uint64_t pa = d->getPhysicalSegment(0, &segLen, 0);
    if (!pa || segLen < 4096u) {
        d->complete();
        d->release();
        return nullptr;
    }
    paOut = pa;
    vaOut = reinterpret_cast<uintptr_t>(va);
    return d;
}

bool gpiSetupAppsSmmuStage1()
{
    if (!mapRegion(0x15000000ULL, 0xd0000ULL, gGpi.appsSmmu)) {
        printf("peridot-touch: apps-smmu map failed\n");
        return false;
    }
    uintptr_t smmu = gGpi.appsSmmu.va;

    gGpi.l1Desc   = gpiAllocPage(gGpi.l1Pa,   gGpi.l1Va);
    gGpi.l2Desc   = gpiAllocPage(gGpi.l2Pa,   gGpi.l2Va);
    gGpi.l3Desc   = gpiAllocPage(gGpi.l3Pa,   gGpi.l3Va);
    gGpi.l2HiDesc = gpiAllocPage(gGpi.l2HiPa, gGpi.l2HiVa);
    gGpi.l3HiDesc = gpiAllocPage(gGpi.l3HiPa, gGpi.l3HiVa);
    if (!gGpi.l1Desc || !gGpi.l2Desc || !gGpi.l3Desc || !gGpi.l2HiDesc || !gGpi.l3HiDesc) {
        printf("peridot-touch: apps-smmu pt alloc failed\n");
        return false;
    }

    /* 4KB 3-level AArch64 Stage-1 page table (T0SZ=28 -> 36-bit VA):
     *   0x00100000..0x00103fff -> ev/tx/rx/buf (gpi-dma@a00000, SID 0xb6)
     *   0x40000000..0x40000fff -> buf          (qupv3_0_geni_se@ac0000, SID 0xa3)
     */
    constexpr uint64_t kAddrMask  = 0x0000fffffffff000ULL;
    constexpr uint64_t kTableDesc = 0x3ULL;
    constexpr uint64_t kPageAttrs = 0x0000000000000743ULL; /* Valid+Page | Attr0(WBWA) | AP=01 | SH=IS | AF=1 */
    uint64_t *l1   = reinterpret_cast<uint64_t *>(gGpi.l1Va);
    uint64_t *l2   = reinterpret_cast<uint64_t *>(gGpi.l2Va);
    uint64_t *l3   = reinterpret_cast<uint64_t *>(gGpi.l3Va);
    uint64_t *l2Hi = reinterpret_cast<uint64_t *>(gGpi.l2HiVa);
    uint64_t *l3Hi = reinterpret_cast<uint64_t *>(gGpi.l3HiVa);
    l1[0] = (gGpi.l2Pa & kAddrMask) | kTableDesc;
    l2[0] = (gGpi.l3Pa & kAddrMask) | kTableDesc;
    l3[0x100] = (gGpi.evPa  & kAddrMask) | kPageAttrs;
    l3[0x101] = (gGpi.txPa  & kAddrMask) | kPageAttrs;
    l3[0x102] = (gGpi.rxPa  & kAddrMask) | kPageAttrs;
    l3[0x103] = (gGpi.bufPa & kAddrMask) | kPageAttrs;
    l1[1] = (gGpi.l2HiPa & kAddrMask) | kTableDesc; /* VA 0x40000000..0x7fffffff */
    l2Hi[0] = (gGpi.l3HiPa & kAddrMask) | kTableDesc;
    l3Hi[0] = (gGpi.bufPa & kAddrMask) | kPageAttrs;
    gpiFlushRange(gGpi.l1Va, 4096u);
    gpiFlushRange(gGpi.l2Va, 4096u);
    gpiFlushRange(gGpi.l3Va, 4096u);
    gpiFlushRange(gGpi.l2HiVa, 4096u);
    gpiFlushRange(gGpi.l3HiVa, 4096u);

    const uint32_t idr0 = rd32(smmu, 0x20u);
    const uint32_t idr2 = rd32(smmu, 0x28u);
    const uint32_t oas  = (idr2 >> 4) & 0x7u;

    auto setupSid = [&](uint16_t sid, uint32_t &cbOut, uint32_t &slotOut, uint32_t &bankOut, bool &reuseOut) -> bool {
        UfsSmmuPlan splan = planUfsSmmu(sid, gGpi.bufPa, 4096u,
                                        [smmu](unsigned off) { return rd32(smmu, off); });
        if (splan.error) {
            printf("peridot-touch: apps-smmu sid=%#x plan FAIL err=%s slot=%u bank=%u\n",
                   sid, splan.error, splan.slot, splan.bank);
            return false;
        }
        const uint32_t bank = splan.bank;
        const uint32_t slot = splan.slot;
        const uint32_t cb   = (splan.pages + bank) * 4096u;
        cbOut    = cb;
        slotOut  = slot;
        bankOut  = bank;
        reuseOut = splan.reuse;

        wr32(smmu, cb + 0x00u, 0u);
        wr32(smmu, 0x1800u + 4u * bank, 1u);          /* CBA2R: VA64=1 */
        wr32(smmu, 0x1000u + 4u * bank, 0x0001f300u); /* CBAR: TYPE=S1_TRANS_S2_BYPASS | MEMATTR=0xf | BPSHCFG=3 */
        wr32(smmu, cb + 0x10u, oas | (1u << 4) | (7u << 15)); /* TCR2: PASIZE=oas, AS=1, SEP=7 */
        wr32(smmu, cb + 0x30u, (2u << 30) | 28u | (1u << 8) | (1u << 10) | (3u << 12) | (1u << 23));
        uint64_t ttbr0 = (static_cast<uint64_t>(bank & 0xffffu) << 48) | (gGpi.l1Pa & kAddrMask);
        wr32(smmu, cb + 0x20u, static_cast<uint32_t>(ttbr0));
        wr32(smmu, cb + 0x24u, static_cast<uint32_t>(ttbr0 >> 32));
        wr32(smmu, cb + 0x28u, 0u);
        wr32(smmu, cb + 0x2cu, 0u);
        wr32(smmu, cb + 0x38u, 0x000000ffu);          /* MAIR0: Attr0=Normal WBWA */
        wr32(smmu, cb + 0x3cu, 0u);
        wr32(smmu, cb + 0x58u, 0xffffffffu);          /* clear FSR */
        wr32(smmu, cb + 0x610u, bank & 0xffffu);      /* TLBIASID (+0x610) */
        wr32(smmu, cb + 0x7f0u, 0xffffffffu);         /* TLBSYNC */
        for (int i = 0; i < 1000 && (rd32(smmu, cb + 0x7f4u) & 1u); ++i) {
            IODelay(1);
        }
        wr32(smmu, cb + 0x00u, 0x1107u);              /* SCTLR: ASIDPNE | HUPCF | AFE | TRE | M */
        wr32(smmu, 0x0c00u + 4u * slot, bank);        /* S2CR: TYPE=TRANSLATE, CBNDX=bank */
        wr32(smmu, 0x0800u + 4u * slot, 0x80000000u | sid); /* SMR: VALID | SID */

        uint32_t r_smr = rd32(smmu, 0x0800u + 4u * slot);
        uint32_t r_s2c = rd32(smmu, 0x0c00u + 4u * slot);
        uint32_t r_ctl = rd32(smmu, cb + 0x00u);
        return (r_smr == (0x80000000u | sid)) && (r_s2c == bank) && ((r_ctl & 1u) == 1u);
    };

    uint32_t slotB6 = 0, bankB6 = 0, slotA3 = 0, bankA3 = 0;
    bool reuseB6 = false, reuseA3 = false;
    bool okB6 = setupSid(0x00b6u, gGpi.smmuCbOff,   slotB6, bankB6, reuseB6);
    bool okA3 = setupSid(0x00a3u, gGpi.smmuCbOffA3, slotA3, bankA3, reuseA3);
    printf("peridot-touch: apps-smmu s1g b6(ok=%u s=%u b=%u r=%u) a3(ok=%u s=%u b=%u r=%u) idr=%#x bufPa=%#llx\n",
           okB6 ? 1u : 0u, slotB6, bankB6, reuseB6 ? 1u : 0u,
           okA3 ? 1u : 0u, slotA3, bankA3, reuseA3 ? 1u : 0u,
           idr0, static_cast<unsigned long long>(gGpi.bufPa));
    return okB6 && okA3;
}

bool gpiSpiInit(unsigned hz)
{
    if (!mapRegion(0x00a00000ULL, 0x60000ULL, gGpi.mmio)) {
        printf("peridot-touch: gpi1 map failed\n");
        return false;
    }
    uintptr_t base = gGpi.mmio.va;

    /* 0. Align with stock spi-msm-geni.ko (FIFO_DISABLE=1 skips geni_se_init; only OUTPUT_CTRL=0x7f + CS_TOGGLE=0) */
    uint32_t se_gsi_pre = rd32(se, SE_GSI_EVENT_EN);
    wr32(se, GENI_OUTPUT_CTRL, GENI_DEFAULT_IO_OUTPUT_CTRL);
    IODelay(10);
    wr32(se, SE_SPI_TRANS_CFG, rd32(se, SE_SPI_TRANS_CFG) & ~GENI_CS_TOGGLE);
    uint32_t se_dma = rd32(se, SE_GENI_DMA_MODE_EN), se_gsi = rd32(se, SE_GSI_EVENT_EN), se_st = rd32(se, SE_GENI_STATUS);

    gGpi.evDesc  = gpiAllocPage(gGpi.evPa,  gGpi.evVa);
    gGpi.txDesc  = gpiAllocPage(gGpi.txPa,  gGpi.txVa);
    gGpi.rxDesc  = gpiAllocPage(gGpi.rxPa,  gGpi.rxVa);
    gGpi.bufDesc = gpiAllocPage(gGpi.bufPa, gGpi.bufVa);
    if (!gGpi.evDesc || !gGpi.txDesc || !gGpi.rxDesc || !gGpi.bufDesc) {
        printf("peridot-touch: gpi1 ring alloc failed\n");
        return false;
    }

    if (!gpiSetupAppsSmmuStage1()) {
        return false;
    }

    auto initEe = [&](uint32_t eeId, uint32_t &scrPre, uint32_t &evStOut, uint32_t &txAOut, uint32_t &txSOut,
                      uint32_t &rxAOut, uint32_t &rxSOut) -> bool {
        const uint32_t ee = 0x10000u + 0x4000u * eeId;
        scrPre = rd32(base, ee + 0x3400u);
        /* Polled mode: INTSET=1 (IRQ, never MSI), TYPE_IRQ_MSK=0 (mask GIC output, keep EV ring active) */
        wr32(base, ee + 0x3088u, 0x0u);       /* TYPE_IRQ_MSK = 0 (no GIC IRQ line) */
        wr32(base, ee + 0x30b8u, 0x0u);       /* SRC_IEOB_IRQ_MSK */
        wr32(base, ee + 0x3098u, 0x0u);       /* SRC_CH_IRQ_MSK */
        wr32(base, ee + 0x309cu, 0x0u);       /* SRC_EV_CH_IRQ_MSK */
        wr32(base, ee + 0x3108u, 0x0u);       /* GLOB_IRQ_EN */
        wr32(base, ee + 0x3120u, 0x0u);       /* GPII_IRQ_EN */
        wr32(base, ee + 0x3188u, 0u);         /* MSI_BASE_LSB */
        wr32(base, ee + 0x318cu, 0u);         /* MSI_BASE_MSB */
        wr32(base, ee + 0x3400u, 0u);         /* CNTXT_SCRATCH_0 */
        wr32(base, ee + 0x3404u, 0u);         /* CNTXT_SCRATCH_1 */
        wr32(base, ee + 0x3180u, 0x1u);       /* CNTXT_INTSET = IRQ */
        wr32(base, ee + 0x3200u, 0u);         /* ERROR_LOG */

        auto pollEv = [&](uint32_t want) -> uint32_t {
            for (int i = 0; i < 2000; ++i) {
                uint32_t st = (rd32(base, ee + 0x1000u) >> 20) & 0xfu;
                if (st == want) return st;
                IODelay(10);
            }
            return (rd32(base, ee + 0x1000u) >> 20) & 0xfu;
        };
        auto pollCh = [&](uint32_t ch, uint32_t want) -> uint32_t {
            for (int i = 0; i < 2000; ++i) {
                uint32_t st = (rd32(base, ee + 0x80u * ch) >> 20) & 0xfu;
                if (st == want) return st;
                IODelay(10);
            }
            return (rd32(base, ee + 0x80u * ch) >> 20) & 0xfu;
        };

        /* 1. Event Ring 0 ALLOCATE -> 32-bit IOVA 0x00100000 */
        wr32(base, ee + 0x3010u, 0x00000000u);
        evStOut = pollEv(1u);
        wr32(base, ee + 0x30a4u, rd32(base, ee + 0x3094u));
        txAOut = rxAOut = txSOut = rxSOut = 0u;
        if (evStOut != 1u) {
            return false;
        }
        wr32(base, ee + 0x1000u, (16u << 24) | (1u << 16) | 2u);
        wr32(base, ee + 0x1004u, kGpiRingBytes);
        wr32(base, ee + 0x1008u, static_cast<uint32_t>(kGpiEvIova));
        wr32(base, ee + 0x100cu, 0u);
        wr32(base, ee + 0x2104u, 0u);
        wr32(base, ee + 0x1020u, 0u);
        wr32(base, ee + 0x1028u, 0u);
        wr32(base, ee + 0x102cu, 0u);
        wr32(base, ee + 0x1030u, 0u);
        wr32(base, ee + 0x1034u, 0u);
        gGpi.evRpIdx = 0u;
        gGpi.evWpIdx = kGpiRingSlots - 1u;
        wr32(base, ee + 0x2100u, static_cast<uint32_t>(kGpiEvIova + gGpi.evWpIdx * 16u));

        /* 2. TX CH0 ALLOCATE -> 32-bit IOVA 0x00101000 */
        wr32(base, ee + 0x3008u, (0u << 24) | 0u);
        txAOut = pollCh(0u, 1u);
        wr32(base, ee + 0x30a0u, rd32(base, ee + 0x3090u));
        if (txAOut == 1u) {
            wr32(base, ee + 0x0000u, (16u << 24) | (1u << 3) | 2u);
            wr32(base, ee + 0x0004u, kGpiRingBytes);
            wr32(base, ee + 0x0008u, static_cast<uint32_t>(kGpiTxIova));
            wr32(base, ee + 0x000cu, 0u);
            wr32(base, ee + 0x2004u, 0u);
            wr32(base, ee + 0x0060u, (1u << 16) | (1u << 4) | 4u);
            wr32(base, ee + 0x0064u, 0u);
            wr32(base, ee + 0x0068u, 0u);
            wr32(base, ee + 0x006cu, 0u);
            wr32(base, ee + 0x005cu, 1u);
        }
        /* 3. RX CH1 ALLOCATE -> 32-bit IOVA 0x00102000 */
        wr32(base, ee + 0x3008u, (0u << 24) | 1u);
        rxAOut = pollCh(1u, 1u);
        wr32(base, ee + 0x30a0u, rd32(base, ee + 0x3090u));
        if (rxAOut == 1u) {
            wr32(base, ee + 0x0080u, (16u << 24) | (0u << 3) | 2u);
            wr32(base, ee + 0x0084u, kGpiRingBytes);
            wr32(base, ee + 0x0088u, static_cast<uint32_t>(kGpiRxIova));
            wr32(base, ee + 0x008cu, 0u);
            wr32(base, ee + 0x200cu, 0u);
            wr32(base, ee + 0x00e0u, (0u << 16) | (1u << 4) | 4u);
            wr32(base, ee + 0x00e4u, 0u);
            wr32(base, ee + 0x00e8u, 0u);
            wr32(base, ee + 0x00ecu, 0u);
            wr32(base, ee + 0x00dcu, 1u);
        }
        if (txAOut == 1u && rxAOut == 1u) {
            wr32(base, ee + 0x3008u, (1u << 24) | 0u);
            txSOut = pollCh(0u, 2u);
            wr32(base, ee + 0x3008u, (1u << 24) | 1u);
            rxSOut = pollCh(1u, 2u);
            wr32(base, ee + 0x30a0u, rd32(base, ee + 0x3090u));
        }
        if (txSOut == 2u && rxSOut == 2u) {
            gGpi.eeId  = eeId;
            gGpi.eeOff = ee;
            return true;
        }
        return false;
    };

    /* Official DTB: spi@a90000 uses static GPII 0 (dmas cell[4]=0x02 -> gpii_id=0); fallback EE2 */
    uint32_t scrPre = 0, evSt = 0, txA = 0, txS = 0, rxA = 0, rxS = 0;
    bool ok = initEe(0u, scrPre, evSt, txA, txS, rxA, rxS);
    if (!ok) {
        printf("peridot-touch: gpi0 ee0 fail (ev=%u tx=%u->%u rx=%u->%u), trying ee2\n", evSt, txA, txS, rxA, rxS);
        ok = initEe(2u, scrPre, evSt, txA, txS, rxA, rxS);
    }

    gGpi.txWpIdx = 0u;
    gGpi.rxWpIdx = 0u;
    gGpi.clkSrc = gSeClockSelect;
    uint32_t div = (hz > 0u) ? ((gSeSourceHz + hz - 1u) / hz) : 20u;
    if (div < 1u) div = 1u;
    if (div > 4095u) div = 4095u;
    gGpi.clkDiv = div;
    gGpi.ready = ok;
    printf("peridot-touch: gpi0 ee%u iova=0x100000 scr=%#x se(dma=%#x gsi=%#x->%#x st=%#x) ev=%u tx=%u->%u rx=%u->%u div=%u rdy=%u\n",
           gGpi.eeId, scrPre, se_dma, se_gsi_pre, se_gsi, se_st, evSt, txA, txS, rxA, rxS, gGpi.clkDiv, gGpi.ready ? 1u : 0u);
    if (gGpi.ready) {
        IODelay(150000);
    }
    return gGpi.ready;
}

bool gpiSpiTransfer(const uint8_t *tx, uint8_t *rx, size_t length)
{
    if (!gGpi.ready || length == 0u || length > 2048u) {
        return false;
    }
    uintptr_t base = gGpi.mmio.va;
    const uint32_t ee = gGpi.eeOff;
    uint8_t *txBuf = reinterpret_cast<uint8_t *>(gGpi.bufVa);
    uint8_t *rxBuf = reinterpret_cast<uint8_t *>(gGpi.bufVa + 2048u);
    for (size_t i = 0; i < length; ++i) {
        txBuf[i] = tx ? tx[i] : 0u;
        if (rx) rxBuf[i] = 0xeeu;
    }
    gpiFlushRange(gGpi.bufVa, 4096u);

    const bool needRx = (rx != nullptr);
    const uint32_t cmd = needRx ? 3u : 1u; /* SPI_DUPLEX=3, SPI_TX=1 */

    auto writeTre = [](uintptr_t ringVa, uint32_t &idx, uint32_t d0, uint32_t d1, uint32_t d2, uint32_t d3) {
        uint32_t *t = reinterpret_cast<uint32_t *>(ringVa + idx * 16u);
        t[0] = d0;
        t[1] = d1;
        t[2] = d2;
        t[3] = d3;
        idx = (idx + 1u) & (kGpiRingSlots - 1u);
    };

    if (needRx) {
        uint64_t rva = kGpiBufIova + 2048u;
        writeTre(gGpi.rxVa, gGpi.rxWpIdx,
                 static_cast<uint32_t>(rva), 0u,
                 static_cast<uint32_t>(length) & 0xffffffu,
                 (0x10u << 16));
        gpiFlushRange(gGpi.rxVa, kGpiRingBytes);
    }

    writeTre(gGpi.txVa, gGpi.txWpIdx,
             4u | (1u << 24) | (1u << 25),
             0u,
             (gGpi.clkDiv & 0xfffu) | ((gGpi.clkSrc & 0xfu) << 16),
             (0x22u << 16) | 1u);

    writeTre(gGpi.txVa, gGpi.txWpIdx,
             cmd & 0x1fu,
             0u,
             0u,
             (0x20u << 16) | 1u | (needRx ? (1u << 11) : 0u));

    writeTre(gGpi.txVa, gGpi.txWpIdx,
             static_cast<uint32_t>(kGpiBufIova), 0u,
             static_cast<uint32_t>(length) & 0xffffffu,
             (0x10u << 16) | (1u << 9));

    gpiFlushRange(gGpi.txVa, kGpiRingBytes);

    if (needRx) {
        wr32(base, ee + 0x2008u, static_cast<uint32_t>(kGpiRxIova + gGpi.rxWpIdx * 16u));
    }
    wr32(base, ee + 0x2000u, static_cast<uint32_t>(kGpiTxIova + gGpi.txWpIdx * 16u));

    bool txDone = false, rxDone = !needRx, hadErr = false;
    uint32_t evCount = 0, lastType = 0, lastCh = 0, lastCode = 0, lastLen = 0;
    for (int poll = 0; poll < 5000 && !(txDone && rxDone); ++poll) {
        uint32_t hwRp = rd32(base, ee + 0x1010u);
        uint32_t hwIdx = ((hwRp - static_cast<uint32_t>(kGpiEvIova)) / 16u) & (kGpiRingSlots - 1u);
        if (hwIdx != gGpi.evRpIdx) {
            gpiFlushRange(gGpi.evVa, kGpiRingBytes);
            while (gGpi.evRpIdx != hwIdx) {
                const uint32_t *e = reinterpret_cast<const uint32_t *>(gGpi.evVa + gGpi.evRpIdx * 16u);
                uint32_t d2 = e[2], d3 = e[3];
                lastLen  = d2 & 0xffffffu;
                lastCode = (d2 >> 24) & 0xffu;
                lastType = (d3 >> 16) & 0xffu;
                lastCh   = (d3 >> 24) & 0xffu;
                ++evCount;
                if (lastType == 0x22u) {
                    if (lastCode == 16u) hadErr = true;
                    if (lastCh == 0u) txDone = true;
                    if (lastCh == 1u) rxDone = true;
                }
                gGpi.evRpIdx = (gGpi.evRpIdx + 1u) & (kGpiRingSlots - 1u);
                gGpi.evWpIdx = (gGpi.evWpIdx + 1u) & (kGpiRingSlots - 1u);
            }
            wr32(base, ee + 0x2100u, static_cast<uint32_t>(kGpiEvIova + gGpi.evWpIdx * 16u));
            wr32(base, ee + 0x30c0u, 1u);
        } else {
            IODelay(10);
        }
    }

    bool ok = txDone && rxDone && !hadErr;
    if (ok && rx) {
        gpiFlushRange(gGpi.bufVa + 2048u, length);
        for (size_t i = 0; i < length; ++i) {
            rx[i] = rxBuf[i];
        }
    }
    if (!ok && gGpi.xferLogs < 6u) {
        uint32_t cbfsr   = rd32(gGpi.appsSmmu.va, gGpi.smmuCbOff + 0x58u);
        uint32_t cbfsrA3 = rd32(gGpi.appsSmmu.va, gGpi.smmuCbOffA3 + 0x58u);
        uint32_t gfsr    = rd32(gGpi.appsSmmu.va, 0x48u);
        uint32_t errl  = rd32(base, ee + 0x3200u);
        uint32_t txrp  = rd32(base, ee + 0x0010u);
        uint32_t sest  = rd32(se, SE_GENI_STATUS);
        uint8_t b0 = (rx && length > 0) ? rx[0] : 0;
        uint8_t b1 = (rx && length > 1) ? rx[1] : 0;
        uint8_t b2 = (rx && length > 2) ? rx[2] : 0;
        uint8_t b3 = (rx && length > 3) ? rx[3] : 0;
        printf("peridot-touch: gpi xfer#%u len=%zu cmd=%u ok=%u d=%u/%u evs=%u last=(%#x,%u,%u,%u) rx=%02x%02x%02x%02x rp=%#x se=%#x err=%#x fsr=%#x/%#x/%#x\n",
               gGpi.xferLogs, length, cmd, ok ? 1u : 0u, txDone ? 1u : 0u, rxDone ? 1u : 0u,
               evCount, lastType, lastCh, lastCode, lastLen, b0, b1, b2, b3,
               txrp, sest, errl, cbfsr, cbfsrA3, gfsr);
        ++gGpi.xferLogs;
    }
    return ok;
}

bool geniSetup(unsigned hz)
{
    struct geni_io seIo = { reinterpret_cast<void *>(gSe.va), ioRd, ioWr, ioDelayUs };
    struct geni_io wrapperIo = { reinterpret_cast<void *>(gWrapper.va), ioRd, ioWr, ioDelayUs };

    for (unsigned pin = TB_GPIO_MISO; pin <= TB_GPIO_CS; pin++) {
        gpioConfigure(pin, TB_FUNC_QUP0_SE4, 0, 6, false);
    }
    gSpi = {};
    gSpi.se = seIo;
    gSpi.wrapper = wrapperIo;
    gSpi.poll_limit = 400000;
    gSpi.poll_only = 1;
    int rc = geni_spi_read_info(&gSpi);

    printf("peridot-touch: GENI firmware %#x, protocol %u, FIFO disable %#x, params %#x, QUP %#x\n",
        gSpi.info.fw_revision, gSpi.info.protocol, gSpi.info.if_disable, gSpi.info.hw_param0, gSpi.info.qup_hw_version);
    if (rc) {
        printf("peridot-touch: GENI read_info failed (%d)\n", rc);
        return false;
    }
    if (gSpi.info.protocol != GENI_PROTO_SPI) {
        printf("peridot-touch: SE4 is not configured for SPI (%u)\n", gSpi.info.protocol);
        return false;
    }
    if (gSpi.info.fifo_disabled) {
        printf("peridot-touch: SE4 FIFO disabled -> using SM8635 GPI/GSI DMA\n");
        bool gok = gpiSpiInit(hz);
        if (!gok) {
            extern int snprintf_t100(char *, size_t, const char *, ...) __asm("_snprintf");
            snprintf_t100(native_touch_id_str, sizeof(native_touch_id_str), "gpi_fail fw=%#x p=%u", gSpi.info.fw_revision, gSpi.info.protocol);
        }
        return gok;
    }
    rc = geni_spi_init(&gSpi);
    if (!rc) {
        rc = geni_spi_set_clock(&gSpi, hz, gSeSourceHz, gSeClockSelect);
    }
    if (!rc) {
        rc = geni_spi_setup(&gSpi, TB_SPI_MODE, 0);
    }
    if (rc) {
        printf("peridot-touch: GENI SPI setup failed (%d)\n", rc);
        return false;
    }
    printf("peridot-touch: GENI SPI at %u Hz\n", hz);
    return true;
}

bool busTransfer(void *, const uint8_t *tx, uint8_t *rx, size_t length)
{
    const bool ok = gGpi.ready ? gpiSpiTransfer(tx, rx, length)
                               : (geni_spi_transfer(&gSpi, tx, rx, length, 0) == 0);
    /* PERIDOT_F528_ALS_PROX_HID: intercept 8-byte Goodix Berlin touch event header at touch_address.
     * Verified in stock goodix_core.ko brl_event_handler @ 0xc428: (rep[2] & 0x10) is hardware palm/ear. */
    if (ok && rx && tx && length >= 16u && tx[0] == 0xf1u && gChip.touch_address != 0u) {
        const uint32_t addr = ((uint32_t)tx[1] << 24) | ((uint32_t)tx[2] << 16) |
                              ((uint32_t)tx[3] << 8)  | (uint32_t)tx[4];
        if (addr == gChip.touch_address) {
            const uint8_t *rep = rx + 8u;
            if ((rep[0] & GOODIX_BERLIN_STATUS_TOUCH) != 0u &&
                (rep[0] & GOODIX_BERLIN_STATUS_REQUEST) == 0u) {
                uint32_t sum = 0u;
                bool blank = true;
                for (unsigned i = 0u; i < 6u; ++i) {
                    sum += rep[i];
                    blank &= (rep[i] == 0u || rep[i] == 0xffu);
                }
                const uint16_t csum = (uint16_t)((uint16_t)rep[6] | ((uint16_t)rep[7] << 8));
                if (!blank && (uint16_t)sum == csum) {
                    const uint32_t palm = (rep[2] & 0x10u) ? 1u : 0u;
                    const uint32_t prev = __atomic_exchange_n(&native_touch_palm, palm, __ATOMIC_ACQ_REL);
                    if (palm != prev && palm != 0u) {
                        __atomic_fetch_add(&native_touch_palm_cnt, 1u, __ATOMIC_RELAXED);
                    }
                }
            }
        }
    }
    return ok;
}

void busDelay(void *, unsigned ms) { IODelay(ms * 1000); }

void chipReset(void *)
{
    __atomic_store_n(&native_touch_palm, 0u, __ATOMIC_RELEASE);
    gpioSet(TB_GPIO_RESET, false);
    IODelay(10000);
    gpioSet(TB_GPIO_RESET, true);
    IODelay(120000);
}

struct goodix_berlin_bus gBus = {
    nullptr, busTransfer, busDelay, chipReset,
};

void publish(unsigned count, const struct goodix_berlin_contact *contacts)
{
    int xs[TB_TOUCH_SLOTS], ys[TB_TOUCH_SLOTS], ids[TB_TOUCH_SLOTS];

    for (unsigned i = 0; i < count && i < TB_TOUCH_SLOTS; i++) {
        uint32_t x = contacts[i].x, y = contacts[i].y;
        uint32_t maxX = gChip.max_x ? gChip.max_x : TB_TOUCH_MAX_X;
        uint32_t maxY = gChip.max_y ? gChip.max_y : TB_TOUCH_MAX_Y;

        x = x >= maxX ? 65535 : static_cast<uint32_t>(static_cast<uint64_t>(x) * 65535 / maxX);
        y = y >= maxY ? 65535 : static_cast<uint32_t>(static_cast<uint64_t>(y) * 65535 / maxY);
        if (gFlip & 1) {
            x = 65535 - x;
        }
        if (gFlip & 2) {
            y = 65535 - y;
        }
        xs[i] = static_cast<int>(x);
        ys[i] = static_cast<int>(y);
        ids[i] = contacts[i].id;
    }
    native_touch_seq = native_touch_seq + 1;
    __asm__ volatile("dmb ish" ::: "memory");
    native_touch_count = count;
    for (unsigned i = 0; i < count && i < TB_TOUCH_SLOTS; i++) {
        native_touch_xs[i] = xs[i];
        native_touch_ys[i] = ys[i];
        native_touch_ids[i] = ids[i];
    }
    native_touch_last_x = count ? xs[0] : -1;
    native_touch_last_y = count ? ys[0] : -1;
    __asm__ volatile("dmb ish" ::: "memory");
    native_touch_seq = native_touch_seq + 1;
    if (void (*sink)(void *) = __atomic_load_n(&gTouchSink, __ATOMIC_ACQUIRE)) {
        sink(gTouchSinkContext);
    }
}

// The stock ABL device tree lists two touch variants behind spi@a90000 chip select 0:
// xiaomi_touch@0 with compatible "xiaomi,peridot-spi", "focaltech,n16t-3683g-spi" (panels
// 0x5e0, 0x5e1, 0x5e2, 0x5d2) and a goodix-berlin@0 node (panels 0x5dc-0x5df).  Which one is
// fitted depends on the unit's panel, which the bootloader selects through
// msm_drm.dsi_display0.  Log both answers before a protocol is trusted: the Goodix
// identification pattern (write and read back 0xaa at 0x10000) and the FocalTech chip-id
// register 0xA3.  Until a unit reports a Goodix pattern match, the FocalTech variant is the
// expected one for a peridot with a n16t panel.
void logIdentity()
{
    struct goodix_berlin_chip probe = {};
    static const uint8_t ftChipId[3] = { 0xA3, 0x00, 0x00 };
    uint8_t frame[8] = {};
    bool goodix, ft;

    probe.bus = &gBus;
    goodix = goodix_berlin_confirm(&probe);
    ft = gBus.transfer(gBus.context, ftChipId, frame, sizeof(frame));
    printf("peridot-touch: identity goodix=%d ft(%s) %02x %02x %02x %02x %02x %02x %02x %02x\n",
        goodix ? 1 : 0, ft ? "ok" : "no",
        frame[0], frame[1], frame[2], frame[3], frame[4], frame[5], frame[6], frame[7]);
    {
        extern int printf_t96(const char *) __asm("_printf");
        extern int snprintf_t96(char *, size_t, const char *, ...) __asm("_snprintf");
        char _tb[160];
        snprintf_t96(native_touch_id_str, sizeof(native_touch_id_str), "g=%d ft=%s:%02x%02x%02x%02x%02x%02x%02x%02x",
            goodix ? 1 : 0, ft ? "ok" : "no",
            frame[0], frame[1], frame[2], frame[3], frame[4], frame[5], frame[6], frame[7]);
        snprintf_t96(_tb, sizeof(_tb), "TOUCH96# %s\n", native_touch_id_str);
        printf_t96(_tb);
    }
}

bool probeChip()
{
    gChip = {};
    gChip.bus = &gBus;
    logIdentity();
    gChip.max_x = TB_TOUCH_MAX_X;
    gChip.max_y = TB_TOUCH_MAX_Y;
    for (int attempt = 0; attempt < 3; attempt++) {
        chipReset(nullptr);
        if (goodix_berlin_confirm(&gChip) && goodix_berlin_probe(&gChip, true)) {
            if (gChip.max_x < 4096 || gChip.max_y < 4096) {
                gChip.max_x = TB_TOUCH_MAX_X;
                gChip.max_y = TB_TOUCH_MAX_Y;
            }
            /* PERIDOT_F528_ALS_PROX_HID: enable Goodix Berlin DSP palm/ear detector (brl_palm_on cmd=0x70). */
            if (gChip.command_address != 0u) {
                uint8_t cmdBuf[16] = { 0x00u, 0x00u, 0x06u, 0x70u, 0x01u, 0x00u, 0x77u, 0x00u };
                uint8_t ans[16] = {};
                bool palmAck = false;
                for (int ca = 0; ca < 4 && !palmAck; ++ca) {
                    if (goodix_berlin_write(&gChip, gChip.command_address, cmdBuf, sizeof(cmdBuf))) {
                        for (int lk = 0; lk < 6; ++lk) {
                            if (goodix_berlin_read(&gChip, gChip.command_address, ans, sizeof(ans)) &&
                                ans[1] == 0x80u) {
                                palmAck = true;
                                __atomic_store_n(&native_touch_palm_cmd_ok, 1u, __ATOMIC_RELEASE);
                                break;
                            }
                            IODelay(1000);
                        }
                    }
                }
                if (!palmAck && goodix_berlin_command(&gChip, 0x70u, 0x01u)) {
                    __atomic_store_n(&native_touch_palm_cmd_ok, 2u, __ATOMIC_RELEASE);
                }
            }
            native_touch_stage_done = 3;
            return true;
        }
        printf("peridot-touch: probe %d failed\n", attempt + 1);
    }
    return false;
}

/* PERIDOT_F294_STANDBY_POWER: display-off / idle adaptive SPI poll interval */
extern "C" volatile uint32_t peridot_display_off __attribute__((weak_import));
extern "C" void peridot_power_note_touch_activity(void) __attribute__((weak_import));
extern "C" volatile uint32_t native_touch_poll_ms = 5u;

void touchThread(void *, wait_result_t)
{
    thread_set_thread_name(current_thread(), "peridot-touch");
    unsigned stage = native_touch_stage_req;
    unsigned hz = TB_SPI_DEFAULT_HZ, flip = 0, interval = 5;

    PE_parse_boot_argn("peridot-touch-hz", &hz, sizeof hz);
    PE_parse_boot_argn("peridot-touch-flip", &flip, sizeof flip);
    PE_parse_boot_argn("peridot-touch-ms", &interval, sizeof interval);
    if (hz < 100000 || hz > TB_SPI_MAX_HZ) {
        hz = TB_SPI_DEFAULT_HZ;
    }
    if (interval < 2 || interval > 100) {
        interval = 8;
    }
    gFlip = flip;
    if (!mapRegion(TB_GCC_BASE, TB_GCC_SIZE, gGcc) || !mapRegion(TB_TLMM_BASE, 0x90000, gTlmm)) {
        native_touch_error = -12;
        return;
    }
    gcc = gGcc.va;
    tlmm = gTlmm.va;
    if (!powerOn()) {
        native_touch_error = -5;
        return;
    }
    native_touch_stage_done = 1;
    if (stage < 2) {
        return;
    }
    if (!clocksOn()) {
        native_touch_error = -6;
        return;
    }
    native_touch_stage_done = 2;
    if (stage < 3) {
        return;
    }
    if (!mapRegion(TB_QUP_WRAPPER_BASE, 0x1000, gWrapper) || !mapRegion(TB_SE_BASE, TB_SE_SIZE, gSe)) {
        native_touch_error = -12;
        return;
    }
    se = gSe.va;
    if (!geniSetup(hz)) {
        native_touch_error = -7;
        return;
    }
    if (!probeChip()) {
        native_touch_error = -8;
        {
            extern int printf_t96(const char *) __asm("_printf");
            extern int snprintf_t96(char *, size_t, const char *, ...) __asm("_snprintf");
            char _tb[120];
            snprintf_t96(_tb, sizeof(_tb), "TOUCH96# done=%u err=%d\n", native_touch_stage_done, native_touch_error);
            printf_t96(_tb);
        }
        return;
    }
    if (stage < 4) {
        return;
    }
    unsigned lastCount = 0, errors = 0, idlePolls = 0;
    for (;;) {
        struct goodix_berlin_contact contacts[TB_TOUCH_SLOTS] = {};
        unsigned count = 0;
        enum goodix_berlin_poll poll = goodix_berlin_poll(&gChip, contacts, &count);

        if (poll == GOODIX_BERLIN_POLL_TOUCH) {
            native_touch_valid = native_touch_valid + 1;
            native_touch_frames = native_touch_frames + 1;
            publish(count, contacts);
            lastCount = count;
            errors = 0;
            idlePolls = 0;
            if (peridot_power_note_touch_activity) peridot_power_note_touch_activity();
        } else if (poll == GOODIX_BERLIN_POLL_IDLE) {
            // Goodix Berlin sets report[0]==0 whenever no new scan frame is ready yet
            // (normal inter-frame gap while a finger is touching or swiping). True lift-off
            // arrives as GOODIX_BERLIN_POLL_TOUCH with count==0; never synthesize a fake
            // lift-off on IDLE, or continuous swipes (Home bar / Control Center) get chopped.
            errors = 0;
        } else if (poll == GOODIX_BERLIN_POLL_RESET) {
            printf("peridot-touch: the chip asked for a reset\n");
            if (lastCount != 0) {
                publish(0, contacts);
                lastCount = 0;
            }
            chipReset(nullptr);
            if (!probeChip()) {
                native_touch_error = -9;
                return;
            }
            lastCount = 0;
        } else if (++errors >= 8) {
            printf("peridot-touch: %u read errors; resetting\n", errors);
            if (lastCount != 0) {
                publish(0, contacts);
                lastCount = 0;
            }
            chipReset(nullptr);
            if (!probeChip()) {
                native_touch_error = -10;
                return;
            }
            lastCount = 0;
            errors = 0;
        }
        uint32_t sleepMs = interval;
        const bool dispOff = (&peridot_display_off) && (__atomic_load_n(&peridot_display_off, __ATOMIC_ACQUIRE) != 0u);
        if (dispOff) {
            /* PERIDOT_F305_TOUCH_STANDBY_250MS */
            const bool earActive = (__atomic_load_n(&native_touch_palm, __ATOMIC_RELAXED) != 0u) ||
                                   ((&native_prox_near) && (__atomic_load_n(&native_prox_near, __ATOMIC_RELAXED) != 0u));
            sleepMs = earActive ? 35u : 250u;
            idlePolls = 1000u;
        } else if (lastCount > 0u) {
            idlePolls = 0u;
            sleepMs = interval;
        } else {
            if (idlePolls < 1000u) ++idlePolls;
            sleepMs = (idlePolls >= 400u) ? (interval > 16u ? interval : 16u) : interval;
        }
        native_touch_poll_ms = sleepMs;
        IOSleep(sleepMs);
    }
}

}  // namespace

extern "C" void native_touch_set_sink(void (*sink)(void *), void *context)
{
    gTouchSinkContext = context;
    __atomic_store_n(&gTouchSink, sink, __ATOMIC_RELEASE);
}

extern "C" void native_touch_probe(void)
{
    unsigned stage = 0;

    if (!PE_parse_boot_argn("peridot-touch", &stage, sizeof stage) || stage < 1 || native_touch_stage_req) {
        return;
    }
    if (stage > 4) {
        stage = 4;
    }
    native_touch_stage_req = stage;
    thread_t thread = nullptr;
    if (kernel_thread_start(touchThread, nullptr, &thread) == KERN_SUCCESS) {
        thread_deallocate(thread);
    } else {
        native_touch_error = -12;
    }
}
