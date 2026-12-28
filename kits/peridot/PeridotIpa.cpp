// SPDX-License-Identifier: BSD-2-Clause-Patent
// Peridot (SM8635 cliffs) IPA v5.5 + GSI v5.0 + Apps SMMU Stage-1 data plane.
// Strictly zero initialized globals (__DATA,__data == 0 B); all mutable state in IOMallocData.

#include "PeridotIpa.h"
#include "PeridotQcomBus.h"

#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <kern/clock.h>
#include <string.h>

extern "C" int armcpu_spi_attach(uint32_t intid, bool edge, void (*handler)(void *),
                                 void *context, uint32_t *readback, uint64_t *router) __attribute__((weak_import));

namespace {

// ---- Physical addresses (verified from vb_0.dts + mainline sm8550.dtsi + f407 log) ----
[[maybe_unused]] constexpr uint64_t kAppsSmmuBase   = 0x15000000ull;
[[maybe_unused]] constexpr uint64_t kAppsSmmuSize   = 0x000d0000ull;
[[maybe_unused]] constexpr uint16_t kIpaSidAp       = 0x04a0u;
[[maybe_unused]] constexpr uint16_t kIpaSidUc       = 0x04a2u;

[[maybe_unused]] constexpr uint64_t kIpaRegBase     = 0x03f40000ull;
[[maybe_unused]] constexpr uint64_t kIpaRegSize     = 0x00010000ull;
[[maybe_unused]] constexpr uint64_t kIpaSharedBase  = 0x03f50000ull;
[[maybe_unused]] constexpr uint64_t kIpaSharedSize  = 0x00005000ull;
[[maybe_unused]] constexpr uint64_t kGsiBase        = 0x03e04000ull;
[[maybe_unused]] constexpr uint64_t kGsiSize        = 0x000fc000ull;

[[maybe_unused]] constexpr uint64_t kSmemPhysBase   = 0x81d00000ull;
[[maybe_unused]] constexpr uint16_t kSmemPidModem   = 1u;
[[maybe_unused]] constexpr uint16_t kSmemItemIpaFlt = 497u;
[[maybe_unused]] constexpr uint32_t kSmemIpaSize    = 0x0000b000u;

[[maybe_unused]] constexpr uint64_t kImemAddMap0    = 0x14683000ull; // vb_0.dts qcom,additional-mapping (8 KiB)
[[maybe_unused]] constexpr uint64_t kImemAddMap1    = 0x14688000ull; // ipa_data-v5.5.c imem_addr (8 KiB)

// Apps SMMU Stage-1 page-table constants (proven recipe from PeridotWpssProbe.cpp)
[[maybe_unused]] constexpr uint64_t kPtAddrMask     = 0x0000fffffffff000ull;
[[maybe_unused]] constexpr uint64_t kPtTableDesc    = 0x3ull;
[[maybe_unused]] constexpr uint64_t kPtPageAttrs    = 0x0000000000000743ull; // Valid+Page | Attr0(WBWA) | AP=01 | SH=IS | AF=1
[[maybe_unused]] constexpr uint64_t kPtDeviceAttrs  = 0x0000000000000747ull; // Valid+Page | Attr1(Device-nGnRnE) | AP=01 | SH=IS | AF=1

// IPA DMA Pool: 1 MiB (256 x 4 KiB pages) mapped contiguously at 32-bit IOVA 0x20000000
[[maybe_unused]] constexpr uint64_t kPoolIovaBase   = 0x20000000ull;
[[maybe_unused]] constexpr uint32_t kPoolPages      = 256u; // 1 MiB
[[maybe_unused]] constexpr uint32_t kPoolBytes      = kPoolPages * 4096u;

// Pool static sub-regions (all page-aligned)
[[maybe_unused]] constexpr uint32_t kOffZeroBuf     = 0x00000u; // 64 KiB
[[maybe_unused]] constexpr uint32_t kOffTableBuf    = 0x10000u; //  4 KiB
[[maybe_unused]] constexpr uint32_t kOffCmdPayloads = 0x11000u; //  4 KiB (64 x 64 B)
[[maybe_unused]] constexpr uint32_t kOffChRing0     = 0x12000u; //  4 KiB (ch 12: AP_COMMAND_TX, 256 x 16B)
[[maybe_unused]] constexpr uint32_t kOffEvRing0     = 0x13000u; //  4 KiB (ev 0, 256 x 16B)
[[maybe_unused]] constexpr uint32_t kOffChRing1     = 0x14000u; //  4 KiB (ch 13: AP_LAN_RX, 256 x 16B)
[[maybe_unused]] constexpr uint32_t kOffEvRing1     = 0x15000u; //  4 KiB (ev 1, 256 x 16B)
[[maybe_unused]] constexpr uint32_t kOffChRing2     = 0x16000u; //  4 KiB (ch 11: AP_MODEM_TX, 256 x 16B)
[[maybe_unused]] constexpr uint32_t kOffEvRing2     = 0x17000u; //  4 KiB (ev 2, 256 x 16B)
[[maybe_unused]] constexpr uint32_t kOffChRing3     = 0x18000u; //  4 KiB (ch  1: AP_MODEM_RX, 256 x 16B)
[[maybe_unused]] constexpr uint32_t kOffEvRing3     = 0x19000u; //  4 KiB (ev 3, 256 x 16B)

[[maybe_unused]] constexpr uint32_t kLanRxBufCount  = 16u;
[[maybe_unused]] constexpr uint32_t kLanRxBufSize   = 8192u;
[[maybe_unused]] constexpr uint32_t kOffLanRxBufs   = 0x20000u; // 16 x 8 KiB = 128 KiB (0x20000..0x3ffff)

[[maybe_unused]] constexpr uint32_t kModemRxCount   = 32u;
[[maybe_unused]] constexpr uint32_t kModemRxSize    = 8192u;
[[maybe_unused]] constexpr uint32_t kOffModemRxBufs = 0x40000u; // 32 x 8 KiB = 256 KiB (0x40000..0x7ffff)

[[maybe_unused]] constexpr uint32_t kModemTxCount   = 32u;
[[maybe_unused]] constexpr uint32_t kModemTxSize    = 8192u;
[[maybe_unused]] constexpr uint32_t kOffModemTxBufs = 0x80000u; // 32 x 8 KiB = 256 KiB (0x80000..0xbffff)

[[maybe_unused]] constexpr uint32_t kRingCount      = 256u;
[[maybe_unused]] constexpr uint32_t kRingElemSz     = 16u;

// ---- IPA v5.5 register offsets (from reg/ipa_reg-v5.5.c) ----
[[maybe_unused]] constexpr uint32_t kRegFlavor0          = 0x0000u;
[[maybe_unused]] constexpr uint32_t kRegCompCfg          = 0x0048u;
[[maybe_unused]] constexpr uint32_t kRegRoute            = 0x0054u;
[[maybe_unused]] constexpr uint32_t kRegSharedMemSize    = 0x005cu;
[[maybe_unused]] constexpr uint32_t kRegQsbMaxWrites     = 0x0070u;
[[maybe_unused]] constexpr uint32_t kRegQsbMaxReads      = 0x0074u;
[[maybe_unused]] constexpr uint32_t kRegStateAggrActive  = 0x0120u;
[[maybe_unused]] constexpr uint32_t kRegLocalPktProcCtx  = 0x0478u;
[[maybe_unused]] constexpr uint32_t kRegIdleIndCfg       = 0x04a8u;
[[maybe_unused]] constexpr uint32_t kRegQtimeTsCfg       = 0x04acu;
[[maybe_unused]] constexpr uint32_t kRegTimersXoDiv      = 0x04b0u;
[[maybe_unused]] constexpr uint32_t kRegTimersPulseGran  = 0x04b4u;
[[maybe_unused]] constexpr uint32_t kRegSrcRsrcBase      = 0x0500u; // stride 0x20 per type, +0/+4/+8/+c for grp 01/23/45/67
[[maybe_unused]] constexpr uint32_t kRegDstRsrcBase      = 0x0600u; // stride 0x20 per type

[[maybe_unused]] constexpr uint32_t kRegEndpCfg          = 0x1008u; // stride 0x80 per endpoint
[[maybe_unused]] constexpr uint32_t kRegEndpNat          = 0x100cu;
[[maybe_unused]] constexpr uint32_t kRegEndpHdr          = 0x1010u;
[[maybe_unused]] constexpr uint32_t kRegEndpHdrExt       = 0x1014u;
[[maybe_unused]] constexpr uint32_t kRegEndpHdrMetaMask  = 0x1018u;
[[maybe_unused]] constexpr uint32_t kRegEndpMode         = 0x1020u;
[[maybe_unused]] constexpr uint32_t kRegEndpAggr         = 0x1024u;
[[maybe_unused]] constexpr uint32_t kRegEndpHolBlockEn   = 0x102cu;
[[maybe_unused]] constexpr uint32_t kRegEndpHolBlockTmr  = 0x1030u;
[[maybe_unused]] constexpr uint32_t kRegEndpDeaggr       = 0x1034u;
[[maybe_unused]] constexpr uint32_t kRegEndpRsrcGrp      = 0x1038u;
[[maybe_unused]] constexpr uint32_t kRegEndpSeq          = 0x103cu;
[[maybe_unused]] constexpr uint32_t kRegEndpStatus       = 0x1040u;
[[maybe_unused]] constexpr uint32_t kRegEndpFltCacheCfg  = 0x105cu;
[[maybe_unused]] constexpr uint32_t kRegEndpRtCacheCfg   = 0x1060u;

[[maybe_unused]] constexpr uint32_t kRegIpaIrqStts       = 0xc008u;
[[maybe_unused]] constexpr uint32_t kRegIpaIrqEn         = 0xc00cu;
[[maybe_unused]] constexpr uint32_t kRegIpaIrqClr        = 0xc010u;

// ---- GSI v5.0 register offsets for EE=0 (AP) (from reg/gsi_reg-v5.0.c) ----
[[maybe_unused]] constexpr uint32_t kGsiInterEeChMsk     = 0x0c01cu;
[[maybe_unused]] constexpr uint32_t kGsiInterEeEvMsk     = 0x0c028u;
[[maybe_unused]] constexpr uint32_t kGsiChCntxt0         = 0x14000u; // stride 0x80
[[maybe_unused]] constexpr uint32_t kGsiChCntxt1         = 0x14004u;
[[maybe_unused]] constexpr uint32_t kGsiChCntxt2         = 0x14008u;
[[maybe_unused]] constexpr uint32_t kGsiChCntxt3         = 0x1400cu;
[[maybe_unused]] constexpr uint32_t kGsiChCntxt4         = 0x14010u;
[[maybe_unused]] constexpr uint32_t kGsiChCntxt5         = 0x14014u;
[[maybe_unused]] constexpr uint32_t kGsiChQos            = 0x14048u;
[[maybe_unused]] constexpr uint32_t kGsiChScratch0       = 0x1404cu;
[[maybe_unused]] constexpr uint32_t kGsiChScratch1       = 0x14050u;
[[maybe_unused]] constexpr uint32_t kGsiChScratch2       = 0x14054u;
[[maybe_unused]] constexpr uint32_t kGsiChScratch3       = 0x14058u;

[[maybe_unused]] constexpr uint32_t kGsiEvCntxt0         = 0x1c000u; // stride 0x80
[[maybe_unused]] constexpr uint32_t kGsiEvCntxt1         = 0x1c004u;
[[maybe_unused]] constexpr uint32_t kGsiEvCntxt2         = 0x1c008u;
[[maybe_unused]] constexpr uint32_t kGsiEvCntxt3         = 0x1c00cu;
[[maybe_unused]] constexpr uint32_t kGsiEvCntxt4         = 0x1c010u;
[[maybe_unused]] constexpr uint32_t kGsiEvCntxt8         = 0x1c020u;
[[maybe_unused]] constexpr uint32_t kGsiEvCntxt9         = 0x1c024u;
[[maybe_unused]] constexpr uint32_t kGsiEvCntxt10        = 0x1c028u;
[[maybe_unused]] constexpr uint32_t kGsiEvCntxt11        = 0x1c02cu;
[[maybe_unused]] constexpr uint32_t kGsiEvCntxt12        = 0x1c030u;
[[maybe_unused]] constexpr uint32_t kGsiEvCntxt13        = 0x1c034u;

[[maybe_unused]] constexpr uint32_t kGsiChDoorbell0      = 0x24000u; // stride 0x08
[[maybe_unused]] constexpr uint32_t kGsiEvDoorbell0      = 0x24800u; // stride 0x08

[[maybe_unused]] constexpr uint32_t kGsiStatus           = 0x25000u;
[[maybe_unused]] constexpr uint32_t kGsiChCmd            = 0x25008u;
[[maybe_unused]] constexpr uint32_t kGsiEvCmd            = 0x25010u;
[[maybe_unused]] constexpr uint32_t kGsiHwParam2         = 0x25038u;
[[maybe_unused]] constexpr uint32_t kGsiHwParam4         = 0x25050u;
[[maybe_unused]] constexpr uint32_t kGsiTypeIrq          = 0x25080u;
[[maybe_unused]] constexpr uint32_t kGsiTypeIrqMsk       = 0x25088u;
[[maybe_unused]] constexpr uint32_t kGsiSrcChIrq         = 0x25090u;
[[maybe_unused]] constexpr uint32_t kGsiSrcChIrqMsk      = 0x25094u;
[[maybe_unused]] constexpr uint32_t kGsiSrcChIrqClr      = 0x25098u;
[[maybe_unused]] constexpr uint32_t kGsiSrcEvIrq         = 0x2509cu;
[[maybe_unused]] constexpr uint32_t kGsiSrcEvIrqMsk      = 0x250a0u;
[[maybe_unused]] constexpr uint32_t kGsiSrcEvIrqClr      = 0x250a4u;
[[maybe_unused]] constexpr uint32_t kGsiSrcIeobIrq       = 0x250a8u;
[[maybe_unused]] constexpr uint32_t kGsiSrcIeobIrqMsk    = 0x250acu;
[[maybe_unused]] constexpr uint32_t kGsiSrcIeobIrqClr    = 0x250b0u;
[[maybe_unused]] constexpr uint32_t kGsiGlobIrqStts      = 0x25200u;
[[maybe_unused]] constexpr uint32_t kGsiGlobIrqEn        = 0x25204u;
[[maybe_unused]] constexpr uint32_t kGsiGlobIrqClr       = 0x25208u;
[[maybe_unused]] constexpr uint32_t kGsiIrqStts          = 0x2520cu;
[[maybe_unused]] constexpr uint32_t kGsiIrqEn            = 0x25210u;
[[maybe_unused]] constexpr uint32_t kGsiIrqClr           = 0x25214u;
[[maybe_unused]] constexpr uint32_t kGsiIntset           = 0x25220u;
[[maybe_unused]] constexpr uint32_t kGsiErrorLog         = 0x25240u;
[[maybe_unused]] constexpr uint32_t kGsiErrorLogClr      = 0x25244u;

// IPA v5.5 endpoint & channel IDs (data/ipa_data-v5.5.c)
[[maybe_unused]] constexpr uint32_t kChCmdTx             = 12u;
[[maybe_unused]] constexpr uint32_t kEpCmdTx             = 14u;
[[maybe_unused]] constexpr uint32_t kEvCmdTx             = 0u;

[[maybe_unused]] constexpr uint32_t kChLanRx             = 14u; // SM8635 stock ipam.ko ver=22 (APPS_LAN_CONS)
[[maybe_unused]] constexpr uint32_t kEpLanRx             = 17u;
[[maybe_unused]] constexpr uint32_t kEvLanRx             = 1u;

[[maybe_unused]] constexpr uint32_t kChModemTx           = 11u; // SM8635 stock ipam.ko ver=22 (APPS_WAN_PROD)
[[maybe_unused]] constexpr uint32_t kEpModemTx           = 2u;
[[maybe_unused]] constexpr uint32_t kEvModemTx           = 2u;

[[maybe_unused]] constexpr uint32_t kChModemRx           = 1u;  // SM8635 stock ipam.ko ver=22 (APPS_WAN_CONS)
[[maybe_unused]] constexpr uint32_t kEpModemRx           = 24u;
[[maybe_unused]] constexpr uint32_t kEvModemRx           = 3u;

[[maybe_unused]] constexpr uint32_t kEpModemApTx         = 12u; // SM8635 stock ipam.ko ver=22 (Q6_LAN_PROD)
[[maybe_unused]] constexpr uint32_t kEpModemApRx         = 22u; // SM8635 stock ipam.ko ver=22 (Q6_LAN_CONS)
[[maybe_unused]] constexpr uint32_t kEpModemDlNloTx      = 15u;

// Filtered endpoints bitmask for IPA v5.5: ep 2 | ep 12 | ep 15
[[maybe_unused]] constexpr uint64_t kFilteredEpMask      = (1ull << kEpModemTx) | (1ull << kEpModemApTx) | (1ull << kEpModemDlNloTx);

// IPA immediate command opcodes
[[maybe_unused]] constexpr uint16_t kCmdV4FilterInit     = 0x03u;
[[maybe_unused]] constexpr uint16_t kCmdV6FilterInit     = 0x04u;
[[maybe_unused]] constexpr uint16_t kCmdV4RouteInit      = 0x07u;
[[maybe_unused]] constexpr uint16_t kCmdV6RouteInit      = 0x08u;
[[maybe_unused]] constexpr uint16_t kCmdHdrInitLocal     = 0x09u;
[[maybe_unused]] constexpr uint16_t kCmdDmaSharedMem     = 0x13u;

// IPA local memory table (data/ipa_data-v5.5.c)
struct IpaMemRegion {
    uint16_t offset;
    uint16_t size;
    uint16_t canaries;
};

static const IpaMemRegion kIpaMemRegions[] = {
    { 0x0000u, 0x1000u, 0u }, // UC_EVENT_RING
    { 0x1000u, 0x0080u, 0u }, // UC_SHARED
    { 0x1080u, 0x0200u, 0u }, // UC_INFO
    { 0x1288u, 0x0078u, 2u }, // V4_FILTER_HASHED
    { 0x1308u, 0x0078u, 2u }, // V4_FILTER
    { 0x1388u, 0x0078u, 2u }, // V6_FILTER_HASHED
    { 0x1408u, 0x0078u, 2u }, // V6_FILTER
    { 0x1488u, 0x0098u, 2u }, // V4_ROUTE_HASHED
    { 0x1528u, 0x0098u, 2u }, // V4_ROUTE
    { 0x15c8u, 0x0098u, 2u }, // V6_ROUTE_HASHED
    { 0x1668u, 0x0098u, 2u }, // V6_ROUTE
    { 0x1708u, 0x0240u, 2u }, // MODEM_HEADER
    { 0x1948u, 0x01e0u, 0u }, // AP_HEADER
    { 0x1b40u, 0x0b20u, 2u }, // MODEM_PROC_CTX
    { 0x2660u, 0x0200u, 0u }, // AP_PROC_CTX
    { 0x2868u, 0x0060u, 2u }, // STATS_QUOTA_MODEM
    { 0x28c8u, 0x0048u, 0u }, // STATS_QUOTA_AP
    { 0x2910u, 0x03c0u, 0u }, // STATS_TETHERING
    { 0x29b8u, 0x0188u, 2u }, // AP_V4_FILTER
    { 0x2b40u, 0x0228u, 0u }, // AP_V6_FILTER
    { 0x2cd0u, 0x0ba0u, 2u }, // STATS_FILTER_ROUTE
    { 0x3870u, 0x0020u, 0u }, // STATS_DROP
    { 0x3898u, 0x0d48u, 2u }, // MODEM
    { 0x45e0u, 0x0900u, 0u }, // NAT_TABLE
    { 0x4ee8u, 0x0100u, 2u }, // PDN_CONFIG
};

struct __attribute__((packed)) GsiTre {
    uint64_t addr;
    uint16_t len_opcode;
    uint16_t reserved;
    uint32_t flags;
};

struct __attribute__((packed)) GsiEvent {
    uint64_t xfer_ptr;
    uint16_t len;
    uint8_t  reserved1;
    uint8_t  code;
    uint16_t reserved2;
    uint8_t  type;
    uint8_t  chid;
};

struct __attribute__((packed)) CmdHdrInitLocal {
    uint64_t hdr_table_addr;
    uint32_t flags;
    uint32_t reserved;
};

struct __attribute__((packed)) CmdDmaSharedMem {
    uint16_t clear_after_read;
    uint16_t size;
    uint16_t local_addr;
    uint16_t flags;
    uint64_t system_addr;
};

struct __attribute__((packed)) CmdIpFltrtInit {
    uint64_t hash_rules_addr;
    uint64_t flags;
    uint64_t nhash_rules_addr;
};

struct Window {
    IOMemoryDescriptor *desc;
    IOMemoryMap        *map;
    volatile uint8_t   *va;
    uint64_t            pa;
    uint64_t            size;
};

struct PtPage {
    IOBufferMemoryDescriptor *desc;
    uint64_t                 *va;
    uint64_t                  pa;
};

struct PoolPage {
    IOBufferMemoryDescriptor *desc;
    uint8_t                  *va;
    uint64_t                  pa;
};

struct ChanTrack {
    uint32_t chId;
    uint32_t evId;
    uint32_t epId;
    uint32_t chOff;   // offset in DMA pool
    uint32_t evOff;   // offset in DMA pool
    uint32_t chIdx;   // next free TRE index
    uint32_t evIdx;   // next unread event index
    bool     started;
};

struct IpaState {
    PeridotIpaLogFn logFn;
    IOLock *txLock;
    Window smmuW;
    Window regW;
    Window sharedW;
    Window gsiW;
    Window imemW;

    // SMMU Stage-1 page tables
    PtPage ptL1;
    PtPage ptL2Low;
    PtPage ptL2High;
    PtPage ptL3Imem;
    PtPage ptL3Pool;
    PtPage ptL3Smem0;
    PtPage ptL3Smem1;
    uint32_t smmuBank;
    uint32_t smmuCbOff;
    uint32_t smmuSlot0;
    uint32_t smmuSlot1;
    uint32_t smmuLastFsr;
    bool     smmuReady;

    // 1 MiB DMA pool (256 x 4 KiB pages, contiguously mapped at kPoolIovaBase)
    PoolPage pool[kPoolPages];
    bool     poolReady;

    // IPA hardware state
    uint32_t memOffset;
    uint32_t memSize;
    uint32_t gsiStatus;
    uint32_t ucResp;
    bool     ready;
    bool     modemPipesUp;

    ChanTrack cmdTx;
    ChanTrack lanRx;
    ChanTrack modemTx;
    ChanTrack modemRx;

    uint32_t cmdSlot;
    uint32_t txBufNext;
    uint32_t rxBufNext;
    uint32_t lanBufNext;

    uint32_t txSubmitted;
    uint32_t txCompleted;
    uint32_t rxPackets;
    uint32_t lanRxEvents;
    uint32_t lanRxLogged;
    uint32_t txEvLogged;
    uint32_t rxEvLogged;

    PeridotIpaWakeFn  irqWakeFn;
    void             *irqWakeCtx;
    bool              gsiIrqAttached;
    volatile uint32_t gsiIrqCount;
};

static IpaState *gIpa = nullptr;

// ---- Helpers ----

static inline void cleanToPoc(const void *va, size_t len) {
    uintptr_t p = reinterpret_cast<uintptr_t>(va) & ~63ull;
    uintptr_t e = reinterpret_cast<uintptr_t>(va) + len;
    for (; p < e; p += 64u) {
        __asm__ volatile("dc cvac, %0" :: "r"(p) : "memory");
    }
    __asm__ volatile("dsb sy" ::: "memory");
}

static inline void invFromPoc(const void *va, size_t len) {
    uintptr_t p = reinterpret_cast<uintptr_t>(va) & ~63ull;
    uintptr_t e = reinterpret_cast<uintptr_t>(va) + len;
    for (; p < e; p += 64u) {
        __asm__ volatile("dc civac, %0" :: "r"(p) : "memory");
    }
    __asm__ volatile("dsb sy" ::: "memory");
}

static inline uint32_t rd32(const Window &w, uint32_t off) {
    uint32_t v = *reinterpret_cast<const volatile uint32_t *>(w.va + off);
    __asm__ volatile("dsb ld" ::: "memory");
    return v;
}

static inline void wr32(const Window &w, uint32_t off, uint32_t v) {
    __asm__ volatile("dsb st" ::: "memory");
    *reinterpret_cast<volatile uint32_t *>(w.va + off) = v;
    __asm__ volatile("dsb sy" ::: "memory");
}

static bool mapWindow(Window &w, uint64_t pa, uint64_t sz, IOOptionBits cacheMode = kIOMapInhibitCache) {
    w.desc = IOMemoryDescriptor::withPhysicalAddress(pa, sz, kIODirectionInOut);
    if (!w.desc) return false;
    w.map = w.desc->createMappingInTask(kernel_task, 0, kIOMapAnywhere | cacheMode);
    if (!w.map) { w.desc->release(); w.desc = nullptr; return false; }
    w.va = reinterpret_cast<volatile uint8_t *>(w.map->getVirtualAddress());
    w.pa = pa;
    w.size = sz;
    return w.va != nullptr;
}

static bool allocSingle4kPage(PtPage &out) {
    IOBufferMemoryDescriptor *d = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
        kernel_task, (IOOptionBits)kIODirectionInOut | (IOOptionBits)kIOMemoryPhysicallyContiguous,
        4096u, 0x0000000fffffffffull);
    if (!d) return false;
    if (d->prepare() != kIOReturnSuccess) { d->release(); return false; }
    void *va = d->getBytesNoCopy();
    if (!va) { d->complete(); d->release(); return false; }
    bzero(va, 4096u);
    cleanToPoc(va, 4096u);
    IOByteCount segLen = 0;
    uint64_t pa = d->getPhysicalSegment(0, &segLen, kIOMemoryMapperNone);
    if (!pa || segLen < 4096u) { d->complete(); d->release(); return false; }
    out.desc = d;
    out.va = reinterpret_cast<uint64_t *>(va);
    out.pa = pa;
    return true;
}

// Pool access helpers (handles multi-page spans cleanly because pool pages are 4 KiB each)
static inline uint8_t *poolPageVa(IpaState *s, uint32_t poolOff) {
    return s->pool[poolOff >> 12].va + (poolOff & 0xfffu);
}

static void poolWrite(IpaState *s, uint32_t poolOff, const void *src, uint32_t len) {
    const uint8_t *p = reinterpret_cast<const uint8_t *>(src);
    while (len > 0) {
        uint32_t pg = poolOff >> 12;
        uint32_t inPg = poolOff & 0xfffu;
        uint32_t chunk = 4096u - inPg;
        if (chunk > len) chunk = len;
        uint8_t *dst = s->pool[pg].va + inPg;
        memcpy(dst, p, chunk);
        cleanToPoc(dst, chunk);
        p += chunk;
        poolOff += chunk;
        len -= chunk;
    }
}

static void poolRead(IpaState *s, uint32_t poolOff, void *dst, uint32_t len) {
    uint8_t *p = reinterpret_cast<uint8_t *>(dst);
    while (len > 0) {
        uint32_t pg = poolOff >> 12;
        uint32_t inPg = poolOff & 0xfffu;
        uint32_t chunk = 4096u - inPg;
        if (chunk > len) chunk = len;
        uint8_t *src = s->pool[pg].va + inPg;
        invFromPoc(src, chunk);
        memcpy(p, src, chunk);
        p += chunk;
        poolOff += chunk;
        len -= chunk;
    }
}

static void smmuTlbInvalidate(IpaState *s) {
    if (!s->smmuW.va || !s->smmuCbOff) return;
    wr32(s->smmuW, s->smmuCbOff + 0x610u, s->smmuBank & 0xffffu);
    wr32(s->smmuW, s->smmuCbOff + 0x7f0u, 0xffffffffu);
    for (int i = 0; i < 1000 && (rd32(s->smmuW, s->smmuCbOff + 0x7f4u) & 1u); ++i) {
        IODelay(1);
    }
}

static void checkSmmuFault(IpaState *s) {
    if (!s->smmuW.va || !s->smmuCbOff) return;
    uint32_t fsr = rd32(s->smmuW, s->smmuCbOff + 0x58u);
    uint32_t err = fsr & 0x1ffu;
    if (err) {
        uint64_t far = (uint64_t)rd32(s->smmuW, s->smmuCbOff + 0x60u) |
                       ((uint64_t)rd32(s->smmuW, s->smmuCbOff + 0x64u) << 32);
        uint32_t fsynr0 = rd32(s->smmuW, s->smmuCbOff + 0x68u);
        s->smmuLastFsr = fsr;
        wr32(s->smmuW, s->smmuCbOff + 0x58u, err);
        if (s->logFn) {
            s->logFn("[ipa] SMMU FAULT! fsr=0x%08x far=0x%llx fsynr0=0x%08x\n",
                     fsr, (unsigned long long)far, fsynr0);
        }
    }
}

// ---- Step I1: Apps SMMU Stage-1 for IPA AP (0x4a0) + uC (0x4a2) ----

static bool configureIpaSmmu(IpaState *s) {
    if (!allocSingle4kPage(s->ptL1) || !allocSingle4kPage(s->ptL2Low) ||
        !allocSingle4kPage(s->ptL2High) || !allocSingle4kPage(s->ptL3Imem) ||
        !allocSingle4kPage(s->ptL3Pool) || !allocSingle4kPage(s->ptL3Smem0) ||
        !allocSingle4kPage(s->ptL3Smem1)) {
        s->logFn("[ipa] FAIL: alloc SMMU page tables\n");
        return false;
    }

    // 1. Allocate 256 x 4 KiB pages for 1 MiB DMA pool at IOVA 0x20000000..0x200fffff
    for (uint32_t i = 0; i < kPoolPages; ++i) {
        IOBufferMemoryDescriptor *d = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
            kernel_task, (IOOptionBits)kIODirectionInOut | (IOOptionBits)kIOMemoryPhysicallyContiguous,
            4096u, 0x0000000fffffffffull);
        if (!d || d->prepare() != kIOReturnSuccess) {
            s->logFn("[ipa] FAIL: alloc pool page %u\n", i);
            return false;
        }
        uint8_t *va = reinterpret_cast<uint8_t *>(d->getBytesNoCopy());
        IOByteCount segLen = 0;
        uint64_t pa = d->getPhysicalSegment(0, &segLen, kIOMemoryMapperNone);
        if (!va || !pa || segLen < 4096u) {
            s->logFn("[ipa] FAIL: pool page %u phys\n", i);
            return false;
        }
        bzero(va, 4096u);
        cleanToPoc(va, 4096u);
        s->pool[i].desc = d;
        s->pool[i].va = va;
        s->pool[i].pa = pa;
        s->ptL3Pool.va[i] = (pa & kPtAddrMask) | kPtPageAttrs;
    }
    s->poolReady = true;

    // 2. Identity-map IMEM regions (0x14683000 8KB + 0x14688000 8KB) under L1[0] -> L2Low[0xa3]
    //    0x14600000 >> 21 = 0xa3
    s->ptL3Imem.va[0x83u] = (0x14683000ull & kPtAddrMask) | kPtDeviceAttrs;
    s->ptL3Imem.va[0x84u] = (0x14684000ull & kPtAddrMask) | kPtDeviceAttrs;
    s->ptL3Imem.va[0x88u] = (0x14688000ull & kPtAddrMask) | kPtDeviceAttrs;
    s->ptL3Imem.va[0x89u] = (0x14689000ull & kPtAddrMask) | kPtDeviceAttrs;
    s->ptL2Low.va[0xa3u]  = (s->ptL3Imem.pa & kPtAddrMask) | kPtTableDesc;

    // Map 1 MiB DMA pool at IOVA 0x20000000 (0x20000000 >> 21 = 0x100)
    s->ptL2Low.va[0x100u] = (s->ptL3Pool.pa & kPtAddrMask) | kPtTableDesc;

    // 3. Allocate & identity-map SMEM_IPA_FILTER_TABLE (pid=1, item=497, size=0xb000)
    //    Also identity-map full 2 MiB SMEM window (0x81d00000..0x81efffff) safely
    int smRc = peridot_qcom_smem_alloc(kSmemPidModem, kSmemItemIpaFlt, kSmemIpaSize);
    uint32_t smemItemSz = 0, smemTotSz = 0;
    volatile uint8_t *smemBase = peridot_qcom_smem_base(&smemTotSz);
    volatile uint8_t *smemItem = peridot_qcom_smem_find(kSmemPidModem, kSmemItemIpaFlt, &smemItemSz);
    uint64_t smemItemPa = 0;
    if (smemBase && smemItem && smemItem >= smemBase) {
        smemItemPa = kSmemPhysBase + (uint64_t)(smemItem - smemBase);
    }
    // Map 0x81c00000..0x81ffffff (L1[2], L2[0x0e] & L2[0x0f]) identity for SMEM
    for (uint32_t p = 0; p < 512u; ++p) {
        uint64_t pa0 = 0x81c00000ull + (uint64_t)p * 4096ull;
        uint64_t pa1 = 0x81e00000ull + (uint64_t)p * 4096ull;
        s->ptL3Smem0.va[p] = (pa0 & kPtAddrMask) | kPtPageAttrs;
        s->ptL3Smem1.va[p] = (pa1 & kPtAddrMask) | kPtPageAttrs;
    }
    s->ptL2High.va[0x0eu] = (s->ptL3Smem0.pa & kPtAddrMask) | kPtTableDesc;
    s->ptL2High.va[0x0fu] = (s->ptL3Smem1.pa & kPtAddrMask) | kPtTableDesc;

    s->ptL1.va[0] = (s->ptL2Low.pa  & kPtAddrMask) | kPtTableDesc;
    s->ptL1.va[2] = (s->ptL2High.pa & kPtAddrMask) | kPtTableDesc;

    cleanToPoc(s->ptL3Imem.va, 4096u);
    cleanToPoc(s->ptL3Pool.va, 4096u);
    cleanToPoc(s->ptL3Smem0.va, 4096u);
    cleanToPoc(s->ptL3Smem1.va, 4096u);
    cleanToPoc(s->ptL2Low.va, 4096u);
    cleanToPoc(s->ptL2High.va, 4096u);
    cleanToPoc(s->ptL1.va, 4096u);

    // 4. Map Apps SMMU & pick highest free context bank + 2 free SMR slots
    if (!mapWindow(s->smmuW, kAppsSmmuBase, kAppsSmmuSize)) {
        s->logFn("[ipa] FAIL: map Apps SMMU\n");
        return false;
    }
    uint32_t idr0 = rd32(s->smmuW, 0x20u);
    uint32_t idr1 = rd32(s->smmuW, 0x24u);
    uint32_t idr2 = rd32(s->smmuW, 0x28u);
    unsigned smrCnt = idr0 & 0xffu;
    if (smrCnt > 128u) smrCnt = 128u;
    unsigned banks = idr1 & 0xffu;
    unsigned pages = 1u << (((idr1 >> 28) & 7u) + 1u);
    uint32_t oas = (idr2 >> 4) & 0x7u;

    uint64_t usedLo = 0, usedHi = 0;
    for (unsigned i = 0; i < smrCnt; ++i) {
        uint32_t smr = rd32(s->smmuW, 0x800u + 4u * i);
        if (!(smr & 0x80000000u)) continue;
        unsigned b = rd32(s->smmuW, 0xc00u + 4u * i) & 0xffu;
        if (b < 64u) usedLo |= (1ull << b);
        else if (b < 128u) usedHi |= (1ull << (b - 64u));
    }
    int chosenBank = -1;
    for (int b = (int)banks - 1; b >= 4; --b) {
        bool used = (b < 64) ? ((usedLo >> b) & 1ull) : ((usedHi >> (b - 64)) & 1ull);
        if (used) continue;
        uint32_t cb = (pages + (unsigned)b) * 4096u;
        if (cb + 0x1000u > kAppsSmmuSize) continue;
        if (!(rd32(s->smmuW, cb) & 1u)) { chosenBank = b; break; }
    }
    if (chosenBank < 0) {
        s->logFn("[ipa] FAIL: no free SMMU bank\n");
        return false;
    }

    const uint16_t sids[2] = { kIpaSidAp, kIpaSidUc };
    unsigned slots[2] = { 0xffffffffu, 0xffffffffu };
    for (int k = 0; k < 2; ++k) {
        for (unsigned i = 0; i < smrCnt; ++i) {
            uint32_t smr = rd32(s->smmuW, 0x800u + 4u * i);
            if ((smr & 0x80000000u) && ((smr & 0x7fffu) == sids[k])) { slots[k] = i; break; }
        }
        if (slots[k] == 0xffffffffu) {
            for (int i = (int)smrCnt - 1; i >= 0; --i) {
                if (k == 1 && (unsigned)i == slots[0]) continue;
                if (!(rd32(s->smmuW, 0x800u + 4u * (unsigned)i) & 0x80000000u)) {
                    slots[k] = (unsigned)i;
                    break;
                }
            }
        }
        if (slots[k] == 0xffffffffu) {
            s->logFn("[ipa] FAIL: no free SMR slot for SID 0x%x\n", sids[k]);
            return false;
        }
    }

    s->smmuBank = (uint32_t)chosenBank;
    s->smmuCbOff = (pages + (unsigned)chosenBank) * 4096u;
    s->smmuSlot0 = slots[0];
    s->smmuSlot1 = slots[1];

    uint32_t cb = s->smmuCbOff;
    uint32_t bank = s->smmuBank;
    wr32(s->smmuW, cb + 0x00u, 0u);
    wr32(s->smmuW, 0x1800u + 4u * bank, 1u);
    wr32(s->smmuW, 0x1000u + 4u * bank, 0x0001f300u);
    wr32(s->smmuW, cb + 0x10u, oas | (1u << 4) | (7u << 15));
    wr32(s->smmuW, cb + 0x30u, (2u << 30) | 28u | (1u << 8) | (1u << 10) | (3u << 12) | (1u << 23));
    uint64_t ttbr0 = ((uint64_t)(bank & 0xffffu) << 48) | (s->ptL1.pa & kPtAddrMask);
    wr32(s->smmuW, cb + 0x20u, (uint32_t)ttbr0);
    wr32(s->smmuW, cb + 0x24u, (uint32_t)(ttbr0 >> 32));
    wr32(s->smmuW, cb + 0x28u, 0u);
    wr32(s->smmuW, cb + 0x2cu, 0u);
    wr32(s->smmuW, cb + 0x38u, 0x000000ffu);
    wr32(s->smmuW, cb + 0x3cu, 0u);
    wr32(s->smmuW, cb + 0x58u, 0xffffffffu);
    smmuTlbInvalidate(s);
    wr32(s->smmuW, cb + 0x00u, 0x1107u);

    for (int k = 0; k < 2; ++k) {
        wr32(s->smmuW, 0x0c00u + 4u * slots[k], bank);
        wr32(s->smmuW, 0x0800u + 4u * slots[k], 0x80000000u | sids[k]);
    }

    uint32_t rSmr0 = rd32(s->smmuW, 0x0800u + 4u * slots[0]);
    uint32_t rSmr1 = rd32(s->smmuW, 0x0800u + 4u * slots[1]);
    uint32_t rCtl  = rd32(s->smmuW, cb + 0x00u);
    s->smmuReady = (rSmr0 == (0x80000000u | kIpaSidAp)) &&
                   (rSmr1 == (0x80000000u | kIpaSidUc)) &&
                   ((rCtl & 1u) == 1u);
    s->logFn("[ipa] SMMU Stage-1 %s: bank=%u slots=%u,%u SMR=%08x/%08x CTL=%04x smem497(rc=%d pa=0x%llx sz=0x%x)\n",
             s->smmuReady ? "OK" : "FAIL", bank, slots[0], slots[1], rSmr0, rSmr1, rCtl,
             smRc, (unsigned long long)smemItemPa, smemItemSz);
    return s->smmuReady;
}

// ---- Step I2: IPA v5.5 Hardware & Shared Memory Config ----

constexpr uint32_t packRsrcPair(uint32_t xMin, uint32_t xMax, uint32_t yMin, uint32_t yMax) {
    return (xMin & 0x3fu) | ((xMax & 0x3fu) << 8) | ((yMin & 0x3fu) << 16) | ((yMax & 0x3fu) << 24);
}

static bool configureIpaHwAndMem(IpaState *s) {
    (void)mapWindow(s->imemW, kImemAddMap0, 0x2000u);
    if (!mapWindow(s->regW, kIpaRegBase, kIpaRegSize) ||
        !mapWindow(s->sharedW, kIpaSharedBase, kIpaSharedSize, kIOMapWriteCombineCache) ||
        !mapWindow(s->gsiW, kGsiBase, kGsiSize)) {
        s->logFn("[ipa] FAIL: map IPA/Shared/GSI MMIO\n");
        return false;
    }

    uint32_t flav0 = rd32(s->regW, kRegFlavor0);
    uint32_t smemReg = rd32(s->regW, kRegSharedMemSize);
    s->memSize   = 8u * (smemReg & 0xffffu);
    s->memOffset = 8u * ((smemReg >> 16) & 0xffffu);
    s->logFn("[ipa] HW flavor0=0x%08x (pipes=%u cons=%u prod=%u) shared_mem(off=0x%x sz=0x%x)\n",
             flav0, flav0 & 0xffu, (flav0 >> 8) & 0xffu, (flav0 >> 16) & 0xffu,
             s->memOffset, s->memSize);

    // 1. COMP_CFG: GSI_MULTI_INORDER_RD_DIS (bit7) | GSI_MULTI_INORDER_WR_DIS (bit8)
    uint32_t comp = rd32(s->regW, kRegCompCfg);
    comp |= (1u << 7) | (1u << 8);
    wr32(s->regW, kRegCompCfg, comp);

    // 2. QSB limits (data/ipa_data-v5.5.c: DDR max_writes=0, max_reads=12; PCIE max_writes=0, max_reads=8)
    wr32(s->regW, kRegQsbMaxWrites, 0u);
    wr32(s->regW, kRegQsbMaxReads, 12u | (8u << 4));

    // 3. Qtime timing (ipa_qtime_config for v5.5)
    wr32(s->regW, kRegQtimeTsCfg, (14u << 8) | (24u << 16));
    wr32(s->regW, kRegTimersPulseGran, 3u | (4u << 3) | (5u << 6) | (5u << 9));
    wr32(s->regW, kRegTimersXoDiv, 191u);
    wr32(s->regW, kRegTimersXoDiv, 191u | (1u << 31));

    // 4. Dynamic clock division idle debounce
    wr32(s->regW, kRegIdleIndCfg, 256u);

    // 5. Resource group limits (exact values from data/ipa_data-v5.5.c)
    // SRC types 0..4, groups 0..5 (0=UL, 1=DL, 2..3=unused, 4=URLLC, 5=U_RX_QC)
    static const uint32_t kSrcLimits[5][3] = {
        { packRsrcPair(3, 9, 4, 10),   0u, packRsrcPair(1, 63, 0, 63) }, // PKT_CONTEXTS
        { packRsrcPair(9, 9, 12, 12),  0u, packRsrcPair(10, 10, 0, 0) }, // DESCRIPTOR_LISTS
        { packRsrcPair(9, 9, 24, 24),  0u, packRsrcPair(20, 20, 0, 0) }, // DESCRIPTOR_BUFF
        { packRsrcPair(0, 63, 0, 63),  0u, packRsrcPair(1, 63, 0, 63) }, // HPS_DMARS
        { packRsrcPair(22, 22, 16, 16),0u, packRsrcPair(16, 16, 0, 0) }, // ACK_ENTRIES
    };
    for (uint32_t t = 0; t < 5u; ++t) {
        wr32(s->regW, kRegSrcRsrcBase + t * 0x20u + 0x0u, kSrcLimits[t][0]);
        wr32(s->regW, kRegSrcRsrcBase + t * 0x20u + 0x4u, kSrcLimits[t][1]);
        wr32(s->regW, kRegSrcRsrcBase + t * 0x20u + 0x8u, kSrcLimits[t][2]);
    }
    // DST types 0..2, groups 0..6 (0=UL, 1=DL, 2..4=unused, 5=UC, 6=DRB_IP)
    static const uint32_t kDstLimits[3][4] = {
        { packRsrcPair(6, 6, 5, 5),   0u, 0u, packRsrcPair(39, 39, 0, 0) }, // DATA_SECTORS
        { packRsrcPair(0, 3, 0, 3),   0u, 0u, 0u },                         // DPS_DMARS
        { packRsrcPair(0, 63, 0, 63), 0u, 0u, 0u },                         // ULSO_SEGMENTS
    };
    for (uint32_t t = 0; t < 3u; ++t) {
        wr32(s->regW, kRegDstRsrcBase + t * 0x20u + 0x0u, kDstLimits[t][0]);
        wr32(s->regW, kRegDstRsrcBase + t * 0x20u + 0x4u, kDstLimits[t][1]);
        wr32(s->regW, kRegDstRsrcBase + t * 0x20u + 0x8u, kDstLimits[t][2]);
        wr32(s->regW, kRegDstRsrcBase + t * 0x20u + 0xcu, kDstLimits[t][3]);
    }

    // 5b. Zero STATS_QUOTA_MODEM (0x2868, 0x60) & STATS_DROP (0x3870, 0x20) so counters start clean
    for (uint32_t o = 0; o < 0x60u; o += 4u)
        *reinterpret_cast<volatile uint32_t *>(s->sharedW.va + s->memOffset + 0x2868u + o) = 0u;
    for (uint32_t o = 0; o < 0x20u; o += 4u)
        *reinterpret_cast<volatile uint32_t *>(s->sharedW.va + s->memOffset + 0x3870u + o) = 0u;

    // 6. Write 0xdeadbeef canaries into IPA-shared SRAM
    for (uint32_t i = 0; i < (uint32_t)(sizeof(kIpaMemRegions) / sizeof(kIpaMemRegions[0])); ++i) {
        uint16_t cc = kIpaMemRegions[i].canaries;
        uint32_t base = s->memOffset + kIpaMemRegions[i].offset;
        for (uint16_t k = 1u; k <= cc; ++k) {
            uint32_t off = base - 4u * (uint32_t)k;
            if (off + 4u <= kIpaSharedSize) {
                *reinterpret_cast<volatile uint32_t *>(s->sharedW.va + off) = 0xdeadbeefu;
            }
        }
    }
    __asm__ volatile("dsb sy" ::: "memory");

    // 7. Zero Filter/Router cache configs for filtered endpoints & route entries (0..18)
    wr32(s->regW, kRegEndpFltCacheCfg + kEpModemTx * 0x80u, 0u);
    wr32(s->regW, kRegEndpFltCacheCfg + kEpModemApTx * 0x80u, 0u);
    wr32(s->regW, kRegEndpFltCacheCfg + kEpModemDlNloTx * 0x80u, 0u);
    for (uint32_t r = 0; r < 19u; ++r) {
        wr32(s->regW, kRegEndpRtCacheCfg + r * 0x80u, 0u);
    }

    // 8. Clear and mask IPA IRQs (polled safely in mpssThread)
    wr32(s->regW, kRegIpaIrqEn, 0u);
    wr32(s->regW, kRegIpaIrqClr, 0xffffffffu);

    // 9. Prepare filter/route table init buffer in DMA pool (kOffTableBuf):
    //    [0] = zero rule (0), [1] = filter bitmap (kFilteredEpMask), [2..31] = zero rule IOVA
    uint64_t tbl[32];
    bzero(tbl, sizeof(tbl));
    uint64_t tblIova = kPoolIovaBase + kOffTableBuf;
    tbl[0] = 0ull;
    tbl[1] = kFilteredEpMask;
    for (uint32_t i = 2u; i < 32u; ++i) tbl[i] = tblIova;
    poolWrite(s, kOffTableBuf, tbl, sizeof(tbl));

    return true;
}

// ---- Step I3: GSI v5.0 Engine + Endpoint Programming + Immediate Commands ----

static uint32_t gsiEvState(IpaState *s, uint32_t evId) {
    return (rd32(s->gsiW, kGsiEvCntxt0 + evId * 0x80u) >> 20) & 0xfu;
}

static uint32_t gsiChState(IpaState *s, uint32_t chId) {
    return (rd32(s->gsiW, kGsiChCntxt0 + chId * 0x80u) >> 20) & 0xfu;
}

static bool gsiExecEvCmd(IpaState *s, uint32_t evId, uint32_t opcode, uint32_t wantState) {
    wr32(s->gsiW, kGsiSrcEvIrqClr, 1u << evId);
    wr32(s->gsiW, kGsiEvCmd, (opcode << 24) | (evId & 0xffu));
    for (int i = 0; i < 500; ++i) {
        if (gsiEvState(s, evId) == wantState) {
            wr32(s->gsiW, kGsiSrcEvIrqClr, 1u << evId);
            return true;
        }
        IODelay(100);
    }
    s->logFn("[ipa] GSI ev%u cmd=%u timeout! state=%u errLog=0x%08x\n",
             evId, opcode, gsiEvState(s, evId), rd32(s->gsiW, kGsiErrorLog));
    return false;
}

static bool gsiExecChCmd(IpaState *s, uint32_t chId, uint32_t opcode, uint32_t wantState) {
    wr32(s->gsiW, kGsiSrcChIrqClr, 1u << chId);
    wr32(s->gsiW, kGsiChCmd, (opcode << 24) | (chId & 0xffu));
    for (int i = 0; i < 500; ++i) {
        if (gsiChState(s, chId) == wantState) {
            wr32(s->gsiW, kGsiSrcChIrqClr, 1u << chId);
            return true;
        }
        IODelay(100);
    }
    s->logFn("[ipa] GSI ch%u cmd=%u timeout! state=%u errLog=0x%08x\n",
             chId, opcode, gsiChState(s, chId), rd32(s->gsiW, kGsiErrorLog));
    return false;
}

static void gsiRingEvDb(IpaState *s, ChanTrack &c) {
    uint32_t evIova = (uint32_t)(kPoolIovaBase + c.evOff);
    uint32_t dbIdx = (c.evIdx + kRingCount - 1u) % kRingCount;
    wr32(s->gsiW, kGsiEvDoorbell0 + c.evId * 8u, evIova + dbIdx * kRingElemSz);
}

static void gsiRingChDb(IpaState *s, ChanTrack &c) {
    uint32_t chIova = (uint32_t)(kPoolIovaBase + c.chOff);
    uint32_t dbIdx = c.chIdx % kRingCount;
    wr32(s->gsiW, kGsiChDoorbell0 + c.chId * 8u, chIova + dbIdx * kRingElemSz);
}

static bool gsiAllocAndProgramPair(IpaState *s, ChanTrack &c, uint32_t chId, uint32_t evId,
                                   uint32_t epId, uint32_t chOff, uint32_t evOff,
                                   bool towardIpa, bool isCmd, uint32_t tlvCount) {
    c.chId = chId; c.evId = evId; c.epId = epId;
    c.chOff = chOff; c.evOff = evOff;
    c.chIdx = 0; c.evIdx = 0; c.started = false;

    uint32_t evSt = gsiEvState(s, evId);
    if (evSt == 0u) {
        if (!gsiExecEvCmd(s, evId, 0u /*ALLOCATE*/, 1u /*ALLOCATED*/)) return false;
    } else if (evSt != 1u) {
        s->logFn("[ipa] GSI ev%u unexpected pre-state=%u\n", evId, evSt);
        return false;
    }

    uint64_t evIova = kPoolIovaBase + evOff;
    uint32_t evBase = evId * 0x80u;
    // EV_CHTYPE=GPI(2) | EV_INTYPE=1(IRQ) | EV_ELEMENT_SIZE=16
    wr32(s->gsiW, kGsiEvCntxt0 + evBase, 2u | (1u << 7) | (kRingElemSz << 24));
    wr32(s->gsiW, kGsiEvCntxt1 + evBase, kRingCount * kRingElemSz);
    wr32(s->gsiW, kGsiEvCntxt2 + evBase, (uint32_t)evIova);
    wr32(s->gsiW, kGsiEvCntxt3 + evBase, (uint32_t)(evIova >> 32));
    // No interrupt coalescing delay (MODT=0, MODC=0) for fast polling
    wr32(s->gsiW, kGsiEvCntxt8 + evBase, 0u);
    wr32(s->gsiW, kGsiEvCntxt9 + evBase, 0u);
    wr32(s->gsiW, kGsiEvCntxt10 + evBase, 0u);
    wr32(s->gsiW, kGsiEvCntxt11 + evBase, 0u);
    wr32(s->gsiW, kGsiEvCntxt12 + evBase, 0u);
    wr32(s->gsiW, kGsiEvCntxt13 + evBase, 0u);
    gsiRingEvDb(s, c);

    uint32_t chSt = gsiChState(s, chId);
    if (chSt == 0u) {
        if (!gsiExecChCmd(s, chId, 0u /*ALLOCATE*/, 1u /*ALLOCATED*/)) return false;
    } else if (chSt != 1u) {
        s->logFn("[ipa] GSI ch%u unexpected pre-state=%u\n", chId, chSt);
        return false;
    }

    uint64_t chIova = kPoolIovaBase + chOff;
    uint32_t chBase = chId * 0x80u;
    // CHTYPE_PROTOCOL=GPI(2) | CHTYPE_DIR | ELEMENT_SIZE=16
    uint32_t c0 = 2u | (towardIpa ? (1u << 7) : 0u) | (kRingElemSz << 24);
    wr32(s->gsiW, kGsiChCntxt0 + chBase, c0);
    wr32(s->gsiW, kGsiChCntxt1 + chBase, (kRingCount * kRingElemSz) | (evId << 24));
    wr32(s->gsiW, kGsiChCntxt2 + chBase, (uint32_t)chIova);
    wr32(s->gsiW, kGsiChCntxt3 + chBase, (uint32_t)(chIova >> 32));

    // CH_C_QOS: WRR_WEIGHT=15 for cmd, PREFETCH_MODE=1(ESCAPE_BUF_ONLY) for non-cmd, DB_IN_BYTES=bit24
    uint32_t qos = (1u << 24);
    if (isCmd) qos |= 15u;
    else       qos |= (1u << 10);
    wr32(s->gsiW, kGsiChQos + chBase, qos);

    // CH_C_SCRATCH_0..3: word1=0, word2=0, word3=(max_outstanding_tre << 16), word4=(threshold << 16) | preserve_low16
    uint32_t maxOut = tlvCount * kRingElemSz;
    uint32_t thresh = 2u * kRingElemSz;
    wr32(s->gsiW, kGsiChScratch0 + chBase, 0u);
    wr32(s->gsiW, kGsiChScratch1 + chBase, 0u);
    wr32(s->gsiW, kGsiChScratch2 + chBase, (maxOut & 0xffffu) << 16);
    uint32_t oldS3 = rd32(s->gsiW, kGsiChScratch3 + chBase);
    wr32(s->gsiW, kGsiChScratch3 + chBase, ((thresh & 0xffffu) << 16) | (oldS3 & 0xffffu));

    return true;
}

static void programEndpoints(IpaState *s) {
    // 1. AP_COMMAND_TX (ep=14, toward_ipa=true, DMA -> AP_LAN_RX(16), rsrc=0, seq=IPA_SEQ_DMA(0))
    {
        uint32_t e = kEpCmdTx * 0x80u;
        wr32(s->regW, kRegEndpCfg + e, 0u);
        wr32(s->regW, kRegEndpNat + e, 0u);
        wr32(s->regW, kRegEndpHdr + e, 0u);
        wr32(s->regW, kRegEndpHdrExt + e, 0u);
        wr32(s->regW, kRegEndpMode + e, 3u /*IPA_DMA*/ | (kEpLanRx << 4));
        wr32(s->regW, kRegEndpAggr + e, 0u);
        wr32(s->regW, kRegEndpDeaggr + e, 0u);
        wr32(s->regW, kRegEndpRsrcGrp + e, 0u);
        wr32(s->regW, kRegEndpSeq + e, 0u);
        wr32(s->regW, kRegEndpStatus + e, 0u);
    }

    // 2. AP_LAN_RX (ep=16, toward_ipa=false, aggr=1, status_en=1, pad_align=2(4B), rsrc=0)
    {
        uint32_t e = kEpLanRx * 0x80u;
        wr32(s->regW, kRegEndpCfg + e, 0u);
        wr32(s->regW, kRegEndpHdr + e, 0u);
        wr32(s->regW, kRegEndpHdrExt + e, (2u << 10));
        wr32(s->regW, kRegEndpHdrMetaMask + e, 0u);
        // AGGR_EN=1 | AGGR_TYPE=4(GENERIC) | BYTE_LIMIT=5KB | TIME_LIMIT=5(500us @ 100us gran)
        wr32(s->regW, kRegEndpAggr + e, 1u | (4u << 2) | (5u << 5) | (5u << 12));
        wr32(s->regW, kRegEndpHolBlockEn + e, 0u);
        wr32(s->regW, kRegEndpRsrcGrp + e, 0u);
        wr32(s->regW, kRegEndpStatus + e, 1u);
    }

    // 3. AP_MODEM_TX (ep=2, toward_ipa=true, QMAP v5 8B hdr, inline csum, rsrc=0, seq=4, status->ep21)
    // Matches mainline Linux data/ipa_data-v5.5.c + ipa_endpoint.c + ipa_sysfs.c ("MAPv5")
    {
        uint32_t e = kEpModemTx * 0x80u;
        // CS_OFFLOAD_EN=INLINE(1) at bits[2:1] | CS_METADATA_HDR_OFFSET=1(4B/4) at bits[6:3]
        wr32(s->regW, kRegEndpCfg + e, (1u << 1) | (1u << 3));
        wr32(s->regW, kRegEndpNat + e, 0u);
        wr32(s->regW, kRegEndpHdr + e, 8u | (1u << 6)); // HDR_LEN=8 (4B MAP + 4B V5 csum) | OFST_METADATA_VALID (off=0)
        wr32(s->regW, kRegEndpHdrExt + e, 1u);          // BIG_ENDIAN
        wr32(s->regW, kRegEndpMode + e, 0u);            // IPA_BASIC
        wr32(s->regW, kRegEndpAggr + e, 0u);
        wr32(s->regW, kRegEndpDeaggr + e, 0u);
        wr32(s->regW, kRegEndpRsrcGrp + e, 0u);         // SRC_UL
        wr32(s->regW, kRegEndpSeq + e, 4u);             // IPA_SEQ_2_PASS_SKIP_LAST_UC
        wr32(s->regW, kRegEndpStatus + e, 1u | (kEpModemApRx << 1));
    }

    // 4. AP_MODEM_RX (ep=23, toward_ipa=false, QMAP v5 8B hdr, inline csum, aggr+eof, rsrc=1)
    {
        uint32_t e = kEpModemRx * 0x80u;
        // CS_OFFLOAD_EN=INLINE(1) at bits[2:1]
        wr32(s->regW, kRegEndpCfg + e, (1u << 1));
        // HDR_LEN=8 | OFST_METADATA_VALID | OFST_METADATA=1(mux_id) | OFST_PKT_SIZE_VALID | OFST_PKT_SIZE=2(pkt_len)
        wr32(s->regW, kRegEndpHdr + e, 8u | (1u << 6) | (1u << 7) | (1u << 19) | (2u << 20));
        // BIG_ENDIAN | TOTAL_LEN_OR_PAD_VALID | PAYLOAD_LEN_INC_PADDING
        wr32(s->regW, kRegEndpHdrExt + e, 1u | (1u << 1) | (1u << 3));
        // cpu_to_be32(0x000000ff) = 0xff000000 on little-endian ARM64
        wr32(s->regW, kRegEndpHdrMetaMask + e, 0xff000000u);
        // AGGR_EN=1 | AGGR_TYPE=4(GENERIC) | BYTE_LIMIT=5KB | TIME_LIMIT=5(500us) | SW_EOF_ACTIVE(bit23)
        wr32(s->regW, kRegEndpAggr + e, 1u | (4u << 2) | (5u << 5) | (5u << 12) | (1u << 23));
        wr32(s->regW, kRegEndpHolBlockEn + e, 0u);
        wr32(s->regW, kRegEndpRsrcGrp + e, 1u);         // DST_DL
        wr32(s->regW, kRegEndpStatus + e, 0u);
    }
}

static uint32_t allocCmdPayload(IpaState *s, const void *data, uint32_t len, uint64_t *outIova) {
    uint32_t slot = s->cmdSlot++ & 63u;
    uint32_t off = kOffCmdPayloads + slot * 64u;
    uint8_t zero64[64];
    bzero(zero64, sizeof(zero64));
    memcpy(zero64, data, (len <= 64u) ? len : 64u);
    poolWrite(s, off, zero64, 64u);
    *outIova = kPoolIovaBase + off;
    return off;
}

static bool commitCmdBatchAndWait(IpaState *s, const GsiTre *tres, uint32_t count) {
    ChanTrack &c = s->cmdTx;
    for (uint32_t i = 0; i < count; ++i) {
        uint32_t slot = (c.chIdx + i) % kRingCount;
        poolWrite(s, c.chOff + slot * kRingElemSz, &tres[i], kRingElemSz);
    }
    c.chIdx += count;
    gsiRingChDb(s, c);

    // Poll EV_CH_E_CNTXT_4 (RP) until evIdx advances
    uint32_t evIova = (uint32_t)(kPoolIovaBase + c.evOff);
    uint32_t wantEv = (c.evIdx + 1u) % kRingCount;
    for (int i = 0; i < 2000; ++i) {
        uint32_t rp = rd32(s->gsiW, kGsiEvCntxt4 + c.evId * 0x80u);
        uint32_t hwIdx = (rp - evIova) / kRingElemSz;
        if (hwIdx != (c.evIdx % kRingCount)) {
            c.evIdx = hwIdx;
            gsiRingEvDb(s, c);
            wr32(s->gsiW, kGsiSrcIeobIrqClr, 1u << c.evId);
            checkSmmuFault(s);
            return true;
        }
        IODelay(100);
    }
    uint32_t rp = rd32(s->gsiW, kGsiEvCntxt4 + c.evId * 0x80u);
    s->logFn("[ipa] CMD batch(%u) TIMEOUT! rp=0x%08x evIova=0x%08x want=%u errLog=0x%08x chSt=%u\n",
             count, rp, evIova, wantEv, rd32(s->gsiW, kGsiErrorLog), gsiChState(s, c.chId));
    checkSmmuFault(s);
    return false;
}

static void fillCmdTre(GsiTre &t, uint64_t payloadIova, uint16_t opcode, bool isLast) {
    t.addr = payloadIova;
    t.len_opcode = opcode;
    t.reserved = 0u;
    // type = GSI_RE_IMMD_CMD (3) at bits[23:16]; IEOT=bit9 on last, CHAIN=bit0 otherwise
    t.flags = (3u << 16) | (isLast ? (1u << 9) : 1u);
}

static bool runIpaMemAndTableSetup(IpaState *s) {
    uint64_t zeroIova = kPoolIovaBase + kOffZeroBuf;
    uint64_t tblIova  = kPoolIovaBase + kOffTableBuf;

    // Batch 1 (4 TREs): ipa_mem_setup()
    {
        GsiTre tres[4];
        bzero(tres, sizeof(tres));
        uint64_t pIova = 0;

        // TRE 0: HDR_INIT_LOCAL (MODEM_HEADER 0x1708 sz 0x240 + AP_HEADER 0x1948 sz 0x1e0 = 0x420)
        CmdHdrInitLocal hdr = {};
        uint32_t hdrOff = s->memOffset + 0x1708u;
        uint32_t hdrSz  = 0x240u + 0x1e0u;
        hdr.hdr_table_addr = zeroIova;
        hdr.flags = (hdrSz & 0xfffu) | ((hdrOff & 0xffffu) << 12);
        allocCmdPayload(s, &hdr, sizeof(hdr), &pIova);
        fillCmdTre(tres[0], pIova, kCmdHdrInitLocal, false);

        // TRE 1..3: DMA_SHARED_MEM zero MODEM_PROC_CTX, AP_PROC_CTX, MODEM
        static const struct { uint16_t off; uint16_t sz; } kZeroRegs[3] = {
            { 0x1b40u, 0x0b20u },
            { 0x2660u, 0x0200u },
            { 0x3898u, 0x0d48u },
        };
        for (int i = 0; i < 3; ++i) {
            CmdDmaSharedMem dma = {};
            dma.size = kZeroRegs[i].sz;
            dma.local_addr = (uint16_t)(s->memOffset + kZeroRegs[i].off);
            dma.flags = 0u; // write to IPA
            dma.system_addr = zeroIova;
            allocCmdPayload(s, &dma, sizeof(dma), &pIova);
            fillCmdTre(tres[1 + i], pIova, kCmdDmaSharedMem, (i == 2));
        }

        if (!commitCmdBatchAndWait(s, tres, 4u)) {
            s->logFn("[ipa] FAIL: ipa_mem_setup immediate commands\n");
            return false;
        }
        // Tell IPA where MODEM_PROC_CTX lives
        wr32(s->regW, kRegLocalPktProcCtx, (s->memOffset + 0x1b40u) & 0x3ffffu);
        s->logFn("[ipa] ipa_mem_setup (4 TREs) PASS! localPktProcCtx=0x%x\n", s->memOffset + 0x1b40u);
    }

    // Batch 2 (8 TREs): ipa_table_setup()
    {
        GsiTre tres[8];
        bzero(tres, sizeof(tres));
        uint32_t n = 0;
        uint64_t pIova = 0;

        auto addTblInit = [&](uint16_t opcode, uint16_t off, uint16_t sz,
                              uint16_t hOff, uint16_t hSz, bool isFilter) {
            CmdIpFltrtInit ti = {};
            uint64_t rulesIova = tblIova + (isFilter ? 8ull : 16ull);
            ti.hash_rules_addr  = rulesIova;
            ti.nhash_rules_addr = rulesIova;
            uint64_t fl = ((uint64_t)(hSz & 0xfffu)) |
                          ((uint64_t)((s->memOffset + hOff) & 0xffffu) << 12) |
                          ((uint64_t)(sz & 0xfffu) << 28) |
                          ((uint64_t)((s->memOffset + off) & 0xffffu) << 40);
            ti.flags = fl;
            allocCmdPayload(s, &ti, sizeof(ti), &pIova);
            fillCmdTre(tres[n], pIova, opcode, false);
            n++;
        };
        auto addZero = [&](uint16_t off, uint16_t sz) {
            CmdDmaSharedMem dma = {};
            dma.size = sz;
            dma.local_addr = (uint16_t)(s->memOffset + off);
            dma.system_addr = zeroIova;
            allocCmdPayload(s, &dma, sizeof(dma), &pIova);
            fillCmdTre(tres[n], pIova, kCmdDmaSharedMem, false);
            n++;
        };

        // Route tables: 0x98 bytes (19 entries)
        addTblInit(kCmdV4RouteInit, 0x1528u, 0x0098u, 0x1488u, 0x0098u, false);
        addTblInit(kCmdV6RouteInit, 0x1668u, 0x0098u, 0x15c8u, 0x0098u, false);

        // Filter tables: bitmap + 3 filtered endpoints = 4 * 8 = 0x20 bytes; zero remaining 0x58 bytes
        addTblInit(kCmdV4FilterInit, 0x1308u, 0x0020u, 0x1288u, 0x0020u, true);
        addZero(0x1308u + 0x0020u, 0x0078u - 0x0020u);
        addZero(0x1288u + 0x0020u, 0x0078u - 0x0020u);

        addTblInit(kCmdV6FilterInit, 0x1408u, 0x0020u, 0x1388u, 0x0020u, true);
        addZero(0x1408u + 0x0020u, 0x0078u - 0x0020u);
        addZero(0x1388u + 0x0020u, 0x0078u - 0x0020u);

        // Mark last TRE as IEOT (clear CHAIN bit0, set IEOT bit9)
        tres[n - 1u].flags = (3u << 16) | (1u << 9);

        if (!commitCmdBatchAndWait(s, tres, n)) {
            s->logFn("[ipa] FAIL: ipa_table_setup immediate commands\n");
            return false;
        }
        s->logFn("[ipa] ipa_table_setup (%u TREs) PASS! (V4/V6 filter+route tables live)\n", n);
    }

    return true;
}

static void postRxBuf(IpaState *s, ChanTrack &c, uint32_t bufPoolOff, uint32_t bufLen) {
    GsiTre t = {};
    t.addr = kPoolIovaBase + bufPoolOff;
    t.len_opcode = (uint16_t)bufLen;
    t.reserved = 0u;
    t.flags = (2u << 16) | (1u << 9); // GSI_RE_XFER | IEOT
    uint32_t slot = c.chIdx % kRingCount;
    poolWrite(s, c.chOff + slot * kRingElemSz, &t, kRingElemSz);
    c.chIdx++;
}

static bool setupGsiAndPipes(IpaState *s) {
    s->gsiStatus = rd32(s->gsiW, kGsiStatus);
    uint32_t hw2 = rd32(s->gsiW, kGsiHwParam2);
    uint32_t hw4 = rd32(s->gsiW, kGsiHwParam4);
    s->logFn("[ipa] GSI status=0x%08x (en=%u) hw2=0x%08x hw4=0x%08x\n",
             s->gsiStatus, s->gsiStatus & 1u, hw2, hw4);
    if (!(s->gsiStatus & 1u)) {
        s->logFn("[ipa] FAIL: GSI not enabled after PAS_AUTH_AND_RESET(15)\n");
        return false;
    }

    // Mask all GSI IRQs (safe polled mode, zero unhandled GIC SPI 432 storms)
    wr32(s->gsiW, kGsiIntset, 1u);
    wr32(s->gsiW, kGsiTypeIrqMsk, 0u);
    wr32(s->gsiW, kGsiSrcChIrqMsk, 0u);
    wr32(s->gsiW, kGsiSrcEvIrqMsk, 0u);
    wr32(s->gsiW, kGsiSrcIeobIrqMsk, 0u);
    wr32(s->gsiW, kGsiInterEeChMsk, 0u);
    wr32(s->gsiW, kGsiInterEeEvMsk, 0u);
    wr32(s->gsiW, kGsiGlobIrqEn, 0u);
    wr32(s->gsiW, kGsiIrqEn, 0u);
    wr32(s->gsiW, kGsiErrorLog, 0u);

    // Alloc & program all 4 AP channels/event rings
    if (!gsiAllocAndProgramPair(s, s->cmdTx,   kChCmdTx,   kEvCmdTx,   kEpCmdTx,   kOffChRing0, kOffEvRing0, true,  true,  20u)) return false;
    if (!gsiAllocAndProgramPair(s, s->lanRx,   kChLanRx,   kEvLanRx,   kEpLanRx,   kOffChRing1, kOffEvRing1, false, false, 9u))  return false;
    if (!gsiAllocAndProgramPair(s, s->modemTx, kChModemTx, kEvModemTx, kEpModemTx, kOffChRing2, kOffEvRing2, true,  false, 25u)) return false;
    if (!gsiAllocAndProgramPair(s, s->modemRx, kChModemRx, kEvModemRx, kEpModemRx, kOffChRing3, kOffEvRing3, false, false, 9u))  return false;

    programEndpoints(s);

    // Start AP_COMMAND_TX (ch12)
    if (!gsiExecChCmd(s, kChCmdTx, 1u /*START*/, 2u /*STARTED*/)) return false;
    s->cmdTx.started = true;

    // Run ipa_mem_setup() + ipa_table_setup()
    if (!runIpaMemAndTableSetup(s)) return false;

    // Start AP_LAN_RX (ch13), replenish 16 buffers, and set default exception route to ep16
    if (!gsiExecChCmd(s, kChLanRx, 1u /*START*/, 2u /*STARTED*/)) return false;
    s->lanRx.started = true;
    for (uint32_t i = 0; i < kLanRxBufCount; ++i) {
        postRxBuf(s, s->lanRx, kOffLanRxBufs + i * kLanRxBufSize, kLanRxBufSize);
    }
    gsiRingChDb(s, s->lanRx);

    // ROUTE: DEF_PIPE=16 | FRAG_DEF_PIPE=16 | DEF_HDR_TABLE(bit26) | DEF_RETAIN_HDR(bit27)
    wr32(s->regW, kRegRoute, kEpLanRx | (kEpLanRx << 8) | (1u << 26) | (1u << 27));
    s->logFn("[ipa] *** GSI + AP_COMMAND_TX + AP_LAN_RX + TABLES READY! (awaiting QMI_IPA) ***\n");
    return true;
}

} // namespace

extern "C" int peridot_ipa_init(PeridotIpaLogFn logFn, uint32_t *outMemOffset, uint32_t *outMemSize) {
    if (gIpa && gIpa->ready) {
        if (outMemOffset) *outMemOffset = gIpa->memOffset;
        if (outMemSize)   *outMemSize   = gIpa->memSize;
        return 0;
    }
    IpaState *s = gIpa;
    if (!s) {
        s = static_cast<IpaState *>(IOMallocData(sizeof(IpaState)));
        if (!s) return -12;
        bzero(s, sizeof(*s));
        s->txLock = IOLockAlloc();
        if (!s->txLock) { IOFreeData(s, sizeof(IpaState)); return -12; }
        gIpa = s;
    }
    s->logFn = logFn;

    if (!configureIpaSmmu(s)) return -21;
    if (!configureIpaHwAndMem(s)) return -22;
    if (!setupGsiAndPipes(s)) return -23;

    s->ready = true;
    if (outMemOffset) *outMemOffset = s->memOffset;
    if (outMemSize)   *outMemSize   = s->memSize;
    return 0;
}

constexpr uint32_t kGsiTypeIeobBit = (1u << 3);
constexpr uint32_t kGsiSpiIntid    = 32u + 432u; // GIC SPI 432 (vb_0.dts gsi-irq=0x1b0, level-high)
constexpr uint32_t kGsiIeobEvMask  = (1u << kEvLanRx) | (1u << kEvModemRx);

static inline void gsiArmIeob(IpaState *s) {
    wr32(s->gsiW, kGsiSrcIeobIrqClr, kGsiIeobEvMask);
    wr32(s->gsiW, kGsiSrcIeobIrqMsk, kGsiIeobEvMask);
    wr32(s->gsiW, kGsiTypeIrqMsk, kGsiTypeIeobBit);
    __asm__ volatile("dsb sy" ::: "memory");
}

static inline bool gsiEvHasPending(IpaState *s, const ChanTrack &c) {
    if (!c.started) return false;
    uint32_t evIova = (uint32_t)(kPoolIovaBase + c.evOff);
    uint32_t rp = rd32(s->gsiW, kGsiEvCntxt4 + c.evId * 0x80u);
    uint32_t hwIdx = (rp - evIova) / kRingElemSz;
    return (hwIdx < kRingCount) && (hwIdx != (c.evIdx % kRingCount));
}

static inline bool gsiHasPendingRx(IpaState *s) {
    return gsiEvHasPending(s, s->modemRx) || gsiEvHasPending(s, s->lanRx);
}

static void gsiIrqHandler(void *arg) {
    IpaState *s = static_cast<IpaState *>(arg);
    if (!s || !s->gsiW.va) return;
    uint32_t type = rd32(s->gsiW, kGsiTypeIrq);
    // NAPI-style mask-before-EOI so level-high SPI 432 de-asserts immediately.
    wr32(s->gsiW, kGsiSrcIeobIrqMsk, 0u);
    wr32(s->gsiW, kGsiTypeIrqMsk, 0u);
    if (type & kGsiTypeIeobBit) {
        uint32_t ieob = rd32(s->gsiW, kGsiSrcIeobIrq);
        wr32(s->gsiW, kGsiSrcIeobIrqClr, ieob ? ieob : 0xffffffffu);
    }
    // Defensive clear for any unexpected source so level-high SPI 432 can never storm.
    if (type & (1u << 0)) {
        wr32(s->gsiW, kGsiSrcChIrqMsk, 0u);
        wr32(s->gsiW, kGsiSrcChIrqClr, rd32(s->gsiW, kGsiSrcChIrq));
    }
    if (type & (1u << 1)) {
        wr32(s->gsiW, kGsiSrcEvIrqMsk, 0u);
        wr32(s->gsiW, kGsiSrcEvIrqClr, rd32(s->gsiW, kGsiSrcEvIrq));
    }
    if (type & (1u << 2)) {
        wr32(s->gsiW, kGsiGlobIrqEn, 0u);
        wr32(s->gsiW, kGsiGlobIrqClr, rd32(s->gsiW, kGsiGlobIrqStts));
    }
    if (type & (1u << 6)) {
        wr32(s->gsiW, kGsiIrqEn, 0u);
        wr32(s->gsiW, kGsiIrqClr, rd32(s->gsiW, kGsiIrqStts));
    }
    __asm__ volatile("dsb sy" ::: "memory");
    __atomic_fetch_add(&s->gsiIrqCount, 1u, __ATOMIC_RELAXED);
    if (s->irqWakeFn) s->irqWakeFn(s->irqWakeCtx);
}

extern "C" void peridot_ipa_set_irq_wake(PeridotIpaWakeFn wakeFn, void *wakeCtx) {
    IpaState *s = gIpa;
    if (!s) return;
    s->irqWakeCtx = wakeCtx;
    __atomic_store_n(&s->irqWakeFn, wakeFn, __ATOMIC_RELEASE);
}

extern "C" int peridot_ipa_irq_active(void) {
    IpaState *s = gIpa;
    return (s && s->modemPipesUp && s->gsiIrqAttached) ? 1 : 0;
}

extern "C" int peridot_ipa_start_modem_pipes(void) {
    IpaState *s = gIpa;
    if (!s || !s->ready) return -1;
    if (s->modemPipesUp) return 0;

    if (!gsiExecChCmd(s, kChModemTx, 1u /*START*/, 2u /*STARTED*/)) return -2;
    s->modemTx.started = true;

    if (!gsiExecChCmd(s, kChModemRx, 1u /*START*/, 2u /*STARTED*/)) return -3;
    s->modemRx.started = true;

    for (uint32_t i = 0; i < kModemRxCount; ++i) {
        postRxBuf(s, s->modemRx, kOffModemRxBufs + i * kModemRxSize, kModemRxSize);
    }
    gsiRingChDb(s, s->modemRx);
    s->rxBufNext = 0u;
    s->modemPipesUp = true;
    s->logFn("[ipa] *** AP_MODEM_TX(ch%u/ep%u) + AP_MODEM_RX(ch%u/ep%u, 32x8KB) STARTED!! ***\n",
             kChModemTx, kEpModemTx, kChModemRx, kEpModemRx);

    if (armcpu_spi_attach && !s->gsiIrqAttached) {
        wr32(s->gsiW, kGsiTypeIrqMsk, 0u);
        wr32(s->gsiW, kGsiSrcIeobIrqMsk, 0u);
        wr32(s->gsiW, kGsiSrcIeobIrqClr, 0xffffffffu);
        wr32(s->gsiW, kGsiSrcChIrqClr, 0xffffffffu);
        wr32(s->gsiW, kGsiSrcEvIrqClr, 0xffffffffu);
        __asm__ volatile("dsb sy" ::: "memory");
        uint32_t rb = 0u;
        uint64_t router = 0ull;
        int irc = armcpu_spi_attach(kGsiSpiIntid, false /*level-high*/, gsiIrqHandler, s, &rb, &router);
        if (irc == 0) {
            s->gsiIrqAttached = true;
            gsiArmIeob(s);
            s->logFn("[ipa] GSI SPI 432 (INTID %u, level) attached OK (rb=0x%x router=0x%llx) -> IEOB armed\n",
                     kGsiSpiIntid, rb, (unsigned long long)router);
        } else {
            s->logFn("[ipa] WARN: GSI SPI 432 (INTID %u) attach rc=%d -> fallback polling\n",
                     kGsiSpiIntid, irc);
        }
    }
    return 0;
}

static void drainModemTxLocked(IpaState *s) {
    if (!s->modemTx.started) return;
    ChanTrack &c = s->modemTx;
    uint32_t evIova = (uint32_t)(kPoolIovaBase + c.evOff);
    uint32_t rp = rd32(s->gsiW, kGsiEvCntxt4 + c.evId * 0x80u);
    uint32_t hwIdx = (rp - evIova) / kRingElemSz;
    uint32_t cur = c.evIdx % kRingCount;
    if (cur != hwIdx && hwIdx < kRingCount) {
        while (cur != hwIdx) {
            GsiEvent ev = {};
            poolRead(s, c.evOff + cur * kRingElemSz, &ev, sizeof(ev));
            s->txCompleted++;
            if (s->txEvLogged < 1u) {
                s->txEvLogged++;
                s->logFn("[ipa] TX_DONE#%u len=%u code=%u type=%u ch=%u\n",
                         s->txCompleted, ev.len, ev.code, ev.type, ev.chid);
            }
            cur = (cur + 1u) % kRingCount;
        }
        c.evIdx = hwIdx;
        gsiRingEvDb(s, c);
        wr32(s->gsiW, kGsiSrcIeobIrqClr, 1u << c.evId);
    }
}

extern "C" int peridot_ipa_tx_ipv4(uint8_t muxId, const uint8_t *ipPkt, uint32_t ipLen) {
    IpaState *s = gIpa;
    if (!s || !s->modemPipesUp || !s->txLock || !ipPkt || ipLen == 0u || ipLen > 2000u) return -1;

    IOLockLock(s->txLock);
    if ((s->txSubmitted - s->txCompleted) >= (kModemTxCount - 2u)) {
        drainModemTxLocked(s);
        if ((s->txSubmitted - s->txCompleted) >= (kModemTxCount - 2u)) {
            IOLockUnlock(s->txLock);
            return -11;
        }
    }

    uint32_t slot = s->txBufNext++ % kModemTxCount;
    uint32_t bufOff = kOffModemTxBufs + slot * kModemTxSize;
    // QMAP v5 header (8B): 4B rmnet_map_header (NEXT_HEADER_FLAG=0x40) + 4B rmnet_map_v5_csum_header
    // Per Linux rmnet_map_data.c: pkt_len excludes the 4B v5 csum header.
    uint8_t qmap[8];
    qmap[0] = 0x40u; // MAP_NEXT_HEADER_FLAG (pad=0, cd_bit=0)
    qmap[1] = muxId;
    qmap[2] = (uint8_t)((ipLen >> 8) & 0xffu);
    qmap[3] = (uint8_t)(ipLen & 0xffu);
    qmap[4] = 0x04u; // header_info: type=2 (CSUM_OFFLOAD) << 1, next_hdr=0
    qmap[5] = 0x00u; // csum_info: 0 (SW checksum already computed)
    qmap[6] = 0x00u;
    qmap[7] = 0x00u;

    poolWrite(s, bufOff, qmap, 8u);
    poolWrite(s, bufOff + 8u, ipPkt, ipLen);

    GsiTre t = {};
    t.addr = kPoolIovaBase + bufOff;
    t.len_opcode = (uint16_t)(8u + ipLen);
    t.reserved = 0u;
    t.flags = (2u << 16) | (1u << 9); // GSI_RE_XFER | IEOT

    ChanTrack &c = s->modemTx;
    uint32_t treSlot = c.chIdx % kRingCount;
    poolWrite(s, c.chOff + treSlot * kRingElemSz, &t, kRingElemSz);
    c.chIdx++;
    gsiRingChDb(s, c);
    s->txSubmitted++;
    IOLockUnlock(s->txLock);
    return 0;
}

extern "C" void peridot_ipa_poll(PeridotIpaRxCb rxCb, void *rxCtx) {
    IpaState *s = gIpa;
    if (!s || !s->ready) return;

    // 1. Check IPA_IRQ_STTS & uC shared response byte
    uint32_t ipaIrq = rd32(s->regW, kRegIpaIrqStts);
    if (ipaIrq) {
        wr32(s->regW, kRegIpaIrqClr, ipaIrq);
        uint32_t ucOff = s->memOffset + 0x1000u;
        if (ucOff + 32u <= kIpaSharedSize) {
            uint8_t resp = s->sharedW.va[ucOff + 12u];
            if (resp != s->ucResp) {
                s->ucResp = resp;
                s->logFn("[ipa] IPA_IRQ=0x%08x uC shared resp=%u event=%u\n",
                         ipaIrq, resp, s->sharedW.va[ucOff + 20u]);
            }
        }
    }

    if (s->gsiIrqAttached) {
        wr32(s->gsiW, kGsiTypeIrqMsk, 0u);
        __asm__ volatile("dsb sy" ::: "memory");
    }

    for (int pass = 0; pass < 4; ++pass) {
    // 2. Drain AP_LAN_RX (exception ring), decode first 2 IPA status packets, & replenish
    if (s->lanRx.started) {
        ChanTrack &c = s->lanRx;
        uint32_t evIova = (uint32_t)(kPoolIovaBase + c.evOff);
        uint32_t rp = rd32(s->gsiW, kGsiEvCntxt4 + c.evId * 0x80u);
        uint32_t hwIdx = (rp - evIova) / kRingElemSz;
        uint32_t cur = c.evIdx % kRingCount;
        bool posted = false;
        while (cur != hwIdx && hwIdx < kRingCount) {
            GsiEvent ev = {};
            poolRead(s, c.evOff + cur * kRingElemSz, &ev, sizeof(ev));
            s->lanRxEvents++;
            uint32_t bufSlot = s->lanBufNext++ % kLanRxBufCount;
            uint32_t bufOff  = kOffLanRxBufs + bufSlot * kLanRxBufSize;
            if (s->lanRxLogged < 2u && ev.len >= 32u && ev.len <= kLanRxBufSize) {
                s->lanRxLogged++;
                uint32_t st[8];
                uint8_t pl[16];
                bzero(pl, sizeof(pl));
                poolRead(s, bufOff, st, sizeof(st));
                uint32_t op   = st[0] & 0xffu;
                uint32_t exc  = (st[0] >> 8) & 0xffu;
                uint32_t slen = st[1] & 0xffffu;
                uint32_t srcE = (st[1] >> 16) & 0xffu;
                uint32_t dstE = (st[7] >> 16) & 0xffu;
                uint32_t meta = st[2];
                uint32_t fltI = (st[3] >> 4) & 0x3ffu;
                uint32_t rtT  = (st[3] >> 14) & 0xffu;
                uint32_t rtI  = (st[3] >> 22) & 0x3ffu;
                if (ev.len >= 48u) poolRead(s, bufOff + 32u, pl, 16u);
                s->logFn("[ipa] LAN_RX#%u evLen=%u code=%u op=%u exc=%u src=%u dst=%u slen=%u meta=0x%08x flt=%u rt=(%u,%u) "
                         "pl=%02x%02x%02x%02x %02x%02x%02x%02x %02x%02x%02x%02x %02x%02x%02x%02x\n",
                         s->lanRxEvents, ev.len, ev.code, op, exc, srcE, dstE, slen, meta, fltI, rtT, rtI,
                         pl[0], pl[1], pl[2], pl[3], pl[4], pl[5], pl[6], pl[7],
                         pl[8], pl[9], pl[10], pl[11], pl[12], pl[13], pl[14], pl[15]);
            }
            postRxBuf(s, c, bufOff, kLanRxBufSize);
            posted = true;
            cur = (cur + 1u) % kRingCount;
        }
        if (posted) {
            c.evIdx = hwIdx;
            gsiRingEvDb(s, c);
            gsiRingChDb(s, c);
            wr32(s->gsiW, kGsiSrcIeobIrqClr, 1u << c.evId);
        }
    }

    // 3. Drain AP_MODEM_TX completions (protected by txLock)
    if (s->modemTx.started && s->txLock) {
        IOLockLock(s->txLock);
        drainModemTxLocked(s);
        IOLockUnlock(s->txLock);
    }

    // 4. Drain AP_MODEM_RX packets, unwrap QMAP v5/v1 aggregated frames, and replenish
    if (s->modemRx.started) {
        ChanTrack &c = s->modemRx;
        uint32_t evIova = (uint32_t)(kPoolIovaBase + c.evOff);
        uint32_t rp = rd32(s->gsiW, kGsiEvCntxt4 + c.evId * 0x80u);
        uint32_t hwIdx = (rp - evIova) / kRingElemSz;
        uint32_t cur = c.evIdx % kRingCount;
        bool posted = false;
        while (cur != hwIdx && hwIdx < kRingCount) {
            GsiEvent ev = {};
            poolRead(s, c.evOff + cur * kRingElemSz, &ev, sizeof(ev));
            uint32_t bufSlot = s->rxBufNext++ % kModemRxCount;
            uint32_t bufOff  = kOffModemRxBufs + bufSlot * kModemRxSize;
            uint32_t rxLen   = ev.len;
            if (s->rxEvLogged < 1u) {
                s->rxEvLogged++;
                uint8_t b16[16];
                bzero(b16, sizeof(b16));
                if (rxLen > 0u) poolRead(s, bufOff, b16, (rxLen < 16u) ? rxLen : 16u);
                s->logFn("[ipa] MODEM_RX#%u evLen=%u code=%u raw=%02x%02x%02x%02x %02x%02x%02x%02x %02x%02x%02x%02x %02x%02x%02x%02x\n",
                         s->rxEvLogged, rxLen, ev.code,
                         b16[0], b16[1], b16[2], b16[3], b16[4], b16[5], b16[6], b16[7],
                         b16[8], b16[9], b16[10], b16[11], b16[12], b16[13], b16[14], b16[15]);
            }
            if (rxLen >= 4u && rxLen <= kModemRxSize) {
                uint8_t tmp[2048];
                uint32_t off = 0u;
                while (off + 4u <= rxLen) {
                    uint8_t hdr[4];
                    poolRead(s, bufOff + off, hdr, 4u);
                    uint8_t pad = hdr[0] & 0x3fu;
                    uint8_t nxt = (hdr[0] >> 6) & 1u;
                    uint8_t cd  = (hdr[0] >> 7) & 1u;
                    uint8_t mux = hdr[1];
                    uint32_t plen = ((uint32_t)hdr[2] << 8) | hdr[3];
                    uint32_t extLen = nxt ? 4u : 0u;
                    if (plen == 0u || off + 4u + extLen + plen > rxLen) break;
                    if (cd == 0u && plen > pad) {
                        uint32_t ipLen = plen - pad;
                        uint32_t copyLen = (ipLen <= sizeof(tmp)) ? ipLen : sizeof(tmp);
                        poolRead(s, bufOff + off + 4u + extLen, tmp, copyLen);
                        s->rxPackets++;
                        if (rxCb) rxCb(rxCtx, mux, tmp, copyLen);
                    }
                    off += 4u + extLen + plen;
                }
            }
            postRxBuf(s, c, bufOff, kModemRxSize);
            posted = true;
            cur = (cur + 1u) % kRingCount;
        }
        if (posted) {
            c.evIdx = hwIdx;
            gsiRingEvDb(s, c);
            gsiRingChDb(s, c);
            wr32(s->gsiW, kGsiSrcIeobIrqClr, 1u << c.evId);
        }
    }

        if (!s->gsiIrqAttached) break;
        gsiArmIeob(s);
        if (!gsiHasPendingRx(s)) break;
        if (pass < 3) {
            wr32(s->gsiW, kGsiTypeIrqMsk, 0u);
            __asm__ volatile("dsb sy" ::: "memory");
        } else if (s->irqWakeFn) {
            s->irqWakeFn(s->irqWakeCtx);
        }
    }

    checkSmmuFault(s);
}

extern "C" void peridot_ipa_get_stats(PeridotIpaStats *out) {
    if (!out) return;
    bzero(out, sizeof(*out));
    IpaState *s = gIpa;
    if (!s) return;
    out->ready        = s->ready ? 1u : 0u;
    out->modemPipesUp = s->modemPipesUp ? 1u : 0u;
    out->smmuBank     = s->smmuBank;
    out->smmuFsr      = s->smmuLastFsr;
    out->memOffset    = s->memOffset;
    out->memSize      = s->memSize;
    out->gsiStatus    = s->gsiStatus;
    out->ucResp       = s->ucResp;
    out->txSubmitted  = s->txSubmitted;
    out->txCompleted  = s->txCompleted;
    out->rxPackets    = s->rxPackets;
    out->lanRxEvents  = s->lanRxEvents;
    out->irqAttached  = s->gsiIrqAttached ? 1u : 0u;
    out->irqCount     = __atomic_load_n(&s->gsiIrqCount, __ATOMIC_RELAXED);
}

extern "C" void peridot_ipa_dump_diag(void) {
    IpaState *s = gIpa;
    if (!s || !s->ready || !s->logFn) return;
    uint32_t aggr0 = rd32(s->regW, kRegStateAggrActive);
    uint32_t aggr1 = rd32(s->regW, kRegStateAggrActive + 4u);
    uint32_t gErr  = rd32(s->gsiW, kGsiErrorLog);
    uint32_t rxRp  = rd32(s->gsiW, kGsiEvCntxt4 + s->modemRx.evId * 0x80u);
    uint32_t txRp  = rd32(s->gsiW, kGsiEvCntxt4 + s->modemTx.evId * 0x80u);
    uint32_t lanRp = rd32(s->gsiW, kGsiEvCntxt4 + s->lanRx.evId * 0x80u);
    uint32_t chTxRp = rd32(s->gsiW, kGsiChCntxt4 + kChModemTx * 0x80u);
    uint32_t chRxRp = rd32(s->gsiW, kGsiChCntxt4 + kChModemRx * 0x80u);
    uint32_t chRxWp = rd32(s->gsiW, 0x14018u + kChModemRx * 0x80u);
    s->logFn("[ipa] DIAG: tx=%u/%u rx=%u lan=%u fsr=0x%x gErr=0x%08x aggr=%08x:%08x "
             "st(tx=%u,rx=%u,lan=%u) evRp(tx=%08x,rx=%08x,lan=%08x) chRp(tx=%08x,rx=%08x/%08x)\n",
             s->txSubmitted, s->txCompleted, s->rxPackets, s->lanRxEvents, s->smmuLastFsr,
             gErr, aggr0, aggr1,
             gsiChState(s, kChModemTx), gsiChState(s, kChModemRx), gsiChState(s, kChLanRx),
             txRp, rxRp, lanRp, chTxRp, chRxRp, chRxWp);
    auto dumpSlots = [&](const char *tag, uint32_t off) {
        uint64_t v[6];
        for (int i = 0; i < 6; ++i) {
            uint32_t p = s->memOffset + off + (uint32_t)i * 8u;
            uint32_t lo = *reinterpret_cast<volatile uint32_t *>(s->sharedW.va + p);
            uint32_t hi = *reinterpret_cast<volatile uint32_t *>(s->sharedW.va + p + 4u);
            v[i] = ((uint64_t)hi << 32) | lo;
        }
        s->logFn("[ipa] SRAM %s(@0x%x): %016llx %016llx %016llx %016llx %016llx %016llx\n",
                 tag, s->memOffset + off,
                 (unsigned long long)v[0], (unsigned long long)v[1], (unsigned long long)v[2],
                 (unsigned long long)v[3], (unsigned long long)v[4], (unsigned long long)v[5]);
    };
    dumpSlots("V4_FLT",   0x1308u);
    dumpSlots("V4_HFLT",  0x1288u);
    dumpSlots("V4_RT",    0x1528u);
    dumpSlots("V4_HRT",   0x1488u);
    auto dumpU32s = [&](const char *tag, uint32_t off) {
        uint32_t v[8];
        for (int i = 0; i < 8; ++i) {
            v[i] = *reinterpret_cast<volatile uint32_t *>(s->sharedW.va + s->memOffset + off + (uint32_t)i * 4u);
        }
        s->logFn("[ipa] SRAM %s(@0x%x): %08x %08x %08x %08x %08x %08x %08x %08x\n",
                 tag, s->memOffset + off, v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7]);
    };
    dumpU32s("DROP_ST",  0x3870u);
    dumpU32s("QUOTA_MD", 0x2868u);
    if (s->imemW.va) {
        uint32_t im[8];
        for (int i = 0; i < 8; ++i) im[i] = rd32(s->imemW, (uint32_t)i * 4u);
        s->logFn("[ipa] IMEM@14683000: %08x %08x %08x %08x %08x %08x %08x %08x\n",
                 im[0], im[1], im[2], im[3], im[4], im[5], im[6], im[7]);
    }
    const uint32_t eps[5] = { kEpModemTx, kEpModemApTx, kEpModemDlNloTx, kEpModemApRx, kEpModemRx };
    for (int i = 0; i < 5; ++i) {
        uint32_t ep = eps[i], e = ep * 0x80u;
        s->logFn("[ipa] EP%u: cfg=%08x hdr=%08x ext=%08x mode=%08x aggr=%08x holb=%08x st=%08x\n",
                 ep, rd32(s->regW, kRegEndpCfg + e), rd32(s->regW, kRegEndpHdr + e),
                 rd32(s->regW, kRegEndpHdrExt + e), rd32(s->regW, kRegEndpMode + e),
                 rd32(s->regW, kRegEndpAggr + e), rd32(s->regW, kRegEndpHolBlockEn + e),
                 rd32(s->regW, kRegEndpStatus + e));
    }
}
