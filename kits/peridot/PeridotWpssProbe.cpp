// SPDX-License-Identifier: MIT
// Peridot (SM8635) P6 Step-4 (f189): WPSS (PAS=6) + GLINK IPCRTR + WCN6750 VRM + PMK8550 32kHz sleep_clk
// + Apps SMMU Bank 68 Stage-1 32-bit IOVA + 32x GIC SPI (800..831) + ath11k_ahb (WCN6750)
// + Native iOS 27 en0 (WifiNet.cpp) + org.unixnu.wifi.control kern_control + unixnu-wpa_supplicant
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IORegistryEntry.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOService.h>
#include <IOKit/IOPlatformExpert.h>
#include <libkern/c++/OSIterator.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSString.h>
#include <libkern/c++/OSNumber.h>
#include <sys/vnode.h>
#include <sys/uio.h>
#include <sys/dirent.h>
#include <sys/fcntl.h>
#include <libkern/c++/OSData.h>
#include <kern/thread.h>
#include <kern/clock.h>
#include <pexpert/pexpert.h>
#include <sys/errno.h>
#include <sys/kern_control.h>
#include <sys/kpi_mbuf.h>
#include <stdint.h>
#include <stdarg.h>
#include <string.h>

extern "C" {
#include "qcom/FatVolume.h"
#include "qcom/QcomMdt.h"
#include "qcom/QcomQmp.h"
#include "qcom/QcomRpmh.h"
#include "qcom/QcomScm.h"
#include "qcom/QcomSmem.h"
#include "qcom/QcomSmp2p.h"
#include "qcom/QcomGlink.h"
#include "qcom/QcomQrtr.h"
#include "PeridotQcomBus.h"
#include "PeridotAdsp.h"
#include "nw_abi.h"
#include "nw_control_endpoint.h"

void nw_wifi_qrtr_set_endpoint(int (*xmit)(void *ctx, const void *pkt, size_t len), void *ctx);
void nw_wifi_qrtr_rx(const void *pkt, size_t len);
void sheng_wifi_net_start(const uint8_t mac[6]);
/* PERIDOT_F303_WIFI_PS: link screen-off STANDBY to WCN6750 Wi-Fi Power Save & relaxed poll */
extern volatile uint32_t peridot_display_off __attribute__((weak_import));
volatile uint32_t peridot_wifi_ps_stats[5]; /* [0]=enabledArg [1]=curPs [2]=onOk [3]=offOk [4]=lastErr */
struct proc; typedef struct proc *proc_t;
int proc_pid(proc_t);
void proc_iterate(unsigned, int (*)(proc_t, void *), void *, int (*)(proc_t, void *), void *);

int wpss_printf_fmt(const char *fmt, ...) __asm("_printf");
int wpss_vsnprintf(char *buf, size_t sz, const char *fmt, va_list ap) __asm("_vsnprintf");
int wpss_snprintf(char *buf, size_t sz, const char *fmt, ...) __asm("_snprintf");

extern void native_hid_hud_set_line(unsigned idx, const char *text, uint32_t bgraColor) __attribute__((weak_import));
extern int native_ufs_part_find(const char *name, uint32_t *lun, uint64_t *first, uint64_t *blocks) __attribute__((weak_import));
extern int native_ufs_part_read(uint32_t lun, uint64_t lba, uint32_t blocks, void *dst) __attribute__((weak_import));
extern int armcpu_spi_attach(uint32_t, bool, void (*)(void *), void *, uint32_t *, uint64_t *) __attribute__((weak_import));
extern volatile int native_wifi_xpc_stage __attribute__((weak_import));
extern volatile int native_wifi_xpc_status __attribute__((weak_import));
extern volatile int native_wifi_bin_stage __attribute__((weak_import));
extern volatile int native_wifi_bin_status __attribute__((weak_import));
}

namespace {

// Peridot (SM8635) verified hardware constants
constexpr uint64_t kSmemBase     = 0x81d00000ull, kSmemSize  = 0x200000ull;
constexpr uint64_t kCmdDbBase    = 0x81c60000ull, kCmdDbSize = 0x20000ull;
constexpr uint64_t kMutexBase    = 0x01f40000ull + 3ull * 0x1000ull;
constexpr uint64_t kIpccBase     = 0x00406000ull;
constexpr uint64_t kAossBase     = 0x0c300000ull;
constexpr uint64_t kRscDrvBase   = 0x17a20000ull;
constexpr uint32_t kRscTcsOff    = 0xd00u;
constexpr uint64_t kWpssBase     = 0x9bb00000ull, kWpssSize  = 0x1900000ull;
constexpr uint64_t kAppsSmmuBase = 0x15000000ull, kAppsSmmuSize = 0xd0000ull;

constexpr uint32_t kPasWpss       = 6u;
constexpr uint16_t kWpssPid       = 13u;
constexpr uint16_t kItemSmp2pIn   = 617u;
constexpr uint16_t kItemSmp2pOut  = 616u;
constexpr uint16_t kItemCrash     = 626u;
constexpr uint16_t kItemGlinkDesc = 478u;
constexpr uint16_t kItemGlinkTx   = 479u;
constexpr uint16_t kItemGlinkRx   = 480u;
constexpr uint32_t kGlinkFifoSz   = 0x4000u;

constexpr uint32_t kIpccClientAop  = 0u;
constexpr uint32_t kIpccClientWpss = 24u;
constexpr uint32_t kSpiIpcc        = 229u;
constexpr uint32_t kSpiRsc         = 5u;
constexpr uint32_t kWlanSpiBase    = 768u; // peridot.dts 0x300..0x31f -> GIC INTID 800..831
constexpr uint32_t kWlanIrqBase    = 32u + kWlanSpiBase; // 800
constexpr uint32_t kWlanIrqCount   = 32u;

constexpr uint32_t kFatalBit    = 1u << 0;
constexpr uint32_t kReadyBit    = 1u << 1;
constexpr uint32_t kHandoverBit = 1u << 2;

constexpr uint32_t kEvSmp2p = 1u << 0;
constexpr uint32_t kEvGlink = 1u << 1;
constexpr uint32_t kEvAop   = 1u << 2;
constexpr uint32_t kEvRsc   = 1u << 3;
constexpr uint32_t kEvSend  = 1u << 4;

// Persistent 64 KiB WPSS/ath11k log buffer (dumped anytime via USB [w] command)
constexpr uint32_t kWpssLogCap = 98304u;
char *gWpssLogBuf = nullptr;
volatile uint32_t gWpssLogLen = 0;
IOLock *gLogLock = nullptr;

// On-screen HUD L0..L7 mirror (zero USB dependency!)
constexpr unsigned kHudLogRows = 6u; // L2..L7
constexpr unsigned kHudCols    = 74u;
char gHudLog[kHudLogRows][kHudCols + 1];
uint32_t gHudLogCol[kHudLogRows];
char gHudAp[kHudLogRows][kHudCols + 1];
uint32_t gHudApCount = 0;
volatile uint32_t gHudBootDelaySec = 0;

void pushHudLogLocked(const char *s, uint32_t color) {
    if (!s || !*s) return;
    // Skip empty or pure newline lines
    while (*s == '\r' || *s == '\n') ++s;
    if (!*s) return;
    for (unsigned i = 0; i + 1u < kHudLogRows; ++i) {
        memcpy(gHudLog[i], gHudLog[i + 1u], kHudCols + 1u);
        gHudLogCol[i] = gHudLogCol[i + 1u];
    }
    unsigned dst = 0;
    for (; s[dst] && s[dst] != '\r' && s[dst] != '\n' && dst < kHudCols; ++dst) {
        char c = s[dst];
        gHudLog[kHudLogRows - 1u][dst] = (c >= 0x20 && c <= 0x7e) ? c : ' ';
    }
    gHudLog[kHudLogRows - 1u][dst] = 0;
    gHudLogCol[kHudLogRows - 1u] = color;
}

bool hasSubstr(const char *s, const char *sub) {
    if (!s || !sub || !*sub) return false;
    for (const char *p = s; *p; ++p) {
        const char *a = p, *b = sub;
        while (*a && *b && *a == *b) { ++a; ++b; }
        if (!*b) return true;
    }
    return false;
}

void logf(const char *fmt, ...) {
    char buf[320];
    va_list ap;
    va_start(ap, fmt);
    int n = wpss_vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n > 0) {
        uint32_t len = (uint32_t)n;
        if (len >= sizeof(buf)) len = sizeof(buf) - 1u;
        buf[len] = 0;
        uint32_t col = 0xFFE0E8F0u;
        if (hasSubstr(buf, "FAIL") || hasSubstr(buf, "ERR") || hasSubstr(buf, "err") || hasSubstr(buf, "ABORT") || hasSubstr(buf, "FAULT")) {
            col = 0xFFFF5040u;
        } else if (hasSubstr(buf, "READY") || hasSubstr(buf, "SCAN DONE") || hasSubstr(buf, "OK")) {
            col = 0xFF40FF60u;
        } else if (hasSubstr(buf, "qmi") || hasSubstr(buf, "QMI") || hasSubstr(buf, "wmi") || hasSubstr(buf, "WMI")) {
            col = 0xFF40E0FFu;
        }
        if (gLogLock) IOLockLock(gLogLock);
        uint32_t cur = gWpssLogLen;
        if (gWpssLogBuf && cur < kWpssLogCap - 1u) {
            uint32_t avail = (kWpssLogCap - 1u) - cur;
            uint32_t cp = (len < avail) ? len : avail;
            memcpy(gWpssLogBuf + cur, buf, cp);
            gWpssLogBuf[cur + cp] = 0;
            __atomic_store_n(&gWpssLogLen, cur + cp, __ATOMIC_RELEASE);
        }
        pushHudLogLocked(buf, col);
        if (gLogLock) IOLockUnlock(gLogLock);
        wpss_printf_fmt("%s", buf);
    }
}

struct Window {
    IOMemoryMap *map;
    volatile uint8_t *va;
};

bool mapWindow(Window &w, uint64_t base, uint64_t size, IOOptionBits cache = kIOMapInhibitCache) {
    IODeviceMemory *mem = IODeviceMemory::withRange(base, size);
    w.map = mem ? mem->map(kIOMapAnywhere | cache) : nullptr;
    if (mem) mem->release();
    w.va = w.map ? reinterpret_cast<volatile uint8_t *>(w.map->getVirtualAddress()) : nullptr;
    return w.va != nullptr;
}

void unmapWindow(Window &w) {
    if (w.map) w.map->release();
    w.map = nullptr;
    w.va = nullptr;
}

uint32_t rd32(const Window &w, uint64_t off) {
    return *reinterpret_cast<volatile uint32_t *>(w.va + off);
}

void wr32(const Window &w, uint64_t off, uint32_t val) {
    *reinterpret_cast<volatile uint32_t *>(w.va + off) = val;
    __asm__ volatile("dsb sy" ::: "memory");
}

void cleanToPoc(const void *start, size_t length) {
    uint64_t ctr = 0;
    __asm__ volatile("mrs %0, ctr_el0" : "=r"(ctr));
    const uintptr_t line = static_cast<uintptr_t>(4) << ((ctr >> 16) & 15);
    for (uintptr_t a = reinterpret_cast<uintptr_t>(start) & ~(line - 1);
         a < reinterpret_cast<uintptr_t>(start) + length; a += line) {
        __asm__ volatile("dc civac, %0" :: "r"(a) : "memory");
    }
    __asm__ volatile("dsb sy" ::: "memory");
}

void cleanOnlyToPoc(const void *start, size_t length) {
    uint64_t ctr = 0;
    __asm__ volatile("mrs %0, ctr_el0" : "=r"(ctr));
    const uintptr_t line = static_cast<uintptr_t>(4) << ((ctr >> 16) & 15);
    for (uintptr_t a = reinterpret_cast<uintptr_t>(start) & ~(line - 1);
         a < reinterpret_cast<uintptr_t>(start) + length; a += line) {
        __asm__ volatile("dc cvac, %0" :: "r"(a) : "memory");
    }
    __asm__ volatile("dsb sy" ::: "memory");
}

static uint16_t getLe16(const uint8_t *p) { return (uint16_t)(p[0] | ((uint16_t)p[1] << 8)); }
static uint32_t getLe32(const uint8_t *p) { return (uint32_t)getLe16(p) | ((uint32_t)getLe16(p + 2) << 16); }
static void putLe32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8);
    p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}

// ---- TrustZone SCM PAS ----
struct ScmResult { int64_t x0; uint64_t x1; };

ScmResult scmCall(uint32_t command, uint32_t arginfo, uint64_t a, uint64_t b, uint64_t c) {
    ScmResult res = {-1, 0};
    for (unsigned busy = 0; busy < 20; ++busy) {
        uint64_t fn = qcom_scm_fn(QCOM_SCM_SVC_PIL, command);
        uint64_t session = 0;
        for (unsigned resumes = 0; resumes < 100000; ++resumes) {
            register uint64_t x0 __asm__("x0") = fn;
            register uint64_t x1 __asm__("x1") = arginfo;
            register uint64_t x2 __asm__("x2") = a;
            register uint64_t x3 __asm__("x3") = b;
            register uint64_t x4 __asm__("x4") = c;
            register uint64_t x5 __asm__("x5") = 0;
            register uint64_t x6 __asm__("x6") = session;
            register uint64_t x7 __asm__("x7") = 0;
            __asm__ volatile("smc #0"
                             : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3), "+r"(x4), "+r"(x5), "+r"(x6), "+r"(x7)
                             :: "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "memory");
            res = {(int64_t)x0, x1};
            if (res.x0 != QCOM_SCM_INTERRUPTED) break;
            fn = QCOM_SCM_INTERRUPTED;
            session = x6;
        }
        if (res.x0 != QCOM_SCM_V2_EBUSY) break;
        IOSleep(10);
    }
    return res;
}

bool scmOk(const ScmResult &r) { return r.x0 == 0 && r.x1 == 0; }

// ---- Shared WPSS / GLINK / QRTR / ath11k state ----
Window gSmemW, gMutexW, gIpccW, gAossW, gRscW;
QcomSmem gSmem;
QcomSmemPartition gWpssPart;
QcomSmp2p gSmp2p;
QcomQmp gQmp;
QcomRscLayout gRscLayout;
QcomRpmhResource gCx, gMx;
QcomGlink gGlink;
QcomGlinkChannel *gIpcrtrCh = nullptr;
QcomQrtr gQrtr;

int gRscTcs = -1;
uint32_t gRscIrqBit = 0;
volatile uint32_t gPending = 0;
volatile uint32_t gRscDone = 0;
uint32_t gSlaveBits = 0;
bool gHandedOver = false;
bool gGlinkStarted = false;
volatile uint32_t gIpccIrqCnt = 0;
volatile uint32_t gRscIrqCnt = 0;

/* PERIDOT_F233_QCOM_BUS: Shared platform bus state (WPSS + ADSP) */
IOLock *gBusInitLock = nullptr;
IOLock *gSmemLock = nullptr;
IOLock *gQmpLock = nullptr;
IOLock *gRpmhLock = nullptr;
volatile uint32_t gBusReady = 0;
volatile uint32_t gWpssBringupDone = 0;
volatile uint32_t gAopWake = 0;
PeridotIpccCb gLpassIpccCb = nullptr;
void *gLpassIpccCtx = nullptr;
// PERIDOT_F394_MPSS_BRINGUP: MPSS IPCC client 2 callback
PeridotIpccCb gMpssIpccCb = nullptr;
void *gMpssIpccCtx = nullptr;
uint32_t gLastQrtrRemoteCount = 0;
bool gLastQrtrHello = false;
volatile bool gWlfwFound = false;
uint32_t gWlfwNode = 0, gWlfwPort = 0, gWlfwInst = 0;

uint8_t *gIpcrtrStorage = nullptr;

// Large QRTR TX queue (supports up to 8 KiB BDF download packets)
struct QrtrPkt {
    uint32_t len;
    uint8_t data[8192];
};
constexpr unsigned kTxSlots = 16u;
constexpr unsigned kRxSlots = 16u;
QrtrPkt *gTxQueue = nullptr;
uint32_t gTxHead = 0, gTxCount = 0;
IOLock *gTxLock = nullptr;

// Inbound QRTR queue for ath11k worker thread
QrtrPkt *gAthRxQueue = nullptr;
uint32_t gAthRxHead = 0, gAthRxCount = 0;
IOLock *gAthRxLock = nullptr;
volatile bool gAthActive = false;
volatile uint32_t gWlanIrqPending = 0;
volatile uint32_t gWlanIrqTotal = 0;
volatile uint32_t gAthWakeFlag = 0;
volatile uint32_t gScanCount = 0;
volatile uint32_t gBssFound = 0;
volatile uint32_t gAthStage = 0;
volatile uint32_t gAthTxCnt = 0, gAthRxCnt = 0;
volatile uint32_t gSpiAttached = 0;
volatile uint32_t gSmmuBank = 0, gSmmuSlot0 = 0, gSmmuSlot1 = 0;
volatile bool gSmmuReady = false;
volatile uint32_t gSmmuLastFsr = 0;
volatile uint32_t gDmaPagesUsed = 0;

// Cached firmware files from modem_a:/image/qca6750/
uint8_t *gFwRegdb = nullptr; size_t gFwRegdbLen = 0;
uint8_t *gFwBoard = nullptr; size_t gFwBoardLen = 0;

// Persistent Apps SMMU mapping + Stage-1 3-level page tables:
//   - 64 MiB Host DMA @ WCN6750 DTS IOVA 0xb000_0000..0xb3ff_ffff (16 lazy 4 MiB non-contiguous slabs = 16384 x 4 KiB pages)
//   - WCN6750 MSI doorbell @ IOVA 0xb800_0000 -> PA 0x1711_0000 (Device-nGnRnE)
Window gSmmuW = {};
uint32_t gWlanCbOff = 0;
constexpr uint64_t kIovaBase = 0xb0000000ull;               // peridot.dts qcom,iommu-dma-addr-pool = <0xb0000000 0x10000000>
constexpr uint32_t kNumSlabs = 16u;                         // 16 x 4 MiB = 64 MiB (unlimited small blocks up to 16,384!)
constexpr uint32_t kPagesPerSlab = 1024u;                   // 4 MiB / 4 KiB
constexpr uint32_t kL3PerSlab = 2u;                         // 2 x 2 MiB L3 tables per 4 MiB slab
constexpr uint32_t kNumL3Tables = kNumSlabs * kL3PerSlab;   // 32 L3 tables (L1[2], L2[0x180..0x19f])
constexpr uint32_t kDmaBlockSz = 4096u;
constexpr size_t   kSlabBytes = (size_t)kPagesPerSlab * kDmaBlockSz; // 4 MiB
constexpr uint64_t kPtAddrMask = 0x0000fffffffff000ull;
constexpr uint64_t kPtTableDesc = 0x3ull;
constexpr uint64_t kPtPageAttrs = 0x0000000000000743ull;    // Valid+Page | Attr0(WBWA) | AP=01 | SH=IS | AF=1

struct PtPage {
    IOBufferMemoryDescriptor *desc;
    uint64_t *va;
    uint64_t pa;
};
PtPage gPtL1 = {};
PtPage gPtL2 = {};
PtPage gPtL3[kNumL3Tables] = {};
PtPage gPtL3Msi = {};      // Maps L1[2], L2[0x1c0], L3[0] -> IOVA 0xb800_0000 -> PA 0x1711_0000 (WCN6750 MSI doorbell)
PtPage gPtL2Low = {};      // Also identity-maps L1[0], L2[0xb8], L3[0x110] -> PA 0x1711_0000 as fallback
PtPage gPtL3MsiLow = {};
constexpr uint64_t kPtDeviceAttrs = 0x0000000000000747ull; // Valid+Page | Attr1(Device-nGnRnE) | AP=01 | SH=IS | AF=1

struct DmaSlab {
    bool ready;
    IOBufferMemoryDescriptor *desc;
    uint8_t *va;
    uint64_t iova;
    uint32_t hint;
    uint8_t  used[kPagesPerSlab];
    uint16_t runLen[kPagesPerSlab];
};
DmaSlab *gDmaSlabs = nullptr;
IOLock *gDmaLock = nullptr;

// Keep track of mapped physical MMIO windows from lx_ioremap
Window gMmioMaps[8];
unsigned gMmioMapCount = 0;

void updateWifiHud() {
    if (!&native_hid_hud_set_line) return;
    struct nw_wifi_status st = {};
    struct nw_control_stats cs = {};
    char link[64] = {};
    if (__atomic_load_n(&gAthActive, __ATOMIC_ACQUIRE)) {
        nw_wifi_status_get(&st);
        nw_wifi_control_stats_get(&cs);
        nw_wifi_link_state(link, sizeof(link));
        int cnt = nw_wifi_bss_count();
        if (cnt >= 0) gBssFound = (uint32_t)cnt;
    }
    const int xpcStg = &native_wifi_xpc_stage ? native_wifi_xpc_stage : -1;
    const int xpcSt  = &native_wifi_xpc_status ? native_wifi_xpc_status : -1;
    const int binStg = &native_wifi_bin_stage ? native_wifi_bin_stage : -1;
    const int binSt  = &native_wifi_bin_status ? native_wifi_bin_status : -1;

    char l0[80], l1[80];
    uint32_t delaySec = __atomic_load_n(&gHudBootDelaySec, __ATOMIC_RELAXED);
    if (delaySec > 0) {
        wpss_snprintf(l0, sizeof(l0),
            "WIFI f194 stg=%u wait=%us wlfw=%u xpc=%d/%d bin=%d/%d",
            gAthStage, delaySec, gWlfwFound ? 1u : 0u, xpcStg, xpcSt, binStg, binSt);
    } else {
        wpss_snprintf(l0, sizeof(l0),
            "WIFI f194 stg=%u sta=%u ch=%u ctl=%llu(%llu) xpc=%d/%d bin=%d/%d",
            gAthStage, st.state, st.channels,
            (unsigned long long)cs.active_session, (unsigned long long)cs.connections,
            xpcStg, xpcSt, binStg, binSt);
    }
    wpss_snprintf(l1, sizeof(l1),
        "WPSS slv=%x irq=%u bss=%u dma=%uKB fsr=%x %.26s",
        gSlaveBits, gWlanIrqTotal, gBssFound, gDmaPagesUsed * 4u, gSmmuLastFsr,
        link[0] ? link : "no-link");

    uint32_t c0 = (st.state == NW_STA_UP) ? 0xFF40FF60u : (gSmmuLastFsr ? 0xFFFF5040u : 0xFF40E0FFu);
    uint32_t c1 = gSmmuLastFsr ? 0xFFFF5040u : ((cs.active_session > 0) ? 0xFF80FF90u : 0xFFFFFF80u);
    native_hid_hud_set_line(0, l0, c0);
    native_hid_hud_set_line(1, l1, c1);

    char rows[kHudLogRows][kHudCols + 1];
    uint32_t cols[kHudLogRows];
    if (gLogLock) IOLockLock(gLogLock);
    for (unsigned i = 0; i < kHudLogRows; ++i) {
        memcpy(rows[i], gHudLog[i], kHudCols + 1u);
        cols[i] = gHudLogCol[i] ? gHudLogCol[i] : 0xFFE0E8F0u;
    }
    if (gLogLock) IOLockUnlock(gLogLock);

    for (unsigned i = 0; i < kHudLogRows; ++i) {
        native_hid_hud_set_line(2u + i, rows[i][0] ? rows[i] : " ", cols[i]);
    }
}

void wakeWpssThread(uint32_t bits) {
    __atomic_fetch_or(&gPending, bits, __ATOMIC_RELEASE);
    thread_wakeup((event_t)&gPending);
}

void wakeAthThread() {
    __atomic_store_n(&gAthWakeFlag, 1, __ATOMIC_RELEASE);
    thread_wakeup((event_t)&gAthWakeFlag);
}

void ipccIrq(void *) {
    uint32_t bits = 0;
    uint32_t lpassEv = 0;
    uint32_t mpssEv = 0;
    bool aopEv = false;
    for (unsigned n = 0; n < 32; ++n) {
        const uint32_t id = rd32(gIpccW, QCOM_IPCC_RECV_ID);
        if (id == QCOM_IPCC_NONE) break;
        wr32(gIpccW, QCOM_IPCC_RECV_CLEAR, id);
        if (id == qcom_ipcc_id(kIpccClientWpss, QCOM_IPCC_SIGNAL_SMP2P)) bits |= kEvSmp2p;
        else if (id == qcom_ipcc_id(kIpccClientWpss, QCOM_IPCC_SIGNAL_GLINK_QMP)) bits |= kEvGlink;
        else if (id == qcom_ipcc_id(kIpccClientAop, QCOM_IPCC_SIGNAL_GLINK_QMP)) { bits |= kEvAop; aopEv = true; }
        else if (id == qcom_ipcc_id(QCOM_IPCC_CLIENT_LPASS, QCOM_IPCC_SIGNAL_SMP2P)) lpassEv |= PERIDOT_LPASS_EV_SMP2P;
        else if (id == qcom_ipcc_id(QCOM_IPCC_CLIENT_LPASS, QCOM_IPCC_SIGNAL_GLINK_QMP)) lpassEv |= PERIDOT_LPASS_EV_GLINK;
        else if (id == qcom_ipcc_id(QCOM_IPCC_CLIENT_MPSS, QCOM_IPCC_SIGNAL_SMP2P)) mpssEv |= PERIDOT_MPSS_EV_SMP2P;
        else if (id == qcom_ipcc_id(QCOM_IPCC_CLIENT_MPSS, QCOM_IPCC_SIGNAL_GLINK_QMP)) mpssEv |= PERIDOT_MPSS_EV_GLINK;
    }
    __atomic_fetch_add(&gIpccIrqCnt, 1, __ATOMIC_RELAXED);
    if (bits) wakeWpssThread(bits);
    if (aopEv) {
        __atomic_fetch_add(&gAopWake, 1u, __ATOMIC_RELEASE);
        thread_wakeup((event_t)&gAopWake);
    }
    if (lpassEv) {
        PeridotIpccCb cb = __atomic_load_n(&gLpassIpccCb, __ATOMIC_ACQUIRE);
        if (cb) cb(lpassEv, __atomic_load_n(&gLpassIpccCtx, __ATOMIC_ACQUIRE));
    }
    if (mpssEv) {
        PeridotIpccCb cb = __atomic_load_n(&gMpssIpccCb, __ATOMIC_ACQUIRE);
        if (cb) cb(mpssEv, __atomic_load_n(&gMpssIpccCtx, __ATOMIC_ACQUIRE));
    }
}

void rscIrq(void *) {
    const uint32_t st = rd32(gRscW, kRscTcsOff + gRscLayout.irq_status) & gRscIrqBit;
    if (!st) return;
    wr32(gRscW, kRscTcsOff + gRscLayout.irq_clear, st);
    __atomic_fetch_or(&gRscDone, st, __ATOMIC_RELEASE);
    __atomic_fetch_add(&gRscIrqCnt, 1, __ATOMIC_RELAXED);
    thread_wakeup((event_t)&gRscDone);
    wakeWpssThread(kEvRsc);
}

void wlanMsiIrq(void *arg) {
    uint32_t vec = (uint32_t)(uintptr_t)arg;
    if (vec < 32u) {
        __atomic_fetch_or(&gWlanIrqPending, 1u << vec, __ATOMIC_RELEASE);
        __atomic_fetch_add(&gWlanIrqTotal, 1, __ATOMIC_RELAXED);
        wakeAthThread();
    }
}

uint32_t waitEvents(uint32_t ms) {
    uint32_t bits = __atomic_exchange_n(&gPending, 0, __ATOMIC_ACQ_REL);
    if (bits) return bits;
    assert_wait_timeout((event_t)&gPending, THREAD_UNINT, ms, kMillisecondScale);
    bits = __atomic_exchange_n(&gPending, 0, __ATOMIC_ACQ_REL);
    if (bits) {
        clear_wait(current_thread(), THREAD_AWAKENED);
        return bits;
    }
    thread_block(THREAD_CONTINUE_NULL);
    return __atomic_exchange_n(&gPending, 0, __ATOMIC_ACQ_REL);
}

void ringIpcc(uint32_t client, uint32_t sig) { wr32(gIpccW, QCOM_IPCC_SEND, qcom_ipcc_id(client, sig)); }
void kickAop(void *) { ringIpcc(kIpccClientAop, QCOM_IPCC_SIGNAL_GLINK_QMP); }
void kickGlink(void *) { ringIpcc(kIpccClientWpss, QCOM_IPCC_SIGNAL_GLINK_QMP); }
void kickSmp2p() { ringIpcc(kIpccClientWpss, QCOM_IPCC_SIGNAL_SMP2P); }

bool lockSmem() {
    for (unsigned i = 0; i < 1000; ++i) {
        wr32(gMutexW, 0, 1);
        if (rd32(gMutexW, 0) == 1) return true;
        IODelay(10);
    }
    return false;
}
void unlockSmem() { wr32(gMutexW, 0, 0); }

int allocSmemItem(uint16_t id, uint32_t size) {
    if (gSmemLock) IOLockLock(gSmemLock);
    int rc = -16;
    if (lockSmem()) {
        rc = qcom_smem_alloc(&gSmem, &gWpssPart, id, size);
        unlockSmem();
    }
    if (gSmemLock) IOLockUnlock(gSmemLock);
    return (rc == QcomSmemExists) ? 0 : rc;
}

volatile uint8_t *findSmemItem(uint16_t id, uint32_t *size) {
    uint32_t at = 0, bytes = 0;
    if (qcom_smem_find(&gSmem, &gWpssPart, id, &at, &bytes) != QcomSmemOk) return nullptr;
    if (size) *size = bytes;
    return gSmemW.va + at;
}

void logCrashReason() {
    QcomSmemPartition glob = {};
    uint32_t at = 0, sz = 0;
    if (qcom_smem_partition(&gSmem, QCOM_SMEM_HOST_GLOBAL, QCOM_SMEM_HOST_GLOBAL, &glob) != QcomSmemOk ||
        qcom_smem_find(&gSmem, &glob, kItemCrash, &at, &sz) != QcomSmemOk || !sz) return;
    char txt[128];
    size_t n = 0;
    for (; n < sizeof(txt) - 1 && n < sz; ++n) {
        char c = (char)gSmemW.va[at + n];
        if (!c) break;
        txt[n] = (c >= 32 && c < 127) ? c : '.';
    }
    txt[n] = 0;
    if (n) logf("[wpss] CRASH REASON (626): \"%s\"\n", txt);
}

void serviceEvents(uint32_t bits);

int rpmhSendBatch(const uint32_t *addrs, const uint32_t *vals, unsigned count) {
    if (!addrs || !vals || !count || count > 4u) return -22;
    if (gRpmhLock) IOLockLock(gRpmhLock);
    if (gRscTcs < 0) {
        gRscTcs = 1;
        gRscIrqBit = 1u << gRscTcs;
        wr32(gRscW, kRscTcsOff + 0, rd32(gRscW, kRscTcsOff + 0) | gRscIrqBit);
    }
    QcomRpmhWrite writes[24];
    const unsigned n = qcom_rpmh_active_request(&gRscLayout, (unsigned)gRscTcs, addrs, vals, count, writes, 24);
    if (!n) {
        if (gRpmhLock) IOLockUnlock(gRpmhLock);
        return -22;
    }
    __atomic_store_n(&gRscDone, 0, __ATOMIC_RELEASE);
    for (unsigned i = 0; i < n; ++i) wr32(gRscW, kRscTcsOff + writes[i].offset, writes[i].value);
    uint64_t deadline = 0;
    clock_interval_to_deadline(100, kMillisecondScale, &deadline);
    while (!(__atomic_load_n(&gRscDone, __ATOMIC_ACQUIRE) & gRscIrqBit) && mach_absolute_time() < deadline) {
        assert_wait_timeout((event_t)&gRscDone, THREAD_UNINT, 20u, kMillisecondScale);
        if (__atomic_load_n(&gRscDone, __ATOMIC_ACQUIRE) & gRscIrqBit) {
            clear_wait(current_thread(), THREAD_AWAKENED);
            break;
        }
        thread_block(THREAD_CONTINUE_NULL);
    }
    bool done = (__atomic_load_n(&gRscDone, __ATOMIC_ACQUIRE) & gRscIrqBit) != 0;
    if (!done && (rd32(gRscW, kRscTcsOff + gRscLayout.irq_status) & gRscIrqBit)) {
        wr32(gRscW, kRscTcsOff + gRscLayout.irq_clear, gRscIrqBit);
        done = true;
    }
    const unsigned m = qcom_rpmh_finish(&gRscLayout, (unsigned)gRscTcs, writes, 24);
    for (unsigned i = 0; i < m; ++i) wr32(gRscW, kRscTcsOff + writes[i].offset, writes[i].value);
    if (gRpmhLock) IOLockUnlock(gRpmhLock);
    return done ? 0 : -110;
}

int voteCxMx(uint32_t cxIdx, uint32_t mxIdx) {
    const uint32_t addrs[2] = { gCx.address, gMx.address };
    const uint32_t vals[2]  = { cxIdx, mxIdx };
    int rc = rpmhSendBatch(addrs, vals, 2);
    logf("[wpss] RPMh vote cx=%u mx=%u tcs=%d rscIrq=%u rc=%d\n", cxIdx, mxIdx, gRscTcs, gRscIrqCnt, rc);
    return rc;
}

// Vote WCN6750 PMXR2230 VRM rails per peridot.dts (smpb1=1.856V xo, smpb2=1.256V HPM rfa, smpb3=0.984V cx-mx)
void enableWcn6750VrmRails(const uint8_t *db, size_t dbLen) {
    QcomRpmhResource s1 = {}, s2 = {}, s3 = {};
    int r1 = qcom_cmd_db_find(db, dbLen, "smpb1", &s1);
    int r2 = qcom_cmd_db_find(db, dbLen, "smpb2", &s2);
    int r3 = qcom_cmd_db_find(db, dbLen, "smpb3", &s3);
    logf("[wpss] VRM cmd-db: smpb1=0x%x(%d) smpb2=0x%x(%d) smpb3=0x%x(%d)\n",
         s1.address, r1, s2.address, r2, s3.address, r3);
    if (r1 == QcomRpmhOk && r2 == QcomRpmhOk && r3 == QcomRpmhOk) {
        // VRM offsets: +0x0 voltage(mV), +0x4 enable(0/1), +0x8 mode(7=PMIC5 HPM/PWM)
        const uint32_t a1[4] = { s1.address + 0x0u, s1.address + 0x4u, s2.address + 0x0u, s2.address + 0x4u };
        const uint32_t v1[4] = { 1856u, 1u, 1256u, 1u };
        int rc1 = rpmhSendBatch(a1, v1, 4);
        const uint32_t a2[3] = { s2.address + 0x8u, s3.address + 0x0u, s3.address + 0x4u };
        const uint32_t v2[3] = { 7u, 984u, 1u };
        int rc2 = rpmhSendBatch(a2, v2, 3);
        logf("[wpss] VRM WCN6750 rails ON (smpb1=1856mV smpb2=1256mV/HPM smpb3=984mV) rc=%d,%d rscIrq=%u\n",
             rc1, rc2, gRscIrqCnt);
    }
    // Diagnostic-only cmd-db probe for secondary rails/clocks
    const char *extraNames[4] = { "smpe3", "ldob7", "rfclka1", "lnbclka1" };
    for (unsigned i = 0; i < 4; ++i) {
        QcomRpmhResource tmp = {};
        if (qcom_cmd_db_find(db, dbLen, extraNames[i], &tmp) == QcomRpmhOk) {
            logf("[wpss] cmd-db probe: %s -> addr=0x%x\n", extraNames[i], tmp.address);
        }
    }
}

// Configure PMK8550 gpio3 (PPID 0x0ba) as alt_sleep_clk (32.768 kHz) via SPMI PMIC Arbiter v7
// Matches peridot.dts pinctrl@b800 alt_sleep_clk_default & mainline pinctrl-spmi-gpio.c
void enablePmk8550SleepClk() {
    constexpr uint64_t kSpmiCoreBase = 0x0c400000ull, kSpmiCoreSize = 0x3000ull;
    constexpr uint64_t kSpmiCnfgBase = 0x0c42d000ull, kSpmiCnfgSize = 0x4000ull;
    constexpr uint64_t kSpmiObsBase  = 0x0c440000ull, kSpmiObsSize  = 0x40000ull;
    constexpr uint64_t kSpmiChnlBase = 0x0c500000ull;

    Window coreW = {}, cnfgW = {}, obsW = {};
    if (!mapWindow(coreW, kSpmiCoreBase, kSpmiCoreSize) ||
        !mapWindow(cnfgW, kSpmiCnfgBase, kSpmiCnfgSize) ||
        !mapWindow(obsW,  kSpmiObsBase,  kSpmiObsSize)) {
        logf("[wpss] SPMI map failed\n");
        unmapWindow(obsW); unmapWindow(cnfgW); unmapWindow(coreW);
        return;
    }
    uint32_t ver   = rd32(coreW, 0x00u);
    uint32_t apids = rd32(coreW, 0x04u) & 0x7ffu;
    if (ver < 0x70000000u || ver >= 0x80000000u || !apids || apids > 1024u) {
        logf("[wpss] SPMI bad ver=0x%08x apids=%u\n", ver, apids);
        unmapWindow(obsW); unmapWindow(cnfgW); unmapWindow(coreW);
        return;
    }

    auto findPpid = [&](uint32_t ppid, int &outOwner) -> int {
        int found = -1;
        outOwner = -1;
        for (uint32_t i = 0; i < apids; ++i) {
            uint32_t m = rd32(coreW, 0x2000u + 4u * i);
            if (!m || ((m >> 8) & 0xfffu) != ppid) continue;
            int own = (int)(rd32(cnfgW, 4u * i) & 7u);
            if (found < 0 || own == 0) { found = (int)i; outOwner = own; }
        }
        return found;
    };
    auto spmiRead8 = [&](int apid, uint8_t reg, uint8_t &val) -> bool {
        uint32_t off = 0x20u * (uint32_t)apid; // EE 0
        for (unsigned tr = 0; tr < 5u; ++tr) {
            wr32(obsW, off + 0x00u, (1u << 27) | ((uint32_t)reg << 4));
            for (unsigned n = 0; n < 50000u; ++n) {
                uint32_t st = rd32(obsW, off + 0x08u);
                if (st & 1u) {
                    if ((st & 0xeu) == 0) {
                        val = (uint8_t)rd32(obsW, off + 0x18u);
                        return true;
                    }
                    break;
                }
            }
            IODelay(100);
        }
        return false;
    };
    uint32_t lastWrSt = 0;
    unsigned lastWrTries = 0;
    auto spmiWrite8 = [&](Window &chnW, uint8_t reg, uint8_t val) -> bool {
        for (unsigned tr = 0; tr < 8u; ++tr) {
            lastWrTries = tr + 1u;
            wr32(chnW, 0x10u, val);
            wr32(chnW, 0x00u, (0u << 27) | ((uint32_t)reg << 4));
            for (unsigned n = 0; n < 50000u; ++n) {
                uint32_t st = rd32(chnW, 0x08u);
                if (st & 1u) {
                    lastWrSt = st;
                    if ((st & 0xeu) == 0) {
                        IODelay(25);
                        return true;
                    }
                    break;
                }
            }
            IODelay(150);
        }
        return false;
    };

    int own3 = -1;
    int apid3 = findPpid(0x0bau, own3); // PMK8550 SID=0, 0xb800 + 2*0x100 = 0xba00 (gpio3)
    if (apid3 >= 0) {
        uint8_t ty = 0, st = 0, md = 0, vn = 0, pl = 0, os = 0, en = 0;
        bool ok = spmiRead8(apid3, 0x04, ty) && spmiRead8(apid3, 0x05, st) &&
                  spmiRead8(apid3, 0x40, md) && spmiRead8(apid3, 0x41, vn) &&
                  spmiRead8(apid3, 0x42, pl) && spmiRead8(apid3, 0x44, os) &&
                  spmiRead8(apid3, 0x46, en);
        logf("[wpss] PMK8550 gpio3(0x0ba) apid=%d own=%d ok=%d BEFORE: type=%02x/%02x mode=%02x vin=%02x pull=%02x src=%02x en=%02x\n",
             apid3, own3, ok ? 1 : 0, ty, st, md, vn, pl, os, en);
        if (ok && own3 == 0 && ty == 0x10u) {
            Window chnW = {};
            if (mapWindow(chnW, kSpmiChnlBase + 0x1000ull * (uint64_t)apid3, 0x1000ull)) {
                bool wOk = false;
                uint8_t md2 = 0, vn2 = 0, pl2 = 0, os2 = 0, en2 = 0;
                for (unsigned rd = 0; rd < 5u; ++rd) {
                    if (st >= 0x10u) { // LV/MV PMIC5 GPIO
                        bool a = spmiWrite8(chnW, 0x40, 0x01u); // PMIC_GPIO_MODE_DIGITAL_OUTPUT
                        bool b = spmiWrite8(chnW, 0x41, 0x00u); // power-source = 0
                        bool c = spmiWrite8(chnW, 0x42, 0x05u); // PMIC_GPIO_PULL_DISABLE
                        bool d = spmiWrite8(chnW, 0x44, 0x02u); // PMIC_GPIO_FUNC_INDEX_FUNC1 (alt_sleep_clk)
                        bool e = spmiWrite8(chnW, 0x46, 0x80u); // MASTER_EN = 1
                        wOk = a && b && c && d && e;
                    } else {
                        bool a = spmiWrite8(chnW, 0x40, (1u << 4) | (2u << 1));
                        bool b = spmiWrite8(chnW, 0x41, 0x00u);
                        bool c = spmiWrite8(chnW, 0x42, 0x05u);
                        bool e = spmiWrite8(chnW, 0x46, 0x80u);
                        wOk = a && b && c && e;
                    }
                    spmiRead8(apid3, 0x40, md2); spmiRead8(apid3, 0x41, vn2);
                    spmiRead8(apid3, 0x42, pl2); spmiRead8(apid3, 0x44, os2);
                    spmiRead8(apid3, 0x46, en2);
                    if (st >= 0x10u ? (md2 == 0x01u && vn2 == 0x00u && pl2 == 0x05u && os2 == 0x02u && en2 == 0x80u)
                                    : (en2 == 0x80u && pl2 == 0x05u)) {
                        wOk = true;
                        break;
                    }
                    IODelay(500);
                }
                unmapWindow(chnW);
                logf("[wpss] PMK8550 gpio3(alt_sleep_clk) write=%d tries=%u st=0x%x AFTER: mode=%02x vin=%02x pull=%02x src=%02x en=%02x\n",
                     wOk ? 1 : 0, lastWrTries, lastWrSt, md2, vn2, pl2, os2, en2);
            }
        }
    } else {
        logf("[wpss] PMK8550 gpio3(0x0ba) NOT found (ver=0x%08x apids=%u)\n", ver, apids);
    }

    // Read-only probe of gpio5 (0x0bc) for diagnostics
    int own5 = -1;
    int apid5 = findPpid(0x0bcu, own5);
    if (apid5 >= 0) {
        uint8_t md = 0, os = 0, en = 0;
        spmiRead8(apid5, 0x40, md); spmiRead8(apid5, 0x44, os); spmiRead8(apid5, 0x46, en);
        logf("[wpss] PMK8550 gpio5(0x0bc) apid=%d own=%d: mode=%02x src=%02x en=%02x\n", apid5, own5, md, os, en);
    }

    unmapWindow(obsW); unmapWindow(cnfgW); unmapWindow(coreW);
}

// ---- QRTR queue helpers (thread-safe between WPSS thread and ath11k thread) ----
int enqueueGlinkTx(const void *pkt, uint32_t len) {
    if (!gTxQueue || !gTxLock || !len || len > sizeof(gTxQueue[0].data)) return -1;
    IOLockLock(gTxLock);
    if (gTxCount >= kTxSlots) {
        IOLockUnlock(gTxLock);
        return -1;
    }
    QrtrPkt &m = gTxQueue[(gTxHead + gTxCount) % kTxSlots];
    memcpy(m.data, pkt, len);
    m.len = len;
    gTxCount++;
    IOLockUnlock(gTxLock);
    wakeWpssThread(kEvSend);
    return 0;
}

int qrtrQueueSendCb(void *, const uint8_t *pkt, uint32_t len) {
    return enqueueGlinkTx(pkt, len);
}

void enqueueAthRx(const uint8_t *pkt, uint32_t len) {
    if (!gAthRxQueue || !gAthRxLock || !len || len > sizeof(gAthRxQueue[0].data)) return;
    IOLockLock(gAthRxLock);
    if (gAthRxCount < kRxSlots) {
        QrtrPkt &m = gAthRxQueue[(gAthRxHead + gAthRxCount) % kRxSlots];
        memcpy(m.data, pkt, len);
        m.len = len;
        gAthRxCount++;
        __atomic_fetch_add(&gAthRxCnt, 1, __ATOMIC_RELAXED);
    }
    IOLockUnlock(gAthRxLock);
    wakeAthThread();
}

static const char *const kWlanSvcs[] = {"wlan/fw", NULL};
static const QcomPdDomain kWpssDomains[] = {
    {"msm/wpss/root_pd", 13, NULL},
    {"msm/wpss/wlan_pd", 13, kWlanSvcs},
    {"msm/adsp/root_pd", 74, NULL},
};

void qrtrServlocRx(void *, QcomQrtr *q, uint32_t port, uint32_t node, uint32_t fromPort, const uint8_t *data, uint32_t len) {
    uint8_t ans[480];
    uint32_t n = qcom_servloc_answer(kWpssDomains, sizeof(kWpssDomains) / sizeof(kWpssDomains[0]), data, len, ans, sizeof(ans));
    if (n) qcom_qrtr_send_data(q, port, node, fromPort, ans, n);
}

void logQrtrChanges() {
    if (gQrtr.hello_received && !gLastQrtrHello) {
        gLastQrtrHello = true;
        logf("[wpss] QRTR HELLO! remote_node=%u\n", gQrtr.remote_node);
    }
    if (gQrtr.remote_count > gLastQrtrRemoteCount) {
        for (uint32_t i = gLastQrtrRemoteCount; i < gQrtr.remote_count; ++i) {
            logf("[wpss] QRTR NEW_SERVER[%u]: svc=0x%x inst=0x%x node=%u port=%u%s\n",
                 i, gQrtr.remote[i].service, gQrtr.remote[i].instance,
                 gQrtr.remote[i].node, gQrtr.remote[i].port,
                 gQrtr.remote[i].service == 0x45u ? " <-- QMI_WLFW" : "");
            if (gQrtr.remote[i].service == 0x45u && !gWlfwFound) {
                gWlfwNode = gQrtr.remote[i].node;
                gWlfwPort = gQrtr.remote[i].port;
                gWlfwInst = gQrtr.remote[i].instance;
                __atomic_store_n(&gWlfwFound, true, __ATOMIC_RELEASE);
                wakeAthThread();
            }
        }
        gLastQrtrRemoteCount = gQrtr.remote_count;
    }
}

void ipcrtrStateCb(void *, QcomGlinkChannel *, int up) {
    logf("[wpss] GLINK IPCRTR=%s\n", up ? "UP" : "DOWN");
    if (up) {
        gQrtr.hello_sent = 0; gQrtr.hello_received = 0; gQrtr.remote_count = 0;
        gQrtr.remote_node = QCOM_QRTR_NODE_BROADCAST;
        gLastQrtrHello = false; gLastQrtrRemoteCount = 0;
        qcom_qrtr_start(&gQrtr);
    }
}

void ipcrtrRxCb(void *, QcomGlinkChannel *, const uint8_t *data, uint32_t len) {
    // Route DATA packets addressed to ath11k's nw_qrtr ephemeral ports (>= 0x4000) directly to ath11k thread!
    if (len >= 32u && getLe32(data) == 1u) {
        uint32_t type = getLe32(data + 4);
        uint32_t dstPort = getLe32(data + 28);
        if (type == QCOM_QRTR_DATA && dstPort >= 0x4000u && __atomic_load_n(&gAthActive, __ATOMIC_ACQUIRE)) {
            enqueueAthRx(data, len);
            return;
        }
    }
    qcom_qrtr_receive(&gQrtr, data, len);
    logQrtrChanges();
}

void pumpQrtrSends() {
    if (!gIpcrtrCh || !gIpcrtrCh->up || !gTxQueue || !gTxLock) return;
    for (;;) {
        IOLockLock(gTxLock);
        if (gTxCount == 0) { IOLockUnlock(gTxLock); break; }
        QrtrPkt *m = &gTxQueue[gTxHead];
        uint32_t len = m->len;
        IOLockUnlock(gTxLock);
        int rc = qcom_glink_send(&gGlink, gIpcrtrCh, m->data, len);
        if (rc != QcomGlinkOk) break;
        IOLockLock(gTxLock);
        gTxHead = (gTxHead + 1) % kTxSlots;
        gTxCount--;
        IOLockUnlock(gTxLock);
    }
}

void serviceSmp2p() {
    if (!gSmp2p.in) {
        volatile uint8_t *in = findSmemItem(kItemSmp2pIn, nullptr);
        if (!in) return;
        gSmp2p.in = reinterpret_cast<volatile uint32_t *>(in);
    }
    uint32_t val = 0, chg = 0;
    if (qcom_smp2p_service(&gSmp2p, "slave-kernel", &val, &chg)) kickSmp2p();
    if (val != gSlaveBits || chg) {
        logf("[wpss] SMP2P slave=0x%x (fatal=%d ready=%d hand=%d)\n",
             val, (val & kFatalBit) ? 1 : 0, (val & kReadyBit) ? 1 : 0, (val & kHandoverBit) ? 1 : 0);
    }
    gSlaveBits = val;
    if (chg & val & kFatalBit) logCrashReason();
    if ((val & kHandoverBit) && !gHandedOver) {
        gHandedOver = true;
        voteCxMx(0, 0);
    }
}

void serviceGlink() {
    if (!gGlinkStarted) return;
    if (!gGlink.rx.data) {
        uint32_t sz = 0;
        volatile uint8_t *rx = findSmemItem(kItemGlinkRx, &sz);
        if (rx && sz) qcom_glink_set_rx(&gGlink, rx, sz);
    }
    qcom_glink_poll(&gGlink);
    pumpQrtrSends();
}

void serviceEvents(uint32_t bits) {
    if (bits & kEvAop) qcom_qmp_step(&gQmp);
    if (bits & (kEvSmp2p | kEvGlink)) serviceSmp2p();
    if (bits & (kEvGlink | kEvSend)) serviceGlink();
}

template <typename F>
bool waitUntil(uint32_t ms, F cond) {
    uint64_t deadline = 0;
    clock_interval_to_deadline(ms, kMillisecondScale, &deadline);
    while (!cond()) {
        uint64_t now = mach_absolute_time();
        if (now >= deadline) return cond();
        uint64_t leftNs = 0;
        absolutetime_to_nanoseconds(deadline - now, &leftNs);
        uint32_t stepMs = (uint32_t)(leftNs / 1000000ull) + 1u;
        if (stepMs > 50u) stepMs = 50u;
        serviceEvents(waitEvents(stepMs));
    }
    return true;
}

// ---- UFS FAT16 firmware reader (loads wpss.b*, regdb.bin, bd_n16t.elf from modem_a) ----
struct UfsPartCtx {
    uint32_t lun;
    uint64_t first;
    uint64_t cachedLba;
    uint8_t block[4096];
};

int ufsPartReadCb(void *context, uint64_t offset, void *to, size_t length) {
    UfsPartCtx *p = reinterpret_cast<UfsPartCtx *>(context);
    uint8_t *out = reinterpret_cast<uint8_t *>(to);
    while (length) {
        const uint64_t lba = offset / 4096;
        const size_t within = (size_t)(offset % 4096);
        if (!within && length >= 4096) {
            const uint32_t n = (length / 4096 > 128) ? 128u : (uint32_t)(length / 4096);
            if (!native_ufs_part_read(p->lun, p->first + lba, n, out)) return -1;
            out += (size_t)n * 4096; offset += (uint64_t)n * 4096; length -= (size_t)n * 4096;
            continue;
        }
        if (p->cachedLba != lba) {
            p->cachedLba = UINT64_MAX;
            if (!native_ufs_part_read(p->lun, p->first + lba, 1, p->block)) return -1;
            p->cachedLba = lba;
        }
        const size_t take = (4096 - within < length) ? (4096 - within) : length;
        memcpy(out, p->block + within, take);
        out += take; offset += take; length -= take;
    }
    return 0;
}

struct SplitFw {
    UfsPartCtx ufs;
    FatVolume vol;
    QcomMdtSplit split;
    FatFile piece[QCOM_MDT_MAX_SEGMENTS];
    QcomMdtImage mdt;
};

int splitPieceRead(void *context, unsigned pieceIdx, uint64_t off, void *to, size_t len) {
    SplitFw *fw = reinterpret_cast<SplitFw *>(context);
    return fat_read(&fw->vol, &fw->piece[pieceIdx], off, to, len) ? -1 : 0;
}
int splitMdtRead(void *context, uint64_t off, void *to, size_t len) {
    SplitFw *fw = reinterpret_cast<SplitFw *>(context);
    return qcom_mdt_split_read(&fw->split, splitPieceRead, fw, off, to, len) ? -1 : 0;
}

bool cacheFileFromFat(FatVolume *vol, const char *path, uint8_t **outBuf, size_t *outLen) {
    FatFile f = {};
    if (fat_open(vol, path, &f) != FatOk || !f.size || f.size > 512 * 1024) return false;
    uint8_t *buf = reinterpret_cast<uint8_t *>(IOMallocData(f.size));
    if (!buf) return false;
    if (fat_read(vol, &f, 0, buf, f.size) != FatOk) {
        IOFreeData(buf, f.size);
        return false;
    }
    *outBuf = buf;
    *outLen = f.size;
    return true;
}

int openWpssFirmware(SplitFw *fw) {
    if (!native_ufs_part_find || !native_ufs_part_read) return -1;
    static const char *const parts[2] = {"modem_a", "modem_b"};
    bool mounted = false;
    for (int i = 0; i < 2 && !mounted; ++i) {
        uint64_t blocks = 0;
        if (!native_ufs_part_find(parts[i], &fw->ufs.lun, &fw->ufs.first, &blocks)) continue;
        fw->ufs.cachedLba = UINT64_MAX;
        if (fat_mount(&fw->vol, blocks * 4096ull, ufsPartReadCb, &fw->ufs) == FatOk) {
            mounted = true;
            logf("[wpss] Mounted %s (lun=%u)\n", parts[i], fw->ufs.lun);
        }
    }
    if (!mounted) return -2;

    // Cache regdb.bin & bd_n16t.elf (fallback bdwlan.elf) for ath11k while modem_a is mounted
    if (cacheFileFromFat(&fw->vol, "image/qca6750/regdb.bin", &gFwRegdb, &gFwRegdbLen)) {
        logf("[wpss] Cached regdb.bin (%zu B)\n", gFwRegdbLen);
    }
    if (cacheFileFromFat(&fw->vol, "image/qca6750/bd_n16t.elf", &gFwBoard, &gFwBoardLen)) {
        logf("[wpss] Cached bd_n16t.elf as board.bin (%zu B)\n", gFwBoardLen);
    } else if (cacheFileFromFat(&fw->vol, "image/qca6750/bdwlan.elf", &gFwBoard, &gFwBoardLen)) {
        logf("[wpss] Cached bdwlan.elf as board.bin (%zu B)\n", gFwBoardLen);
    }

    FatFile b00 = {};
    if (fat_open(&fw->vol, "image/qca6750/wpss.b00", &b00) != FatOk) return -3;
    if (b00.size < 52 || b00.size > 65536) return -4;
    uint8_t *hdr = reinterpret_cast<uint8_t *>(IOMallocData(b00.size));
    if (!hdr) return -12;
    int rc = fat_read(&fw->vol, &b00, 0, hdr, b00.size) ? -5 : 0;
    if (!rc && qcom_mdt_split(&fw->split, hdr, b00.size) != QcomMdtOk) rc = -6;
    IOFreeData(hdr, b00.size);
    if (rc) return rc;

    for (unsigned i = 0; i < fw->split.count; ++i) {
        if (!fw->split.piece[i].size) continue;
        char path[64];
        wpss_snprintf(path, sizeof(path), "image/qca6750/wpss.b%02u", i);
        if (fat_open(&fw->vol, path, &fw->piece[i]) != FatOk) return -7;
        if (fw->piece[i].size < fw->split.piece[i].size) return -8;
    }
    if (qcom_mdt_parse(&fw->mdt, fw->split.size, splitMdtRead, fw) != QcomMdtOk) return -9;
    return 0;
}

// ---- Apps SMMU Stage-1 3-level Page Table (matches proven TouchProbe.cpp recipe!) ----
bool allocSingle4kPage(PtPage &out) {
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

void smmuTlbInvalidate() {
    if (!gSmmuW.va || !gWlanCbOff) return;
    wr32(gSmmuW, gWlanCbOff + 0x610u, gSmmuBank & 0xffffu); // TLBIASID
    wr32(gSmmuW, gWlanCbOff + 0x7f0u, 0xffffffffu);         // TLBSYNC
    for (int i = 0; i < 1000 && (rd32(gSmmuW, gWlanCbOff + 0x7f4u) & 1u); ++i) {
        IODelay(1);
    }
}

void checkSmmuFault() {
    if (!gSmmuW.va || !gWlanCbOff) return;
    uint32_t fsr = rd32(gSmmuW, gWlanCbOff + 0x58u);
    uint32_t err = fsr & 0x1ffu; // Ignore QSMMU-v500 normal read-only bit10 (0x400)
    if (err) {
        uint64_t far = (uint64_t)rd32(gSmmuW, gWlanCbOff + 0x60u) |
                       ((uint64_t)rd32(gSmmuW, gWlanCbOff + 0x64u) << 32);
        uint32_t fsynr0 = rd32(gSmmuW, gWlanCbOff + 0x68u);
        gSmmuLastFsr = fsr;
        wr32(gSmmuW, gWlanCbOff + 0x58u, err);
        logf("[ath11k] SMMU FAULT! fsr=0x%08x far=0x%llx fsynr0=0x%08x\n",
             fsr, (unsigned long long)far, fsynr0);
    }
}

bool configureWlanSmmuStage1() {
    logf("[ath11k] S1: mapping Apps SMMU (0x%llx, 0x%llx)\n",
         (unsigned long long)kAppsSmmuBase, (unsigned long long)kAppsSmmuSize);
    updateWifiHud();

    // 1. Allocate page-table pages:
    //    - L1[2] -> L2[0x180..0x19f] -> 32x L3 = 64 MiB Host DMA @ 0xb000_0000..0xb3ff_ffff (16 x 4 MiB slabs)
    //    - L1[2] -> L2[0x1c0]        -> L3Msi[0] = IOVA 0xb800_0000 -> PA 0x1711_0000 (WCN6750 MSI doorbell)
    //    - L1[0] -> L2Low[0xb8]      -> L3MsiLow[0x110] = IOVA 0x1711_0000 -> PA 0x1711_0000 (identity fallback)
    if (!allocSingle4kPage(gPtL1) || !allocSingle4kPage(gPtL2) ||
        !allocSingle4kPage(gPtL3Msi) || !allocSingle4kPage(gPtL2Low) || !allocSingle4kPage(gPtL3MsiLow)) {
        logf("[ath11k] FAIL: alloc L1/L2/MSI page tables\n");
        return false;
    }
    for (uint32_t i = 0; i < kNumL3Tables; ++i) {
        if (!allocSingle4kPage(gPtL3[i])) {
            logf("[ath11k] FAIL: alloc L3[%u] page table\n", i);
            return false;
        }
        gPtL2.va[0x180u + i] = (gPtL3[i].pa & kPtAddrMask) | kPtTableDesc;
    }
    // Map WCN6750 MSI doorbell into 0xb800_0000 (L1[2], L2[0x1c0], L3[0]) + identity 0x1711_0000
    gPtL3Msi.va[0]        = (0x17110000ull & kPtAddrMask) | kPtDeviceAttrs;
    gPtL2.va[0x1c0u]      = (gPtL3Msi.pa & kPtAddrMask) | kPtTableDesc;
    gPtL3MsiLow.va[0x110] = (0x17110000ull & kPtAddrMask) | kPtDeviceAttrs;
    gPtL2Low.va[0xb8u]    = (gPtL3MsiLow.pa & kPtAddrMask) | kPtTableDesc;
    // T0SZ=28 (36-bit VA): L1[0] = 0x0000_0000..0x3fff_ffff, L1[2] = 0x8000_0000..0xbfff_ffff
    gPtL1.va[0] = (gPtL2Low.pa & kPtAddrMask) | kPtTableDesc;
    gPtL1.va[2] = (gPtL2.pa & kPtAddrMask) | kPtTableDesc;
    cleanToPoc(gPtL3Msi.va, 4096u);
    cleanToPoc(gPtL3MsiLow.va, 4096u);
    cleanToPoc(gPtL2Low.va, 4096u);
    cleanToPoc(gPtL2.va, 4096u);
    cleanToPoc(gPtL1.va, 4096u);

    // 2. Allocate lazy 16 x 4 MiB DMA slab metadata (no large contiguous alloc!)
    gDmaLock = IOLockAlloc();
    gDmaSlabs = reinterpret_cast<DmaSlab *>(IOMallocData(sizeof(DmaSlab) * kNumSlabs));
    if (!gDmaLock || !gDmaSlabs) {
        logf("[ath11k] FAIL: alloc DMA slab metadata\n");
        return false;
    }
    bzero(gDmaSlabs, sizeof(DmaSlab) * kNumSlabs);

    // 3. Map Apps SMMU persistently
    if (!mapWindow(gSmmuW, kAppsSmmuBase, kAppsSmmuSize)) {
        logf("[ath11k] FAIL: map Apps SMMU\n");
        return false;
    }
    uint32_t idr0 = rd32(gSmmuW, 0x20u);
    uint32_t idr1 = rd32(gSmmuW, 0x24u);
    uint32_t idr2 = rd32(gSmmuW, 0x28u);
    unsigned smrCnt = idr0 & 0xffu;
    if (smrCnt > 128u) smrCnt = 128u;
    unsigned banks = idr1 & 0xffu;
    unsigned pages = 1u << (((idr1 >> 28) & 7u) + 1u);
    uint32_t oas = (idr2 >> 4) & 0x7u;

    // 4. Pick highest unused context bank with SCTLR.M==0 (expect bank 68, below Touch 70/69)
    uint64_t usedLo = 0, usedHi = 0;
    for (unsigned i = 0; i < smrCnt; ++i) {
        uint32_t smr = rd32(gSmmuW, 0x800u + 4u * i);
        if (!(smr & 0x80000000u)) continue;
        unsigned b = rd32(gSmmuW, 0xc00u + 4u * i) & 0xffu;
        if (b < 64u) usedLo |= (1ull << b);
        else if (b < 128u) usedHi |= (1ull << (b - 64u));
    }
    int chosenBank = -1;
    for (int b = (int)banks - 1; b >= 4; --b) {
        bool used = (b < 64) ? ((usedLo >> b) & 1ull) : ((usedHi >> (b - 64)) & 1ull);
        if (used) continue;
        uint32_t cb = (pages + (unsigned)b) * 4096u;
        if (cb + 0x1000u > kAppsSmmuSize) continue;
        uint32_t sctlr = rd32(gSmmuW, cb);
        if (!(sctlr & 1u)) { chosenBank = b; break; }
    }
    if (chosenBank < 0) {
        logf("[ath11k] FAIL: no free SMMU bank\n");
        return false;
    }

    // 5. Find HIGHEST free SMR slots (descending from smrCnt-1 like SmmuTakeover/TouchProbe -> expect 107, 106!)
    const uint16_t sids[2] = { 0x1400u, 0x1401u };
    unsigned slots[2] = { 0xffffffffu, 0xffffffffu };
    for (int k = 0; k < 2; ++k) {
        // First check if already mapped
        for (unsigned i = 0; i < smrCnt; ++i) {
            uint32_t smr = rd32(gSmmuW, 0x800u + 4u * i);
            if ((smr & 0x80000000u) && ((smr & 0x7fffu) == sids[k])) {
                slots[k] = i;
                break;
            }
        }
        if (slots[k] == 0xffffffffu) {
            for (int i = (int)smrCnt - 1; i >= 0; --i) {
                if (k == 1 && (unsigned)i == slots[0]) continue;
                uint32_t smr = rd32(gSmmuW, 0x800u + 4u * (unsigned)i);
                if (!(smr & 0x80000000u)) {
                    slots[k] = (unsigned)i;
                    break;
                }
            }
        }
        if (slots[k] == 0xffffffffu) {
            logf("[ath11k] FAIL: no high free SMR slot for SID 0x%x\n", sids[k]);
            return false;
        }
    }

    gSmmuBank = (uint32_t)chosenBank;
    gSmmuSlot0 = slots[0];
    gSmmuSlot1 = slots[1];
    gWlanCbOff = (pages + (unsigned)chosenBank) * 4096u;
    logf("[ath11k] S1b: prog Stage-1 bank=%u slots=%u,%u cb=0x%x l1Pa=0x%llx\n",
         gSmmuBank, slots[0], slots[1], gWlanCbOff, (unsigned long long)gPtL1.pa);
    updateWifiHud();

    // 6. Program Stage-1 context bank identically to proven TouchProbe.cpp (L451..L475)
    uint32_t cb = gWlanCbOff;
    uint32_t bank = gSmmuBank;
    wr32(gSmmuW, cb + 0x00u, 0u);
    wr32(gSmmuW, 0x1800u + 4u * bank, 1u);          // CBA2R: VA64=1
    wr32(gSmmuW, 0x1000u + 4u * bank, 0x0001f300u); // CBAR: S1_TRANS_S2_BYPASS | MEMATTR=0xf | BPSHCFG=3
    wr32(gSmmuW, cb + 0x10u, oas | (1u << 4) | (7u << 15)); // TCR2: PASIZE=oas, AS=1, SEP=7
    wr32(gSmmuW, cb + 0x30u, (2u << 30) | 28u | (1u << 8) | (1u << 10) | (3u << 12) | (1u << 23));
    uint64_t ttbr0 = ((uint64_t)(bank & 0xffffu) << 48) | (gPtL1.pa & kPtAddrMask);
    wr32(gSmmuW, cb + 0x20u, (uint32_t)ttbr0);
    wr32(gSmmuW, cb + 0x24u, (uint32_t)(ttbr0 >> 32));
    wr32(gSmmuW, cb + 0x28u, 0u);
    wr32(gSmmuW, cb + 0x2cu, 0u);
    wr32(gSmmuW, cb + 0x38u, 0x000000ffu);          // MAIR0: Attr0=Normal WBWA
    wr32(gSmmuW, cb + 0x3cu, 0u);
    wr32(gSmmuW, cb + 0x58u, 0xffffffffu);          // clear FSR
    smmuTlbInvalidate();
    wr32(gSmmuW, cb + 0x00u, 0x1107u);              // SCTLR: ASIDPNE | HUPCF | AFE | TRE | M

    for (int k = 0; k < 2; ++k) {
        wr32(gSmmuW, 0x0c00u + 4u * slots[k], bank);
        wr32(gSmmuW, 0x0800u + 4u * slots[k], 0x80000000u | sids[k]);
    }

    uint32_t rSmr0 = rd32(gSmmuW, 0x0800u + 4u * slots[0]);
    uint32_t rS2c0 = rd32(gSmmuW, 0x0c00u + 4u * slots[0]);
    uint32_t rSmr1 = rd32(gSmmuW, 0x0800u + 4u * slots[1]);
    uint32_t rCtl  = rd32(gSmmuW, cb + 0x00u);
    bool ok = (rSmr0 == (0x80000000u | sids[0])) && (rS2c0 == bank) &&
              (rSmr1 == (0x80000000u | sids[1])) && ((rCtl & 1u) == 1u);
    gSmmuReady = ok;
    logf("[ath11k] S1 Stage-1 %s: b=%u s=%u,%u SMR0=%08x SMR1=%08x CTL=%04x\n",
         ok ? "OK" : "VERIFY_FAIL", bank, slots[0], slots[1], rSmr0, rSmr1, rCtl);
    updateWifiHud();
    return ok;
}

// ---- lx_platform & nw_board callbacks for libPeridotAth11k.a ----
uint64_t platNowNs() {
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns;
}
uint64_t platNowMs() { return platNowNs() / 1000000ull; }
void platSleepMs(unsigned int ms) { IOSleep(ms ? ms : 1u); }
void platBusyDelayUs(unsigned int us) { IODelay(us); }
void platHalt() { logf("[ath11k] HALT requested!\n"); updateWifiHud(); }

void platLog(int level, const char *line) {
    if (level <= 6 || hasSubstr(line, "qmi") || hasSubstr(line, "QMI") ||
        hasSubstr(line, "ath11k") || hasSubstr(line, "wmi") || hasSubstr(line, "scan") ||
        hasSubstr(line, "boot") || hasSubstr(line, "BOOT")) {
        logf("[ath11k:%d] %s\n", level, line);
        updateWifiHud();
    }
}

void *platAlloc(size_t n) {
    if (!n) n = 1;
    size_t total = n + 16u;
    uint8_t *raw = reinterpret_cast<uint8_t *>(IOMallocData(total));
    if (!raw) return nullptr;
    *reinterpret_cast<size_t *>(raw) = total;
    bzero(raw + 16u, n);
    return raw + 16u;
}
void platFree(void *p) {
    if (!p) return;
    uint8_t *raw = reinterpret_cast<uint8_t *>(p) - 16u;
    size_t total = *reinterpret_cast<size_t *>(raw);
    IOFreeData(raw, total);
}

// Lazy 4 MiB non-contiguous slab initializer (maps 1024 scattered 4 KiB pages into contiguous 32-bit IOVA)
bool ensureSlabReadyLocked(uint32_t sIdx) {
    if (sIdx >= kNumSlabs) return false;
    if (gDmaSlabs[sIdx].ready) return true;
    IOLockUnlock(gDmaLock);

    IOBufferMemoryDescriptor *desc = IOBufferMemoryDescriptor::withOptions(
        (IOOptionBits)kIODirectionInOut, kSlabBytes, 4096u);
    if (!desc) {
        IOLockLock(gDmaLock);
        return false;
    }
    if (desc->prepare() != kIOReturnSuccess) {
        desc->release();
        IOLockLock(gDmaLock);
        return false;
    }
    uint8_t *va = reinterpret_cast<uint8_t *>(desc->getBytesNoCopy());
    if (!va) {
        desc->complete();
        desc->release();
        IOLockLock(gDmaLock);
        return false;
    }
    bzero(va, kSlabBytes);
    cleanToPoc(va, kSlabBytes);

    IOLockLock(gDmaLock);
    if (gDmaSlabs[sIdx].ready) {
        IOLockUnlock(gDmaLock);
        desc->complete();
        desc->release();
        IOLockLock(gDmaLock);
        return true;
    }
    // Map all 1024 pages into this slab's two 2 MiB L3 tables
    uint32_t l3Base = sIdx * kL3PerSlab;
    uint32_t pgIdx = 0;
    bool mapOk = true;
    while (pgIdx < kPagesPerSlab) {
        IOByteCount segLen = 0;
        uint64_t pa = desc->getPhysicalSegment((IOByteCount)pgIdx * kDmaBlockSz, &segLen, kIOMemoryMapperNone);
        if (!pa || segLen < kDmaBlockSz || (pa & ~kPtAddrMask)) {
            mapOk = false;
            break;
        }
        uint32_t segPages = (uint32_t)(segLen / kDmaBlockSz);
        if (segPages > kPagesPerSlab - pgIdx) segPages = kPagesPerSlab - pgIdx;
        for (uint32_t k = 0; k < segPages; ++k) {
            uint32_t p = pgIdx + k;
            gPtL3[l3Base + (p / 512u)].va[p % 512u] = ((pa + (uint64_t)k * kDmaBlockSz) & kPtAddrMask) | kPtPageAttrs;
        }
        pgIdx += segPages;
    }
    if (!mapOk) {
        for (uint32_t k = 0; k < kL3PerSlab; ++k) bzero(gPtL3[l3Base + k].va, 4096u);
        IOLockUnlock(gDmaLock);
        desc->complete();
        desc->release();
        IOLockLock(gDmaLock);
        return false;
    }
    for (uint32_t k = 0; k < kL3PerSlab; ++k) cleanToPoc(gPtL3[l3Base + k].va, 4096u);
    smmuTlbInvalidate();

    DmaSlab &sl = gDmaSlabs[sIdx];
    sl.desc = desc;
    sl.va = va;
    sl.iova = kIovaBase + (uint64_t)sIdx * kSlabBytes;
    sl.hint = 0;
    sl.ready = true;
    return true;
}

// Fast O(1)-amortized 64 MiB (16 x 4 MiB slab) DMA allocator: zero per-packet TLB flush, up to 16,384 live blocks!
void *platDmaAlloc(size_t n, uint64_t *bus) {
    if (!n) n = kDmaBlockSz;
    uint32_t pages = (uint32_t)((n + kDmaBlockSz - 1u) / kDmaBlockSz);
    if (!gDmaLock || !gDmaSlabs || pages > kPagesPerSlab) {
        logf("[ath11k] DMA req too large (%zu B, %u pages > 4 MiB)\n", n, pages);
        return nullptr;
    }

    uint8_t *outVa = nullptr;
    uint64_t outIova = 0;
    IOLockLock(gDmaLock);
    for (uint32_t s = 0; s < kNumSlabs && !outVa; ++s) {
        if (!ensureSlabReadyLocked(s)) break;
        DmaSlab &sl = gDmaSlabs[s];
        uint32_t start = 0, run = 0;
        bool found = false;
        if (pages == 1u) {
            for (uint32_t off = 0; off < kPagesPerSlab; ++off) {
                uint32_t idx = (sl.hint + off) % kPagesPerSlab;
                if (!sl.used[idx]) {
                    start = idx;
                    sl.hint = (idx + 1u) % kPagesPerSlab;
                    found = true;
                    break;
                }
            }
        } else {
            for (uint32_t i = 0; i < kPagesPerSlab; ++i) {
                if (!sl.used[i]) {
                    if (!run) start = i;
                    if (++run == pages) { found = true; break; }
                } else {
                    run = 0;
                }
            }
        }
        if (found) {
            for (uint32_t k = 0; k < pages; ++k) sl.used[start + k] = 1;
            sl.runLen[start] = (uint16_t)pages;
            gDmaPagesUsed += pages;
            outVa = sl.va + (size_t)start * kDmaBlockSz;
            outIova = sl.iova + (uint64_t)start * kDmaBlockSz;
        }
    }
    IOLockUnlock(gDmaLock);

    if (!outVa) {
        logf("[ath11k] DMA 64MiB OOM req=%zu (%u pages, used=%u)\n", n, pages, gDmaPagesUsed);
        return nullptr;
    }
    bzero(outVa, (size_t)pages * kDmaBlockSz);
    cleanToPoc(outVa, (size_t)pages * kDmaBlockSz);
    if (bus) *bus = outIova;
    return outVa;
}

void platDmaFree(size_t n, void *p, uint64_t) {
    if (!p || !gDmaLock || !gDmaSlabs) return;
    uintptr_t addr = reinterpret_cast<uintptr_t>(p);
    IOLockLock(gDmaLock);
    for (uint32_t s = 0; s < kNumSlabs; ++s) {
        DmaSlab &sl = gDmaSlabs[s];
        if (!sl.ready) continue;
        uintptr_t base = reinterpret_cast<uintptr_t>(sl.va);
        if (addr >= base && addr < base + kSlabBytes) {
            uint32_t start = (uint32_t)((addr - base) / kDmaBlockSz);
            uint32_t pages = sl.runLen[start];
            if (!pages && n) pages = (uint32_t)((n + kDmaBlockSz - 1u) / kDmaBlockSz);
            if (!pages) pages = 1u;
            sl.runLen[start] = 0;
            for (uint32_t k = 0; k < pages && start + k < kPagesPerSlab; ++k) sl.used[start + k] = 0;
            if (start < sl.hint) sl.hint = start;
            if (gDmaPagesUsed >= pages) gDmaPagesUsed -= pages;
            break;
        }
    }
    IOLockUnlock(gDmaLock);
}

uint64_t platDmaMap(void *p, size_t n, int dir) {
    if (!p || !gDmaSlabs) return 0;
    uintptr_t addr = reinterpret_cast<uintptr_t>(p);
    uint64_t foundIova = 0;
    for (uint32_t s = 0; s < kNumSlabs; ++s) {
        const DmaSlab &sl = gDmaSlabs[s];
        if (!sl.ready) continue;
        uintptr_t base = reinterpret_cast<uintptr_t>(sl.va);
        if (addr >= base && addr < base + kSlabBytes && n <= (base + kSlabBytes) - addr) {
            foundIova = sl.iova + (uint64_t)(addr - base);
            break;
        }
    }
    if (!foundIova) return 0; // lx_rt automatically bounces non-DMA memory into a platDmaAlloc buffer
    if (dir == 1) cleanOnlyToPoc(p, n);
    else cleanToPoc(p, n);
    return foundIova;
}

void platDmaSync(uint64_t bus, size_t n, int dir) {
    if (!gDmaSlabs || bus < kIovaBase || bus >= kIovaBase + (uint64_t)kNumSlabs * kSlabBytes) return;
    uint32_t s = (uint32_t)((bus - kIovaBase) / kSlabBytes);
    const DmaSlab &sl = gDmaSlabs[s];
    if (!sl.ready) return;
    size_t off = (size_t)((bus - kIovaBase) % kSlabBytes);
    if (off >= kSlabBytes || n > kSlabBytes - off) return;
    void *va = sl.va + off;
    if (dir == 1) cleanOnlyToPoc(va, n);
    else cleanToPoc(va, n);
}

int platFwGet(const char *name, const uint8_t **data, size_t *size) {
    if (!name || !data || !size) return -22;
    const char *base = name;
    for (const char *p = name; *p; ++p) {
        if (*p == '/') base = p + 1;
    }
    logf("[ath11k] fw_get(\"%s\" -> \"%s\")\n", name, base);
    if (!strcmp(base, "regdb.bin") && gFwRegdb && gFwRegdbLen) {
        *data = gFwRegdb; *size = gFwRegdbLen; return 0;
    }
    if (!strcmp(base, "board.bin") && gFwBoard && gFwBoardLen) {
        *data = gFwBoard; *size = gFwBoardLen; return 0;
    }
    return -2; // -ENOENT (forces ath11k board-2.bin -> board.bin fallback)
}

// ---- Step-4 native kern_control socket ("org.unixnu.wifi.control") for unixnu-wpa_supplicant ----
struct ControlClient { uint64_t session; uint32_t unit; };
kern_ctl_ref gControlRef = nullptr;
IOLock *gControlLock = nullptr;
ControlClient *gControlClient = nullptr;
bool gNetStarted = false;

errno_t controlError(int status) {
    switch (status) {
        case NW_CONTROL_OK:          return 0;
        case NW_CONTROL_INVALID:     return EINVAL;
        case NW_CONTROL_BUSY:        return EWOULDBLOCK;
        case NW_CONTROL_NOT_READY:   return ENXIO;
        case NW_CONTROL_AUTH_FAILED: return EACCES;
        case NW_CONTROL_TIMED_OUT:   return ETIMEDOUT;
        case NW_CONTROL_UNSUPPORTED: return EOPNOTSUPP;
        case NW_CONTROL_NO_MEMORY:   return ENOBUFS;
        case NW_CONTROL_NOT_FOUND:   return ENOENT;
        case NW_CONTROL_STALE:       return ESTALE;
        default:                     return EIO;
    }
}

errno_t controlConnect(kern_ctl_ref, sockaddr_ctl *address, void **information) {
    auto *owner = static_cast<ControlClient *>(IOMalloc(sizeof(ControlClient)));
    if (!owner) return ENOMEM;
    const int status = nw_wifi_control_attach(&owner->session);
    if (status) {
        IOFree(owner, sizeof(*owner));
        logf("[ath11k] ctrl connect rejected status=%d\n", status);
        return controlError(status);
    }
    owner->unit = address->sc_unit;
    IOLockLock(gControlLock);
    gControlClient = owner;
    IOLockUnlock(gControlLock);
    *information = owner;
    logf("[ath11k] ctrl client connected unit=%u session=%llu\n",
         owner->unit, (unsigned long long)owner->session);
    updateWifiHud();
    return 0;
}

errno_t controlDisconnect(kern_ctl_ref, uint32_t, void *information) {
    if (!information) return 0;
    auto *owner = static_cast<ControlClient *>(information);
    const uint64_t sess = owner->session;
    nw_wifi_control_detach(sess);
    IOLockLock(gControlLock);
    if (gControlClient == owner) gControlClient = nullptr;
    IOLockUnlock(gControlLock);
    IOFree(owner, sizeof(*owner));
    logf("[ath11k] ctrl client disconnected session=%llu\n", (unsigned long long)sess);
    updateWifiHud();
    return 0;
}

int controlReadMbuf(void *source, void *destination, size_t length) {
    return mbuf_copydata(static_cast<mbuf_t>(source), 0, length, destination);
}

errno_t controlReceive(kern_ctl_ref, uint32_t, void *information, mbuf_t packet, int) {
    auto *owner = static_cast<ControlClient *>(information);
    const int status = nw_wifi_control_receive(owner->session, mbuf_pkthdr_len(packet), controlReadMbuf, packet);
    mbuf_freem(packet);
    return controlError(status);
}

void controlReceived(kern_ctl_ref, uint32_t, void *information, int) {
    nw_wifi_control_writable(static_cast<ControlClient *>(information)->session);
}

errno_t controlGetOption(kern_ctl_ref, uint32_t, void *information, int option, void *bytes, size_t *length) {
    if (option != NW_CONTROL_GET_SESSION) return ENOPROTOOPT;
    if (!length) return EINVAL;
    if (!bytes || *length < sizeof(uint64_t)) {
        *length = sizeof(uint64_t);
        return EMSGSIZE;
    }
    const uint64_t session = static_cast<ControlClient *>(information)->session;
    memcpy(bytes, &session, sizeof(session));
    *length = sizeof(session);
    return 0;
}

int controlSend(void *, uint64_t session, const void *bytes, size_t length) {
    IOLockLock(gControlLock);
    const bool active = gControlClient && gControlClient->session == session;
    const uint32_t unit = active ? gControlClient->unit : 0;
    IOLockUnlock(gControlLock);
    if (!active) return NW_CONTROL_SEND_CLOSED;
    const errno_t result = ctl_enqueuedata(gControlRef, unit, const_cast<void *>(bytes), length, CTL_DATA_EOR);
    if (!result) return NW_CONTROL_SEND_OK;
    if (result == ENOBUFS || result == EWOULDBLOCK) return NW_CONTROL_SEND_AGAIN;
    return NW_CONTROL_SEND_CLOSED;
}

void ctrlWake(void *) { wakeAthThread(); }

int controlStart() {
    if (gControlRef) return 0;
    if (!gControlLock) gControlLock = IOLockAlloc();
    if (!gControlLock) return ENOMEM;
    kern_ctl_reg registration = {};
    wpss_snprintf(registration.ctl_name, sizeof(registration.ctl_name), "%s", NW_CONTROL_NAME);
    registration.ctl_flags = CTL_FLAG_PRIVILEGED | CTL_FLAG_REG_EXTENDED;
    registration.ctl_sendsize = 256 * 1024;
    registration.ctl_recvsize = 512 * 1024;
    registration.ctl_connect = controlConnect;
    registration.ctl_disconnect = controlDisconnect;
    registration.ctl_send = controlReceive;
    registration.ctl_getopt = controlGetOption;
    registration.ctl_rcvd = controlReceived;
    const errno_t result = ctl_register(&registration, &gControlRef);
    if (result) return result;
    static const struct nw_control_transport kTransport = {
        .context = nullptr,
        .send = controlSend,
        .wake = ctrlWake,
    };
    const int status = nw_wifi_control_transport_set(&kTransport);
    if (status) {
        ctl_deregister(gControlRef);
        gControlRef = nullptr;
        return controlError(status);
    }
    return 0;
}

void drainAthInputs();
void platPoll() {
    drainAthInputs();
}

void *boardMapPhys(uint64_t pa, size_t n) {
    if (!n) n = 0x1000;
    if (gMmioMapCount >= 8) return nullptr;
    Window &w = gMmioMaps[gMmioMapCount];
    if (!mapWindow(w, pa, n, kIOMapInhibitCache)) {
        logf("[ath11k] map_phys(0x%llx, 0x%zx) FAILED\n", (unsigned long long)pa, n);
        return nullptr;
    }
    gMmioMapCount++;
    logf("[ath11k] map_phys(0x%llx, 0x%zx) -> %p\n", (unsigned long long)pa, n, w.va);
    return const_cast<uint8_t *>(w.va);
}

int glinkQrtrXmit(void *, const void *pkt, size_t len) {
    // Filter out redundant HELLO sent by nw_qrtr_set_endpoint so we don't reset WPSS QRTR session
    if (len >= 32u) {
        const uint8_t *b = reinterpret_cast<const uint8_t *>(pkt);
        uint32_t type = getLe32(b + 4);
        if (type == QCOM_QRTR_HELLO) return 0;
    }
    __atomic_fetch_add(&gAthTxCnt, 1, __ATOMIC_RELAXED);
    return enqueueGlinkTx(pkt, (uint32_t)len);
}

QrtrPkt gDrainTmp[2];
uint32_t gDrainDepth = 0;

void drainAthInputs() {
    if (gDrainDepth < 2u) {
        uint32_t slot = gDrainDepth++;
        while (gAthRxLock) {
            IOLockLock(gAthRxLock);
            if (gAthRxCount == 0) { IOLockUnlock(gAthRxLock); break; }
            QrtrPkt &local = gDrainTmp[slot];
            local.len = gAthRxQueue[gAthRxHead].len;
            memcpy(local.data, gAthRxQueue[gAthRxHead].data, local.len);
            gAthRxHead = (gAthRxHead + 1) % kRxSlots;
            gAthRxCount--;
            IOLockUnlock(gAthRxLock);
            nw_wifi_qrtr_rx(local.data, local.len);
        }
        gDrainDepth--;
    }
    uint32_t vecs = __atomic_exchange_n(&gWlanIrqPending, 0, __ATOMIC_ACQ_REL);
    if (vecs) {
        nw_wifi_irq_pending(vecs);
    }
}

void onScanDone() {
    __atomic_fetch_add(&gScanCount, 1, __ATOMIC_RELAXED);
    int cnt = nw_wifi_bss_count();
    gBssFound = (cnt > 0) ? (uint32_t)cnt : 0u;
    logf("[ath11k] *** SCAN DONE #%u! Found %d Wi-Fi networks ***\n", gScanCount, cnt);

    if (gLogLock) IOLockLock(gLogLock);
    gHudApCount = 0;
    for (unsigned i = 0; i < kHudLogRows; ++i) gHudAp[i][0] = 0;
    if (gLogLock) IOLockUnlock(gLogLock);

    for (int i = 0; i < cnt && i < 30; ++i) {
        struct nw_bss_info bss = {};
        if (nw_wifi_bss_get(i, &bss) == 0) {
            char ssid[33];
            size_t sl = bss.ssid_len < 32 ? bss.ssid_len : 32;
            memcpy(ssid, bss.ssid, sl);
            ssid[sl] = 0;
            for (size_t c = 0; c < sl; ++c) {
                if ((unsigned char)ssid[c] < 0x20 || (unsigned char)ssid[c] > 0x7e) ssid[c] = '?';
            }
            logf("[ath11k]   AP[%02d] %02x:%02x:%02x:%02x:%02x:%02x %4u MHz %4d dBm SSID=\"%s\"\n",
                 i, bss.bssid[0], bss.bssid[1], bss.bssid[2], bss.bssid[3], bss.bssid[4], bss.bssid[5],
                 bss.freq_mhz, (int)bss.signal_dbm, ssid);
            if (i < (int)kHudLogRows) {
                if (gLogLock) IOLockLock(gLogLock);
                wpss_snprintf(gHudAp[i], sizeof(gHudAp[i]),
                    "AP[%d] %4uMHz %3ddBm %02x:%02x:%02x %.28s",
                    i, bss.freq_mhz, (int)bss.signal_dbm,
                    bss.bssid[3], bss.bssid[4], bss.bssid[5],
                    ssid[0] ? ssid : "<hidden>");
                gHudApCount = (uint32_t)(i + 1);
                if (gLogLock) IOLockUnlock(gLogLock);
            }
        }
    }
    updateWifiHud();
}

void injectSyntheticNewServer(uint32_t svc, uint32_t inst, uint32_t node, uint32_t port) {
    uint8_t pkt[52];
    bzero(pkt, sizeof(pkt));
    putLe32(pkt + 0,  1u);                  // version = 1
    putLe32(pkt + 4,  QCOM_QRTR_NEW_SERVER);
    putLe32(pkt + 8,  node);                // src_node
    putLe32(pkt + 12, QCOM_QRTR_PORT_CTRL); // src_port
    putLe32(pkt + 16, 0u);                  // confirm_rx
    putLe32(pkt + 20, 20u);                 // size
    putLe32(pkt + 24, 1u);                  // dst_node (local)
    putLe32(pkt + 28, QCOM_QRTR_PORT_CTRL); // dst_port
    putLe32(pkt + 32, QCOM_QRTR_NEW_SERVER);
    putLe32(pkt + 36, svc);
    putLe32(pkt + 40, inst);
    putLe32(pkt + 44, node);
    putLe32(pkt + 48, port);
    nw_wifi_qrtr_rx(pkt, sizeof(pkt));
    logf("[ath11k] Injected NEW_SERVER(svc=0x%x inst=0x%x %u:%u) into nw_qrtr\n", svc, inst, node, port);
}

void publishMac(const uint8_t mac[6]) {
    auto setProp = [&](const char *path, const char *prop) -> bool {
        IORegistryEntry *e = IORegistryEntry::fromPath(path, gIODTPlane);
        if (!e) return false;
        OSData *d = OSData::withBytes(mac, 6);
        bool ok = false;
        if (d) {
            ok = e->setProperty(prop, d);
            d->release();
        }
        e->release();
        return ok;
    };
    bool okChosen = setProp("/chosen", "mac-address-wifi0");
    bool okWlan   = setProp("/arm-io/wlan", "local-mac-address");
    logf("[wpss] publishMac(%02x:%02x:%02x:%02x:%02x:%02x): chosen=%d wlan=%d\n",
         mac[0], mac[1], mac[2], mac[3], mac[4], mac[5], okChosen ? 1 : 0, okWlan ? 1 : 0);
}


static bool strContainsI(const char *hay, const char *needle) {
    if (!hay || !needle || !needle[0]) return false;
    size_t nlen = strlen(needle);
    for (const char *p = hay; *p; ++p) {
        size_t i = 0;
        while (i < nlen && p[i]) {
            char a = p[i]; if (a >= 'A' && a <= 'Z') a = (char)(a + 32);
            char b = needle[i]; if (b >= 'A' && b <= 'Z') b = (char)(b + 32);
            if (a != b) break;
            ++i;
        }
        if (i == nlen) return true;
    }
    return false;
}

struct DiagProcCtx { unsigned count; unsigned matched; };
static int diagProcCb(proc_t p, void *arg) {
    auto *ctx = static_cast<DiagProcCtx *>(arg);
    ctx->count++;
    const char *nm = proc_best_name(p);
    if (!nm) return 0;
    static const char *const kWatch[] = {
        "wifi", "wlan", "configd", "wireless", "radio", "pref", "spring",
        "supp", "eapol", "airport", "symptom", "comm", "keybag", "lockdown",
        "gestalt", "trustd", "security", "network", "settings", "location", "blue"
    };
    for (size_t i = 0; i < sizeof(kWatch) / sizeof(kWatch[0]); ++i) {
        if (strContainsI(nm, kWatch[i])) {
            ctx->matched++;
            logf("[wpss-diag] proc pid=%d name=%s\n", proc_pid(p), nm);
            break;
        }
    }
    return 0;
}

static void diagDumpFile(const char *path, vfs_context_t ctx) {
    vnode_t vp = NULLVP;
    int err = vnode_lookup(path, 0, &vp, ctx);
    if (err || !vp) {
        logf("[wpss-diag] file %s -> lookup err=%d\n", path, err);
        return;
    }
    struct vnode_attr va;
    VATTR_INIT(&va);
    VATTR_WANTED(&va, va_data_size);
    int gerr = vnode_getattr(vp, &va, ctx);
    uint64_t sz = gerr ? 0 : va.va_data_size;
    char buf[385];
    memset(buf, 0, sizeof(buf));
    int resid = 0;
    int toRead = (int)(sz < 384 ? sz : 384);
    int rerr = (toRead > 0) ? vn_rdwr(UIO_READ, vp, buf, toRead, 0, UIO_SYSSPACE, IO_NODELOCKED, vfs_context_ucred(ctx), &resid, vfs_context_proc(ctx)) : 0;
    vnode_put(vp);
    int got = toRead - resid;
    if (got < 0) got = 0;
    if (got > 384) got = 384;
    bool isBplist = (got >= 8 && memcmp(buf, "bplist00", 8) == 0);
    char clean[385];
    int ci = 0;
    for (int i = 0; i < got && ci < 320; ++i) {
        unsigned char c = (unsigned char)buf[i];
        if (c >= 32 && c < 127) clean[ci++] = (char)c;
        else if (c == '\n' || c == '\r' || c == '\t') clean[ci++] = ' ';
        else if (isBplist) clean[ci++] = '.';
    }
    clean[ci] = 0;
    logf("[wpss-diag] file %s sz=%llu rerr=%d %s: %s\n", path, (unsigned long long)sz, rerr, isBplist ? "bplist" : "txt", clean);
}

static void diagScanDir(const char *dirPath, vfs_context_t ctx) {
    vnode_t dir = NULLVP;
    int err = vnode_lookup(dirPath, 0, &dir, ctx);
    if (err || !dir) {
        logf("[wpss-diag] dir %s -> lookup err=%d\n", dirPath, err);
        return;
    }
    if (vnode_vtype(dir) != VDIR) { vnode_put(dir); return; }
    char *buf = static_cast<char *>(IOMallocData(4096));
    if (!buf) { vnode_put(dir); return; }
    off_t off = 0;
    unsigned total = 0, hits = 0;
    char firstWifiCrash[256] = {};
    for (int eof = 0; !eof && total < 512;) {
        uio_t uio = uio_create(1, off, UIO_SYSSPACE, UIO_READ);
        if (!uio) break;
        uio_addiov(uio, CAST_USER_ADDR_T(buf), 4096);
        int cnt = 0;
        int rerr = VNOP_READDIR(dir, uio, 0, &eof, &cnt, ctx);
        size_t got = 4096 - (size_t)uio_resid(uio);
        off = uio_offset(uio);
        uio_free(uio);
        if (rerr || !got) break;
        for (size_t at = 0; at + offsetof(struct dirent, d_name) <= got;) {
            const struct dirent *d = reinterpret_cast<const struct dirent *>(buf + at);
            if (!d->d_reclen) { eof = 1; break; }
            at += d->d_reclen;
            if (!d->d_ino || d->d_namlen == 0) continue;
            if ((d->d_namlen == 1 && d->d_name[0] == '.') || (d->d_namlen == 2 && d->d_name[0] == '.' && d->d_name[1] == '.')) continue;
            total++;
            char nm[128];
            size_t nl = d->d_namlen < 127 ? d->d_namlen : 127;
            memcpy(nm, d->d_name, nl); nm[nl] = 0;
            if (strContainsI(nm, "wifi") || strContainsI(nm, "wlan") || strContainsI(nm, "configd") ||
                strContainsI(nm, "wireless") || strContainsI(nm, "supp") || strContainsI(nm, "pref") ||
                strContainsI(nm, "airport") || strContainsI(nm, "spring")) {
                hits++;
                if (hits <= 20) logf("[wpss-diag] dir %s/%s\n", dirPath, nm);
                if (!firstWifiCrash[0] && (strContainsI(nm, "wifid") || strContainsI(nm, "supp") || strContainsI(nm, "wireless"))) {
                    wpss_snprintf(firstWifiCrash, sizeof(firstWifiCrash), "%s/%s", dirPath, nm);
                }
            }
        }
    }
    logf("[wpss-diag] dir %s total=%u matched=%u\n", dirPath, total, hits);
    IOFreeData(buf, 4096);
    vnode_put(dir);
    if (firstWifiCrash[0]) diagDumpFile(firstWifiCrash, ctx);
}


static bool gWifiLogSeeded = false;
static char gCurWifiLogPath[256] = {};
static uint64_t gCurWifiLogOff = 0;

extern "C" int vnode_setsize(vnode_t vp, off_t size, int ioflag, vfs_context_t ctx);

static int diagWriteFileText(const char *path, const char *body, vfs_context_t ctx) {
    vnode_t vp = NULLVP;
    int err = vnode_open(path, O_CREAT | FWRITE | O_TRUNC, 0644, 0, &vp, ctx);
    if (err || !vp) return err ? err : EIO;
    (void)vnode_setsize(vp, (off_t)0, 0, ctx);
    int len = (int)strlen(body);
    int resid = 0;
    int werr = vn_rdwr(UIO_WRITE, vp, const_cast<char *>(body), len, 0, UIO_SYSSPACE, 0,
                       vfs_context_ucred(ctx), &resid, vfs_context_proc(ctx));
    vnode_close(vp, FWRITE, ctx);
    return werr;
}

static void seedWifiLoggingPrefs() {
    if (gWifiLogSeeded) return;
    vfs_context_t ctx = vfs_context_current();
    vnode_t scDir = NULLVP;
    if (vnode_lookup("/Library/Preferences/SystemConfiguration", 0, &scDir, ctx) != 0 || !scDir) {
        return;
    }
    vnode_put(scDir);
    static const char kWifiPlist[] =
        "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
        "<!DOCTYPE plist PUBLIC \"-//Apple//DTD PLIST 1.0//EN\" \"http://www.apple.com/DTDs/PropertyList-1.0.dtd\">\n"
        "<plist version=\"1.0\"><dict>"
        "<key>LoggingFileEnabled</key><false/>"
        "<key>LoggingFileClassC</key><false/>"
        "<key>WiFiSettingsLogging</key><false/>"
        "<key>WiFiATJPickerLogging</key><false/>"
        "<key>DiagnosticsEnabled</key><false/>"
        "</dict></plist>\n";
    /* PERIDOT_F230_CLEAN_JOIN: AppleKeyStoreState on peridot is an ephemeral stub without
     * persistent Keychain/keybag across fastboot boots. Keeping a stale com.apple.wifi.plist
     * yielded 0 native wifid auto-joins, triggered continuous scan-type-3 polling storms, and
     * broke manual joins with stale Keychain-orphaned entries. Always reset com.apple.wifi.plist
     * to a clean 918 B baseline (with vnode_setsize(0) truncation in diagWriteFileText) and let
     * WifiNet's OwnerData /private/var/ngpu/wifi-autoconnect.dat handle persistent auto-reconnect. */
    uint64_t existingWifiSize = 0;
    {
        vnode_t existVp = NULLVP;
        if (vnode_lookup("/Library/Preferences/SystemConfiguration/com.apple.wifi.plist", 0, &existVp, ctx) == 0 && existVp) {
            struct vnode_attr va;
            VATTR_INIT(&va);
            VATTR_WANTED(&va, va_data_size);
            if (vnode_getattr(existVp, &va, ctx) == 0 && VATTR_IS_SUPPORTED(&va, va_data_size)) {
                existingWifiSize = va.va_data_size;
            }
            vnode_put(existVp);
        }
    }
    int rc1 = diagWriteFileText("/Library/Preferences/SystemConfiguration/com.apple.wifi.plist", kWifiPlist, ctx);
    static const char kDbgPlist[] =
        "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
        "<!DOCTYPE plist PUBLIC \"-//Apple//DTD PLIST 1.0//EN\" \"http://www.apple.com/DTDs/PropertyList-1.0.dtd\">\n"
        "<plist version=\"1.0\"><dict>"
        "<key>WiFiManagerLoggingEnabled</key><string>false</string>"
        "</dict></plist>\n";
    int rc2 = diagWriteFileText("/private/var/Managed Preferences/mobile/com.apple.MobileWiFi.debug.plist", kDbgPlist, ctx);
    /* PERIDOT_F204_KBD_DICTATION_FIX:
     * f203 10-frame backtrace proved UIKeyboardDockController::updateDockItemsVisibility
     * (observing UIKeyboardDictationAvailabilityDidChangeNotification) looped 4k+/s while
     * enabledInputModeIdentifiers saw AppleKeyboardsExpanded==NO and re-ran defaultEnabledInputModes.
     * Seed Managed Preferences (overlaid without clobbering user .GlobalPreferences AppleLanguages/Locale)
     * plus com.apple.assistant.support to disable Dictation & mark AppleKeyboardsExpanded=1.
     */
    static const char kAssistPlist[] =
        "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
        "<!DOCTYPE plist PUBLIC \"-//Apple//DTD PLIST 1.0//EN\" \"http://www.apple.com/DTDs/PropertyList-1.0.dtd\">\n"
        "<plist version=\"1.0\"><dict>"
        "<key>Assistant Enabled</key><false/>"
        "<key>Dictation Enabled</key><false/>"
        "<key>Suppress Dictation Opt In</key><true/>"
        "<key>Streaming Dictation Enabled</key><false/>"
        "<key>Offline Dictation Status</key><dict><key>en_US</key><dict><key>Installed</key><false/></dict></dict>"
        "</dict></plist>\n";
    int rc3 = diagWriteFileText("/private/var/Managed Preferences/mobile/com.apple.assistant.support.plist", kAssistPlist, ctx);
    int rc4 = diagWriteFileText("/private/var/mobile/Library/Preferences/com.apple.assistant.support.plist", kAssistPlist, ctx);
    static const char kKbdGlobalPlist[] =
        "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
        "<!DOCTYPE plist PUBLIC \"-//Apple//DTD PLIST 1.0//EN\" \"http://www.apple.com/DTDs/PropertyList-1.0.dtd\">\n"
        "<plist version=\"1.0\"><dict>"
        "<key>AppleKeyboardsExpanded</key><integer>1</integer>"
        "<key>AppleKeyboards</key><array>"
        "<string>en_US@hw=Automatic;sw=QWERTY</string>"
        "<string>zh_Hans-Pinyin@sw=Pinyin-Simplified;hw=Automatic</string>"
        "<string>emoji@sw=Emoji</string>"
        "</array>"
        "<key>ApplePasscodeKeyboards</key><array>"
        "<string>en_US@hw=Automatic;sw=QWERTY</string>"
        "</array>"
        "</dict></plist>\n";
    int rc5 = diagWriteFileText("/private/var/Managed Preferences/mobile/.GlobalPreferences.plist", kKbdGlobalPlist, ctx);
    /* PERIDOT_F358_ROT_MANAGED_PREF / PERIDOT_F359_ROT_PORTRAIT_STR:
     * NativeAdrenoMetalV2 disables CAEnableFramebufferCompression and rejects QuartzCore's
     * [2712x1220] setRotation:3 Metal RT fallback when backboardd calls
     * [CAWindowServerDisplay setOrientation:landscape], freezing all frames until returning to
     * portrait. BKSLocalDefaults.forceMirroredOrientation expects NSString* ("portrait",
     * kCAWindowServerOrientation_Portrait), NOT CFBoolean <true/> (which fails class check and
     * returns nil). Writing <string>portrait</string> keeps BKDisplayOrientationController/touch/
     * SpringBoard/UIKit rotation intact while keeping [1220x2712] rotation=0 renders at 60Hz. */
    static const char kBackboardRotPlist[] =
        "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
        "<!DOCTYPE plist PUBLIC \"-//Apple//DTD PLIST 1.0//EN\" \"http://www.apple.com/DTDs/PropertyList-1.0.dtd\">\n"
        "<plist version=\"1.0\"><dict>"
        "<key>BKForceMirroredOrientation</key><string>portrait</string>"
        "</dict></plist>\n";
    int rc6 = diagWriteFileText("/private/var/Managed Preferences/mobile/com.apple.backboardd.plist", kBackboardRotPlist, ctx);
    int rc7 = diagWriteFileText("/private/var/Managed Preferences/root/com.apple.backboardd.plist", kBackboardRotPlist, ctx);
    logf("[wpss-diag] seedWifiLoggingPrefs: sc_wifi=%d(prev=%llu->clean) managed_dbg=%d assist_m=%d assist_u=%d kbd_m=%d bb_m=%d bb_r=%d\n",
         rc1, (unsigned long long)existingWifiSize, rc2, rc3, rc4, rc5, rc6, rc7);
    if (rc1 == 0) gWifiLogSeeded = true;
}

static void diagDumpLogRange(const char *path, uint64_t *inOutOff, uint64_t maxBytes, vfs_context_t ctx) {
    vnode_t vp = NULLVP;
    int err = vnode_lookup(path, 0, &vp, ctx);
    if (err || !vp) {
        logf("[wpss-diag] log %s -> err=%d\n", path, err);
        return;
    }
    struct vnode_attr va;
    VATTR_INIT(&va);
    VATTR_WANTED(&va, va_data_size);
    int gerr = vnode_getattr(vp, &va, ctx);
    uint64_t sz = gerr ? 0 : va.va_data_size;
    uint64_t startOff = inOutOff ? *inOutOff : 0;
    if (startOff > sz) startOff = 0;
    uint64_t avail = sz - startOff;
    if (avail > maxBytes) {
        startOff = sz - maxBytes;
        avail = maxBytes;
    }
    logf("[wpss-diag] log %s sz=%llu read_off=%llu len=%llu\n", path,
         (unsigned long long)sz, (unsigned long long)startOff, (unsigned long long)avail);
    if (avail == 0) { vnode_put(vp); return; }
    char *buf = static_cast<char *>(IOMallocData((size_t)avail + 1));
    if (!buf) { vnode_put(vp); return; }
    int resid = 0;
    int rerr = vn_rdwr(UIO_READ, vp, buf, (int)avail, (off_t)startOff, UIO_SYSSPACE, IO_NODELOCKED,
                       vfs_context_ucred(ctx), &resid, vfs_context_proc(ctx));
    vnode_put(vp);
    int got = (int)avail - resid;
    if (got < 0) got = 0;
    if (inOutOff) *inOutOff = startOff + (uint64_t)got;
    if (rerr == 0 && got > 0) {
        buf[got] = 0;
        int pos = 0;
        while (pos < got) {
            int end = pos;
            while (end < got && buf[end] != '\n' && buf[end] != '\r') end++;
            int len = end - pos;
            if (len > 0) {
                char line[224];
                int cp = len < 220 ? len : 220;
                for (int k = 0; k < cp; ++k) {
                    unsigned char c = (unsigned char)buf[pos + k];
                    line[k] = (c >= 32 && c < 127) ? (char)c : ' ';
                }
                line[cp] = 0;
                logf("[wifid] %s\n", line);
            }
            pos = end + 1;
        }
    }
    IOFreeData(buf, (size_t)avail + 1);
}

static uint64_t diagGetFileSize(const char *path, vfs_context_t ctx) {
    vnode_t vp = NULLVP;
    if (vnode_lookup(path, 0, &vp, ctx) != 0 || !vp) return 0;
    struct vnode_attr va;
    VATTR_INIT(&va);
    VATTR_WANTED(&va, va_data_size);
    int gerr = vnode_getattr(vp, &va, ctx);
    vnode_put(vp);
    return gerr ? 0 : va.va_data_size;
}

static void diagDumpCrashWifiDir(unsigned tag, vfs_context_t ctx) {
    static const char kDir[] = "/private/var/mobile/Library/Logs/CrashReporter/WiFi";
    vnode_t dir = NULLVP;
    int err = vnode_lookup(kDir, 0, &dir, ctx);
    if (err || !dir) {
        logf("[wpss-diag] ls %s -> err=%d\n", kDir, err);
        return;
    }
    if (vnode_vtype(dir) != VDIR) { vnode_put(dir); return; }
    char *buf = static_cast<char *>(IOMallocData(4096));
    if (!buf) { vnode_put(dir); return; }
    char names[16][128];
    uint64_t sizes[16];
    unsigned cntFiles = 0;
    off_t off = 0;
    for (int eof = 0; !eof && cntFiles < 16;) {
        uio_t uio = uio_create(1, off, UIO_SYSSPACE, UIO_READ);
        if (!uio) break;
        uio_addiov(uio, CAST_USER_ADDR_T(buf), 4096);
        int cnt = 0;
        int rerr = VNOP_READDIR(dir, uio, 0, &eof, &cnt, ctx);
        size_t got = 4096 - (size_t)uio_resid(uio);
        off = uio_offset(uio);
        uio_free(uio);
        if (rerr || !got) break;
        for (size_t at = 0; at + offsetof(struct dirent, d_name) <= got && cntFiles < 16;) {
            const struct dirent *d = reinterpret_cast<const struct dirent *>(buf + at);
            if (!d->d_reclen) { eof = 1; break; }
            at += d->d_reclen;
            if (!d->d_ino || d->d_namlen == 0) continue;
            if ((d->d_namlen == 1 && d->d_name[0] == '.') || (d->d_namlen == 2 && d->d_name[0] == '.' && d->d_name[1] == '.')) continue;
            size_t nl = d->d_namlen < 127 ? d->d_namlen : 127;
            memcpy(names[cntFiles], d->d_name, nl);
            names[cntFiles][nl] = 0;
            char full[256];
            wpss_snprintf(full, sizeof(full), "%s/%s", kDir, names[cntFiles]);
            sizes[cntFiles] = diagGetFileSize(full, ctx);
            if (tag == 1u) logf("[wpss-diag] wifi-log[%u]: %s sz=%llu\n", cntFiles, names[cntFiles], (unsigned long long)sizes[cntFiles]);
            cntFiles++;
        }
    }
    IOFreeData(buf, 4096);
    vnode_put(dir);

    if (cntFiles == 0) return;

    // Pick newest lexicographically (current boot) AND largest different file (previous f192 boot)
    int newestIdx = 0;
    int largestOther = -1;
    for (unsigned i = 1; i < cntFiles; ++i) {
        if (strcmp(names[i], names[newestIdx]) > 0) newestIdx = (int)i;
    }
    for (unsigned i = 0; i < cntFiles; ++i) {
        if ((int)i == newestIdx) continue;
        if (largestOther < 0 || sizes[i] > sizes[largestOther]) largestOther = (int)i;
    }

    char newestPath[256];
    wpss_snprintf(newestPath, sizeof(newestPath), "%s/%s", kDir, names[newestIdx]);
    if (strcmp(gCurWifiLogPath, newestPath) != 0) {
        wpss_snprintf(gCurWifiLogPath, sizeof(gCurWifiLogPath), "%s", newestPath);
        gCurWifiLogOff = 0;
    }

    (void)largestOther;
    logf("[wpss-diag] --- CUR BOOT LOG (%s) ---\n", names[newestIdx]);
    diagDumpLogRange(gCurWifiLogPath, &gCurWifiLogOff, 24576u, ctx);
}

static void diagDumpWifiState(unsigned tag) {
    logf("[wpss-diag] === SNAPSHOT #%u (bss=%d seeded=%u) ===\n", tag, nw_wifi_bss_count(), gWifiLogSeeded ? 1u : 0u);
    if (tag > 1u) {
        vfs_context_t ctx = vfs_context_current();
        diagDumpCrashWifiDir(tag, ctx);
        logf("[wpss-diag] === END SNAPSHOT #%u ===\n", tag);
        return;
    }
    DiagProcCtx pctx = {0, 0};
    proc_iterate(1, diagProcCb, &pctx, nullptr, nullptr);
    logf("[wpss-diag] procs total=%u matched=%u\n", pctx.count, pctx.matched);
    unsigned ifCnt = 0, stkCnt = 0;
    if (OSDictionary *m = IOService::serviceMatching("IO80211Interface")) {
        if (OSIterator *it = IOService::getMatchingServices(m)) {
            while (OSObject *o = it->getNextObject()) {
                ifCnt++;
                auto *svc = OSDynamicCast(IOService, o);
                if (svc) {
                    auto *iname = OSDynamicCast(OSString, svc->getProperty("IOInterfaceName"));
                    auto *role = OSDynamicCast(OSString, svc->getProperty("IO80211InterfaceRole"));
                    auto *bsd = OSDynamicCast(OSString, svc->getProperty("BSD Name"));
                    auto *unit = OSDynamicCast(OSNumber, svc->getProperty("IOInterfaceUnit"));
                    IORegistryEntry *par = svc->getParentEntry(gIOServicePlane);
                    logf("[wpss-diag] IO80211Interface #%u cls=%s parent=%s name=%s bsd=%s role=%s unit=%u\n",
                         ifCnt, svc->getMetaClass()->getClassName(), par ? par->getMetaClass()->getClassName() : "null",
                         iname ? iname->getCStringNoCopy() : "null", bsd ? bsd->getCStringNoCopy() : "null",
                         role ? role->getCStringNoCopy() : "null", unit ? unit->unsigned32BitValue() : 999u);
                }
            }
            it->release();
        }
        m->release();
    }
    if (OSDictionary *m = IOService::serviceMatching("IONetworkStack")) {
        if (OSIterator *it = IOService::getMatchingServices(m)) {
            while (it->getNextObject()) stkCnt++;
            it->release();
        }
        m->release();
    }
    IORegistryEntry *chosen = IORegistryEntry::fromPath("/chosen", gIODTPlane);
    IORegistryEntry *wlan = IORegistryEntry::fromPath("/arm-io/wlan", gIODTPlane);
    OSData *cmac = chosen ? OSDynamicCast(OSData, chosen->getProperty("mac-address-wifi0")) : nullptr;
    OSData *wmac = wlan ? OSDynamicCast(OSData, wlan->getProperty("local-mac-address")) : nullptr;
    OSData *ucid = chosen ? OSDynamicCast(OSData, chosen->getProperty("unique-chip-id")) : nullptr;
    OSData *cid = chosen ? OSDynamicCast(OSData, chosen->getProperty("chip-id")) : nullptr;
    IOPlatformExpert *pe = IOService::getPlatform();
    IORegistryEntry *peProv = pe ? pe->getProvider() : nullptr;
    OSString *uuidStr = peProv ? OSDynamicCast(OSString, peProv->getProperty("IOPlatformUUID")) : nullptr;
    IOService *sroot = IOService::getServiceRoot();
    uint32_t busy = sroot ? sroot->getBusyState() : 999u;
    logf("[wpss-diag] ioreg: IO80211If=%u IONetStack=%u chosen_mac=%u wlan_mac=%u ucid=%u cid=%u busy=%u uuid=%s\n",
         ifCnt, stkCnt, cmac ? cmac->getLength() : 0u, wmac ? wmac->getLength() : 0u,
         ucid ? ucid->getLength() : 0u, cid ? cid->getLength() : 0u, busy,
         uuidStr ? uuidStr->getCStringNoCopy() : "null");
    if (chosen) chosen->release();
    if (wlan) wlan->release();
    vfs_context_t ctx = vfs_context_current();
    logf("[wpss-diag] sc: prefs=%llu netif=%llu wifi=%llu\n",
         (unsigned long long)diagGetFileSize("/Library/Preferences/SystemConfiguration/preferences.plist", ctx),
         (unsigned long long)diagGetFileSize("/Library/Preferences/SystemConfiguration/NetworkInterfaces.plist", ctx),
         (unsigned long long)diagGetFileSize("/Library/Preferences/SystemConfiguration/com.apple.wifi.plist", ctx));
    logf("[wpss-diag] === END SNAPSHOT #%u ===\n", tag);
}

void ath11kWorker(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "peridot-ath11k");
    logf("[ath11k] Worker started, waiting for WPSS QMI_WLFW...\n");
    if (!gWifiLogSeeded) seedWifiLoggingPrefs();

    // Wait up to 15 seconds for WPSS to announce QMI_WLFW (0x45)
    for (int i = 0; i < 150 && !__atomic_load_n(&gWlfwFound, __ATOMIC_ACQUIRE); ++i) {
        IOSleep(100);
    }
    if (!__atomic_load_n(&gWlfwFound, __ATOMIC_ACQUIRE)) {
        logf("[ath11k] ABORT: QMI_WLFW not announced within 15s\n");
        updateWifiHud();
        return;
    }

    // Brief 3s delay so launchd mounts & early HUD settle before WCN6750 radio starts
    for (uint32_t sec = 3u; sec > 0u; --sec) {
        __atomic_store_n(&gHudBootDelaySec, sec, __ATOMIC_RELAXED);
        updateWifiHud();
        IOSleep(1000);
    }
    __atomic_store_n(&gHudBootDelaySec, 0u, __ATOMIC_RELAXED);
    logf("[ath11k] mount check: xpc=%d/%d bin=%d/%d\n",
         &native_wifi_xpc_stage ? native_wifi_xpc_stage : -1,
         &native_wifi_xpc_status ? native_wifi_xpc_status : -1,
         &native_wifi_bin_stage ? native_wifi_bin_stage : -1,
         &native_wifi_bin_status ? native_wifi_bin_status : -1);

    gAthStage = 1;
    if (!configureWlanSmmuStage1()) {
        updateWifiHud();
        return;
    }
    gAthStage = 2;

    // Attach all 32 WCN6750 GIC SPIs (800..831, edge-triggered; ARMCPU_SPI_SLOTS=64)
    unsigned attached = 0;
    for (uint32_t v = 0; v < kWlanIrqCount; ++v) {
        if (armcpu_spi_attach &&
            armcpu_spi_attach(kWlanIrqBase + v, true, wlanMsiIrq, (void *)(uintptr_t)v, nullptr, nullptr) == kIOReturnSuccess) {
            attached++;
        }
    }
    gSpiAttached = attached;
    logf("[ath11k] S2: Attached %u/%u GIC SPIs (%u..%u edge)\n",
         attached, kWlanIrqCount, kWlanIrqBase, kWlanIrqBase + kWlanIrqCount - 1u);
    updateWifiHud();

    static const struct lx_platform kPlat = {
        .now_ms = platNowMs,
        .sleep_ms = platSleepMs,
        .poll = platPoll,
        .log = platLog,
        .halt = platHalt,
        .alloc = platAlloc,
        .free = platFree,
        .dma_alloc = platDmaAlloc,
        .dma_free = platDmaFree,
        .dma_map = platDmaMap,
        .dma_sync = platDmaSync,
        .fw_get = platFwGet,
        .now_ns = platNowNs,
        .boottime_ns = platNowNs,
        .busy_delay_us = platBusyDelayUs,
        .preempt_disable = nullptr,
        .preempt_enable = nullptr,
    };
    static const struct nw_board kBoard = {
        .bar = nullptr,
        .bar_len = 0,
        .device_id = 0x6750,
        .msi_cap = 0,
        .irq_base = (int)kWlanIrqBase,
        .cfg_read = nullptr,
        .cfg_write = nullptr,
        .msi_target = nullptr,
        .map_phys = boardMapPhys,
        .diagnostics = 0,
    };
    int ctlRc = controlStart();
    gAthStage = 3;
    logf("[ath11k] S3: ctl_register(%s) rc=%d, calling nw_wifi_start...\n", NW_CONTROL_NAME, ctlRc);
    updateWifiHud();

    int rc = nw_wifi_start(&kPlat, &kBoard);
    if (rc) {
        logf("[ath11k] nw_wifi_start FAILED rc=%d\n", rc);
        updateWifiHud();
        return;
    }
    nw_wifi_irq_mode(1); // Hardware SPIs deliver MSI vectors directly
    __atomic_store_n(&gAthActive, true, __ATOMIC_RELEASE);
    nw_wifi_qrtr_set_endpoint(glinkQrtrXmit, nullptr);
    injectSyntheticNewServer(0x45u, gWlfwInst, gWlfwNode, gWlfwPort);
    gAthStage = 4;
    updateWifiHud();

    uint32_t lastState = 0xffffffffu;
    uint32_t wifiPsEnable = 1u;
    (void)PE_parse_boot_argn("peridot-wifi-ps", &wifiPsEnable, sizeof(wifiPsEnable));
    peridot_wifi_ps_stats[0] = wifiPsEnable ? 1u : 0u;
    uint32_t curWifiPs = 0u;
    uint64_t nextPsRetryMs = 0ull;
    uint64_t nextHeartbeat = platNowMs() + 5000ull;
    uint64_t nextHudRefresh = platNowMs() + 500ull;
    uint64_t sliceStarted = platNowNs();

    for (;;) {
        drainAthInputs();
        int busy = nw_wifi_step();

        struct nw_wifi_status st = {};
        nw_wifi_status_get(&st);
        if (st.state != lastState) {
            logf("[ath11k] STA state %u -> %u (channels=%u)\n", lastState, st.state, st.channels);
            lastState = st.state;
            updateWifiHud();
        }
        if (st.state >= NW_STA_IDLE && !gNetStarted) {
            gNetStarted = true;
            gAthStage = 5;
            logf("[ath11k] *** WCN6750 RADIO READY! MAC=%02x:%02x:%02x:%02x:%02x:%02x ch=%u -> starting en0 (WifiNet) ***\n",
                 st.mac[0], st.mac[1], st.mac[2], st.mac[3], st.mac[4], st.mac[5], st.channels);
            publishMac(st.mac);
            sheng_wifi_net_start(st.mac);
            updateWifiHud();
        }
        uint64_t now = platNowMs();
        const bool dispOff = (&peridot_display_off != nullptr) &&
            (__atomic_load_n(&peridot_display_off, __ATOMIC_ACQUIRE) != 0u);
        if (wifiPsEnable && gNetStarted && st.state == NW_STA_UP) {
            const uint32_t wantPs = dispOff ? 1u : 0u;
            if (wantPs != curWifiPs && now >= nextPsRetryMs) {
                int psRc = nw_wifi_set_powersave(wantPs ? 1 : 0, wantPs ? 100 : -1);
                peridot_wifi_ps_stats[4] = static_cast<uint32_t>(psRc);
                if (psRc == 0) {
                    curWifiPs = wantPs;
                    peridot_wifi_ps_stats[1] = curWifiPs;
                    __atomic_fetch_add(&peridot_wifi_ps_stats[wantPs ? 2u : 3u], 1u, __ATOMIC_RELAXED);
                } else {
                    nextPsRetryMs = now + 2000ull;
                }
            }
        } else if (curWifiPs != 0u && st.state < NW_STA_UP) {
            curWifiPs = 0u;
            peridot_wifi_ps_stats[1] = 0u;
        }
        if (!dispOff && now >= nextHudRefresh) {
            nextHudRefresh = now + 1000ull;
            checkSmmuFault();
            updateWifiHud();
        }
        if (now >= nextHeartbeat && now < 240000ull) {
            nextHeartbeat = now + 5000ull;
            struct nw_control_stats cs = {};
            nw_wifi_control_stats_get(&cs);
            char link[96] = {};
            nw_wifi_link_state(link, sizeof(link));
            logf("[ath11k] hb: stg=%u sta=%u bss=%u irqs=%u dma=%uKB fsr=%x ctl(sess=%llu conn=%llu disc=%llu acc=%llu op=%u st=%u) link=%s\n",
                 gAthStage, st.state, (unsigned)nw_wifi_bss_count(), gWlanIrqTotal, gDmaPagesUsed * 4u, gSmmuLastFsr,
                 (unsigned long long)cs.active_session, (unsigned long long)cs.connections,
                 (unsigned long long)cs.disconnections, (unsigned long long)cs.accepted,
                 cs.last_operation, cs.last_status, link[0] ? link : "-");
            if (gNetStarted) {
                static unsigned postNetHb = 0;
                postNetHb++;
                if (postNetHb == 4) diagDumpWifiState(1u);
            }
        }

        if (!busy) {
            const unsigned maxWait = dispOff ? 250u : 50u;
            unsigned waitMs = nw_wifi_wait_ms(maxWait);
            if (waitMs > maxWait) waitMs = maxWait;
            if (waitMs > 0u) {
                uint32_t woken = __atomic_exchange_n(&gAthWakeFlag, 0, __ATOMIC_ACQ_REL);
                if (!woken) {
                    assert_wait_timeout((event_t)&gAthWakeFlag, THREAD_UNINT, waitMs, kMillisecondScale);
                    if (__atomic_exchange_n(&gAthWakeFlag, 0, __ATOMIC_ACQ_REL)) {
                        clear_wait(current_thread(), THREAD_AWAKENED);
                    } else {
                        thread_block(THREAD_CONTINUE_NULL);
                    }
                }
            }
            sliceStarted = platNowNs();
        } else if (platNowNs() - sliceStarted >= 2000000ull) {
            thread_yield_to_preemption();
            sliceStarted = platNowNs();
        }
    }
}

bool bringupWpss() {
    if (!peridot_qcom_bus_ensure()) {
        logf("[wpss] FAIL: shared bus init\n");
        return false;
    }
    if (qcom_smem_partition(&gSmem, QCOM_SMEM_HOST_APPS, kWpssPid, &gWpssPart) != QcomSmemOk) return false;

    SplitFw *fw = reinterpret_cast<SplitFw *>(IOMallocData(sizeof(SplitFw)));
    if (!fw) return false;
    bzero(fw, sizeof(SplitFw));
    if (openWpssFirmware(fw)) { IOFreeData(fw, sizeof(SplitFw)); return false; }

    int rc = allocSmemItem(kItemSmp2pOut, QCOM_SMP2P_ITEM_BYTES);
    volatile uint8_t *outPtr = rc ? nullptr : findSmemItem(kItemSmp2pOut, nullptr);
    if (rc || !outPtr) { IOFreeData(fw, sizeof(SplitFw)); return false; }
    qcom_smp2p_init_out(&gSmp2p, reinterpret_cast<volatile uint32_t *>(outPtr), 0, kWpssPid);
    (void)qcom_smp2p_add_entry(&gSmp2p, "master-kernel");
    qcom_smp2p_add_entry(&gSmp2p, "wlan");
    qcom_smp2p_add_entry(&gSmp2p, "wlan_soc_wake");
    qcom_smp2p_add_entry(&gSmp2p, "wlan_ep_power_save");

    wr32(gIpccW, QCOM_IPCC_RECV_ENABLE, qcom_ipcc_id(kIpccClientWpss, QCOM_IPCC_SIGNAL_SMP2P));
    wr32(gIpccW, QCOM_IPCC_RECV_ENABLE, qcom_ipcc_id(kIpccClientWpss, QCOM_IPCC_SIGNAL_GLINK_QMP));
    kickSmp2p();

    if (peridot_qcom_qmp_send("{class: image, res: load_state, name: wpss, val: on}") != 0) {
        IOFreeData(fw, sizeof(SplitFw));
        return false;
    }

    {
        Window dbW = {};
        uint8_t *db = reinterpret_cast<uint8_t *>(IOMallocData(kCmdDbSize));
        bool ok = db && mapWindow(dbW, kCmdDbBase, kCmdDbSize);
        if (ok) {
            for (uint32_t i = 0; i < kCmdDbSize; i += 4) { uint32_t v = rd32(dbW, i); memcpy(db + i, &v, 4); }
            unmapWindow(dbW);
        }
        uint32_t cxIdx = 0, mxIdx = 0;
        if (!ok || qcom_cmd_db_find(db, kCmdDbSize, "cx.lvl", &gCx) || qcom_cmd_db_find(db, kCmdDbSize, "mx.lvl", &gMx) ||
            qcom_rpmh_level_index(&gCx, 0xffffffffu, &cxIdx) || qcom_rpmh_level_index(&gMx, 0xffffffffu, &mxIdx)) {
            if (db) IOFreeData(db, kCmdDbSize); IOFreeData(fw, sizeof(SplitFw)); return false;
        }
        voteCxMx(cxIdx, mxIdx);
        enableWcn6750VrmRails(db, kCmdDbSize);
        IOFreeData(db, kCmdDbSize);
        enablePmk8550SleepClk();
    }

    const uint64_t metaBytes = qcom_mdt_metadata_size(&fw->mdt);
    IOBufferMemoryDescriptor *meta = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
        kernel_task, (IOOptionBits)kIODirectionInOut | (IOOptionBits)kIOMemoryPhysicallyContiguous,
        metaBytes, 0xfffffffffffff000ull);
    if (!meta || meta->prepare() != kIOReturnSuccess) {
        if (meta) meta->release(); voteCxMx(0, 0); IOFreeData(fw, sizeof(SplitFw)); return false;
    }
    uint8_t *metaVa = reinterpret_cast<uint8_t *>(meta->getBytesNoCopy());
    int mrc = qcom_mdt_metadata(&fw->mdt, splitMdtRead, fw, metaVa, metaBytes);
    cleanToPoc(metaVa, metaBytes);
    uint64_t metaPa = meta->getPhysicalSegment(0, nullptr, kIOMemoryMapperNone);
    if (mrc != QcomMdtOk ||
        !scmOk(scmCall(QCOM_SCM_PAS_INIT_IMAGE, qcom_scm_args(2, QCOM_SCM_VAL, QCOM_SCM_RW, 0), kPasWpss, metaPa, 0)) ||
        (fw->mdt.relocatable && !scmOk(scmCall(QCOM_SCM_PAS_MEM_SETUP, qcom_scm_args(3, 0, 0, 0), kPasWpss, kWpssBase, qcom_mdt_span(&fw->mdt))))) {
        meta->release(); voteCxMx(0, 0); IOFreeData(fw, sizeof(SplitFw)); return false;
    }

    Window regW = {};
    if (!mapWindow(regW, kWpssBase, kWpssSize, kIOMapWriteCombineCache)) {
        meta->release(); voteCxMx(0, 0); IOFreeData(fw, sizeof(SplitFw)); return false;
    }
    constexpr size_t kChunk = 256 * 1024;
    uint8_t *bounce = reinterpret_cast<uint8_t *>(IOMallocData(kChunk));
    int loadRc = bounce ? 0 : -12;
    for (unsigned i = 0; !loadRc && i < fw->mdt.count; ++i) {
        const QcomMdtSegment &s = fw->mdt.segment[i];
        if (!s.load) continue;
        uint64_t at = 0;
        if (qcom_mdt_place(&fw->mdt, i, kWpssBase, kWpssSize, &at) != QcomMdtOk) { loadRc = -7; break; }
        uint8_t *to = const_cast<uint8_t *>(regW.va) + at;
        for (uint64_t done = 0; !loadRc && done < s.file_size;) {
            size_t n = (s.file_size - done < kChunk) ? (size_t)(s.file_size - done) : kChunk;
            if (splitMdtRead(fw, s.file_offset + done, bounce, n)) { loadRc = -5; break; }
            memcpy(to + done, bounce, n);
            done += n;
        }
        if (!loadRc && s.memory_size > s.file_size) bzero(to + s.file_size, (size_t)(s.memory_size - s.file_size));
    }
    __asm__ volatile("dsb sy" ::: "memory");
    if (bounce) IOFreeData(bounce, kChunk);
    unmapWindow(regW);
    if (loadRc || !scmOk(scmCall(QCOM_SCM_PAS_AUTH_AND_RESET, qcom_scm_args(1, 0, 0, 0), kPasWpss, 0, 0))) {
        meta->release(); voteCxMx(0, 0); IOFreeData(fw, sizeof(SplitFw)); return false;
    }

    const uint64_t t0 = mach_absolute_time();
    bool ready = waitUntil(5000, [] { return (gSlaveBits & (kReadyBit | kFatalBit)) != 0; });
    uint64_t ns = 0; absolutetime_to_nanoseconds(mach_absolute_time() - t0, &ns);
    meta->release();
    IOFreeData(fw, sizeof(SplitFw));
    if (!ready || (gSlaveBits & kFatalBit)) {
        logCrashReason();
        scmCall(QCOM_SCM_PAS_SHUTDOWN, qcom_scm_args(1, 0, 0, 0), kPasWpss, 0, 0);
        if (!gHandedOver) voteCxMx(0, 0);
        return false;
    }
    logf("[wpss] WPSS READY in %llu ms!\n", (unsigned long long)(ns / 1000000ull));
    return true;
}

bool startGlinkAndQrtr() {
    int rc = allocSmemItem(kItemGlinkDesc, 32);
    if (!rc) rc = allocSmemItem(kItemGlinkTx, kGlinkFifoSz);
    uint32_t txSz = 0;
    volatile uint8_t *desc = findSmemItem(kItemGlinkDesc, nullptr);
    volatile uint8_t *txf  = findSmemItem(kItemGlinkTx, &txSz);
    if (rc || !desc || !txf) return false;

    // 4 x 8 KiB intents for large QMI/BDF replies
    gIpcrtrStorage = reinterpret_cast<uint8_t *>(IOMallocData(8192u * 4u));
    gTxQueue = reinterpret_cast<QrtrPkt *>(IOMallocData(sizeof(QrtrPkt) * kTxSlots));
    gAthRxQueue = reinterpret_cast<QrtrPkt *>(IOMallocData(sizeof(QrtrPkt) * kRxSlots));
    gTxLock = IOLockAlloc();
    gAthRxLock = IOLockAlloc();
    if (!gIpcrtrStorage || !gTxQueue || !gAthRxQueue || !gTxLock || !gAthRxLock) return false;

    qcom_qrtr_init(&gQrtr, 1u, qrtrQueueSendCb, nullptr);
    qcom_qrtr_add_service(&gQrtr, QCOM_SERVLOC_SERVICE, QCOM_SERVLOC_INSTANCE, 1u, qrtrServlocRx, nullptr);

    volatile uint32_t *d = reinterpret_cast<volatile uint32_t *>(desc);
    const QcomGlinkFifo tx = { &d[1], &d[0], txf, txSz };
    const QcomGlinkFifo rx = { &d[3], &d[2], nullptr, 0 };
    qcom_glink_init(&gGlink, tx, rx, kickGlink, nullptr);
    gGlinkStarted = true;

    static const QcomGlinkClient kIpcrtrClient = { ipcrtrStateCb, ipcrtrRxCb };
    gIpcrtrCh = qcom_glink_channel(&gGlink, "IPCRTR", 8192u, 4u, gIpcrtrStorage, &kIpcrtrClient, nullptr, 0);
    serviceGlink();
    return true;
}

void wpssWorker(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "peridot-wpss");
    uint32_t mode = 0;
    PE_parse_boot_argn("peridot-wpss", &mode, sizeof(mode));
    static const uint8_t kEarlyMac[6] = { 0x02, 0x86, 0x35, 0x67, 0x50, 0x01 };
    publishMac(kEarlyMac);
    for (int i = 0; i < 50; ++i) {
        if (!gWifiLogSeeded) seedWifiLoggingPrefs();
        IOSleep(100);
    }
    logf("[wpss] ========== PERIDOT SM8635 P6-STEP4f f194 (mode=%u) START ==========\n", mode);
    const bool wpssUp = bringupWpss();
    __atomic_store_n(&gWpssBringupDone, 1u, __ATOMIC_RELEASE);
    thread_wakeup((event_t)&gWpssBringupDone);
    if (!wpssUp || !startGlinkAndQrtr()) {
        logf("[wpss] WPSS/GLINK startup failed\n");
        updateWifiHud();
        return;
    }
    if (mode >= 3) {
        thread_t at = nullptr;
        if (kernel_thread_start(ath11kWorker, nullptr, &at) == KERN_SUCCESS && at) {
            thread_deallocate(at);
        }
    }
    for (;;) {
        bool hasTx = false;
        if (gTxLock) { IOLockLock(gTxLock); hasTx = (gTxCount > 0); IOLockUnlock(gTxLock); }
        uint32_t bits = waitEvents(hasTx ? 20u : 200u);
        serviceEvents(bits | (hasTx ? kEvSend : 0u));
    }
}

}  // namespace

extern "C" void native_wifi_logf(int, const char *fmt, ...) {
    char msg[220];
    va_list ap;
    va_start(ap, fmt);
    wpss_vsnprintf(msg, sizeof(msg), fmt, ap);
    va_end(ap);
    logf("%s\n", msg);
}

extern "C" void sheng_wifi_wake(void) {
    wakeAthThread();
}

extern "C" int sheng_wifi_file(const char *, const uint8_t **data, size_t *size) {
    if (data) *data = nullptr;
    if (size) *size = 0;
    return -ENOENT;
}

extern "C" int boot_kthread_report(const char *, char *out, unsigned size) {
    if (out && size) out[0] = 0;
    return -1;
}

extern "C" unsigned boot_cpu_kick(char *out, unsigned size) {
    if (out && size) out[0] = 0;
    return 0;
}

extern "C" const char *peridot_wpss_get_log(uint32_t *outLen) {
    if (outLen) *outLen = gWpssLogBuf ? __atomic_load_n(&gWpssLogLen, __ATOMIC_ACQUIRE) : 0u;
    return gWpssLogBuf;
}

extern "C" uint32_t peridot_wpss_status_text(char *buf, uint32_t cap) {
    if (!buf || !cap) return 0;
    struct nw_wifi_status st = {};
    struct nw_control_stats cs = {};
    char link[64] = {};
    if (__atomic_load_n(&gAthActive, __ATOMIC_ACQUIRE)) {
        nw_wifi_status_get(&st);
        nw_wifi_control_stats_get(&cs);
        nw_wifi_link_state(link, sizeof(link));
    }
    int n = wpss_snprintf(buf, cap,
        "WPSS-f219: slave=0x%x glink(ver=%u rx=%u tx=%u) ipcrtr=%u xpc=%d/%d bin=%d/%d smmu=%u(b%u,s%u/%u,fsr=%x) spi=%u/32 dma=%uKB ath11k(stg=%u sta=%u ch=%u bss=%u irqs=%u ctl=%llu/%llu link=%s)",
        gSlaveBits, gGlink.version_agreed, gGlink.rx_messages, gGlink.tx_messages,
        (gIpcrtrCh && gIpcrtrCh->up) ? 1u : 0u,
        &native_wifi_xpc_stage ? native_wifi_xpc_stage : -1,
        &native_wifi_xpc_status ? native_wifi_xpc_status : -1,
        &native_wifi_bin_stage ? native_wifi_bin_stage : -1,
        &native_wifi_bin_status ? native_wifi_bin_status : -1,
        gSmmuReady ? 1u : 0u, gSmmuBank, gSmmuSlot0, gSmmuSlot1, gSmmuLastFsr,
        gSpiAttached, gDmaPagesUsed * 4u,
        gAthStage, st.state, st.channels, gBssFound, gWlanIrqTotal,
        (unsigned long long)cs.active_session, (unsigned long long)cs.connections,
        link[0] ? link : "-");
    if (n < 0) return 0;
    return ((uint32_t)n >= cap) ? (cap - 1u) : (uint32_t)n;
}

/* PERIDOT_F228_WIFI_PERSIST: Binary-safe root-only VFS helpers for WifiNet persisted auto-reconnect. */
static const char kWifiPersistPath[] = "/private/var/ngpu/wifi-autoconnect.dat";

extern "C" int peridot_wifi_persist_save(const void *buf, size_t len) {
    if (!buf || !len || len > 4096) return EINVAL;
    vfs_context_t ctx = vfs_context_current();
    vnode_t dirVp = NULLVP;
    if (vnode_lookup("/private/var/ngpu", 0, &dirVp, ctx) != 0 || !dirVp) return ENOENT;
    vnode_put(dirVp);
    vnode_t vp = NULLVP;
    int err = vnode_open(kWifiPersistPath, O_CREAT | FWRITE | O_TRUNC, 0600, 0, &vp, ctx);
    if (err || !vp) return err ? err : EIO;
    (void)vnode_setsize(vp, (off_t)0, 0, ctx);
    int resid = 0;
    int werr = vn_rdwr(UIO_WRITE, vp, reinterpret_cast<char *>(const_cast<void *>(buf)), (int)len, 0, UIO_SYSSPACE, 0,
                       vfs_context_ucred(ctx), &resid, vfs_context_proc(ctx));
    vnode_close(vp, FWRITE, ctx);
    return werr ? werr : (resid ? EIO : 0);
}

extern "C" int peridot_wifi_persist_load(void *buf, size_t cap, size_t *outLen) {
    if (outLen) *outLen = 0;
    if (!buf || !cap || cap > 4096) return EINVAL;
    vfs_context_t ctx = vfs_context_current();
    vnode_t vp = NULLVP;
    int err = vnode_open(kWifiPersistPath, FREAD, 0, 0, &vp, ctx);
    if (err || !vp) return err ? err : ENOENT;
    int resid = 0;
    int rerr = vn_rdwr(UIO_READ, vp, static_cast<char *>(buf), (int)cap, 0, UIO_SYSSPACE, 0,
                       vfs_context_ucred(ctx), &resid, vfs_context_proc(ctx));
    vnode_close(vp, FREAD, ctx);
    if (rerr) return rerr;
    if (resid < 0 || (size_t)resid > cap) return EIO;
    if (outLen) *outLen = cap - (size_t)resid;
    return 0;
}

extern "C" int peridot_wifi_persist_clear(void) {
    vfs_context_t ctx = vfs_context_current();
    vnode_t vp = NULLVP;
    int err = vnode_open(kWifiPersistPath, FWRITE | O_TRUNC, 0600, 0, &vp, ctx);
    if (err || !vp) return err ? err : ENOENT;
    int serr = vnode_setsize(vp, (off_t)0, 0, ctx);
    vnode_close(vp, FWRITE, ctx);
    return serr;
}

/* ---- PERIDOT_F233_QCOM_BUS: Shared Platform Bus Implementation (WPSS + ADSP) ---- */
extern "C" bool peridot_qcom_bus_ensure(void) {
    if (__atomic_load_n(&gBusReady, __ATOMIC_ACQUIRE)) return true;
    if (gBusInitLock) IOLockLock(gBusInitLock);
    if (__atomic_load_n(&gBusReady, __ATOMIC_ACQUIRE)) {
        if (gBusInitLock) IOLockUnlock(gBusInitLock);
        return true;
    }
    bool ok = mapWindow(gSmemW, kSmemBase, kSmemSize) &&
              mapWindow(gMutexW, kMutexBase, 0x1000) &&
              mapWindow(gIpccW, kIpccBase, 0x1000) &&
              mapWindow(gAossW, kAossBase, 0x1000) &&
              mapWindow(gRscW, kRscDrvBase, 0x10000);
    if (ok) {
        gSmem = { gSmemW.va, (uint32_t)kSmemSize };
        gRscLayout = qcom_rsc_layout(rd32(gRscW, 0));
        if (!armcpu_spi_attach) {
            ok = false;
        } else {
            int irc = kIOReturnNotReady;
            for (unsigned tries = 0; tries < 240u; ++tries) {
                irc = armcpu_spi_attach(32u + kSpiIpcc, false, ipccIrq, nullptr, nullptr, nullptr);
                if (irc != kIOReturnNotReady) break;
                IOSleep(100);
            }
            if (irc != kIOReturnSuccess) {
                ok = false;
            } else {
                (void)armcpu_spi_attach(32u + kSpiRsc, false, rscIrq, nullptr, nullptr, nullptr);
                wr32(gIpccW, QCOM_IPCC_RECV_ENABLE, qcom_ipcc_id(kIpccClientAop, QCOM_IPCC_SIGNAL_GLINK_QMP));
            }
        }
    }
    if (ok) __atomic_store_n(&gBusReady, 1u, __ATOMIC_RELEASE);
    if (gBusInitLock) IOLockUnlock(gBusInitLock);
    return ok;
}

extern "C" void peridot_qcom_wait_wpss_done(uint32_t timeoutMs) {
    if (__atomic_load_n(&gWpssBringupDone, __ATOMIC_ACQUIRE)) return;
    uint64_t deadline = 0;
    clock_interval_to_deadline(timeoutMs, kMillisecondScale, &deadline);
    while (!__atomic_load_n(&gWpssBringupDone, __ATOMIC_ACQUIRE) && mach_absolute_time() < deadline) {
        assert_wait_timeout((event_t)&gWpssBringupDone, THREAD_UNINT, 100u, kMillisecondScale);
        if (__atomic_load_n(&gWpssBringupDone, __ATOMIC_ACQUIRE)) {
            clear_wait(current_thread(), THREAD_AWAKENED);
            break;
        }
        thread_block(THREAD_CONTINUE_NULL);
    }
}

extern "C" volatile uint8_t *peridot_qcom_smem_base(uint32_t *outSize) {
    if (outSize) *outSize = __atomic_load_n(&gBusReady, __ATOMIC_ACQUIRE) ? (uint32_t)kSmemSize : 0u;
    return __atomic_load_n(&gBusReady, __ATOMIC_ACQUIRE) ? gSmemW.va : nullptr;
}

extern "C" int peridot_qcom_smem_alloc(uint16_t remotePid, uint16_t item, uint32_t size) {
    if (!__atomic_load_n(&gBusReady, __ATOMIC_ACQUIRE)) return -19;
    QcomSmemPartition part = {};
    if (qcom_smem_partition(&gSmem, QCOM_SMEM_HOST_APPS, remotePid, &part) != QcomSmemOk) return -2;
    if (gSmemLock) IOLockLock(gSmemLock);
    int rc = -16;
    if (lockSmem()) {
        rc = qcom_smem_alloc(&gSmem, &part, item, size);
        unlockSmem();
    }
    if (gSmemLock) IOLockUnlock(gSmemLock);
    return (rc == QcomSmemExists) ? 0 : rc;
}

extern "C" volatile uint8_t *peridot_qcom_smem_find(uint16_t remotePid, uint16_t item, uint32_t *outSize) {
    if (!__atomic_load_n(&gBusReady, __ATOMIC_ACQUIRE)) return nullptr;
    QcomSmemPartition part = {};
    uint32_t at = 0, bytes = 0;
    if (qcom_smem_partition(&gSmem, QCOM_SMEM_HOST_APPS, remotePid, &part) != QcomSmemOk ||
        qcom_smem_find(&gSmem, &part, item, &at, &bytes) != QcomSmemOk) {
        return nullptr;
    }
    if (outSize) *outSize = bytes;
    return gSmemW.va + at;
}

extern "C" volatile uint8_t *peridot_qcom_smem_find_global(uint16_t item, uint32_t *outSize) {
    if (!__atomic_load_n(&gBusReady, __ATOMIC_ACQUIRE)) return nullptr;
    QcomSmemPartition glob = {};
    uint32_t at = 0, bytes = 0;
    if (qcom_smem_partition(&gSmem, QCOM_SMEM_HOST_GLOBAL, QCOM_SMEM_HOST_GLOBAL, &glob) != QcomSmemOk ||
        qcom_smem_find(&gSmem, &glob, item, &at, &bytes) != QcomSmemOk) {
        return nullptr;
    }
    if (outSize) *outSize = bytes;
    return gSmemW.va + at;
}

extern "C" void peridot_qcom_ipcc_register_lpass(PeridotIpccCb cb, void *ctx) {
    __atomic_store_n(&gLpassIpccCtx, ctx, __ATOMIC_RELEASE);
    __atomic_store_n(&gLpassIpccCb, cb, __ATOMIC_RELEASE);
}

extern "C" void peridot_qcom_ipcc_enable_lpass(void) {
    if (!__atomic_load_n(&gBusReady, __ATOMIC_ACQUIRE)) return;
    wr32(gIpccW, QCOM_IPCC_RECV_ENABLE, qcom_ipcc_id(QCOM_IPCC_CLIENT_LPASS, QCOM_IPCC_SIGNAL_SMP2P));
    wr32(gIpccW, QCOM_IPCC_RECV_ENABLE, qcom_ipcc_id(QCOM_IPCC_CLIENT_LPASS, QCOM_IPCC_SIGNAL_GLINK_QMP));
}

extern "C" void peridot_qcom_ipcc_register_mpss(PeridotIpccCb cb, void *ctx) {
    __atomic_store_n(&gMpssIpccCtx, ctx, __ATOMIC_RELEASE);
    __atomic_store_n(&gMpssIpccCb, cb, __ATOMIC_RELEASE);
}

extern "C" void peridot_qcom_ipcc_enable_mpss(void) {
    if (!__atomic_load_n(&gBusReady, __ATOMIC_ACQUIRE)) return;
    wr32(gIpccW, QCOM_IPCC_RECV_ENABLE, qcom_ipcc_id(QCOM_IPCC_CLIENT_MPSS, QCOM_IPCC_SIGNAL_SMP2P));
    wr32(gIpccW, QCOM_IPCC_RECV_ENABLE, qcom_ipcc_id(QCOM_IPCC_CLIENT_MPSS, QCOM_IPCC_SIGNAL_GLINK_QMP));
}

extern "C" void peridot_qcom_ipcc_send(uint32_t client, uint32_t sig) {
    if (!__atomic_load_n(&gBusReady, __ATOMIC_ACQUIRE)) return;
    ringIpcc(client, sig);
}

extern "C" uint32_t peridot_qcom_ipcc_irq_count(void) {
    return __atomic_load_n(&gIpccIrqCnt, __ATOMIC_ACQUIRE);
}

extern "C" uint32_t peridot_qcom_aoss_status(void) {
    if (!__atomic_load_n(&gBusReady, __ATOMIC_ACQUIRE)) return 0u;
    const uint32_t up = 0xffffu;
    uint32_t st = (gQmp.state & 0xffu) |
                  ((rd32(gAossW, 0x0c) == up ? 1u : 0u) << 8) |
                  ((rd32(gAossW, 0x24) == up ? 1u : 0u) << 9) |
                  ((rd32(gAossW, 0x14) == up ? 1u : 0u) << 10) |
                  ((rd32(gAossW, 0x2c) == up ? 1u : 0u) << 11) |
                  ((rd32(gAossW, 0x00) == 0x4d41494cu ? 1u : 0u) << 12);
    return st;
}

extern "C" int peridot_qcom_qmp_send(const char *msg) {
    if (!msg || !__atomic_load_n(&gBusReady, __ATOMIC_ACQUIRE)) return -22;
    if (gQmpLock) IOLockLock(gQmpLock);
    auto waitAop = [](uint32_t ms, auto pred) -> bool {
        uint64_t deadline = 0;
        clock_interval_to_deadline(ms, kMillisecondScale, &deadline);
        while (!pred()) {
            if (mach_absolute_time() >= deadline) return pred();
            const uint32_t seq = __atomic_load_n(&gAopWake, __ATOMIC_ACQUIRE);
            assert_wait_timeout((event_t)&gAopWake, THREAD_UNINT, 20u, kMillisecondScale);
            if (__atomic_load_n(&gAopWake, __ATOMIC_ACQUIRE) != seq || pred()) {
                clear_wait(current_thread(), THREAD_AWAKENED);
                continue;
            }
            thread_block(THREAD_CONTINUE_NULL);
        }
        return true;
    };
    if (gQmp.state != QcomQmpOpen) {
        qcom_qmp_init(&gQmp, reinterpret_cast<volatile uint32_t *>(gAossW.va), 0x400, kickAop, nullptr);
        for (int phase = 0; phase < 4 && qcom_qmp_step(&gQmp) > 0 && gQmp.state != QcomQmpOpen; ++phase) {
            (void)waitAop(1000u, [] { return qcom_qmp_step(&gQmp) == QcomQmpOpen || gQmp.state < 0; });
        }
    }
    if (gQmp.state != QcomQmpOpen) {
        int st = gQmp.state ? gQmp.state : -5;
        if (gQmpLock) IOLockUnlock(gQmpLock);
        return st;
    }
    int src = qcom_qmp_send(&gQmp, msg);
    if (src != QcomQmpSending && src != QcomQmpOpen) {
        if (gQmpLock) IOLockUnlock(gQmpLock);
        return src;
    }
    bool ok = waitAop(1000u, [] { return qcom_qmp_step(&gQmp) == QcomQmpOpen; });
    if (!ok) qcom_qmp_abandon(&gQmp);
    if (gQmpLock) IOLockUnlock(gQmpLock);
    return ok ? 0 : -60;
}

extern "C" int peridot_qcom_rpmh_send(const uint32_t *addrs, const uint32_t *vals, unsigned count) {
    if (!__atomic_load_n(&gBusReady, __ATOMIC_ACQUIRE)) return -19;
    return rpmhSendBatch(addrs, vals, count);
}

extern "C" uint32_t peridot_qcom_rsc_drv_id(void) {
    return __atomic_load_n(&gBusReady, __ATOMIC_ACQUIRE) ? rd32(gRscW, 0) : 0u;
}

extern "C" uint32_t peridot_qcom_rsc_irq_count(void) {
    return __atomic_load_n(&gRscIrqCnt, __ATOMIC_ACQUIRE);
}

extern "C" void peridot_backlight_probe(void);
extern "C" void peridot_audio_probe(void);
/* PERIDOT_F296_THERMAL_SCHED: SM8635 TSENS v2 35-sensor hardware thermal monitor */
extern "C" void peridot_thermal_probe(void);
/* PERIDOT_F310_WCN6750_BT: WCN6750 Moselle Bluetooth HS-UART bring-up */
extern "C" void peridot_bt_probe(void);
/* PERIDOT_F347_SENSOR_SSC: SM8635 ADSP QSH/SSC sensor hub (IPCRTR -> QRTR -> QMI SNS_CLIENT) */
extern "C" void peridot_sensor_probe(void);
/* PERIDOT_F349_SENSOR_FASTRPC: SM8635 ADSP FastRPC (sensorspd + adsp_default_listener + apps_std) */
extern "C" void peridot_fastrpc_probe(void);
/* PERIDOT_F385_IRIS_BRINGUP: SM8635 Qualcomm Iris VPU30 (vpu30_2v.mbn) */
extern "C" void peridot_iris_probe(void);
extern "C" void peridot_mpss_probe(void);

/* PERIDOT_F339_SLOT_SUCCESSFUL: iOS never calls Android bootctl, so mark boot_a "successful" in the GPT once UFS is up
 * (retries until the UFS driver is ready, at most ~2 minutes). Writes only if the bit is not already set. */
extern "C" int native_ufs_mark_slot_successful(const char *partName, uint64_t *oldAttrOut, uint64_t *newAttrOut) __attribute__((weak_import));

static void slotSuccessWorker(void *, wait_result_t) {
    if (!native_ufs_mark_slot_successful) return;
    uint64_t oldAttr = 0, newAttr = 0;
    int rc = -1;
    for (unsigned tries = 0; tries < 120u && rc == -1; ++tries) {
        IOSleep(1000);
        rc = native_ufs_mark_slot_successful("boot_a", &oldAttr, &newAttr);
    }
    logf("PERIDOT_F339_SLOT_OK: boot_a rc=%d old=0x%llx new=0x%llx\n", rc, (unsigned long long)oldAttr, (unsigned long long)newAttr);
}

/* PERIDOT_F340_PSCI_PM: PE_halt_restart was NULL, so "Shut Down" spun in halt_all_cpus() without ever cutting power.
 * Register a PSCI SYSTEM_OFF / SYSTEM_RESET handler (flushing the UFS write cache first). */
extern "C" int native_ufs_store_sync(void) __attribute__((weak_import));
extern "C" volatile int peridot_shutdown_howto __attribute__((weak_import));
extern "C" volatile uint32_t peridot_shutdown_step __attribute__((weak_import));

/* PERIDOT_F342_PON_GEN3_SHUTDOWN: PMK8550 uses PON Gen3 (verified in stock PmicDxeLa.efi pm_pon_ps_hold_cfg @ 0xede4):
 * PON_PBS (PPID 0x008) PS_HOLD_RESET_CTL = 0x52 (0x01=WARM, 0x04=SHUTDOWN, 0x07=HARD) and PS_HOLD_RESET_CTL2 = 0x53 (0x80=EN),
 * NOT Gen2 0x5a/0x5b. Map SPMI arbiter v7 (EE 0) windows at boot and program 0x53/0x52 before PSCI SYSTEM_OFF. */
struct PonState {   /* heap allocated: a single pointer is the only static data this feature adds */
    volatile uint32_t *core, *cnfg, *obs, *pbsChn, *sdamChn, *psHold;
    int pbsApid, sdamApid;
    uint32_t apids;
};
static PonState *gPon;

static volatile uint32_t *ponMap(uint64_t phys, uint64_t size) {
    IODeviceMemory *m = IODeviceMemory::withRange(phys, size);
    IOMemoryMap *mp = m ? m->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (m) m->release();
    return mp ? reinterpret_cast<volatile uint32_t *>(mp->getVirtualAddress()) : nullptr; /* map kept for the life of the system */
}

static int ponWait(volatile uint32_t *ch) {
    for (unsigned n = 0; n < 100000u; ++n) {
        uint32_t s = ch[2];
        if (s & 1u) return (s & 0xeu) ? 2 : 0;
    }
    return 1;
}

static int ponRead8(int apid, uint8_t addr, uint8_t *value) {
    volatile uint32_t *ch = gPon->obs + (0x20u * (uint32_t)apid) / 4u;
    ch[0] = (1u << 27) | ((uint32_t)addr << 4);
    int rc = ponWait(ch);
    if (rc) return rc;
    *value = (uint8_t)ch[6];
    return 0;
}

static int ponWrite8(volatile uint32_t *ch, uint8_t addr, uint8_t value) {
    ch[4] = value;
    ch[0] = ((uint32_t)addr << 4);
    return ponWait(ch);
}

static int ponFind(uint32_t ppid, int *owner) {
    int best = -1;
    for (uint32_t i = 0; i < gPon->apids; ++i) {
        uint32_t m = gPon->core[(0x2000u + 4u * i) / 4u];
        if (!m || ((m >> 8) & 0xfffu) != ppid) continue;
        int o = (int)(gPon->cnfg[(4u * i) / 4u] & 7u);
        if (best < 0 || o == 0) { best = (int)i; *owner = o; }
    }
    return best;
}

static void peridotPonInit(void) {
    gPon = static_cast<PonState *>(IOMallocData(sizeof(PonState)));
    if (!gPon) { logf("PERIDOT_F341_PON: FAIL alloc\n"); return; }
    bzero(gPon, sizeof(PonState));
    gPon->pbsApid = -1;
    gPon->sdamApid = -1;
    gPon->core = ponMap(0xc400000ULL, 0x3000ULL);
    gPon->cnfg = ponMap(0xc42d000ULL, 0x4000ULL);
    if (!gPon->core || !gPon->cnfg) { logf("PERIDOT_F341_PON: FAIL arbiter map\n"); return; }
    uint32_t ver = gPon->core[0];
    gPon->apids = gPon->core[1] & 0x7ffu;
    if (ver < 0x70000000u || ver >= 0x80000000u || !gPon->apids || gPon->apids > 1024u) {
        logf("PERIDOT_F341_PON: FAIL arbiter ver=%x apids=%u\n", ver, gPon->apids); return;
    }
    gPon->obs = ponMap(0xc440000ULL, ((uint64_t)0x20u * gPon->apids + 0xfffu) & ~0xfffULL);
    if (!gPon->obs) { logf("PERIDOT_F341_PON: FAIL observer map\n"); return; }
    int pbsOwner = -1, sdamOwner = -1;
    gPon->pbsApid = ponFind(0x008u, &pbsOwner);
    gPon->sdamApid = ponFind(0x071u, &sdamOwner);
    uint8_t c52 = 0xff, c53 = 0xff, c48 = 0xff;
    int r52 = -1, r53 = -1, r48 = -1;
    if (gPon->pbsApid >= 0) { r52 = ponRead8(gPon->pbsApid, 0x52, &c52); r53 = ponRead8(gPon->pbsApid, 0x53, &c53); }
    if (gPon->sdamApid >= 0) r48 = ponRead8(gPon->sdamApid, 0x48, &c48);
    if (gPon->pbsApid >= 0 && pbsOwner == 0) gPon->pbsChn = ponMap(0xc500000ULL + 0x1000ULL * (uint32_t)gPon->pbsApid, 0x1000ULL);
    if (gPon->sdamApid >= 0 && sdamOwner == 0) gPon->sdamChn = ponMap(0xc500000ULL + 0x1000ULL * (uint32_t)gPon->sdamApid, 0x1000ULL);
    gPon->psHold = ponMap(0x01264000ULL, 0x1000ULL); /* stock DALSYSDxe.efi MPM_POWER_STATE_HOLD */
    logf("PERIDOT_F342_PON: ver=%x apids=%u pbs=%d/%d sdam=%d/%d ctl52=%x(%d) ctl53=%x(%d) cell48=%x(%d) wr=%d/%d psh=%d\n",
         ver, gPon->apids, gPon->pbsApid, pbsOwner, gPon->sdamApid, sdamOwner, (unsigned)c52, r52, (unsigned)c53, r53,
         (unsigned)c48, r48, gPon->pbsChn ? 1 : 0, gPon->sdamChn ? 1 : 0, gPon->psHold ? 1 : 0);
    if (gPon->sdamApid >= 0) {
        uint8_t bb[8] = {0};
        for (unsigned i = 0; i < 8u; ++i) (void)ponRead8(gPon->sdamApid, (uint8_t)(0xa0u + i), &bb[i]);
        logf("PERIDOT_F345_LAST_HALT: m=%02x type=%u stg=%u w=%02x rd52=%02x rd53=%02x sdi=%02x arb=%02x\n",
             (unsigned)bb[0], (unsigned)bb[1], (unsigned)bb[2], (unsigned)bb[3],
             (unsigned)bb[4], (unsigned)bb[5], (unsigned)bb[6], (unsigned)bb[7]);
        if (bb[0] == 0x5au && gPon->sdamChn) (void)ponWrite8(gPon->sdamChn, 0xa0u, 0x00u);
    }
}

static uint64_t qcomScmFastCall(uint64_t fid, uint64_t arginfo, uint64_t a0, uint64_t a1) {
    uint64_t x0v = fid, x6v = 0;
    for (unsigned tries = 0; tries < 8u; ++tries) {
        register uint64_t x0 __asm__("x0") = x0v;
        register uint64_t x1 __asm__("x1") = arginfo;
        register uint64_t x2 __asm__("x2") = a0;
        register uint64_t x3 __asm__("x3") = a1;
        register uint64_t x4 __asm__("x4") = 0;
        register uint64_t x5 __asm__("x5") = 0;
        register uint64_t x6 __asm__("x6") = x6v;
        register uint64_t x7 __asm__("x7") = 0;
        __asm__ volatile("smc #0"
            : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3), "+r"(x6)
            : "r"(x4), "r"(x5), "r"(x7)
            : "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "memory");
        if (x0 != 1ULL) return x0; /* 1 = QCOM_SCM_INTERRUPTED */
        x0v = fid;
        x6v = x6;
    }
    return 1ULL;
}

static inline void sdamBB(uint8_t off, uint8_t val) {
    if (gPon && gPon->sdamChn) (void)ponWrite8(gPon->sdamChn, off, val);
}

static int peridotHaltRestart(unsigned int type) {
    uint64_t fid;
    bool off = false;
    switch (type) {
    case kPEHaltCPU:
    case kPEUPSDelayHaltCPU:
        fid = 0x84000008ULL; /* PSCI SYSTEM_OFF */
        off = true;
        break;
    case kPERestartCPU:
        fid = 0x84000009ULL; /* PSCI SYSTEM_RESET */
        break;
    case kPEPanicRestartCPU:
    case kPEPanicRestartCPUNoCallouts:
        /* PERIDOT_F346_HALT_OVERRIDE: if user explicitly initiated Shut Down (RB_HALT=0x8),
         * never let a late-shutdown panic hijack power-off into a reboot! */
        if ((&peridot_shutdown_howto) && ((peridot_shutdown_howto & 0x08) != 0)) {
            fid = 0x84000008ULL;
            off = true;
        } else {
            fid = 0x84000009ULL; /* PSCI SYSTEM_RESET */
        }
        break;
    default:
        return 0;
    }
    {
        uint32_t sdStep = (&peridot_shutdown_step) ? peridot_shutdown_step : 0u;
        sdamBB(0xa0u, 0x5au);
        sdamBB(0xa1u, (uint8_t)(((sdStep & 0x0fu) << 4) | (type & 0x0fu)));
    }
    sdamBB(0xa2u, 1u);
    sdamBB(0xa3u, 0xffu);
    sdamBB(0xa4u, 0xffu);
    sdamBB(0xa5u, 0xffu);
    sdamBB(0xa6u, 0xffu);
    sdamBB(0xa7u, 0xffu);
    if (native_ufs_store_sync) (void)native_ufs_store_sync();
    sdamBB(0xa2u, 2u);
    if (off && gPon) {
        int w53a = 3, w52 = 3, w53b = 3;
        uint8_t rd52 = 0xee, rd53 = 0xee;
        if (gPon->pbsChn) {
            /* Match stock PmicDxeLa.efi pm_pon_ps_hold_cfg(0, SHUTDOWN) @ 0xede4 on PMK8550 (PON Gen3) */
            w53a = ponWrite8(gPon->pbsChn, 0x53, 0x00);
            IODelay(500);
            (void)ponWrite8(gPon->pbsChn, 0x16, 0x10);
            (void)ponWrite8(gPon->pbsChn, 0x14, 0x10);
            w52  = ponWrite8(gPon->pbsChn, 0x52, 0x04);
            IODelay(500);
            w53b = ponWrite8(gPon->pbsChn, 0x53, 0x80);
            IODelay(200);
            (void)ponWrite8(gPon->pbsChn, 0x15, 0x10);
            if (gPon->pbsApid >= 0) {
                (void)ponRead8(gPon->pbsApid, 0x52, &rd52);
                (void)ponRead8(gPon->pbsApid, 0x53, &rd53);
            }
        }
        sdamBB(0xa3u, (uint8_t)((w53a & 3) | ((w52 & 3) << 2) | ((w53b & 3) << 4)));
        sdamBB(0xa4u, rd52);
        sdamBB(0xa5u, rd53);
        sdamBB(0xa2u, 3u);
        if (gPon->sdamChn && gPon->sdamApid >= 0) {
            uint8_t v = 0;
            if (!ponRead8(gPon->sdamApid, 0x48, &v)) (void)ponWrite8(gPon->sdamChn, 0x48, (uint8_t)(v & 0x01u));
        }
        uint64_t sdiRc = qcomScmFastCall(0xC2000109ULL, 0x2ULL, 1ULL, 0ULL);
        sdamBB(0xa6u, (uint8_t)(sdiRc & 0xffu));
        sdamBB(0xa2u, 4u);
        /* Note: QCOM_SCM_PWR_IO_DISABLE_PMIC_ARBITER(0) disables SPMI writes; record stage 5 right before calling it */
        sdamBB(0xa2u, 5u);
        uint64_t arbRc = qcomScmFastCall(0xC2000901ULL, 0x1ULL, 0ULL, 0ULL);
        sdamBB(0xa7u, (uint8_t)(arbRc & 0xffu));
        sdamBB(0xa2u, 6u);
        __asm__ volatile("msr daifset, #15; dsb sy; isb" ::: "memory");
    }
    register uint64_t x0 __asm__("x0") = fid;
    register uint64_t x1 __asm__("x1") = 0;
    register uint64_t x2 __asm__("x2") = 0;
    register uint64_t x3 __asm__("x3") = 0;
    __asm__ volatile("smc #0" : "+r"(x0) : "r"(x1), "r"(x2), "r"(x3) : "memory");
    if (off) {
        sdamBB(0xa2u, 7u);
        (void)qcomScmFastCall(0xC2000902ULL, 0x0ULL, 0ULL, 0ULL);
        if (gPon && gPon->psHold) { *gPon->psHold = 0u; __asm__ volatile("dsb sy; isb" ::: "memory"); }
    }
    for (;;) { __asm__ volatile("wfe"); }
}

extern "C" void peridot_wpss_probe(void) {
    gBusInitLock = IOLockAlloc();
    gSmemLock = IOLockAlloc();
    gQmpLock = IOLockAlloc();
    gRpmhLock = IOLockAlloc();

    uint32_t mode = 0;
    if (PE_parse_boot_argn("peridot-wpss", &mode, sizeof(mode)) && mode != 0) {
        gWpssLogBuf = static_cast<char *>(IOMallocData(kWpssLogCap));
        if (gWpssLogBuf) gWpssLogBuf[0] = 0;
        gLogLock = IOLockAlloc();
        thread_t t = nullptr;
        if (kernel_thread_start(wpssWorker, nullptr, &t) == KERN_SUCCESS && t) {
            thread_deallocate(t);
        } else {
            __atomic_store_n(&gWpssBringupDone, 1u, __ATOMIC_RELEASE);
        }
    } else {
        __atomic_store_n(&gWpssBringupDone, 1u, __ATOMIC_RELEASE);
    }

    /* PERIDOT_F233_P5_BATTERY: Start ADSP transport first (creates gClientLock), then register battery IOPMPowerSource. */
    peridot_adsp_probe();
    peridot_battery_probe();
    /* PERIDOT_F237_P2_BACKLIGHT: Start DSI0 AMOLED AppleARMBacklight service. */
    peridot_backlight_probe();
    /* PERIDOT_F252_P4_AUDIO: Start iOS 27 IOAudio2Device + ADSP AudioReach GPR/PRM probe. */
    peridot_audio_probe();
    /* PERIDOT_F296_THERMAL_SCHED: Bring up SM8635 TSENS v2 (35 sensors) + thermal mitigation. */
    peridot_thermal_probe();
    /* PERIDOT_F310_WCN6750_BT: Bring up WCN6750 Bluetooth hardware & firmware. */
    peridot_bt_probe();
    /* PERIDOT_F347_SENSOR_SSC: Start ADSP QSH/SSC sensor hub over GLINK IPCRTR. */
    peridot_sensor_probe();
    /* PERIDOT_F349_SENSOR_FASTRPC: Start ADSP FastRPC sensorspd + adsp_default_listener reverse-RPC server. */
    peridot_fastrpc_probe();
    /* PERIDOT_F385_IRIS_BRINGUP: Start SM8635 Qualcomm Iris VPU30 bringup & HFI2 handshake. */
    peridot_iris_probe();
    peridot_mpss_probe();
    /* PERIDOT_F339_SLOT_SUCCESSFUL: mark boot_a successful so the stock ABL never exhausts its retry counter. */
    {
        thread_t st = nullptr;
        if (kernel_thread_start(slotSuccessWorker, nullptr, &st) == KERN_SUCCESS && st) thread_deallocate(st);
    }
    /* PERIDOT_F340_PSCI_PM: real power-off / reset. */
    peridotPonInit();
    PE_halt_restart = peridotHaltRestart;
    logf("PERIDOT_F340_PSCI_PM: registered PE_halt_restart (OFF=0x84000008 RST=0x84000009)\n");
}
