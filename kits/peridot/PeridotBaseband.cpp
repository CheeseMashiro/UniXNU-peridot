// SPDX-License-Identifier: BSD-2-Clause-Patent
// PERIDOT_F426_BASEBAND: Native IOKit services:
//   1) AppleIPAppender + AppleIPAppenderUserClient (ApplePDPHelper / DATA.ServiceController)
//   2) AppleBaseband (/baseband DT) + AppleBasebandUserClient
//   3) ApplePPM (CPMSSupported=OSArray([0,18])) + ApplePPMUserClient (CommCenter CPMSAgent)
//   4) AppleBasebandPCIControl (bootstage=3/AMSS) + AppleBasebandPCIControlUserClient
//   5) AppleBasebandPCIInterface (qmux1/qmux2) + AppleBasebandPCIUserClient <-> SM8635 MPSS QRTR gateway
// Strictly zero initialized globals (__DATA,__data == 0 B).

#include "PeridotBaseband.h"

#include <IOKit/IOLib.h>
#include <kern/clock.h>
#include <kern/thread_call.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <libkern/c++/OSArray.h>
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSNumber.h>
#include <sys/proc.h>
#include <string.h>
#include <stdarg.h>

extern "C" void peridot_cellnet_get_pdp_stats(uint32_t *outReadyMask, uint32_t *outTx,
                                              uint32_t *outRx, uint32_t *outDrop);

class AppleBasebandPCIUserClient;

namespace {

constexpr uint32_t kQmuxMaxFrame    = 4096u;
constexpr uint32_t kQmuxPendReads   = 32u;
constexpr uint32_t kQmuxRxSlots     = 128u;
constexpr uint32_t kQmuxMaxClients  = 250u;
constexpr uint32_t kQmuxBasePort    = 0x4000u;
constexpr uint32_t kNasMuxPort0     = 0x40FEu; // Shared QRTR port for NAS (svc=3) sub=0 (Primary / Slot 1)
constexpr uint32_t kNasMuxPort1     = 0x40FFu; // Shared QRTR port for NAS (svc=3) sub=1 (Secondary / Slot 2)
static_assert(kQmuxBasePort+kQmuxMaxClients<=0x40fcu && kNasMuxPort0>0x40fdu && kNasMuxPort1>0x40fdu, "F457 NAS port overlap");
constexpr uint32_t kNasMuxPendSlots = 128u;
constexpr uint8_t  kQmiSvcBsp       = 226u; // 0xE2 (Apple qmi::SVC_BSP)
constexpr uint8_t  kQmiSvcMs        = 82u;  // 0x52 (Apple QMIRTPCommandDriver / Media Service)
constexpr uint8_t  kQmiSvcRfs       = 44u;  // 0x2C (PERIDOT_F524_RFS44_VOICE_SS: Apple QMIRFSCommandDriver)
constexpr uint8_t  kQmiSvcSft       = 228u; // 0xE4: SM8635 QRTR service collides with Apple QMI_SFT (satellite)
constexpr uint32_t kBbLiveSlots     = 96u;
constexpr uint32_t kBbLiveLineLen   = 96u;

struct QmuxClientSlot {
    bool     inUse;
    uint8_t  svc;
    uint8_t  cid;
    uint8_t  chanIdx;
    uint8_t  nasSub; // 0=primary/slot1, 1=secondary/slot2 (for svc==3)
    uint16_t bindTxn456;
    uint8_t target456, bound456;
    bool bindPending456;
    uint8_t wdsIpFam500;   // PERIDOT_F500_IMS_PDN: last 0x004D ip family (4 or 6)
    uint8_t wdsCcMux500;   // last CommCenter mux_id from 0x00A2 TLV 0x11
    uint8_t wdsIpaMux500;  // mapped SM8635 IPA mux_id (2..5 for pdp_ip0..3)
    uint8_t wdsIsIms500;   // 1 if WDS 0x0020 was selectively passed for IMS
    uint8_t wdsConn502;    // PERIDOT_F502_IMS_DAD: 1 while IMS WDS client is connected
    uint8_t wdsC27Pend500; // 1 if WDS 0x0027 CREATE_PROFILE request is pending
    char    wdsC27Apn500[32];
    AppleBasebandPCIUserClient *ownerUc;
};

struct NasMuxPend {
    bool     inUse;
    uint8_t  cid;
    uint16_t realTxn;
    uint16_t origTxn;
    uint32_t realPort;
    AppleBasebandPCIUserClient *ownerUc;
};

struct QmuxPendingRead {
    bool     valid;
    uint64_t userAddr;
    uint64_t maxLen;
    OSAsyncReference64 asyncRef;
};

struct QmuxRxEntry {
    uint16_t len;
    uint8_t  data[kQmuxMaxFrame];
};

struct BspSubSlot {
    bool     inUse;
    uint8_t  cid;
    AppleBasebandPCIUserClient *ownerUc;
};

struct UimPendReq {
    bool     inUse;
    uint8_t  cid;
    uint8_t  slotIdx;
    bool     singleCardGw;
    uint16_t txnId;
    uint16_t fileId;
    uint32_t epoch;
    uint32_t port456;
};

struct Route456 {
    uint32_t seen, bad, miss, queued, failed, stale, overlap;
    uint32_t bind[3], ok[3], start[3], startMiss, bindFail, lastError;
    uint32_t reports[2], reg[2], ps[2], rat[2], sys[2], lte[2], nr[2];
};
// F458: protected by qmuxLock. A claim covers a complete reset/alive pair.
struct Reset458 {
    uint64_t last;
    unsigned burst, delay, joined, deferred, failed, fallback;
    bool busy;
};
static bool claim458(Reset458 &r, uint64_t now) {
    if (r.busy) { ++r.joined; return false; }
    if (!r.last || now<r.last || now-r.last>=5000000000ull) r.burst=0;
    if (r.burst<8u) ++r.burst;
    r.last=now; r.busy=true;
    r.delay=r.burst<4u ? 0u : (r.burst<8u ? 500u : 2000u);
    if (r.delay) ++r.deferred;
    return true;
}
// Count only transport metadata. Each field is accessed atomically.
struct QmuxIngress460 {
    uint32_t writes, notReady, badArgs, empty, truncated;
    uint32_t shortFrame, marker, length, trailing, shortSdu;
    uint32_t dsd, switchNonRequest;
};

enum EvtKind463 : uint8_t {
    kEvt463BspReq     = 0u,
    kEvt463BspIndSync = 1u,
    kEvt463BspHold    = 2u,
    kEvt463BspPush    = 3u,
    kEvt463UimMap     = 4u,
    kEvt463UimId      = 5u,
    kEvt463AbReset    = 6u,
};

struct BspEvt463 {
    uint64_t monoNs;
    uint16_t svc;
    uint16_t msgId;
    uint16_t sduLen;
    uint16_t aux;
    uint8_t  kind;
    uint8_t  simMask;
    uint8_t  gw0;
    uint8_t  gw1;
};

struct BspTlvItem463 {
    uint8_t  type;
    uint8_t  valKind; // 0=empty, 1=scalar_le(<=4B), 2=blob_hdr2(>4B)
    uint16_t len;
    uint32_t preview;
};

struct BspMsgShape463 {
    bool     used;
    uint8_t  tlvTotal;
    uint8_t  tlvStored;
    uint8_t  malformed;
    uint16_t msgId;
    uint16_t firstSduLen;
    uint32_t count;
    BspTlvItem463 items[8];
};

struct FirstResetSnap463 {
    bool     valid;
    uint8_t  present;
    uint8_t  ready;
    uint8_t  sent;
    uint8_t  pushes;
    uint8_t  gw0;
    uint8_t  gw1;
    uint8_t  nframes;
    uint32_t seq;
    int32_t  pid;
    uint32_t selector;
    uint32_t inSCnt;
    uint32_t inBLen;
    uint32_t abState752;
    uint32_t b00cCnt;
    uint32_t a000Cnt;
    uint32_t b001Cnt;
    uint64_t monoNs;
    uint64_t inS0;
    int64_t  dtHoldUs;
    int64_t  dtRelUs;
    int64_t  dtB00cUs;
    int64_t  dtA000Us;
    int64_t  dtE001Us;
    int64_t  dtB001Us;
    uint64_t slide;
    uint64_t unslidPc;
    uint64_t unslidLr;
    uint64_t unslidBt[16];
};

struct Diag463 {
    uint32_t totalSel06;
    uint32_t evtHead;
    uint32_t frozenHead;
    uint32_t frozenCnt;
    bool     frozenDone;
    uint64_t holdNs;
    uint64_t releaseNs;
    uint64_t firstFullB00cNs;
    uint64_t lastA000Ns;
    uint64_t lastE001Ns;
    uint64_t lastB001Ns;
    BspEvt463 liveEvts[16];
    BspEvt463 frozenEvts[16];
    BspMsgShape463 shapes[12];
    FirstResetSnap463 snaps[2];
};

struct BspA000State464 {
    uint32_t reqs;
    uint32_t ok;
    uint32_t done;
    uint32_t bad;
    uint16_t lastSeg;
    uint16_t lastTotal;
    uint8_t  lastType;
    uint8_t  lastFlags;
    uint16_t lastErr;
};

struct BspA000Req464 {
    uint8_t  fileType;
    uint8_t  flags;
    uint16_t segNum;
    uint16_t totalSeg;
    uint16_t chunkLen;
    uint8_t  slot0;
    bool     hasSlot;
};

struct BspA001State465 {
    uint32_t sent;
    uint32_t withSlot;
    uint16_t lastTxn;
    uint8_t  lastType;
    uint8_t  lastResult;
    uint8_t  lastSlot;
    uint8_t  lastHasSlot;
};

struct BspE00dState466 {
    uint32_t ok;
    uint16_t lastLen;
    uint8_t  priHeadLen;
    uint8_t  priHead[8];
};

// F469: passive per-subscription observation (no behaviour change).
// PERIDOT_F524_RFS44_VOICE_SS: Virtual QMI_RFS (svc=44) + QMI_VOICE (svc=9) CS SS timeout guard (__DATA,__data == 0 B)
constexpr uint32_t kVoiceSsSlots524 = 16u;
constexpr uint64_t kVoiceSsTimeoutNs524 = 15000000000ull; // 15s (CommCenter ATCS_TIMEOUT is 120s)
constexpr uint64_t kVoiceSsLateDropNs524 = 180000000000ull; // 180s late-reply suppression window

struct Rfs524State {
    uint32_t indCnt;
    uint32_t syncCnt;
    uint32_t otherCnt;
};

struct VoiceSsSlot524 {
    bool     inUse;
    uint8_t  cid;
    uint16_t txnId;
    uint16_t msgId;
    uint64_t deadlineNs;
    AppleBasebandPCIUserClient *ownerUc;
};

struct VoiceSsExp524 {
    bool     valid;
    uint8_t  cid;
    uint16_t txnId;
    uint16_t msgId;
    uint64_t expireAtNs;
};

struct VoiceSsGuard524 {
    VoiceSsSlot524 pend[kVoiceSsSlots524];
    VoiceSsExp524  exp[kVoiceSsSlots524];
    uint32_t expWr;
    uint32_t txCnt;
    uint32_t mpOkCnt;
    uint32_t synthCnt;
    uint32_t lateDropCnt;
    uint32_t cancelCnt;
    bool     timerArmed;
};

static inline bool bbIsVoiceSsGuardMsg524(uint16_t msgId) {
    return msgId >= 0x0037u && msgId <= 0x0040u;
}

static inline uint32_t bbBuildRfs44Resp524(uint8_t cid, uint16_t txnId, uint16_t msgId,
                                           uint8_t *out, uint32_t cap) {
    if (!out) return 0u;
    if (msgId == 0x0020u) {
        if (cap < 27u) return 0u;
        // QMUX header (6B) + QMI SDU header (7B) + TLV 0x02 (7B: result=1,err=3) + TLV 0x11 (7B: 0x1F Nothing to sync)
        out[0] = 0x01u;
        out[1] = 26u; out[2] = 0u;
        out[3] = 0x80u;
        out[4] = kQmiSvcRfs;
        out[5] = cid;
        out[6] = 0x02u; // QMI_RESPONSE
        out[7] = (uint8_t)(txnId & 0xffu);
        out[8] = (uint8_t)((txnId >> 8) & 0xffu);
        out[9] = 0x20u; out[10] = 0x00u;
        out[11] = 14u; out[12] = 0u;
        // TLV 0x02: QMI_RESULT_FAILURE (1) / QMI_ERR_INTERNAL (3) -> sets qmi::MessageBase::error != 0 so TLV 0x11 is parsed
        out[13] = 0x02u; out[14] = 4u; out[15] = 0u;
        out[16] = 0x01u; out[17] = 0x00u; out[18] = 0x03u; out[19] = 0x00u;
        // TLV 0x11: EFS_SYNC_NO_NEW_DATA (0x1F = 31) -> QMIRFSCommandDriver "Nothing to sync" -> FSModule cancels 9s watchdog
        out[20] = 0x11u; out[21] = 4u; out[22] = 0u;
        out[23] = 0x1Fu; out[24] = 0x00u; out[25] = 0x00u; out[26] = 0x00u;
        return 27u;
    }
    if (cap < 20u) return 0u;
    out[0] = 0x01u;
    out[1] = 19u; out[2] = 0u;
    out[3] = 0x80u;
    out[4] = kQmiSvcRfs;
    out[5] = cid;
    out[6] = 0x02u;
    out[7] = (uint8_t)(txnId & 0xffu);
    out[8] = (uint8_t)((txnId >> 8) & 0xffu);
    out[9] = (uint8_t)(msgId & 0xffu);
    out[10] = (uint8_t)((msgId >> 8) & 0xffu);
    out[11] = 7u; out[12] = 0u;
    out[13] = 0x02u; out[14] = 4u; out[15] = 0u;
    out[16] = 0x00u; out[17] = 0x00u; out[18] = 0x00u; out[19] = 0x00u;
    return 20u;
}

static inline uint32_t bbBuildVoiceSsUnsupResp524(uint8_t cid, uint16_t txnId, uint16_t msgId,
                                                  uint8_t *out, uint32_t cap) {
    if (!out || cap < 20u) return 0u;
    out[0] = 0x01u;
    out[1] = 19u; out[2] = 0u;
    out[3] = 0x80u;
    out[4] = 9u; // QMI_VOICE
    out[5] = cid;
    out[6] = 0x02u;
    out[7] = (uint8_t)(txnId & 0xffu);
    out[8] = (uint8_t)((txnId >> 8) & 0xffu);
    out[9] = (uint8_t)(msgId & 0xffu);
    out[10] = (uint8_t)((msgId >> 8) & 0xffu);
    out[11] = 7u; out[12] = 0u;
    // TLV 0x02: QMI_RESULT_FAILURE (1) / QMI_ERR_OP_NOT_SUPPORTED (0x005E)
    out[13] = 0x02u; out[14] = 4u; out[15] = 0u;
    out[16] = 0x01u; out[17] = 0x00u; out[18] = 0x5Eu; out[19] = 0x00u;
    return 20u;
}

struct Nas33Sub469 {
    uint32_t cnt;
    uint16_t lastLen, modePref;
    uint8_t  hasMode, emg, netMode, dur, dom, usage, voiceDom, regRestr;
    uint8_t  rawLen, rawHead[16];
};
struct Wds20Sub469 {
    uint32_t cnt, imsCnt;
    uint8_t  lastProf, lastIpFam, lastCallType, lastApnLen;
    char     lastApn[17];
};
struct Diag469 {
    Nas33Sub469 nas33[2];
    Wds20Sub469 wds20[3]; // 0=unbound, 1=sub1, 2=sub2
};


// PERIDOT_F500_IMS_PDN: selective IMS PDN passthrough & WDS diagnostics (all zero-init in BbBridgeState).
struct ImsDiag500 {
    uint8_t  profIsIms[32];   // 0=non-IMS, 1=explicit ims APN, 2=empty-APN IPv6 candidate
    char     profApn[32][32]; // sanitized APN per 3GPP profile index
    uint32_t a2Tx, a2Rewrite, a2Ok, a2Err;
    uint32_t c7Cnt;
    uint32_t w20Pass, w20Ok, w20Fail;
    uint32_t w22Conn, w22Disc;
    uint32_t rt2dOk, pcscfCnt;
    uint32_t logCnt;
    uint32_t dadTx, dadSkip, dadTxn;
    uint32_t ms52Req, ms52Ind, ms52Txn;
};

struct BbBridgeState {
    Reset458 reset458;
    QmuxIngress460 ingress460;
    Diag463 diag463;
    BspA000State464 a000State464;
    BspA001State465 a001State465;
    BspE00dState466 e00dState466;
    Diag469 diag469;
    ImsDiag500 ims500;
    thread_call_t pulse458;
    IOService *pulseOwner458;
    PeridotBasebandLogFn     logFn;
    PeridotQmuxTxFn          qmuxTxFn;
    PeridotQmuxListSvcsFn    qmuxListFn;
    PeridotQmuxHasSvcFn      qmuxHasFn;
    PeridotQmuxReleasePortFn qmuxRelFn;

    IOService *ipAppSvc;
    IOService *abSvc;
    IOService *ppmSvc;
    IOService *pciCtrlSvc;
    IOService *pciIfSvc[2];

    IOLock    *qmuxLock;
    QmuxClientSlot clients[kQmuxMaxClients];

    uint32_t ipAppOpens;
    uint32_t ipAppCalls;
    uint32_t abOpens;
    uint32_t abCalls;
    uint32_t ppmOpens;
    uint32_t ppmCalls;
    uint32_t abState752;

    uint32_t pciCtrlOpens;
    uint32_t pciCtrlCalls;
    uint32_t pciIfOpens;
    uint32_t pciIfCalls;
    uint32_t qmuxTx;
    uint32_t qmuxRx;
    uint32_t qmuxCtlReq;
    uint32_t qmuxQmiFwd;
    uint32_t qmuxBlocked;
    uint32_t dmsPassOnline471;
    uint32_t dmsPassLpm471;
    uint32_t dmsBlock471;
    uint32_t uim0032Parsed471;
    uint32_t qmuxPeak;
    uint32_t qmuxExhausted;
    uint32_t qmuxRxDrop;
    uint32_t qmuxTxLogCnt;
    uint32_t qmuxRxLogCnt;
    uint32_t latePublished;
    int      earlyCcPid;
    int      earlyAbmPid;

    // F431: NAS (svc=3) 2-port QRTR multiplexer state (all zero-initialized via bzero)
    IOLock    *nasRxLock;
    IOLock    *nasTxLock;
    uint8_t   *nasRxScratch;
    uint8_t   *nasTxScratch;
    uint16_t   nasNextTxn;
    uint32_t   nasEvictIdx;
    uint8_t    nasIndEnabled[2][80];
    NasMuxPend nasPend[kNasMuxPendSlots];
    uint32_t   nas4eDumped;
    uint32_t   pciClosedLogCnt;
    char      *liveRing;
    uint32_t   liveHead;
    uint8_t    rfsAutoSyncSigOk;
    uint8_t    rfsAutoSyncArmed;

    // F447: Dual-slot dynamic SIM ICCID/IMSI sniffed from QMI_UIM_READ_TRANSPARENT
    // for BSP 0xB00C (TLV 0x42/0x43 for Slot 1, 0x46/0x47 for Slot 2).
    // Strictly NO TLV 0x40/0x41 (PriVersion) and NO BSP 0xB001 to prevent PRI reset loops.
    BspSubSlot bspSubs[8];
    UimPendReq uimPend[32];
    uint32_t   uimPendNext;
    uint32_t idEpoch[2];
    uint8_t gwSlot[2], presentMask;
    bool mapKnown;
    uint64_t idsDue455;
    uint64_t slot2PublishAt462;
    bool slot2Published462;
    uint32_t idsPending455, published455, pushCount455, ddsReplies455;
    uint32_t ddsLast455, ddsError455, ddsSeq455;
    Route456 route456;
    uint32_t ddsPort456;
    uint32_t ddsTarget, ddsAck;
    uint16_t ddsTxn;
    uint8_t ddsCid;
    uint8_t    bspIccid[2][10];
    uint8_t    bspImsi[2][8];
    bool       hasBspIccid[2];
    bool       hasBspImsi[2];
    bool       bspIndSentWithSim[2];
    bool       bspSimPushedActive[2];
    bool       bspSimMatched[2];
    uint16_t   bspIndTxn;
    uint32_t   bspB00cCnt;
    uint32_t   bspA000Cnt;
    uint32_t   bspB001Cnt;
    uint32_t   wdsAttachApnCnt;
    uint32_t   abResetSel3Cnt;
    uint32_t   abResetActive;
    uint32_t   abResetSel0Cnt;
    uint32_t   abResetMsgCnt;
    uint32_t   dsdTxLogCnt;
    uint32_t   wdsBindLogCnt;
    Rfs524State     rfs524;
    VoiceSsGuard524 voiceSs524;
    thread_call_t   voiceSsTimer524;
};

// Strictly uninitialized BSS global (__DATA,__data == 0 B)
static BbBridgeState *gBb;

static inline uint16_t bbRd16le(const uint8_t *p) {
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static inline void bbWr16le(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)(v & 0xffu);
    p[1] = (uint8_t)((v >> 8) & 0xffu);
}

static void bbFmtHex(const uint8_t *buf, uint32_t len, uint32_t maxBytes, char *out, uint32_t cap) {
    static const char kHex[] = "0123456789abcdef";
    uint32_t n = (len < maxBytes) ? len : maxBytes;
    uint32_t pos = 0u;
    for (uint32_t i = 0u; i < n && pos + 3u < cap; ++i) {
        if (i > 0u) out[pos++] = ' ';
        out[pos++] = kHex[(buf[i] >> 4) & 0xfu];
        out[pos++] = kHex[buf[i] & 0xfu];
    }
    out[pos] = '\0';
}

static void bbLiveRec(BbBridgeState *st, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
static void bbLiveRec(BbBridgeState *st, const char *fmt, ...) {
    if (!st || !st->liveRing) return;
    uint32_t seq = __atomic_fetch_add(&st->liveHead, 1u, __ATOMIC_RELAXED);
    char *dst = st->liveRing + (seq % kBbLiveSlots) * kBbLiveLineLen;
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(dst, kBbLiveLineLen, fmt, ap);
    va_end(ap);
    dst[kBbLiveLineLen - 1u] = '\0';
}

static bool bbExtractQmiResult(const uint8_t *sdu, uint32_t sduLen, uint16_t *outRes, uint16_t *outErr) {
    if (!sdu || sduLen < 7u) return false;
    uint16_t tlvLen = bbRd16le(sdu + 5u);
    uint32_t avail = (7u + tlvLen <= sduLen) ? tlvLen : (sduLen - 7u);
    const uint8_t *p = sdu + 7u;
    uint32_t off = 0u;
    while (off + 3u <= avail) {
        uint8_t t = p[off];
        uint16_t l = bbRd16le(p + off + 1u);
        if (off + 3u + l > avail) break;
        if (t == 0x02u && l >= 4u) {
            if (outRes) *outRes = bbRd16le(p + off + 3u);
            if (outErr) *outErr = bbRd16le(p + off + 5u);
            return true;
        }
        off += 3u + l;
    }
    return false;
}

static void copyAsyncRef(OSAsyncReference64 dst, const IOExternalMethodArguments *args) {
    bzero(dst, sizeof(OSAsyncReference64));
    if (!args || !args->asyncReference) return;
    uint32_t n = args->asyncReferenceCount;
    if (n > 8u) n = 8u;
    for (uint32_t i = 0; i < n; ++i) dst[i] = args->asyncReference[i];
}

static void logUcCall(const char *tag, uint32_t callNum, uint32_t selector,
                      IOExternalMethodArguments *args, uint64_t inS0, uint64_t outS0) {
    BbBridgeState *st = __atomic_load_n(&gBb, __ATOMIC_ACQUIRE);
    if (!st || !st->logFn || callNum > 256u) return;
    char pn[32];
    bzero(pn, sizeof(pn));
    int pid = proc_selfpid();
    proc_name(pid, pn, (int)sizeof(pn));
    uint32_t inS  = args ? args->scalarInputCount : 0u;
    uint32_t outS = args ? args->scalarOutputCount : 0u;
    uint32_t inB  = args ? (uint32_t)args->structureInputSize : 0u;
    uint32_t outB = args ? (uint32_t)args->structureOutputSize : 0u;
    uint32_t async = (args && args->asyncWakePort != MACH_PORT_NULL) ? 1u : 0u;
    if (inS > 0u || outS > 0u) {
        st->logFn("[%s] UC#%u [%s:%d] sel=%u a=%u inS=%u(0x%llx) outS=%u(0x%llx) inB=%u outB=%u -> OK\n",
                  tag, callNum, pn[0] ? pn : "?", pid, selector, async,
                  inS, (unsigned long long)inS0, outS, (unsigned long long)outS0, inB, outB);
    } else {
        st->logFn("[%s] UC#%u [%s:%d] sel=%u a=%u inS=0 outS=0 inB=%u outB=%u -> OK\n",
                  tag, callNum, pn[0] ? pn : "?", pid, selector, async, inB, outB);
    }
}

static void zeroOutArgs(IOExternalMethodArguments *args) {
    if (!args) return;
    if (args->scalarOutput && args->scalarOutputCount > 0u) {
        bzero(args->scalarOutput, args->scalarOutputCount * sizeof(uint64_t));
    }
    if (args->structureOutput && args->structureOutputSize > 0u) {
        bzero(args->structureOutput, args->structureOutputSize);
    }
}

static const uint8_t *findTlv(const uint8_t *buf, uint32_t len, uint8_t wantType, uint16_t *outLen) {
    uint32_t off = 0u;
    while (off + 3u <= len) {
        uint8_t t = buf[off];
        uint16_t l = bbRd16le(buf + off + 1u);
        if (off + 3u + l > len) break;
        if (t == wantType) {
            if (outLen) *outLen = l;
            return buf + off + 3u;
        }
        off += 3u + l;
    }
    return nullptr;
}

static void bbRecordNas33_469(Diag469 &d, uint8_t subIdx, const uint8_t *tlvs, uint16_t tlvLen, uint16_t sduLen) {
    (void)sduLen;
    Nas33Sub469 &n = d.nas33[subIdx ? 1u : 0u];
    ++n.cnt;
    n.lastLen = tlvLen; n.modePref = 0u; n.hasMode = 0u;
    n.emg = n.netMode = n.dur = n.dom = n.usage = n.voiceDom = n.regRestr = 0xFFu;
    n.rawLen = (uint8_t)(tlvLen > 16u ? 16u : tlvLen);
    for (uint32_t k = 0u; k < 16u; ++k) n.rawHead[k] = (k < n.rawLen) ? tlvs[k] : 0u;
    uint16_t l = 0u;
    const uint8_t *v = findTlv(tlvs, tlvLen, 0x10u, &l); if (v && l >= 1u) n.emg = v[0];
    v = findTlv(tlvs, tlvLen, 0x11u, &l); if (v && l >= 2u) { n.modePref = (uint16_t)(v[0] | (v[1] << 8)); n.hasMode = 1u; }
    v = findTlv(tlvs, tlvLen, 0x16u, &l); if (v && l >= 1u) n.netMode = v[0];
    v = findTlv(tlvs, tlvLen, 0x17u, &l); if (v && l >= 1u) n.dur = v[0];
    v = findTlv(tlvs, tlvLen, 0x18u, &l); if (v && l >= 4u) n.dom = v[0];
    v = findTlv(tlvs, tlvLen, 0x1Fu, &l); if (v && l >= 4u) n.regRestr = v[0];
    v = findTlv(tlvs, tlvLen, 0x21u, &l); if (v && l >= 4u) n.usage = v[0];
    v = findTlv(tlvs, tlvLen, 0x23u, &l); if (v && l >= 4u) n.voiceDom = v[0];
}

static char bbLower469(uint8_t c) {
    return (char)((c >= 'A' && c <= 'Z') ? (c + 32u) : c);
}

static void bbRecordWds20_469(Diag469 &d, uint8_t subIdx, const uint8_t *tlvs, uint16_t tlvLen) {
    Wds20Sub469 &w = d.wds20[subIdx > 2u ? 0u : subIdx];
    ++w.cnt;
    w.lastProf = w.lastIpFam = w.lastCallType = 0xFFu;
    w.lastApnLen = 0u; w.lastApn[0] = '\0';
    uint16_t l = 0u;
    const uint8_t *v = findTlv(tlvs, tlvLen, 0x14u, &l);
    if (v) {
        w.lastApnLen = (uint8_t)(l > 255u ? 255u : l);
        const uint32_t cp = l > 16u ? 16u : l;
        for (uint32_t k = 0u; k < cp; ++k) {
            const uint8_t ch = v[k];
            const bool ok = (ch >= '0' && ch <= '9') || (ch >= 'A' && ch <= 'Z') || (ch >= 'a' && ch <= 'z') ||
                            ch == '.' || ch == '_' || ch == '-';
            w.lastApn[k] = ok ? (char)ch : '?';
        }
        w.lastApn[cp] = '\0';
        for (uint32_t k = 0u; k + 3u <= l; ++k) {
            if (bbLower469(v[k]) == 'i' && bbLower469(v[k + 1u]) == 'm' && bbLower469(v[k + 2u]) == 's') { ++w.imsCnt; break; }
        }
    }
    v = findTlv(tlvs, tlvLen, 0x19u, &l); if (v && l >= 1u) w.lastIpFam = v[0];
    v = findTlv(tlvs, tlvLen, 0x31u, &l); if (v && l >= 1u) w.lastProf = v[0];
    v = findTlv(tlvs, tlvLen, 0x35u, &l); if (v && l >= 1u) w.lastCallType = v[0];
}

static uint32_t appendTlv(uint8_t *buf, uint32_t off, uint32_t cap,
                          uint8_t type, const void *val, uint16_t vlen) {
    if (off + 3u + vlen > cap) return off;
    buf[off] = type;
    bbWr16le(buf + off + 1u, vlen);
    if (vlen > 0u && val) memcpy(buf + off + 3u, val, vlen);
    return off + 3u + vlen;
}

static uint32_t appendResultTlv(uint8_t *buf, uint32_t off, uint32_t cap,
                                uint16_t result, uint16_t err) {
    uint8_t v[4];
    bbWr16le(v + 0u, result);
    bbWr16le(v + 2u, err);
    return appendTlv(buf, off, cap, 0x02u, v, 4u);
}

// PERIDOT_F500_IMS_PDN: pure helpers (unit-tested on host via prepare-f500.py).
static inline uint8_t bbMapCcMuxToIpa500(uint8_t ccMux) {
    // F501: empirical CommCenter mapping is ccMux = pdp_unit + 1 (1..4 -> IPA mux 2..5, preserving en1=1).
    if (ccMux >= 1u && ccMux <= 4u) return (uint8_t)(ccMux + 1u);
    return ccMux;
}

static void bbSanitizeApn500(const uint8_t *src, uint32_t srcLen, char out[32]) {
    if (!out) return;
    const uint32_t cp = (src && srcLen > 0u) ? (srcLen > 31u ? 31u : srcLen) : 0u;
    for (uint32_t k = 0u; k < cp; ++k) {
        const uint8_t ch = src[k];
        const bool ok = (ch >= '0' && ch <= '9') || (ch >= 'A' && ch <= 'Z') ||
                        (ch >= 'a' && ch <= 'z') || ch == '.' || ch == '_' || ch == '-';
        out[k] = ok ? (char)ch : '?';
    }
    out[cp] = '\0';
}

static bool bbApnEqCi500(const char *a, const char *b) {
    if (!a || !b) return false;
    uint32_t i = 0u;
    while (a[i] && b[i]) {
        if (bbLower469((uint8_t)a[i]) != bbLower469((uint8_t)b[i])) return false;
        ++i;
    }
    return a[i] == '\0' && b[i] == '\0';
}

static bool bbApnHasIms500(const char *apn) {
    if (!apn) return false;
    for (uint32_t i = 0u; apn[i] != '\0'; ++i) {
        if (apn[i + 1u] == '\0' || apn[i + 2u] == '\0') break;
        if (bbLower469((uint8_t)apn[i]) == 'i' &&
            bbLower469((uint8_t)apn[i + 1u]) == 'm' &&
            bbLower469((uint8_t)apn[i + 2u]) == 's') {
            return true;
        }
    }
    return false;
}

static bool bbApnIsKnownData500(const char *apn) {
    if (!apn || apn[0] == '\0') return false;
    return bbApnEqCi500(apn, "3gnet") || bbApnEqCi500(apn, "ctnet") ||
           bbApnEqCi500(apn, "cmnet") || bbApnEqCi500(apn, "3gwap") ||
           bbApnEqCi500(apn, "cmwap") || bbApnEqCi500(apn, "ctwap") ||
           bbApnEqCi500(apn, "uninet") || bbApnEqCi500(apn, "uniwap") ||
           bbApnEqCi500(apn, "wonet");
}

static uint8_t bbClassifyWdsProfile500(ImsDiag500 &d, uint8_t prof, uint8_t ipFam, const char *apn) {
    if (prof >= 32u) return 0u;
    uint8_t cls = 0u;
    if (apn && apn[0] != '\0') {
        for (uint32_t k = 0u; k < 31u && apn[k] != '\0'; ++k) {
            d.profApn[prof][k] = apn[k];
            d.profApn[prof][k + 1u] = '\0';
        }
        if (bbApnHasIms500(apn)) {
            cls = 1u;
        } else {
            cls = 0u;
        }
    } else if (ipFam == 6u) {
        cls = 2u;
    } else {
        cls = 0u;
    }
    d.profIsIms[prof] = cls;
    return cls;
}

static bool bbShouldPassWds20_500(const ImsDiag500 &d, uint8_t /*ipFam*/, uint8_t prof, const char *apn) {
    if (apn && bbApnHasIms500(apn)) return true;
    if (apn && bbApnIsKnownData500(apn)) return false;
    if (prof < 32u && d.profIsIms[prof] != 0u) return true;
    return false;
}

static bool bbRewriteWdsBindMux500(const uint8_t *inSdu, uint32_t inLen,
                                   uint8_t *outSdu, uint32_t outCap, uint32_t *outLen,
                                   uint8_t *outCcMux, uint8_t *outIpaMux) {
    if (outLen)    *outLen    = 0u;
    if (outCcMux)  *outCcMux  = 0xFFu;
    if (outIpaMux) *outIpaMux = 0xFFu;
    if (!inSdu || !outSdu || inLen < 7u || outCap < 25u) return false;
    const uint16_t tlvLen = bbRd16le(inSdu + 5u);
    if (7u + tlvLen > inLen) return false;

    const uint8_t *tlvs = inSdu + 7u;
    uint16_t ml = 0u;
    const uint8_t *mv = findTlv(tlvs, tlvLen, 0x11u, &ml);
    if (!mv || ml < 1u) return false;

    const uint8_t ccMux  = mv[0];
    const uint8_t ipaMux = bbMapCcMuxToIpa500(ccMux);
    if (outCcMux)  *outCcMux  = ccMux;
    if (outIpaMux) *outIpaMux = ipaMux;

    // Copy 7B QMI SDU header, rebuild TLV 0x10 (ep_type=4 EMBEDDED, iface_id=1) + TLV 0x11 (ipaMux)
    memcpy(outSdu, inSdu, 7u);
    uint32_t off = 7u;
    uint8_t ep[8];
    ep[0] = 4u; ep[1] = 0u; ep[2] = 0u; ep[3] = 0u;
    ep[4] = 1u; ep[5] = 0u; ep[6] = 0u; ep[7] = 0u;
    if (off + 3u + 8u > outCap) return false;
    off = appendTlv(outSdu, off, outCap, 0x10u, ep, 8u);
    if (off + 3u + 1u > outCap) return false;
    off = appendTlv(outSdu, off, outCap, 0x11u, &ipaMux, 1u);

    // Preserve any other TLVs verbatim
    uint32_t p = 0u;
    while (p + 3u <= tlvLen) {
        const uint8_t t = tlvs[p];
        const uint16_t l = bbRd16le(tlvs + p + 1u);
        if (l > tlvLen - (p + 3u)) break;
        if (t != 0x10u && t != 0x11u) {
            if (off + 3u + l > outCap) return false;
            off = appendTlv(outSdu, off, outCap, t, tlvs + p + 3u, l);
        }
        p += 3u + l;
    }
    bbWr16le(outSdu + 5u, (uint16_t)(off - 7u));
    if (outLen) *outLen = off;
    return true;
}

static void bbInspectWdsRuntime500(const uint8_t *tlvs, uint16_t tlvLen,
                                   bool *hasV4, bool *hasV6, uint8_t *v6Len,
                                   bool *hasPcscf4, uint16_t *pcscf4Len,
                                   bool *hasPcscf6, uint16_t *pcscf6Len,
                                   uint32_t *mtuOut) {
    if (hasV4)     *hasV4     = false;
    if (hasV6)     *hasV6     = false;
    if (v6Len)     *v6Len     = 0u;
    if (hasPcscf4) *hasPcscf4 = false;
    if (pcscf4Len) *pcscf4Len = 0u;
    if (hasPcscf6) *hasPcscf6 = false;
    if (pcscf6Len) *pcscf6Len = 0u;
    if (mtuOut)    *mtuOut    = 0u;
    if (!tlvs || tlvLen < 3u) return;
    uint16_t l = 0u;
    const uint8_t *v = nullptr;
    v = findTlv(tlvs, tlvLen, 0x1Eu, &l);
    if (v && l >= 4u && hasV4) *hasV4 = true;
    v = findTlv(tlvs, tlvLen, 0x25u, &l);
    if (v && l >= 16u) {
        if (hasV6) *hasV6 = true;
        if (v6Len) *v6Len = (uint8_t)(l > 255u ? 255u : l);
    }
    v = findTlv(tlvs, tlvLen, 0x29u, &l);
    if (v && l >= 4u && mtuOut) {
        *mtuOut = (uint32_t)v[0] | ((uint32_t)v[1] << 8) | ((uint32_t)v[2] << 16) | ((uint32_t)v[3] << 24);
    }
    // F502: TLV 0x24 len=1B is PCSCF_ADDR_USING_PCO bool; require >=4B for IPv4 list (0x1C/0x24)
    // and >=16B for IPv6 list (0x23), plus 0x2C or fallback 0x2B FQDN list (>=4B).
    v = findTlv(tlvs, tlvLen, 0x1Cu, &l);
    if (!v || l < 4u) v = findTlv(tlvs, tlvLen, 0x24u, &l);
    if (v && l >= 4u) {
        if (hasPcscf4) *hasPcscf4 = true;
        if (pcscf4Len) *pcscf4Len = l;
    }
    v = findTlv(tlvs, tlvLen, 0x2Cu, &l);
    if (!v || l == 0u) v = findTlv(tlvs, tlvLen, 0x23u, &l);
    if (v && l >= 16u) {
        if (hasPcscf6) *hasPcscf6 = true;
        if (pcscf6Len) *pcscf6Len = l;
    } else {
        v = findTlv(tlvs, tlvLen, 0x2Bu, &l);
        if (v && l >= 4u) {
            if (hasPcscf6) *hasPcscf6 = true;
            if (pcscf6Len) *pcscf6Len = l;
        }
    }
}

// PERIDOT_F502_IMS_DAD: pure helpers (unit-tested on host via prepare-f502.py).
static bool bbIsGlobalIpv6DadAddr502(const uint8_t ip6[16]) {
    if (!ip6) return false;
    bool allZero = true;
    bool isLoopback = true;
    for (uint32_t i = 0u; i < 16u; ++i) {
        if (ip6[i] != 0u) allZero = false;
        if (i < 15u && ip6[i] != 0u) isLoopback = false;
    }
    if (allZero) return false;
    if (isLoopback && ip6[15] == 1u) return false;
    if (ip6[0] == 0xffu) return false;
    if (ip6[0] == 0xfeu && (ip6[1] & 0xc0u) == 0x80u) return false;
    return true;
}

static uint32_t bbBuildWdsDadCompleteInd502(uint16_t txn, const uint8_t ipv6[16],
                                            uint8_t prefixLen, uint8_t *outSdu,
                                            uint32_t outCap) {
    if (!ipv6 || !outSdu || outCap < 27u) return 0u;
    outSdu[0] = 0x04u; // QMI Indication
    bbWr16le(outSdu + 1u, txn);
    bbWr16le(outSdu + 3u, 0x5561u); // WdsDadCompleteInd
    bbWr16le(outSdu + 5u, 20u);     // TLV total length (3 + 17)
    outSdu[7] = 0x01u;              // TLV 0x01: IPv6 address + prefix length
    bbWr16le(outSdu + 8u, 17u);
    memcpy(outSdu + 10u, ipv6, 16u);
    outSdu[26] = prefixLen;
    return 27u;
}

// PERIDOT_F504_IMS_DAD_RT2D: extract 16B IPv6 + 1B prefix length from WDS 0x002D TLV 0x25.
static bool bbExtractWdsRuntimeIpv6_504(const uint8_t *tlvs, uint16_t tlvLen,
                                        uint8_t ip6Out[16], uint8_t *plenOut) {
    if (!tlvs || tlvLen < 3u || !ip6Out || !plenOut) return false;
    uint16_t l = 0u;
    const uint8_t *v = findTlv(tlvs, tlvLen, 0x25u, &l);
    if (!v || l < 17u) return false;
    uint8_t plen = v[16];
    if (plen == 0u || plen > 128u || !bbIsGlobalIpv6DadAddr502(v)) return false;
    memcpy(ip6Out, v, 16u);
    *plenOut = plen;
    return true;
}

// F451: Build QMI BSP 0xB00C indication with Gemini+5G flags, non-zero PRI versions
// (TLV 0x40/0x41 = 1.0.1) and optional dual-slot ICCID/IMSI TLVs verified against
// libCommCenterMCommandDrivers.dylib (0x2487b0424..0x2487b0800) & CommCenter (0x101a2e2b0..0x101a2e8c0):
//   0x40 (4B)  = Slot 1 ActivationPriVersion {u8 major=1, u8 minor=0, u16 release_le=1}
//   0x41 (4B)  = Slot 2 ActivationPriVersion {u8 major=1, u8 minor=0, u16 release_le=1}
//   0x42 (10B) = Slot 1 ICCID, 0x43 (8B) = Slot 1 IMSI
//   0x46 (10B) = Slot 2 ICCID, 0x47 (8B) = Slot 2 IMSI
// Non-zero 0x40/0x41 avoids CommCenter 0x101a2e874 ("Detected baseband PRI version 0.0.0, forcing push of PRI").
// F470: Build WDS START_NET(0x0020) CALL_FAILED + WDS_PKT_SRVC_STATUS_IND(0x0022 DISCONNECTED).
// Response uses Verbose Call End Reason type=1 (MobileIP) so startNetworkIfaceResult waits for 0x0022;
// Indication uses type=8 (EHRPD), reason=1 -> CSIError=1, errorType=2 (!= kErrorType3GPP),
// throttleType=0 (kThrottleTypeNetwork 30..600s backoff), preserving 5G/4G/LTE status bar icon.
static void bbBuildWdsGuard470(uint8_t cid, uint16_t txnId, uint16_t indTxn,
                               uint8_t wdsResp[32], uint8_t wdsInd[30]) {
    // 32B WDS 0x0020 RESPONSE: qlen=31, tlvLen=19
    wdsResp[0] = 0x01u; wdsResp[1] = 31u; wdsResp[2] = 0x00u;
    wdsResp[3] = 0x80u; wdsResp[4] = 0x01u; wdsResp[5] = cid;
    wdsResp[6] = 0x02u;
    bbWr16le(wdsResp + 7u, txnId);
    bbWr16le(wdsResp + 9u, 0x0020u);
    bbWr16le(wdsResp + 11u, 19u);
    // TLV 0x02: QMI_RESULT_FAILURE (1) / QMI_ERR_CALL_FAILED (0x000E)
    wdsResp[13] = 0x02u; wdsResp[14] = 0x04u; wdsResp[15] = 0x00u;
    wdsResp[16] = 0x01u; wdsResp[17] = 0x00u; wdsResp[18] = 0x0Eu; wdsResp[19] = 0x00u;
    // TLV 0x10: Call End Reason = 1 (UNSPECIFIED)
    wdsResp[20] = 0x10u; wdsResp[21] = 0x02u; wdsResp[22] = 0x00u;
    wdsResp[23] = 0x01u; wdsResp[24] = 0x00u;
    // TLV 0x11: Verbose Call End Reason type=1 (MobileIP), reason=1
    wdsResp[25] = 0x11u; wdsResp[26] = 0x04u; wdsResp[27] = 0x00u;
    wdsResp[28] = 0x01u; wdsResp[29] = 0x00u; wdsResp[30] = 0x01u; wdsResp[31] = 0x00u;

    // 30B WDS 0x0022 INDICATION: qlen=29, tlvLen=17
    wdsInd[0] = 0x01u; wdsInd[1] = 29u; wdsInd[2] = 0x00u;
    wdsInd[3] = 0x80u; wdsInd[4] = 0x01u; wdsInd[5] = cid;
    wdsInd[6] = 0x04u;
    bbWr16le(wdsInd + 7u, indTxn);
    bbWr16le(wdsInd + 9u, 0x0022u);
    bbWr16le(wdsInd + 11u, 17u);
    // TLV 0x01: Packet Data Connection Status = 1 (DISCONNECTED), reconfig_required = 0
    wdsInd[13] = 0x01u; wdsInd[14] = 0x02u; wdsInd[15] = 0x00u;
    wdsInd[16] = 0x01u; wdsInd[17] = 0x00u;
    // TLV 0x10: Call End Reason = 1 (UNSPECIFIED)
    wdsInd[18] = 0x10u; wdsInd[19] = 0x02u; wdsInd[20] = 0x00u;
    wdsInd[21] = 0x01u; wdsInd[22] = 0x00u;
    // TLV 0x11: Verbose Call End Reason type=8 (EHRPD), reason=1
    wdsInd[23] = 0x11u; wdsInd[24] = 0x04u; wdsInd[25] = 0x00u;
    wdsInd[26] = 0x08u; wdsInd[27] = 0x00u; wdsInd[28] = 0x01u; wdsInd[29] = 0x00u;
}

static uint32_t bbBuildBspB00cInd(uint8_t cid, uint16_t txnId,
                                  const bool hasIccid[2], const uint8_t iccid[2][10],
                                  const bool hasImsi[2],  const uint8_t imsi[2][8],
                                  uint8_t *out, uint32_t cap) {
    if (!out || cap < 144u) return 0u;
    uint32_t off = 13u; // QMUX(6) + QMI SDU(7)
    static const uint8_t kZero4[4] = { 0x00u, 0x00u, 0x00u, 0x00u };
    static const uint8_t kOne4[4]  = { 0x01u, 0x00u, 0x00u, 0x00u };
    static const uint8_t kProv4[4] = { 0x03u, 0x00u, 0x00u, 0x00u };
    static const uint8_t kOne1[1]  = { 0x01u };
    static const uint8_t kZero1[1] = { 0x00u };

    // Base 48B TLVs (identical to f446):
    off = appendTlv(out, off, cap, 0x01u, kZero4, 4u); // bsp::ActivationState::kActivated (0)
    off = appendTlv(out, off, cap, 0x14u, kOne4,  4u); // ActivationVersion = 1
    off = appendTlv(out, off, cap, 0x15u, kOne1,  1u); // valid range 1..2
    off = appendTlv(out, off, cap, 0x16u, kZero1, 1u);
    off = appendTlv(out, off, cap, 0x52u, kZero1, 1u); // ActivationMode = 0
    off = appendTlv(out, off, cap, 0x50u, kProv4, 4u); // Slot 1 provisioned (3 -> kProvisioned)
    off = appendTlv(out, off, cap, 0x51u, kProv4, 4u); // Slot 2 provisioned (3 -> kProvisioned)
    off = appendTlv(out, off, cap, 0x53u, kOne1,  1u); // Gemini DualSIM activation = 1
    off = appendTlv(out, off, cap, 0x54u, kOne1,  1u); // 5G activation = 1

    // F451: Non-zero PRI version 1.0.1 for Slot 1 & Slot 2 (4B: major=1, minor=0, release_le=1 < 1000)
    // so CommCenter does NOT treat baseband PRI as 0.0.0 and force a PRI push + reset loop.
    static const uint8_t kPriVer4[4] = { 0x01u, 0x00u, 0x01u, 0x00u };
    off = appendTlv(out, off, cap, 0x40u, kPriVer4, 4u); // ActivationPriVersionSlot1
    off = appendTlv(out, off, cap, 0x41u, kPriVer4, 4u); // ActivationPriVersionSlot2

    // Optional Slot 1 & Slot 2 ICCID/IMSI (enables kCarrier kSimBased -> RoamingHandler home=true)
    if (hasIccid && iccid && hasIccid[0]) {
        off = appendTlv(out, off, cap, 0x42u, iccid[0], 10u);
    }
    if (hasImsi && imsi && hasImsi[0]) {
        off = appendTlv(out, off, cap, 0x43u, imsi[0], 8u);
    }
    if (hasIccid && iccid && hasIccid[1]) {
        off = appendTlv(out, off, cap, 0x46u, iccid[1], 10u);
    }
    if (hasImsi && imsi && hasImsi[1]) {
        off = appendTlv(out, off, cap, 0x47u, imsi[1], 8u);
    }

    uint32_t tlvLen = off - 13u;
    out[0] = 0x01u;
    bbWr16le(out + 1u, (uint16_t)(off - 1u));
    out[3] = 0x80u;
    out[4] = kQmiSvcBsp;
    out[5] = cid;
    out[6] = 0x04u; // QMI_INDICATION
    bbWr16le(out + 7u, txnId);
    bbWr16le(out + 9u, 0xB00Cu);
    bbWr16le(out + 11u, (uint16_t)tlvLen);
    return off;
}

// PERIDOT_F503_IMS_MS52: Pure QMUX/QMI builders for virtual local svc=0x52 (Media Service).
// Confirmed via libIPTelephony.dylib ARM64 disassembly:
// - serviceBindReq (0x003E) & serviceInitializeReq (0x003F) check TLV 0x02 Result == 0/0.
// - serviceInitializeIndication (ctl=0x04, 0x003F) reads TLV 0x01 as 4B LE uint32_t status (0 = OK).
static uint32_t bbBuildMs52Resp503(uint8_t cid, uint16_t txnId, uint16_t msgId, uint8_t *out, uint32_t cap) {
    if (!out || cap < 20u) return 0u;
    out[0] = 0x01u;
    bbWr16le(out + 1u, 19u);
    out[3] = 0x80u;
    out[4] = kQmiSvcMs;
    out[5] = cid;
    out[6] = 0x02u; // QMI_RESPONSE
    bbWr16le(out + 7u, txnId);
    bbWr16le(out + 9u, msgId);
    bbWr16le(out + 11u, 7u);
    out[13] = 0x02u; // TLV 0x02: Result Code
    bbWr16le(out + 14u, 4u);
    out[16] = 0u; out[17] = 0u; out[18] = 0u; out[19] = 0u;
    return 20u;
}

static uint32_t bbBuildMs52InitInd503(uint8_t cid, uint16_t txnId, uint32_t status, uint8_t *out, uint32_t cap) {
    if (!out || cap < 20u) return 0u;
    out[0] = 0x01u;
    bbWr16le(out + 1u, 19u);
    out[3] = 0x80u;
    out[4] = kQmiSvcMs;
    out[5] = cid;
    out[6] = 0x04u; // QMI_INDICATION
    bbWr16le(out + 7u, txnId);
    bbWr16le(out + 9u, 0x003Fu); // SERVICE_INITIALIZE_IND
    bbWr16le(out + 11u, 7u);
    out[13] = 0x01u; // TLV 0x01: 4B LE uint32_t status
    bbWr16le(out + 14u, 4u);
    out[16] = (uint8_t)(status & 0xFFu);
    out[17] = (uint8_t)((status >> 8) & 0xFFu);
    out[18] = (uint8_t)((status >> 16) & 0xFFu);
    out[19] = (uint8_t)((status >> 24) & 0xFFu);
    return 20u;
}

// PERIDOT_F504_MS52_004F: QMI_INDICATION (ctl=0x04, msgId=0x004F) for uninitializeAllSessionsReq.
// Confirmed via libIPTelephony.dylib (0x20f13ad9c..0x20f13b05c):
// - TLV 0x01 = 4B LE uint32_t status (0 = OK), TLV 0x10 = 4B LE uint32_t apnType.
static uint32_t bbBuildMs52UninitAllInd504(uint8_t cid, uint16_t txnId, uint32_t status, uint32_t apnType,
                                           uint8_t *out, uint32_t cap) {
    if (!out || cap < 27u) return 0u;
    out[0] = 0x01u;
    bbWr16le(out + 1u, 26u);
    out[3] = 0x80u;
    out[4] = kQmiSvcMs;
    out[5] = cid;
    out[6] = 0x04u; // QMI_INDICATION
    bbWr16le(out + 7u, txnId);
    bbWr16le(out + 9u, 0x004Fu); // UNINITIALIZE_ALL_SESSIONS_IND
    bbWr16le(out + 11u, 14u);
    out[13] = 0x01u; // TLV 0x01: 4B LE uint32_t status
    bbWr16le(out + 14u, 4u);
    out[16] = (uint8_t)(status & 0xFFu);
    out[17] = (uint8_t)((status >> 8) & 0xFFu);
    out[18] = (uint8_t)((status >> 16) & 0xFFu);
    out[19] = (uint8_t)((status >> 24) & 0xFFu);
    out[20] = 0x10u; // TLV 0x10: 4B LE uint32_t apnType
    bbWr16le(out + 21u, 4u);
    out[23] = (uint8_t)(apnType & 0xFFu);
    out[24] = (uint8_t)((apnType >> 8) & 0xFFu);
    out[25] = (uint8_t)((apnType >> 16) & 0xFFu);
    out[26] = (uint8_t)((apnType >> 24) & 0xFFu);
    return 27u;
}

// PERIDOT_F505_MS52_CALL: QMI_INDICATION (ctl=0x04) builders for MS52 call session control.
// Confirmed via libIPTelephony.dylib ARM64 disassembly:
// - IND 0x0041 (handleSessionInitializeIndication): TLV 0x01 (4B LE status),
//   TLV 0x10 (1B qmiSessionId), TLV 0x11 (4B LE sessionId echoed from req TLV 0x12).
static uint32_t bbBuildMs52SessInitInd505(uint8_t cid, uint16_t txnId, uint32_t status,
                                           uint8_t qmiSessionId, uint32_t sessionId,
                                           uint8_t *out, uint32_t cap) {
    if (!out || cap < 31u) return 0u;
    out[0] = 0x01u;
    bbWr16le(out + 1u, 30u);
    out[3] = 0x80u;
    out[4] = kQmiSvcMs;
    out[5] = cid;
    out[6] = 0x04u; // QMI_INDICATION
    bbWr16le(out + 7u, txnId);
    bbWr16le(out + 9u, 0x0041u); // SESSION_INITIALIZE_IND
    bbWr16le(out + 11u, 18u);
    out[13] = 0x01u; // TLV 0x01: 4B LE uint32_t status
    bbWr16le(out + 14u, 4u);
    out[16] = (uint8_t)(status & 0xFFu);
    out[17] = (uint8_t)((status >> 8) & 0xFFu);
    out[18] = (uint8_t)((status >> 16) & 0xFFu);
    out[19] = (uint8_t)((status >> 24) & 0xFFu);
    out[20] = 0x10u; // TLV 0x10: 1B uint8_t qmiSessionId
    bbWr16le(out + 21u, 1u);
    out[23] = qmiSessionId;
    out[24] = 0x11u; // TLV 0x11: 4B LE uint32_t sessionId
    bbWr16le(out + 25u, 4u);
    out[27] = (uint8_t)(sessionId & 0xFFu);
    out[28] = (uint8_t)((sessionId >> 8) & 0xFFu);
    out[29] = (uint8_t)((sessionId >> 16) & 0xFFu);
    out[30] = (uint8_t)((sessionId >> 24) & 0xFFu);
    return 31u;
}

// - IND 0x0042 (handleSessionUninitializeIndication) & IND 0x0043 (handleSessionConfigureIndication):
//   TLV 0x01 (4B LE status), TLV 0x02 (1B qmiSessionId echoed from req TLV 0x01).
static uint32_t bbBuildMs52SessIdInd505(uint8_t cid, uint16_t txnId, uint16_t msgId, uint32_t status,
                                         uint8_t qmiSessionId, uint8_t *out, uint32_t cap) {
    if (!out || cap < 24u) return 0u;
    out[0] = 0x01u;
    bbWr16le(out + 1u, 23u);
    out[3] = 0x80u;
    out[4] = kQmiSvcMs;
    out[5] = cid;
    out[6] = 0x04u; // QMI_INDICATION
    bbWr16le(out + 7u, txnId);
    bbWr16le(out + 9u, msgId);
    bbWr16le(out + 11u, 11u);
    out[13] = 0x01u; // TLV 0x01: 4B LE uint32_t status
    bbWr16le(out + 14u, 4u);
    out[16] = (uint8_t)(status & 0xFFu);
    out[17] = (uint8_t)((status >> 8) & 0xFFu);
    out[18] = (uint8_t)((status >> 16) & 0xFFu);
    out[19] = (uint8_t)((status >> 24) & 0xFFu);
    out[20] = 0x02u; // TLV 0x02: 1B uint8_t qmiSessionId
    bbWr16le(out + 21u, 1u);
    out[23] = qmiSessionId;
    return 24u;
}

// F471: Extended Card Status TLV tag differs between UIM 0x002F resp (0x13)
// and UIM 0x0032 STATUS_CHANGE_IND (0x12).
static uint8_t uimExtCardStatusTag471(uint16_t mid) {
    return (mid == 0x0032u) ? 0x12u : 0x13u;
}

// F454: index cached identities by physical slot, not provisioning order.
struct CardMap454 { uint8_t gw[2], present; };
static bool readMap454(const uint8_t *v, unsigned n, bool ext, CardMap454 &out) {
    CardMap454 m = {{255,255},0};
    if (!v || n < 3) return false;
    unsigned count = ext ? v[0] : 2u, p = ext ? 1u : 0u;
    if (count > 16 || p + 2*count >= n) return false;
    for (unsigned j=0; j<count && j<2; ++j) {
        unsigned off = ext ? 1+2*j : 4*j;
        if (off+2>n) return false;
        if (v[off]!=255 && v[off+1]<2) m.gw[j]=v[off+1];
    }
    if (ext) { p+=2*count; unsigned cdma=v[p++]; if (cdma>16) return false; p+=2*cdma; }
    else p=8;
    if (p>=n) return false;
    unsigned cards=v[p++]; if (cards>8) return false;
    for (unsigned c=0; c<cards; ++c) {
        if (p+6>n) return false;
        if (c<2 && v[p]==1) m.present |= (1u<<c);
        unsigned apps=v[p+5]; p+=6;
        for (unsigned j=0; j<apps; ++j) {
            if (p+14>n) return false;
            p+=14+v[p+6]; if (p>n) return false;
        }
    }
    if (m.gw[0]<2 && m.gw[0]==m.gw[1]) return false;
    out=m; return true;
}
// F456: one CID may exist on multiple QMUX ports. Caller holds qmuxLock.
static bool same456(const UimPendReq &p,uint32_t port,uint8_t cid,uint16_t txn) {
    return p.inUse && p.port456==port && p.cid==cid && p.txnId==txn;
}
static void release456(BbBridgeState *st,uint32_t i) {
    const uint32_t port=kQmuxBasePort+i;
    if (st->clients[i].svc==11u) for (auto &p:st->uimPend) if (p.port456==port) p.inUse=false;
    if (st->ddsPort456==port) { st->ddsTarget=0; st->ddsPort456=0; }
    st->clients[i].bindPending456=false; st->clients[i].bound456=0;
}
static unsigned sub456(const uint8_t *tlvs,uint16_t n) {
    uint16_t len=0; const uint8_t *v=findTlv(tlvs,n,1,&len);
    return v && len==4 && (v[0]==1 || v[0]==2) && !(v[1]|v[2]|v[3]) ? v[0] : 0u;
}
static void reply456(QmuxClientSlot &c,Route456 &r,uint16_t txn,bool good,unsigned err) {
    if (!c.bindPending456 || c.bindTxn456!=txn) { ++r.stale; return; }
    c.bindPending456=false; c.bound456=good ? c.target456 : 0u;
    if (good) ++r.ok[c.bound456]; else { ++r.bindFail; r.lastError=err; }
}
static bool matchDds456(const BbBridgeState *st,uint32_t port,uint8_t cid,uint16_t txn) {
    return st->ddsTarget && st->ddsPort456==port && st->ddsCid==cid && st->ddsTxn==txn;
}
static void observe456(Route456 &r,unsigned i,uint16_t mid,const uint8_t *v,uint16_t n) {
    uint16_t l=0; if (i>=2) return;
    if (mid==0x24u) {
        const uint8_t *p=findTlv(v,n,1,&l);
        if (!p || l<5u || 5u+p[4]>l) return;
        ++r.reports[i]; r.reg[i]=p[0]; r.ps[i]=p[2]; r.rat[i]=p[4] ? p[5] : 0u;
    } else if (mid==0x4du || mid==0x4eu) {
        const uint8_t nrTag=(mid==0x4du) ? 0x4au : 0x4cu;
        const uint8_t *p=findTlv(v,n,0x14,&l);
        r.lte[i]=p && l ? p[0] : 255u;
        p=findTlv(v,n,nrTag,&l); r.nr[i]=p && l ? p[0] : 255u; ++r.sys[i];
    }
}
// F455: expose only complete identity pairs. Caller holds qmuxLock.
static unsigned complete455(const BbBridgeState *st) {
    unsigned mask=0;
    for (unsigned i=0;i<2;++i) if (st->hasBspIccid[i] && st->hasBspImsi[i]) mask|=1u<<i;
    return mask & (st->mapKnown ? st->presentMask : 3u);
}
static bool mayPublish455(unsigned present, unsigned ready, bool expired) {
    return ready && (expired || ready==present);
}
// F462 diagnostic: delay the first complete identity for a card alone in
// physical slot 2. Keep the deadline across provisioning (GW) remaps.
static bool deferSlot2Identity462(const BbBridgeState *st, unsigned present) {
    return present == 2u && !st->slot2Published462;
}

static bool waitSlot2Identity462(BbBridgeState *st, uint64_t now, bool &started) {
    started = st->slot2PublishAt462 == 0;
    if (started) st->slot2PublishAt462 = now + 15000000000ull;
    return now < st->slot2PublishAt462;
}

static void resetSlot2Identity462(BbBridgeState *st, unsigned present) {
    if (!st->mapKnown || st->presentMask != present) {
        st->slot2PublishAt462 = 0;
        st->slot2Published462 = false;
    }
}

static void queueIds455(BbBridgeState *st) {
    __atomic_store_n(&st->idsPending455,1u,__ATOMIC_RELEASE);
}
static void clearId454(BbBridgeState *st,unsigned s) {
    st->idsDue455=0; st->published455 &= ~(1u<<s);
    ++st->idEpoch[s];
    st->hasBspIccid[s]=st->hasBspImsi[s]=st->bspIndSentWithSim[s]=false;
    memset(st->bspIccid[s],0,10); memset(st->bspImsi[s],0,8);
    for (auto &p: st->uimPend) if (p.slotIdx==s) p.inUse=false;
}
static inline uint64_t bbMonoNs463(void) {
    uint64_t ns = 0u;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns;
}

static inline int64_t deltaUs463(uint64_t nowNs, uint64_t refNs) {
    if (!refNs || nowNs < refNs) return -1;
    return static_cast<int64_t>((nowNs - refNs) / 1000ull);
}

static inline uint8_t packSimMask463(unsigned present, unsigned ready, unsigned sent, unsigned pushes) {
    return static_cast<uint8_t>(((present & 3u) << 6) | ((ready & 3u) << 4) |
                                ((sent & 3u) << 2) | (pushes & 3u));
}

static void pushEvt463(Diag463 &d, uint64_t nowNs, uint8_t kind, uint16_t svc,
                       uint16_t msgId, uint16_t sduLen, uint16_t aux,
                       uint8_t simMask, uint8_t gw0, uint8_t gw1) {
    BspEvt463 &e = d.liveEvts[d.evtHead % 16u];
    e.monoNs  = nowNs;
    e.svc     = svc;
    e.msgId   = msgId;
    e.sduLen  = sduLen;
    e.aux     = aux;
    e.kind    = kind;
    e.simMask = simMask;
    e.gw0     = gw0;
    e.gw1     = gw1;
    d.evtHead++;
}

static void recordBspEvtLocked463(BbBridgeState *st, uint64_t nowNs, uint8_t kind,
                                  uint16_t svc, uint16_t msgId, uint16_t sduLen, uint16_t aux) {
    const unsigned present = st->mapKnown ? st->presentMask : 0u;
    const unsigned ready   = complete455(st);
    const uint8_t mask = packSimMask463(present, ready, st->published455, st->pushCount455);
    pushEvt463(st->diag463, nowNs, kind, svc, msgId, sduLen, aux, mask, st->gwSlot[0], st->gwSlot[1]);
}

// F464: BSP 0xA000 == QMI BSP SendFile. TLV 0x01 value = {fileType, flags, segNum_le16, totalSeg_le16, data...}.
static bool parseBspA000Req464(const uint8_t *sdu, uint32_t sduLen, BspA000Req464 &out) {
    if (!sdu || sduLen < 7u) return false;
    const uint32_t declLen = bbRd16le(sdu + 5u);
    if (declLen > sduLen - 7u) return false;
    uint16_t vLen = 0u;
    const uint8_t *v = findTlv(sdu + 7u, declLen, 0x01u, &vLen);
    if (!v || vLen < 6u) return false;
    const uint16_t segNum = bbRd16le(v + 2u);
    const uint16_t totalSeg = bbRd16le(v + 4u);
    if (totalSeg == 0u || segNum >= totalSeg) return false;
    out.fileType = v[0];
    out.flags = v[1];
    out.segNum = segNum;
    out.totalSeg = totalSeg;
    out.chunkLen = (uint16_t)(vLen - 6u);
    uint16_t slotLen = 0u;
    const uint8_t *slotV = findTlv(sdu + 7u, declLen, 0x11u, &slotLen);
    out.hasSlot = (slotV != nullptr && slotLen == 1u);
    out.slot0 = out.hasSlot ? slotV[0] : 0u;
    return true;
}

static uint32_t buildBspA000Resp464(uint8_t cid, uint16_t txnId, bool parsed, uint16_t segNum, uint16_t totalSeg,
                                    uint8_t *out, uint32_t cap, uint16_t *outErr) {
    if (!out || cap < 25u) return 0u;
    const bool more = parsed && ((uint32_t)segNum + 1u < (uint32_t)totalSeg);
    const uint32_t total = more ? 25u : 20u;
    out[0] = 0x01u;
    bbWr16le(out + 1u, (uint16_t)(total - 1u));
    out[3] = 0x80u;
    out[4] = kQmiSvcBsp;
    out[5] = cid;
    out[6] = 0x02u; // QMI_RESPONSE
    bbWr16le(out + 7u, txnId);
    bbWr16le(out + 9u, 0xA000u);
    bbWr16le(out + 11u, (uint16_t)(total - 13u));
    out[13] = 0x02u;
    bbWr16le(out + 14u, 4u);
    if (parsed) {
        out[16] = 0u; out[17] = 0u; out[18] = 0u; out[19] = 0u;
        if (outErr) *outErr = 0u;
        if (more) {
            out[20] = 0x40u;
            bbWr16le(out + 21u, 2u);
            bbWr16le(out + 23u, (uint16_t)(segNum + 1u));
        }
    } else {
        out[16] = 0x01u; out[17] = 0x00u; out[18] = 0x30u; out[19] = 0x00u;
        if (outErr) *outErr = 0x0030u;
    }
    return total;
}

// F465: BSP 0xA001 == QMI BSP FileTransferComplete indication.
// Mandatory TLV 0x01 = {uint8 fileType, uint8 result (0=success)}.
// Optional  TLV 0x10 = {uint8 slot0Based (0=Slot1, 1=Slot2)}.
static uint32_t buildBspA001Ind465(uint8_t cid, uint16_t indTxn, uint8_t fileType, uint8_t result,
                                   bool hasSlot, uint8_t slot0, uint8_t *out, uint32_t cap) {
    const uint32_t total = hasSlot ? 22u : 18u;
    if (!out || cap < total) return 0u;
    out[0] = 0x01u;
    bbWr16le(out + 1u, (uint16_t)(total - 1u));
    out[3] = 0x80u;
    out[4] = kQmiSvcBsp;
    out[5] = cid;
    out[6] = 0x04u; // QMI_INDICATION
    bbWr16le(out + 7u, indTxn);
    bbWr16le(out + 9u, 0xA001u);
    bbWr16le(out + 11u, (uint16_t)(total - 13u));
    out[13] = 0x01u;
    bbWr16le(out + 14u, 2u);
    out[16] = fileType;
    out[17] = result;
    if (hasSlot) {
        out[18] = 0x10u;
        bbWr16le(out + 19u, 1u);
        out[21] = slot0;
    }
    return total;
}

static void captureBspTlvShape463(Diag463 &d, uint16_t msgId, const uint8_t *sdu, uint32_t sduLen) {
    int slot = -1;
    for (int i = 0; i < 12; ++i) {
        if (d.shapes[i].used && d.shapes[i].msgId == msgId) {
            d.shapes[i].count++;
            return;
        }
        if (slot < 0 && !d.shapes[i].used) slot = i;
    }
    if (slot < 0) return;

    BspMsgShape463 &sh = d.shapes[slot];
    bzero(&sh, sizeof(sh));
    sh.used = true;
    sh.msgId = msgId;
    sh.firstSduLen = (sduLen > 0xFFFFu) ? 0xFFFFu : static_cast<uint16_t>(sduLen);
    sh.count = 1u;
    if (!sdu || sduLen < 7u) {
        sh.malformed = 1u;
        return;
    }
    uint16_t declLen = bbRd16le(sdu + 5u);
    uint32_t avail = sduLen - 7u;
    if (declLen > avail) {
        sh.malformed = 1u;
    } else {
        avail = declLen;
    }
    const uint8_t *p = sdu + 7u;
    uint32_t off = 0u;
    while (off + 3u <= avail) {
        uint8_t t = p[off];
        uint16_t l = bbRd16le(p + off + 1u);
        if (off + 3u + l > avail) {
            sh.malformed = 1u;
            break;
        }
        const uint8_t *v = p + off + 3u;
        if (sh.tlvStored < 8u) {
            BspTlvItem463 &it = sh.items[sh.tlvStored++];
            it.type = t;
            it.len  = l;
            if (l == 0u) {
                it.valKind = 0u;
                it.preview = 0u;
            } else if (l <= 4u) {
                it.valKind = 1u;
                uint32_t acc = 0u;
                for (uint16_t b = 0u; b < l; ++b) {
                    acc |= (static_cast<uint32_t>(v[b]) << (8u * b));
                }
                it.preview = acc;
            } else {
                it.valKind = 2u;
                it.preview = (static_cast<uint32_t>(v[0]) << 8) | static_cast<uint32_t>(v[1]);
            }
        }
        sh.tlvTotal++;
        off += 3u + l;
    }
    if (off != avail) sh.malformed = 1u;
}

static void freezeResetSnap463(Diag463 &d, uint64_t nowNs, int32_t pid, uint32_t selector,
                               uint32_t inSCnt, uint32_t inBLen, uint64_t inS0,
                               uint32_t abState752, uint8_t present, uint8_t ready,
                               uint8_t sent, uint8_t pushes, uint8_t gw0, uint8_t gw1,
                               uint32_t b00cCnt, uint32_t a000Cnt, uint32_t b001Cnt,
                               const FirstResetSnap463 *btIn, FirstResetSnap463 *outLogged) {
    uint32_t seq = __atomic_add_fetch(&d.totalSel06, 1u, __ATOMIC_RELAXED);
    pushEvt463(d, nowNs, kEvt463AbReset, 0xAB00u, static_cast<uint16_t>(selector),
               static_cast<uint16_t>(inBLen > 0xFFFFu ? 0xFFFFu : inBLen),
               static_cast<uint16_t>(inS0 & 0xFFFFu),
               packSimMask463(present, ready, sent, pushes), gw0, gw1);
    if (!d.frozenDone) {
        d.frozenDone = true;
        d.frozenHead = d.evtHead;
        d.frozenCnt  = (d.evtHead < 16u) ? d.evtHead : 16u;
        memcpy(d.frozenEvts, d.liveEvts, sizeof(d.frozenEvts));
    }
    if (seq <= 2u) {
        FirstResetSnap463 &s = d.snaps[seq - 1u];
        bzero(&s, sizeof(s));
        if (btIn) {
            s.slide    = btIn->slide;
            s.unslidPc = btIn->unslidPc;
            s.unslidLr = btIn->unslidLr;
            s.nframes  = btIn->nframes;
            memcpy(s.unslidBt, btIn->unslidBt, sizeof(s.unslidBt));
        }
        s.valid      = true;
        s.seq        = seq;
        s.monoNs     = nowNs;
        s.pid        = pid;
        s.selector   = selector;
        s.inSCnt     = inSCnt;
        s.inBLen     = inBLen;
        s.inS0       = inS0;
        s.abState752 = abState752;
        s.present    = present;
        s.ready      = ready;
        s.sent       = sent;
        s.pushes     = pushes;
        s.gw0        = gw0;
        s.gw1        = gw1;
        s.b00cCnt    = b00cCnt;
        s.a000Cnt    = a000Cnt;
        s.b001Cnt    = b001Cnt;
        s.dtHoldUs   = deltaUs463(nowNs, d.holdNs);
        s.dtRelUs    = deltaUs463(nowNs, d.releaseNs);
        s.dtB00cUs   = deltaUs463(nowNs, d.firstFullB00cNs);
        s.dtA000Us   = deltaUs463(nowNs, d.lastA000Ns);
        s.dtE001Us   = deltaUs463(nowNs, d.lastE001Ns);
        s.dtB001Us   = deltaUs463(nowNs, d.lastB001Ns);
        if (outLogged) *outLogged = s;
    } else if (outLogged) {
        bzero(outLogged, sizeof(*outLogged));
    }
}

static void updateMap454(BbBridgeState *st,const uint8_t *sdu,unsigned len) {
    unsigned n=bbRd16le(sdu+5); if (n+7>len) return;
    const uint16_t mid=bbRd16le(sdu+3);
    const uint8_t extTag=uimExtCardStatusTag471(mid);
    CardMap454 m{}; uint16_t l=0;
    const uint8_t *v=findTlv(sdu+7,n,extTag,&l);
    if (!readMap454(v,l,true,m)) {
        v=findTlv(sdu+7,n,0x10,&l); if (!readMap454(v,l,false,m)) return;
    }
    IOLockLock(st->qmuxLock);
    if (mid==0x0032u) ++st->uim0032Parsed471;
    bool remap=st->mapKnown && (st->gwSlot[0]!=m.gw[0] || st->gwSlot[1]!=m.gw[1]);
    bool changed=remap || !st->mapKnown || st->presentMask!=m.present;
    if (changed) {
        st->idsDue455=0; queueIds455(st);
        for (auto &p : st->uimPend) {
            if (p.inUse && p.singleCardGw) p.inUse = false;
        }
        st->ddsPort456=0;
        for (auto &c:st->clients) { c.bindPending456=false; c.bound456=0; }
        for (unsigned i=0;i<2;++i) {
            st->route456.reports[i]=st->route456.sys[i]=0;
            st->route456.reg[i]=st->route456.ps[i]=st->route456.rat[i]=255;
            st->route456.lte[i]=st->route456.nr[i]=255;
        }
        st->ddsTarget=0; __atomic_store_n(&st->ddsAck,0u,__ATOMIC_RELEASE);
        __atomic_add_fetch(&st->ddsSeq455,1u,__ATOMIC_RELEASE);
    }
    for (unsigned i=0;i<2;++i) {
        if (remap || !(m.present & (1u<<i)) || (!st->mapKnown && m.gw[i]<2 && m.gw[i]!=i)) clearId454(st,i);
        st->gwSlot[i]=m.gw[i];
    }
    resetSlot2Identity462(st, m.present);
    st->mapKnown=true; st->presentMask=m.present;
    if (changed) {
        recordBspEvtLocked463(st, bbMonoNs463(), kEvt463UimMap, 11u, bbRd16le(sdu + 3u),
                              (uint16_t)(len > 0xFFFFu ? 0xFFFFu : len), (uint16_t)m.present);
    }
    IOLockUnlock(st->qmuxLock);
    if (changed && st->logFn) st->logFn("[q] F454 UIM mask=%u GW=%u/%u (zero-based,255=none)\n",(unsigned)m.present,(unsigned)m.gw[0],(unsigned)m.gw[1]);
}
static bool bbParseUimReadTransparentReq(const uint8_t *sdu, uint32_t sduLen,
                                         uint16_t *outFid, uint8_t *outSlot,
                                         bool *outSingleCardGw, const BbBridgeState *st) {
    if (!sdu || sduLen < 7u || !outFid || !outSlot || !outSingleCardGw) return false;
    uint16_t tlvLen = bbRd16le(sdu + 5u);
    if (7u + tlvLen > sduLen) return false;
    const uint8_t *tlvs = sdu + 7u;
    uint16_t sl = 0u;
    const uint8_t *sv = findTlv(tlvs, tlvLen, 0x01u, &sl);
    if (!sv || sl < 1u) return false;
    uint8_t slotIdx = 0u;
    bool singleCardGw = false;
    if (sv[0] == 0u || sv[0] == 2u) {
        const unsigned sub = sv[0] / 2u;
        slotIdx = st->mapKnown ? st->gwSlot[sub] : static_cast<uint8_t>(sub);
        // The modem accepts AID-less secondary GW identity reads for the sole
        // present card even when only the primary GW mapping is provisioned.
        const uint8_t primary = st->gwSlot[0];
        if (st->mapKnown && sub == 1u && slotIdx == 255u && sl == 2u && sv[1] == 0u &&
            primary < 2u && st->presentMask == (1u << primary)) {
            slotIdx = primary;
            singleCardGw = true;
        }
    } else if (sv[0]==6 || sv[0]==7) slotIdx=sv[0]-6;
    else return false;
    if (slotIdx>1 || (st->mapKnown && !(st->presentMask & (1u<<slotIdx)))) return false;
    uint16_t fl = 0u;
    const uint8_t *fv = findTlv(tlvs, tlvLen, 0x02u, &fl);
    if (!fv || fl < 2u) return false;
    uint16_t fid = bbRd16le(fv);
    if (fid != 0x2FE2u && fid != 0x6F07u) return false;
    *outFid = fid;
    *outSlot = slotIdx;
    *outSingleCardGw = singleCardGw;
    return true;
}

static bool bbSniffUimReadTransparentResp(const uint8_t *sdu, uint32_t sduLen,
                                          uint16_t fid, uint8_t outBuf[10], bool *isIccid) {
    if (!sdu || sduLen < 7u || !outBuf || !isIccid) return false;
    uint16_t tlvLen = bbRd16le(sdu + 5u);
    if (7u + tlvLen > sduLen) return false;
    uint16_t rl = 0u;
    const uint8_t *rv = findTlv(sdu + 7u, tlvLen, 0x11u, &rl);
    if (!rv || rl < 2u) return false;
    uint16_t rawLen = bbRd16le(rv);
    if (rawLen == 0u || (uint32_t)rawLen + 2u > rl) return false;
    const uint8_t *raw = rv + 2u;

    if (fid == 0x2FE2u) {
        // EF_ICCID: 9..10B nibble-swapped BCD -> 10B MSB-first BCD, padded with 0xFF
        if (rawLen < 9u || rawLen > 10u) return false;
        memset(outBuf, 0xFF, 10u);
        for (uint16_t i = 0u; i < rawLen; ++i) {
            uint8_t b = raw[i];
            outBuf[i] = (uint8_t)(((b & 0x0Fu) << 4) | ((b >> 4) & 0x0Fu));
        }
        if (outBuf[0] != 0x89u) return false;
        *isIccid = true;
        return true;
    }

    if (fid == 0x6F07u) {
        // EF_IMSI (3GPP TS 31.102): raw[0]=length(<=8), raw[1]>>4=digit1, raw[2..n]=lo,hi digits
        if (rawLen < 2u) return false;
        uint8_t nBytes = raw[0];
        if (nBytes < 2u || nBytes > 8u || (uint32_t)nBytes + 1u > rawLen) return false;
        uint8_t digits[16];
        uint32_t dcnt = 0u;
        uint8_t d0 = (uint8_t)((raw[1] >> 4) & 0x0Fu);
        if (d0 > 9u) return false;
        digits[dcnt++] = d0;
        for (uint8_t i = 2u; i <= nBytes && dcnt < 16u; ++i) {
            uint8_t lo = (uint8_t)(raw[i] & 0x0Fu);
            if (lo > 9u) break;
            digits[dcnt++] = lo;
            if (dcnt >= 16u) break;
            uint8_t hi = (uint8_t)((raw[i] >> 4) & 0x0Fu);
            if (hi > 9u) break;
            digits[dcnt++] = hi;
        }
        if (dcnt < 14u || dcnt > 16u) return false;
        memset(outBuf, 0xFF, 10u);
        for (uint32_t i = 0u; i < 8u; ++i) {
            uint8_t hi = (i * 2u < dcnt) ? digits[i * 2u] : 0x0Fu;
            uint8_t lo = (i * 2u + 1u < dcnt) ? digits[i * 2u + 1u] : 0x0Fu;
            outBuf[i] = (uint8_t)((hi << 4) | lo);
        }
        *isIccid = false;
        return true;
    }

    return false;
}

} // namespace
extern "C" unsigned peridot_dds_ack454(void) {
    BbBridgeState *st=__atomic_load_n(&gBb,__ATOMIC_ACQUIRE);
    return st ? __atomic_load_n(&st->ddsAck,__ATOMIC_ACQUIRE) : 0u;
}
extern "C" unsigned peridot_dds_seq455(void) {
    BbBridgeState *st=__atomic_load_n(&gBb,__ATOMIC_ACQUIRE);
    return st ? __atomic_load_n(&st->ddsSeq455,__ATOMIC_ACQUIRE) : 0u;
}

/* ---- AppleIPAppender IOService + AppleIPAppenderUserClient (ApplePDPHelper backend) ---- */
class AppleIPAppender : public IOService {
    OSDeclareDefaultStructors(AppleIPAppender)
public:
    bool start(IOService *provider) override {
        if (!IOService::start(provider)) return false;
        setProperty("IOClass", "AppleIPAppender");
        setProperty("IOUserClientClass", "AppleIPAppenderUserClient");
        setProperty("NativeSandboxGrantProcess", "*");
        registerService();
        return true;
    }
};
OSDefineMetaClassAndStructors(AppleIPAppender, IOService)

class AppleIPAppenderUserClient : public IOUserClient {
    OSDeclareDefaultStructors(AppleIPAppenderUserClient)
private:
    AppleIPAppender *owner;
public:
    bool initWithTask(task_t owningTask, void *securityToken, UInt32 type,
                      OSDictionary *properties) override {
        if (!IOUserClient::initWithTask(owningTask, securityToken, type, properties)) {
            return false;
        }
        owner = nullptr;
        return true;
    }

    bool start(IOService *provider) override {
        if (!IOUserClient::start(provider)) return false;
        owner = OSDynamicCast(AppleIPAppender, provider);
        if (!owner) return false;
        owner->retain();
        BbBridgeState *st = __atomic_load_n(&gBb, __ATOMIC_ACQUIRE);
        if (st) {
            uint32_t n = __atomic_add_fetch(&st->ipAppOpens, 1u, __ATOMIC_RELAXED);
            if (st->logFn && n <= 24u) {
                char pn[32]; bzero(pn, sizeof(pn));
                int pid = proc_selfpid();
                proc_name(pid, pn, (int)sizeof(pn));
                st->logFn("[bb-ipapp] AppleIPAppenderUserClient opened #%u by [%s:%d]\n",
                          n, pn[0] ? pn : "?", pid);
            }
        }
        return true;
    }

    IOReturn clientClose(void) override {
        if (owner) { owner->release(); owner = nullptr; }
        terminate();
        return kIOReturnSuccess;
    }

    IOReturn clientDied(void) override { return clientClose(); }

    IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *args,
                            IOExternalMethodDispatch * /*dispatch*/,
                            OSObject * /*target*/, void * /*reference*/) override {
        uint64_t inS0 = (args && args->scalarInput && args->scalarInputCount > 0u) ? args->scalarInput[0] : 0u;
        zeroOutArgs(args);
        uint64_t outS0 = (args && args->scalarOutput && args->scalarOutputCount > 0u) ? args->scalarOutput[0] : 0u;
        BbBridgeState *st = __atomic_load_n(&gBb, __ATOMIC_ACQUIRE);
        if (st) {
            uint32_t n = __atomic_add_fetch(&st->ipAppCalls, 1u, __ATOMIC_RELAXED);
            logUcCall("bb-ipapp", n, selector, args, inS0, outS0);
        }
        return kIOReturnSuccess;
    }
};
OSDefineMetaClassAndStructors(AppleIPAppenderUserClient, IOUserClient)

/* ---- AppleBaseband IOService + AppleBasebandUserClient (/baseband DT & control) ---- */
class AppleBaseband : public IOService {
    OSDeclareDefaultStructors(AppleBaseband)
public:
    bool start(IOService *provider) override {
        if (!IOService::start(provider)) return false;
        setProperty("IOClass", "AppleBaseband");
        setProperty("IOUserClientClass", "AppleBasebandUserClient");
        setProperty("NativeSandboxGrantProcess", "*");
        // Phase 3C-3d: registerService() deferred to peridot_baseband_publish_pci() so
        // AppleBaseband + ApplePPM + PCIControl + qmux1/2 publish atomically with latePublished=1.
        return true;
    }
};
OSDefineMetaClassAndStructors(AppleBaseband, IOService)

static void armCommCenterFakeBootForTask(task_t clientTask, const char *pn, int pid, BbBridgeState *st) {
    if (!clientTask || !pn || strncmp(pn, "CommCenter", 10) != 0) return;
    if (!st || !__atomic_load_n(&st->latePublished, __ATOMIC_ACQUIRE)) {
        if (st && pid > 1) {
            __atomic_store_n(&st->earlyCcPid, pid, __ATOMIC_RELEASE);
        }
        return;
    }
        // F427: Verify libTelephonyCapabilities::needsBoot() at 0x1cd3b23f0 (unslid shared cache)
        // exact 16-byte instruction signature before writing 2 bytes into CommCenter's writable
        // __DATA_DIRTY page: value(0x1e7279712)=0 (false), guard(0x1e72797c8)=1 (initialized).
        // Zero __TEXT modification; lets BootModule take its native "Faking bootup" -> "Baseband bootup succeeded"
        // path instead of failing on missing /usr/standalone/firmware/Baseband (BBUpdaterExtreme).
        static const uint32_t kExpectedSig[4] = { 0xf00cf628u, 0x911f2108u, 0x38bfc108u, 0x36000088u };
        uint32_t actualSig[4] = { 0u, 0u, 0u, 0u };
        bool sigOk = false;
        IOMemoryDescriptor *mdSig = IOMemoryDescriptor::withAddressRange(
            (mach_vm_address_t)0x1cd3b23f0ULL, sizeof(actualSig), kIODirectionOut, clientTask);
        if (mdSig) {
            if (mdSig->prepare(kIODirectionOut) == kIOReturnSuccess) {
                if (mdSig->readBytes(0, actualSig, sizeof(actualSig)) == sizeof(actualSig)) {
                    sigOk = (actualSig[0] == kExpectedSig[0] && actualSig[1] == kExpectedSig[1] &&
                             actualSig[2] == kExpectedSig[2] && actualSig[3] == kExpectedSig[3]);
                }
                mdSig->complete(kIODirectionOut);
            }
            mdSig->release();
        }
        if (!sigOk) {
            if (st && st->logFn) {
                st->logFn("[bb-ctrl] F427 FakeBoot sig mismatch [%s:%d]: %08x %08x %08x %08x\n",
                          pn, pid, actualSig[0], actualSig[1], actualSig[2], actualSig[3]);
            }
            return;
        }
        // Write value=0 at 0x1e7279712 first, then guard=1 at 0x1e72797c8 (both in same RW page 0x1e7279000)
        uint8_t oldVal = 0xffu, oldGuard = 0xffu;
        uint8_t newVal = 0u, newGuard = 1u;
        bool wroteVal = false, wroteGuard = false;
        IOMemoryDescriptor *mdVal = IOMemoryDescriptor::withAddressRange(
            (mach_vm_address_t)0x1e7279712ULL, 1u, kIODirectionInOut, clientTask);
        if (mdVal) {
            if (mdVal->prepare(kIODirectionInOut) == kIOReturnSuccess) {
                mdVal->readBytes(0, &oldVal, 1u);
                wroteVal = (mdVal->writeBytes(0, &newVal, 1u) == 1u);
                mdVal->complete(kIODirectionInOut);
            }
            mdVal->release();
        }
        IOMemoryDescriptor *mdGrd = IOMemoryDescriptor::withAddressRange(
            (mach_vm_address_t)0x1e72797c8ULL, 1u, kIODirectionInOut, clientTask);
        if (mdGrd) {
            if (mdGrd->prepare(kIODirectionInOut) == kIOReturnSuccess) {
                mdGrd->readBytes(0, &oldGuard, 1u);
                wroteGuard = (mdGrd->writeBytes(0, &newGuard, 1u) == 1u);
                mdGrd->complete(kIODirectionInOut);
            }
            mdGrd->release();
        }
        if (st && st->logFn && (oldGuard != 1u || oldVal != 0u)) {
            st->logFn("[bb-ctrl] F427 FakeBoot armed [%s:%d]: sig=OK val(%u->0,ok=%u) grd(%u->1,ok=%u)\n",
                      pn, pid, (unsigned)oldVal, wroteVal ? 1u : 0u,
                      (unsigned)oldGuard, wroteGuard ? 1u : 0u);
        }
        // F444: Disable libTelephonyCapabilities::getAutoSyncInterval() (0x1cd3b2344) default 7200s
        // periodic RFS sync timer (which fires at 2.0h, waits 180s watchdog, then triggers Baseband Reset
        // loop because SM8635 MPSS uses Qualcomm rmtfs/tqftpserv instead of Apple QMI RFS sync).
        // Cache value uint64_t @ 0x1e72797b0 = 0, guard uint8_t @ 0x1e72797b8 = 1 (same RW page).
        {
            static const uint32_t kExpectedRfsSig[4] = { 0xf00cf628u, 0x911ee108u, 0x38bfc108u, 0x36000088u };
            uint32_t actualRfsSig[4] = { 0u, 0u, 0u, 0u };
            bool rfsSigOk = false;
            IOMemoryDescriptor *mdRfsSig = IOMemoryDescriptor::withAddressRange(
                (mach_vm_address_t)0x1cd3b2344ULL, sizeof(actualRfsSig), kIODirectionOut, clientTask);
            if (mdRfsSig) {
                if (mdRfsSig->prepare(kIODirectionOut) == kIOReturnSuccess) {
                    if (mdRfsSig->readBytes(0, actualRfsSig, sizeof(actualRfsSig)) == sizeof(actualRfsSig)) {
                        rfsSigOk = (actualRfsSig[0] == kExpectedRfsSig[0] && actualRfsSig[1] == kExpectedRfsSig[1] &&
                                    actualRfsSig[2] == kExpectedRfsSig[2] && actualRfsSig[3] == kExpectedRfsSig[3]);
                    }
                    mdRfsSig->complete(kIODirectionOut);
                }
                mdRfsSig->release();
            }
            if (!rfsSigOk) {
                if (st) st->rfsAutoSyncSigOk = 0u;
                if (st && st->logFn) {
                    st->logFn("[bb-ctrl] F444 RfsAutoSync sig mismatch [%s:%d]: %08x %08x %08x %08x\n",
                              pn, pid, actualRfsSig[0], actualRfsSig[1], actualRfsSig[2], actualRfsSig[3]);
                }
            } else {
                uint64_t oldRfsVal = 0xffffffffffffffffULL;
                uint64_t newRfsVal = 0ULL;
                uint8_t oldRfsGuard = 0xffu;
                uint8_t newRfsGuard = 1u;
                bool wroteRfsVal = false, wroteRfsGuard = false;
                IOMemoryDescriptor *mdRfsVal = IOMemoryDescriptor::withAddressRange(
                    (mach_vm_address_t)0x1e72797b0ULL, sizeof(uint64_t), kIODirectionInOut, clientTask);
                if (mdRfsVal) {
                    if (mdRfsVal->prepare(kIODirectionInOut) == kIOReturnSuccess) {
                        mdRfsVal->readBytes(0, &oldRfsVal, sizeof(uint64_t));
                        wroteRfsVal = (mdRfsVal->writeBytes(0, &newRfsVal, sizeof(uint64_t)) == sizeof(uint64_t));
                        mdRfsVal->complete(kIODirectionInOut);
                    }
                    mdRfsVal->release();
                }
                IOMemoryDescriptor *mdRfsGrd = IOMemoryDescriptor::withAddressRange(
                    (mach_vm_address_t)0x1e72797b8ULL, 1u, kIODirectionInOut, clientTask);
                if (mdRfsGrd) {
                    if (mdRfsGrd->prepare(kIODirectionInOut) == kIOReturnSuccess) {
                        mdRfsGrd->readBytes(0, &oldRfsGuard, 1u);
                        wroteRfsGuard = (mdRfsGrd->writeBytes(0, &newRfsGuard, 1u) == 1u);
                        mdRfsGrd->complete(kIODirectionInOut);
                    }
                    mdRfsGrd->release();
                }
                if (st) {
                    st->rfsAutoSyncSigOk = 1u;
                    if (wroteRfsVal && wroteRfsGuard) st->rfsAutoSyncArmed = 1u;
                }
                if (st && st->logFn && (oldRfsGuard != 1u || oldRfsVal != 0ULL)) {
                    st->logFn("[bb-ctrl] F444 RfsAutoSync=0 armed [%s:%d]: sig=OK val(%llu->0,ok=%u) grd(%u->1,ok=%u)\n",
                              pn, pid, (unsigned long long)oldRfsVal, wroteRfsVal ? 1u : 0u,
                              (unsigned)oldRfsGuard, wroteRfsGuard ? 1u : 0u);
                }
            }
        }
}

// The bridge and its one delayed call live for the lifetime of the driver.
// Pin the service (not the user client) while queued. Never sleep or notify under lock.
static void voiceSsScheduleLocked524(BbBridgeState *st, uint64_t nowNs);
static void voiceSsTimerCb524(thread_call_param_t ctx, thread_call_param_t);

static void pulse458(thread_call_param_t ctx, thread_call_param_t) {
    auto *st=static_cast<BbBridgeState *>(ctx);
    IOLockLock(st->qmuxLock);
    IOService *svc=st->pulseOwner458;
    IOLockUnlock(st->qmuxLock);
    __atomic_store_n(&st->abResetActive,1u,__ATOMIC_RELEASE);
    IOReturn first=svc->messageClients(0xe3ff8000u);
    IOSleep(30u);
    __atomic_store_n(&st->abResetActive,0u,__ATOMIC_RELEASE);
    IOReturn second=svc->messageClients(0xe3ff8001u);
    IOSleep(30u);
    unsigned pair=__atomic_add_fetch(&st->abResetMsgCnt,1u,__ATOMIC_RELAXED);
    if (st->logFn && pair<=16u)
        st->logFn("[bb-ctrl] F452 reset pulse #%u F458 pair rc=%x/%x\n",pair,(unsigned)first,(unsigned)second);
    IOLockLock(st->qmuxLock);
    if (first!=kIOReturnSuccess || second!=kIOReturnSuccess) ++st->reset458.failed;
    st->pulseOwner458=nullptr;
    st->reset458.busy=false;
    IOLockUnlock(st->qmuxLock);
    svc->release();
}
static void recordAbResetEntry463(BbBridgeState *st, void *task_ptr, uint32_t selector,
                                  const IOExternalMethodArguments *args, uint64_t inS0);
static void request458(BbBridgeState *st, IOService *svc) {
    __atomic_add_fetch(&st->abResetSel0Cnt,1u,__ATOMIC_RELAXED);
    IOLockLock(st->qmuxLock);
    uint64_t ns=0;
    absolutetime_to_nanoseconds(mach_absolute_time(),&ns);
    bool accepted=claim458(st->reset458,ns);
    unsigned delay=st->reset458.delay;
    if (accepted) {
        svc->retain(); st->pulseOwner458=svc;
        if (delay && !st->pulse458) ++st->reset458.fallback;
    }
    IOLockUnlock(st->qmuxLock);
    if (!accepted) return;
    if (delay && st->pulse458) {
        uint64_t deadline=0;
        clock_interval_to_deadline(delay,kMillisecondScale,&deadline);
        thread_call_enter_delayed(st->pulse458,deadline);
    } else {
        pulse458(st,nullptr); // cold boot, isolated request, or allocation fallback
    }
}

class AppleBasebandUserClient : public IOUserClient {
    OSDeclareDefaultStructors(AppleBasebandUserClient)
private:
    AppleBaseband *owner;
    task_t         clientTask;

public:
    bool initWithTask(task_t owningTask, void *securityToken, UInt32 type,
                      OSDictionary *properties) override {
        if (!IOUserClient::initWithTask(owningTask, securityToken, type, properties)) {
            return false;
        }
        owner = nullptr;
        clientTask = owningTask;
        return true;
    }

    bool start(IOService *provider) override {
        if (!IOUserClient::start(provider)) return false;
        owner = OSDynamicCast(AppleBaseband, provider);
        if (!owner) return false;
        owner->retain();
        BbBridgeState *st = __atomic_load_n(&gBb, __ATOMIC_ACQUIRE);
        if (st) {
            uint32_t n = __atomic_add_fetch(&st->abOpens, 1u, __ATOMIC_RELAXED);
            char pn[32]; bzero(pn, sizeof(pn));
            int pid = proc_selfpid();
            proc_name(pid, pn, (int)sizeof(pn));
            if (st->logFn && n <= 64u) {
                st->logFn("[bb-ctrl] AppleBasebandUserClient opened #%u by [%s:%d]\n",
                          n, pn[0] ? pn : "?", pid);
            }
            if (!__atomic_load_n(&st->latePublished, __ATOMIC_ACQUIRE) &&
                strncmp(pn, "abm-helper", 10) == 0 && pid > 1) {
                __atomic_store_n(&st->earlyAbmPid, pid, __ATOMIC_RELEASE);
            }
            armCommCenterFakeBootForTask(clientTask, pn, pid, st);
        }
        return true;
    }

    IOReturn clientClose(void) override {
        if (owner) { owner->release(); owner = nullptr; }
        terminate();
        return kIOReturnSuccess;
    }

    IOReturn clientDied(void) override { return clientClose(); }

    IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *args,
                            IOExternalMethodDispatch * /*dispatch*/,
                            OSObject * /*target*/, void * /*reference*/) override {
        uint64_t inS0 = (args && args->scalarInput && args->scalarInputCount > 0u) ? args->scalarInput[0] : 0u;
        zeroOutArgs(args);
        BbBridgeState *st = __atomic_load_n(&gBb, __ATOMIC_ACQUIRE);
        if (st && args) {
            if (selector == 22u && args->scalarInput && args->scalarInputCount >= 1u) {
                __atomic_store_n(&st->abState752, (uint32_t)inS0, __ATOMIC_RELAXED);
            } else if (selector == 23u && args->scalarOutput && args->scalarOutputCount >= 1u) {
                args->scalarOutput[0] = (uint64_t)__atomic_load_n(&st->abState752, __ATOMIC_RELAXED);
            } else if (selector == 3u && args->scalarOutput && args->scalarOutputCount >= 1u) {
                args->scalarOutput[0] = (uint64_t)__atomic_load_n(&st->abResetActive, __ATOMIC_ACQUIRE);
            }
        }
        // F452: AppleBaseband sel=0 (reset modem) / sel=6 (powercycle modem) must emit
        // kIOGeneralInterest messages 0xe3ff8000 (reset detected) -> 0xe3ff8001 (alive detected)
        // so libBasebandManager::ResetDetection drains its stale "Baseband Crash Recovery"
        // map entry while BootState is Resetting/Booting (mask 0x1c7), preventing the
        // 0xe020e003 duplicate-key infinite HardReset loop on re-entry to Booted.
        if (st && owner && (selector == 0u || selector == 6u)) {
            recordAbResetEntry463(st, (void *)clientTask, selector, args, inS0);
            request458(st,owner);
        }
        uint64_t outS0 = (args && args->scalarOutput && args->scalarOutputCount > 0u) ? args->scalarOutput[0] : 0u;
        if (st) {
            if (selector == 3u) {
                __atomic_add_fetch(&st->abResetSel3Cnt, 1u, __ATOMIC_RELAXED);
            }
            uint32_t n = __atomic_add_fetch(&st->abCalls, 1u, __ATOMIC_RELAXED);
            logUcCall("bb-ctrl", n, selector, args, inS0, outS0);
            bbLiveRec(st, "AB#%u sel=%u in=%llx out=%llx", n, selector,
                      (unsigned long long)inS0, (unsigned long long)outS0);
        }
        return kIOReturnSuccess;
    }
};
OSDefineMetaClassAndStructors(AppleBasebandUserClient, IOUserClient)

/* ---- ApplePPM IOService + ApplePPMUserClient (CPMS.framework / CPMSAgent backend) ---- */
class ApplePPM : public IOService {
    OSDeclareDefaultStructors(ApplePPM)
public:
    bool start(IOService *provider) override {
        if (!IOService::start(provider)) return false;
        setProperty("IOClass", "ApplePPM");
        setProperty("IOUserClientClass", "ApplePPMUserClient");
        setProperty("NativeSandboxGrantProcess", "*");
        if (OSArray *arr = OSArray::withCapacity(2)) {
            if (OSNumber *n0 = OSNumber::withNumber((unsigned long long)0u, 32u)) {
                arr->setObject(n0);
                n0->release();
            }
            if (OSNumber *n18 = OSNumber::withNumber((unsigned long long)18u, 32u)) {
                arr->setObject(n18);
                n18->release();
            }
            setProperty("CPMSSupported", arr);
            arr->release();
        }
        registerService();
        return true;
    }
};
OSDefineMetaClassAndStructors(ApplePPM, IOService)

class ApplePPMUserClient : public IOUserClient {
    OSDeclareDefaultStructors(ApplePPMUserClient)
private:
    ApplePPM *owner;
    task_t    clientTask;
public:
    bool initWithTask(task_t owningTask, void *securityToken, UInt32 type,
                      OSDictionary *properties) override {
        if (!IOUserClient::initWithTask(owningTask, securityToken, type, properties)) {
            return false;
        }
        owner = nullptr;
        clientTask = owningTask;
        return true;
    }

    bool start(IOService *provider) override {
        char pn[32]; bzero(pn, sizeof(pn));
        int pid = proc_selfpid();
        proc_name(pid, pn, (int)sizeof(pn));
        if (strncmp(pn, "CommCenter", 10) != 0 && strcmp(pn, "abm-helper") != 0) {
            BbBridgeState *st = __atomic_load_n(&gBb, __ATOMIC_ACQUIRE);
            if (st && st->logFn) {
                static uint32_t denyCnt;
                uint32_t d = __atomic_add_fetch(&denyCnt, 1u, __ATOMIC_RELAXED);
                if (d <= 16u) {
                    st->logFn("[bb-ppm] ApplePPMUserClient denied #%u for [%s:%d]\n",
                              d, pn[0] ? pn : "?", pid);
                }
            }
            return false;
        }
        if (!IOUserClient::start(provider)) return false;
        owner = OSDynamicCast(ApplePPM, provider);
        if (!owner) return false;
        owner->retain();
        BbBridgeState *st = __atomic_load_n(&gBb, __ATOMIC_ACQUIRE);
        if (st) {
            uint32_t n = __atomic_add_fetch(&st->ppmOpens, 1u, __ATOMIC_RELAXED);
            if (st->logFn && n <= 24u) {
                st->logFn("[bb-ppm] ApplePPMUserClient opened #%u by [%s:%d]\n",
                          n, pn[0] ? pn : "?", pid);
            }
            armCommCenterFakeBootForTask(clientTask, pn, pid, st);
        }
        return true;
    }

    IOReturn clientClose(void) override {
        BbBridgeState *st = __atomic_load_n(&gBb, __ATOMIC_ACQUIRE);
        if (st && st->logFn) {
            char pn[32]; bzero(pn, sizeof(pn));
            int pid = proc_selfpid();
            proc_name(pid, pn, (int)sizeof(pn));
            st->logFn("[bb-ppm] ApplePPMUserClient closed by [%s:%d]\n", pn[0] ? pn : "?", pid);
        }
        if (owner) { owner->release(); owner = nullptr; }
        terminate();
        return kIOReturnSuccess;
    }

    IOReturn clientDied(void) override { return clientClose(); }

    IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *args,
                            IOExternalMethodDispatch * /*dispatch*/,
                            OSObject * /*target*/, void * /*reference*/) override {
        uint64_t inS0 = (args && args->scalarInput && args->scalarInputCount > 0u) ? args->scalarInput[0] : 0u;
        zeroOutArgs(args);
        if (args) {
            if (args->structureInput && args->structureOutput &&
                args->structureInputSize > 0u &&
                args->structureInputSize == args->structureOutputSize) {
                memcpy(args->structureOutput, args->structureInput, args->structureOutputSize);
            }
        }
        uint64_t outS0 = (args && args->scalarOutput && args->scalarOutputCount > 0u) ? args->scalarOutput[0] : 0u;
        BbBridgeState *st = __atomic_load_n(&gBb, __ATOMIC_ACQUIRE);
        if (st) {
            uint32_t n = __atomic_add_fetch(&st->ppmCalls, 1u, __ATOMIC_RELAXED);
            logUcCall("bb-ppm", n, selector, args, inS0, outS0);
        }
        return kIOReturnSuccess;
    }
};
OSDefineMetaClassAndStructors(ApplePPMUserClient, IOUserClient)

/* ---- AppleBasebandPCIControl + AppleBasebandPCIControlUserClient (IOABPControlClass backend) ---- */
class AppleBasebandPCIControl : public IOService {
    OSDeclareDefaultStructors(AppleBasebandPCIControl)
public:
    bool start(IOService *provider) override {
        if (!IOService::start(provider)) return false;
        setProperty("IOClass", "AppleBasebandPCIControl");
        setProperty("IOUserClientClass", "AppleBasebandPCIControlUserClient");
        setProperty("NativeSandboxGrantProcess", "*");
        setProperty("bootstage", (unsigned long long)3u, 32u); // 3 = AMSS
        setProperty("BasebandInReset", kOSBooleanFalse);
        setProperty("PCIDriverIsUp", kOSBooleanTrue);
        setProperty("logSnapshotBufferSize", (unsigned long long)4096u, 32u);
        registerService();
        return true;
    }
};
OSDefineMetaClassAndStructors(AppleBasebandPCIControl, IOService)

class AppleBasebandPCIControlUserClient : public IOUserClient {
    OSDeclareDefaultStructors(AppleBasebandPCIControlUserClient)
private:
    AppleBasebandPCIControl *owner;
public:
    bool initWithTask(task_t owningTask, void *securityToken, UInt32 type,
                      OSDictionary *properties) override {
        if (!IOUserClient::initWithTask(owningTask, securityToken, type, properties)) {
            return false;
        }
        owner = nullptr;
        return true;
    }

    bool start(IOService *provider) override {
        if (!IOUserClient::start(provider)) return false;
        owner = OSDynamicCast(AppleBasebandPCIControl, provider);
        if (!owner) return false;
        owner->retain();
        BbBridgeState *st = __atomic_load_n(&gBb, __ATOMIC_ACQUIRE);
        if (st) {
            uint32_t n = __atomic_add_fetch(&st->pciCtrlOpens, 1u, __ATOMIC_RELAXED);
            if (st->logFn && n <= 24u) {
                char pn[32]; bzero(pn, sizeof(pn));
                int pid = proc_selfpid();
                proc_name(pid, pn, (int)sizeof(pn));
                st->logFn("[bb-pcictrl] AppleBasebandPCIControlUserClient opened #%u by [%s:%d]\n",
                          n, pn[0] ? pn : "?", pid);
            }
        }
        return true;
    }

    IOReturn clientClose(void) override {
        if (owner) { owner->release(); owner = nullptr; }
        terminate();
        return kIOReturnSuccess;
    }

    IOReturn clientDied(void) override { return clientClose(); }

    IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *args,
                            IOExternalMethodDispatch * /*dispatch*/,
                            OSObject * /*target*/, void * /*reference*/) override {
        uint64_t inS0 = (args && args->scalarInput && args->scalarInputCount > 0u) ? args->scalarInput[0] : 0u;
        zeroOutArgs(args);
        bool async = (args && args->asyncWakePort != MACH_PORT_NULL);
        BbBridgeState *st = __atomic_load_n(&gBb, __ATOMIC_ACQUIRE);
        if (st) {
            uint32_t n = __atomic_add_fetch(&st->pciCtrlCalls, 1u, __ATOMIC_RELAXED);
            logUcCall("bb-pcictrl", n, selector, args, inS0, 0u);
        }
        if (async) {
            OSAsyncReference64 aRef;
            copyAsyncRef(aRef, args);
            if (selector == 2u) {
                io_user_reference_t zero = 0u;
                IOUserClient::sendAsyncResult64(aRef, kIOReturnSuccess, &zero, 1u);
            } else {
                IOUserClient::sendAsyncResult64(aRef, kIOReturnSuccess, nullptr, 0u);
            }
        }
        return kIOReturnSuccess;
    }
};
OSDefineMetaClassAndStructors(AppleBasebandPCIControlUserClient, IOUserClient)

/* ---- AppleBasebandPCIInterface + AppleBasebandPCIUserClient (qmux1/qmux2 <-> QRTR gateway) ---- */
class AppleBasebandPCIInterface : public IOService {
    OSDeclareDefaultStructors(AppleBasebandPCIInterface)
public:
    uint32_t unitIdx;
    bool start(IOService *provider) override {
        if (!IOService::start(provider)) return false;
        setProperty("IOClass", "AppleBasebandPCIInterface");
        setProperty("IOUserClientClass", "AppleBasebandPCIUserClient");
        setProperty("NativeSandboxGrantProcess", "*");
        setProperty("execenv", (unsigned long long)3u, 32u); // 3 = AMSS
        registerService();
        return true;
    }
};
OSDefineMetaClassAndStructors(AppleBasebandPCIInterface, IOService)

class AppleBasebandPCIUserClient : public IOUserClient {
    OSDeclareDefaultStructors(AppleBasebandPCIUserClient)
private:
    AppleBasebandPCIInterface *owner;
    task_t   clientTask;
    IOLock  *ioLock;
    IOLock  *txLock;
    bool     closing;
    uint8_t  chanIdx;
    char     protoName[16];

    QmuxPendingRead pend[kQmuxPendReads];
    QmuxRxEntry    *rxRing;
    uint32_t        rxHead;
    uint32_t        rxTail;
    uint32_t        rxCount;
    uint32_t        rxCond;
    uint8_t        *txScratch;
    uint8_t        *ctlScratch;

    void completeRead(const QmuxPendingRead &pr, const uint8_t *hdr, uint32_t hdrLen,
                      const uint8_t *body, uint32_t bodyLen) {
        uint32_t totalLen = hdrLen + bodyLen;
        uint32_t copyLen = totalLen;
        if ((uint64_t)copyLen > pr.maxLen) copyLen = (uint32_t)pr.maxLen;
        IOReturn rc = kIOReturnSuccess;
        if (copyLen > 0u) {
            IOMemoryDescriptor *md = IOMemoryDescriptor::withAddressRange(
                (mach_vm_address_t)pr.userAddr, copyLen, kIODirectionInOut, clientTask);
            if (md) {
                if (md->prepare(kIODirectionInOut) == kIOReturnSuccess) {
                    uint32_t hCopy = (copyLen < hdrLen) ? copyLen : hdrLen;
                    if (hCopy > 0u && hdr) md->writeBytes(0, hdr, hCopy);
                    if (copyLen > hCopy && body) md->writeBytes(hCopy, body, copyLen - hCopy);
                    md->complete(kIODirectionInOut);
                } else {
                    rc = kIOReturnVMError;
                }
                md->release();
            } else {
                rc = kIOReturnNoMemory;
            }
        }
        io_user_reference_t out = (io_user_reference_t)copyLen;
        OSAsyncReference64 ref;
        bcopy(pr.asyncRef, ref, sizeof(ref));
        IOUserClient::sendAsyncResult64(ref, rc, &out, 1u);
    }

    void abortAllPendingReads(void) {
        if (!ioLock) return;
        QmuxPendingRead tmp[kQmuxPendReads];
        uint32_t n = 0u;
        IOLockLock(ioLock);
        for (uint32_t i = 0u; i < kQmuxPendReads; ++i) {
            if (pend[i].valid) {
                tmp[n++] = pend[i];
                pend[i].valid = false;
            }
        }
        IOLockWakeup(ioLock, &rxCond, false);
        IOLockUnlock(ioLock);
        for (uint32_t i = 0u; i < n; ++i) {
            io_user_reference_t zero = 0u;
            OSAsyncReference64 ref;
            bcopy(tmp[i].asyncRef, ref, sizeof(ref));
            IOUserClient::sendAsyncResult64(ref, kIOReturnAborted, &zero, 1u);
        }
    }

    void releaseAllQmuxClients(void) {
        BbBridgeState *st = __atomic_load_n(&gBb, __ATOMIC_ACQUIRE);
        if (!st || !st->qmuxLock) return;
        for (;;) {
            uint32_t relPorts[32];
            uint32_t relCnt = 0u;
            IOLockLock(st->qmuxLock);
            for (uint32_t i = 0u; i < kQmuxMaxClients && relCnt < 32u; ++i) {
                if (st->clients[i].inUse && st->clients[i].ownerUc == this) {
                    uint8_t s = st->clients[i].svc;
                    release456(st,i);
                    st->clients[i].wdsConn502 = 0u;
                    st->clients[i].inUse = false;
                    st->clients[i].ownerUc = nullptr;
                    if (s != 3u && s != kQmiSvcBsp && s != kQmiSvcMs && s != kQmiSvcRfs) relPorts[relCnt++] = kQmuxBasePort + i;
                }
            }
            for (uint32_t k = 0u; k < kNasMuxPendSlots; ++k) {
                if (st->nasPend[k].inUse && st->nasPend[k].ownerUc == this) {
                    st->nasPend[k].inUse = false;
                    st->nasPend[k].ownerUc = nullptr;
                }
            }
            for (uint32_t k = 0u; k < 8u; ++k) {
                if (st->bspSubs[k].inUse && st->bspSubs[k].ownerUc == this) {
                    st->bspSubs[k].inUse = false;
                    st->bspSubs[k].ownerUc = nullptr;
                }
            }
            for (uint32_t k = 0u; k < kVoiceSsSlots524; ++k) {
                if (st->voiceSs524.pend[k].inUse && st->voiceSs524.pend[k].ownerUc == this) {
                    st->voiceSs524.pend[k].inUse = false;
                    st->voiceSs524.pend[k].ownerUc = nullptr;
                    ++st->voiceSs524.cancelCnt;
                }
            }
            IOLockUnlock(st->qmuxLock);
            if (relCnt == 0u) break;
            if (st->qmuxRelFn) {
                for (uint32_t i = 0u; i < relCnt; ++i) st->qmuxRelFn(relPorts[i]);
            }
        }
    }

    void handleQmuxCtl(const uint8_t *sdu, uint32_t sduLen) {
        BbBridgeState *st = __atomic_load_n(&gBb, __ATOMIC_ACQUIRE);
        if (!st || !ctlScratch || sduLen < 6u) return;
        (void)sdu[0];
        uint8_t  txnId    = sdu[1];
        uint16_t msgId    = bbRd16le(sdu + 2u);
        uint16_t tlvLen   = bbRd16le(sdu + 4u);
        if (6u + tlvLen > sduLen) tlvLen = (uint16_t)(sduLen - 6u);
        const uint8_t *tlvs = sdu + 6u;

        __atomic_add_fetch(&st->qmuxCtlReq, 1u, __ATOMIC_RELAXED);
        uint32_t lg = __atomic_add_fetch(&st->qmuxTxLogCnt, 1u, __ATOMIC_RELAXED);
        if (msgId != 0x0022u) {
            bbLiveRec(st, "C#%u m=%04x t=%u l=%u", lg, (unsigned)msgId, (unsigned)txnId, (unsigned)tlvLen);
        }
        if (st->logFn && lg <= 600u && msgId != 0x0022u) {
            st->logFn("[q] C#%u m=%04x t=%u l=%u\n", lg, (unsigned)msgId, (unsigned)txnId, (unsigned)tlvLen);
        }

        uint8_t *resp = ctlScratch;
        uint32_t off = 12u; // 6B QMUX hdr + 6B CTL SDU hdr

        if (msgId == 0x0021u) {
            // QMI_CTL_GET_VERSION_INFO
            off = appendResultTlv(resp, off, kQmuxMaxFrame, 0u, 0u);
            uint8_t svcs[128];
            uint16_t majs[128];
            uint16_t mins[128];
            svcs[0] = 0u; majs[0] = 1u; mins[0] = 5u;
            uint32_t cnt = 1u;
            if (st->qmuxListFn) {
                uint32_t extra = st->qmuxListFn(svcs + 1u, majs + 1u, mins + 1u, 127u);
                cnt += extra;
            }
            if (cnt > 128u) cnt = 128u;
            // F451: Hide SM8635 QRTR service 228 (0xE4) so CommCenter does not mistake it for Apple QMI_SFT.
            uint32_t outCnt = 0u;
            for (uint32_t i = 0u; i < cnt; ++i) {
                if (svcs[i] == kQmiSvcSft) continue;
                svcs[outCnt] = svcs[i];
                majs[outCnt] = majs[i];
                mins[outCnt] = mins[i];
                outCnt++;
            }
            cnt = outCnt;
            bool hasBspVer = false;
            for (uint32_t i = 0u; i < cnt; ++i) {
                if (svcs[i] == kQmiSvcBsp) { hasBspVer = true; break; }
            }
            if (!hasBspVer && cnt < 128u) {
                svcs[cnt] = kQmiSvcBsp;
                majs[cnt] = 1u;
                mins[cnt] = 0u;
                cnt++;
            }
            bool hasMsVer = false;
            for (uint32_t i = 0u; i < cnt; ++i) {
                if (svcs[i] == kQmiSvcMs) { hasMsVer = true; break; }
            }
            if (!hasMsVer && cnt < 128u) {
                svcs[cnt] = kQmiSvcMs;
                majs[cnt] = 1u;
                mins[cnt] = 0u;
                cnt++;
            }
            bool hasRfsVer = false;
            for (uint32_t i = 0u; i < cnt; ++i) {
                if (svcs[i] == kQmiSvcRfs) { hasRfsVer = true; break; }
            }
            if (!hasRfsVer && cnt < 128u) {
                svcs[cnt] = kQmiSvcRfs;
                majs[cnt] = 1u;
                mins[cnt] = 0u;
                cnt++;
            }
            uint16_t vlen = (uint16_t)(1u + cnt * 5u);
            if (off + 3u + vlen <= kQmuxMaxFrame) {
                resp[off] = 0x01u;
                bbWr16le(resp + off + 1u, vlen);
                uint32_t p = off + 3u;
                resp[p++] = (uint8_t)cnt;
                for (uint32_t i = 0u; i < cnt; ++i) {
                    resp[p++] = svcs[i];
                    bbWr16le(resp + p, majs[i]); p += 2u;
                    bbWr16le(resp + p, mins[i]); p += 2u;
                }
                off = p;
            }
            if (st->logFn && lg <= 600u) {
                st->logFn("[qmux] CTL GET_VERSION_INFO -> %u services\n", cnt);
            }
        } else if (msgId == 0x0022u) {
            // QMI_CTL_GET_CLIENT_ID
            uint16_t l = 0u;
            const uint8_t *v = findTlv(tlvs, tlvLen, 0x01u, &l);
            if (!v || l < 1u) {
                off = appendResultTlv(resp, off, kQmuxMaxFrame, 1u, 0x0011u); // MISSING_ARG
            } else {
                uint8_t reqSvc = v[0];
                int hasSvc = 0;
                if (reqSvc == kQmiSvcSft) {
                    hasSvc = 0;
                } else if (reqSvc == kQmiSvcBsp || reqSvc == kQmiSvcMs || reqSvc == kQmiSvcRfs) {
                    hasSvc = 1;
                } else {
                    hasSvc = st->qmuxHasFn ? st->qmuxHasFn(reqSvc) : 0;
                }
                if (!hasSvc) {
                    off = appendResultTlv(resp, off, kQmuxMaxFrame, 1u, 0x0003u); // INTERNAL / unsupported
                    if (st->logFn && lg <= 600u) {
                        if (reqSvc == kQmiSvcSft) {
                            st->logFn("[qmux] CTL GET_CLIENT_ID svc=228 -> BLOCKED(SFT_COLLISION)\n");
                        } else {
                            st->logFn("[qmux] CTL GET_CLIENT_ID svc=%u -> NOT_FOUND\n", (unsigned)reqSvc);
                        }
                    }
                } else {
                    int freeIdx = -1;
                    uint8_t allocCid = 0u;
                    IOLockLock(st->qmuxLock);
                    for (uint32_t i = 0u; i < kQmuxMaxClients; ++i) {
                        if (!st->clients[i].inUse) { freeIdx = (int)i; break; }
                    }
                    if (freeIdx >= 0) {
                        for (uint32_t c = 1u; c <= 254u; ++c) {
                            bool used = false;
                            for (uint32_t i = 0u; i < kQmuxMaxClients; ++i) {
                                if (st->clients[i].inUse && st->clients[i].ownerUc == this &&
                                    st->clients[i].svc == reqSvc && st->clients[i].cid == (uint8_t)c) {
                                    used = true;
                                    break;
                                }
                            }
                            if (!used) { allocCid = (uint8_t)c; break; }
                        }
                        if (allocCid != 0u) {
                            st->clients[freeIdx].bindPending456=false; st->clients[freeIdx].bound456=0;
                            st->clients[freeIdx].wdsConn502=0u;
                            st->clients[freeIdx].inUse   = true;
                            st->clients[freeIdx].svc     = reqSvc;
                            st->clients[freeIdx].cid     = allocCid;
                            st->clients[freeIdx].chanIdx = chanIdx;
                            st->clients[freeIdx].nasSub  = 0u;
                            st->clients[freeIdx].ownerUc = this;
                            uint32_t activeCnt = 0u;
                            for (uint32_t k = 0u; k < kQmuxMaxClients; ++k) {
                                if (st->clients[k].inUse) activeCnt++;
                            }
                            if (activeCnt > st->qmuxPeak) st->qmuxPeak = activeCnt;
                        }
                    }
                    IOLockUnlock(st->qmuxLock);

                    if (freeIdx >= 0 && allocCid != 0u) {
                        off = appendResultTlv(resp, off, kQmuxMaxFrame, 0u, 0u);
                        uint8_t idVal[2] = { reqSvc, allocCid };
                        off = appendTlv(resp, off, kQmuxMaxFrame, 0x01u, idVal, 2u);
                        if (st->logFn && lg <= 600u) {
                            st->logFn("[q] CID#%u s=%u->c=%u p=%x\n",
                                      lg, (unsigned)reqSvc, (unsigned)allocCid,
                                      (unsigned)(kQmuxBasePort + (uint32_t)freeIdx));
                        }
                    } else {
                        uint32_t ex = __atomic_add_fetch(&st->qmuxExhausted, 1u, __ATOMIC_RELAXED);
                        if (st->logFn && ex <= 16u) {
                            st->logFn("[qmux] CTL GET_CLIENT_ID (%s) svc=%u -> EXHAUSTED (#%u)\n",
                                      protoName, (unsigned)reqSvc, ex);
                        }
                        off = appendResultTlv(resp, off, kQmuxMaxFrame, 1u, 0x0006u); // CLIENT_IDS_EXHAUSTED
                    }
                }
            }
        } else if (msgId == 0x0023u) {
            // QMI_CTL_RELEASE_CLIENT_ID
            uint16_t l = 0u;
            const uint8_t *v = findTlv(tlvs, tlvLen, 0x01u, &l);
            if (!v || l < 2u) {
                off = appendResultTlv(resp, off, kQmuxMaxFrame, 1u, 0x0011u);
            } else {
                uint8_t reqSvc = v[0];
                uint8_t reqCid = v[1];
                uint32_t relPort = 0u;
                IOLockLock(st->qmuxLock);
                for (uint32_t i = 0u; i < kQmuxMaxClients; ++i) {
                    if (st->clients[i].inUse && st->clients[i].ownerUc == this &&
                        st->clients[i].svc == reqSvc && st->clients[i].cid == reqCid) {
                        release456(st,i);
                        st->clients[i].wdsConn502 = 0u;
                        st->clients[i].inUse = false;
                        st->clients[i].ownerUc = nullptr;
                        if (reqSvc != 3u && reqSvc != kQmiSvcBsp && reqSvc != kQmiSvcMs && reqSvc != kQmiSvcRfs) relPort = kQmuxBasePort + i;
                        break;
                    }
                }
                if (reqSvc == 3u) {
                    for (uint32_t k = 0u; k < kNasMuxPendSlots; ++k) {
                        if (st->nasPend[k].inUse && st->nasPend[k].ownerUc == this && st->nasPend[k].cid == reqCid) {
                            st->nasPend[k].inUse = false;
                            st->nasPend[k].ownerUc = nullptr;
                        }
                    }
                } else if (reqSvc == kQmiSvcBsp) {
                    for (uint32_t k = 0u; k < 8u; ++k) {
                        if (st->bspSubs[k].inUse && st->bspSubs[k].ownerUc == this && st->bspSubs[k].cid == reqCid) {
                            st->bspSubs[k].inUse = false;
                            st->bspSubs[k].ownerUc = nullptr;
                        }
                    }
                } else if (reqSvc == 9u) {
                    for (uint32_t k = 0u; k < kVoiceSsSlots524; ++k) {
                        if (st->voiceSs524.pend[k].inUse && st->voiceSs524.pend[k].ownerUc == this && st->voiceSs524.pend[k].cid == reqCid) {
                            st->voiceSs524.pend[k].inUse = false;
                            st->voiceSs524.pend[k].ownerUc = nullptr;
                            ++st->voiceSs524.cancelCnt;
                        }
                        if (st->voiceSs524.exp[k].valid && st->voiceSs524.exp[k].cid == reqCid) {
                            st->voiceSs524.exp[k].valid = false;
                        }
                    }
                }
                IOLockUnlock(st->qmuxLock);
                if (relPort != 0u && st->qmuxRelFn) st->qmuxRelFn(relPort);
                off = appendResultTlv(resp, off, kQmuxMaxFrame, 0u, 0u);
                uint8_t idVal[2] = { reqSvc, reqCid };
                off = appendTlv(resp, off, kQmuxMaxFrame, 0x01u, idVal, 2u);
            }
        } else if (msgId == 0x0026u) {
            // QMI_CTL_SET_INSTANCE_ID
            off = appendResultTlv(resp, off, kQmuxMaxFrame, 0u, 0u);
            uint8_t qid[2] = { 0u, 0u };
            off = appendTlv(resp, off, kQmuxMaxFrame, 0x01u, qid, 2u);
        } else if (msgId == 0x002Bu) {
            // QMI_CTL_GET_PWR_SAVE_MODE: Result TLV + TLV 0x01 (uint32 mode = 0 / Normal)
            off = appendResultTlv(resp, off, kQmuxMaxFrame, 0u, 0u);
            uint8_t pwrMode[4] = { 0u, 0u, 0u, 0u };
            off = appendTlv(resp, off, kQmuxMaxFrame, 0x01u, pwrMode, 4u);
        } else {
            // 0x0020 SET_DATA_FORMAT, 0x0027 SYNC, 0x0028..0x002A PWR_SAVE, etc.
            off = appendResultTlv(resp, off, kQmuxMaxFrame, 0u, 0u);
        }

        uint16_t respTlvLen = (uint16_t)(off - 12u);
        resp[0] = 0x01u;
        bbWr16le(resp + 1u, (uint16_t)(off - 1u));
        resp[3] = 0x80u;
        resp[4] = 0x00u;
        resp[5] = 0x00u;
        resp[6] = 0x01u; // CTL_RESPONSE
        resp[7] = txnId;
        bbWr16le(resp + 8u, msgId);
        bbWr16le(resp + 10u, respTlvLen);

        deliverRxFrame(resp, off, nullptr, 0u);
    }

    void handleQmuxTx(const uint8_t *frame, uint32_t len) {
        BbBridgeState *st = __atomic_load_n(&gBb, __ATOMIC_ACQUIRE);
        if (!st) return;
        auto &ingress = st->ingress460;
        if (len < 6u) {
            __atomic_add_fetch(&ingress.shortFrame, 1u, __ATOMIC_RELAXED);
            return;
        }
        if (frame[0] != 0x01u) {
            __atomic_add_fetch(&ingress.marker, 1u, __ATOMIC_RELAXED);
            return;
        }
        __atomic_add_fetch(&st->qmuxTx, 1u, __ATOMIC_RELAXED);

        uint16_t qlen = bbRd16le(frame + 1u);
        uint32_t totalLen = (uint32_t)qlen + 1u;
        if (totalLen < 6u || totalLen > len) {
            __atomic_add_fetch(&ingress.length, 1u, __ATOMIC_RELAXED);
            totalLen = len;
        } else if (totalLen < len) {
            __atomic_add_fetch(&ingress.trailing, 1u, __ATOMIC_RELAXED);
        }
        uint8_t svc = frame[4];
        uint8_t cid = frame[5];
        const uint8_t *sdu = frame + 6u;
        uint32_t sduLen = totalLen - 6u;

        if (svc == 0x00u) {
            if (sduLen < 6u) __atomic_add_fetch(&ingress.shortSdu, 1u, __ATOMIC_RELAXED);
            handleQmuxCtl(sdu, sduLen);
            return;
        }
        if (sduLen < 7u) {
            __atomic_add_fetch(&ingress.shortSdu, 1u, __ATOMIC_RELAXED);
            return;
        }

        uint8_t  qmiType = sdu[0];
        uint16_t txnId   = bbRd16le(sdu + 1u);
        uint16_t msgId   = bbRd16le(sdu + 3u);
        uint16_t tlvLen  = bbRd16le(sdu + 5u);
        if (svc == 42u) {
            __atomic_add_fetch(&ingress.dsd, 1u, __ATOMIC_RELAXED);
            if (msgId == 0x004eu && qmiType != 0u)
                __atomic_add_fetch(&ingress.switchNonRequest, 1u, __ATOMIC_RELAXED);
        }

        // F440: Virtual local QMI BSP (svc=226 / 0xE2) service for QMIMav13ActivationCommandDriver.
        if (svc == kQmiSvcBsp) {
            bool validClient = false;
            IOLockLock(st->qmuxLock);
            for (uint32_t i = 0u; i < kQmuxMaxClients; ++i) {
                if (st->clients[i].inUse && st->clients[i].ownerUc == this &&
                    st->clients[i].svc == kQmiSvcBsp && st->clients[i].cid == cid) {
                    validClient = true;
                    break;
                }
            }
            IOLockUnlock(st->qmuxLock);
            BspA000Req464 a000Req464{};
            bool a000Parsed464 = false;
            uint16_t a000Err464 = 0x005Eu;
            if (validClient && qmiType == 0x00u) {
                if (msgId == 0xB00Cu) __atomic_add_fetch(&st->bspB00cCnt, 1u, __ATOMIC_RELAXED);
                else if (msgId == 0xA000u) {
                    uint32_t ac = __atomic_add_fetch(&st->bspA000Cnt, 1u, __ATOMIC_RELAXED);
                    a000Parsed464 = parseBspA000Req464(sdu, sduLen, a000Req464);
                    a000Err464 = a000Parsed464 ? 0u : 0x0030u;
                    if (st->logFn && (ac <= 4u || !a000Parsed464 || a000Req464.segNum == 0u ||
                                      (uint32_t)a000Req464.segNum + 1u == (uint32_t)a000Req464.totalSeg)) {
                        st->logFn("[q] BSP-A000#%u c=%u x=%x l=%u t=%u s=%u/%u -> %s\n", ac, (unsigned)cid, (unsigned)txnId, sduLen,
                                  (unsigned)a000Req464.fileType, (unsigned)a000Req464.segNum, (unsigned)a000Req464.totalSeg,
                                  a000Parsed464 ? "A000-OK" : "A000-BAD(30)");
                    }
                } else if (msgId == 0xB001u) __atomic_add_fetch(&st->bspB001Cnt, 1u, __ATOMIC_RELAXED);
                const uint64_t bspReqNs463 = bbMonoNs463();
                IOLockLock(st->qmuxLock);
                captureBspTlvShape463(st->diag463, msgId, sdu, sduLen);
                if (msgId == 0xA000u) {
                    st->diag463.lastA000Ns = bspReqNs463;
                    BspA000State464 &a464 = st->a000State464;
                    ++a464.reqs;
                    if (a000Parsed464) {
                        ++a464.ok;
                        if ((uint32_t)a000Req464.segNum + 1u == (uint32_t)a000Req464.totalSeg) ++a464.done;
                        a464.lastType = a000Req464.fileType;
                        a464.lastFlags = a000Req464.flags;
                        a464.lastSeg = a000Req464.segNum;
                        a464.lastTotal = a000Req464.totalSeg;
                    } else {
                        ++a464.bad;
                    }
                    a464.lastErr = a000Err464;
                    if (a000Parsed464 && a000Req464.fileType == 9u && a000Req464.segNum == 0u) {
                        uint16_t pv466 = 0u;
                        const uint8_t *pvp466 = findTlv(sdu + 7u, bbRd16le(sdu + 5u), 0x01u, &pv466);
                        if (pvp466 && pv466 > 6u) {
                            uint16_t n466 = (uint16_t)(pv466 - 6u);
                            if (n466 > 8u) n466 = 8u;
                            memcpy(st->e00dState466.priHead, pvp466 + 6u, n466);
                            st->e00dState466.priHeadLen = (uint8_t)n466;
                        }
                    }
                }
                else if (msgId == 0xE00Du) {
                    ++st->e00dState466.ok;
                    st->e00dState466.lastLen = (uint16_t)(sduLen > 0xFFFFu ? 0xFFFFu : sduLen);
                }
                else if (msgId == 0xE001u) st->diag463.lastE001Ns = bspReqNs463;
                else if (msgId == 0xB001u) st->diag463.lastB001Ns = bspReqNs463;
                recordBspEvtLocked463(st, bspReqNs463, kEvt463BspReq, kQmiSvcBsp, msgId,
                                      (uint16_t)(sduLen > 0xFFFFu ? 0xFFFFu : sduLen),
                                      (msgId == 0xB00Cu || msgId == 0xE00Du) ? 0u : ((msgId == 0xA000u) ? a000Err464 : 0x005eu));
                IOLockUnlock(st->qmuxLock);
            }
            uint32_t lg = __atomic_add_fetch(&st->qmuxTxLogCnt, 1u, __ATOMIC_RELAXED);
            bbLiveRec(st, "BSP#%u c=%u t=%u m=%04x x=%x l=%u%s", lg, (unsigned)cid,
                      (unsigned)qmiType, (unsigned)msgId, (unsigned)txnId, sduLen,
                      validClient ? "" : " DROP");
            if (st->logFn && lg <= 600u) {
                if (validClient) {
                    st->logFn("[q] BSP-TX#%u c=%u t=%u m=%04x x=%x l=%u -> %s\n",
                              lg, (unsigned)cid, (unsigned)qmiType, (unsigned)msgId, (unsigned)txnId, sduLen,
                              (msgId == 0xB00Cu) ? "OK+IND" : (msgId == 0xE00Du ? "E00D-OK" : (msgId == 0xA000u ? (a000Parsed464 ? "A000-OK" : "A000-BAD(30)") : "UNSUP(5e)")));
                } else {
                    st->logFn("[qmux] TX-DROP (%s) unmapped BSP cid=%u msg=0x%04x len=%u\n",
                              protoName, (unsigned)cid, (unsigned)msgId, sduLen);
                }
            }
            if (!validClient) return;
            if (qmiType == 0x00u) {
                uint8_t resp[20];
                resp[0] = 0x01u;
                bbWr16le(resp + 1u, 19u);
                resp[3] = 0x80u;
                resp[4] = kQmiSvcBsp;
                resp[5] = cid;
                resp[6] = 0x02u; // QMI_RESPONSE
                bbWr16le(resp + 7u, txnId);
                bbWr16le(resp + 9u, msgId);
                bbWr16le(resp + 11u, 7u);
                resp[13] = 0x02u;
                bbWr16le(resp + 14u, 4u);
                if (msgId == 0xB00Cu || msgId == 0xE00Du) {
                    resp[16] = 0u; resp[17] = 0u; resp[18] = 0u; resp[19] = 0u;
                } else {
                    // F441: Return QMI_RESULT_FAILURE / QMI_ERR_OP_NOT_SUPPORTED (0x005E)
                    // so callers safely skip TLV parsing instead of throwing vector out_of_range.
                    resp[16] = 0x01u; resp[17] = 0x00u; resp[18] = 0x5Eu; resp[19] = 0x00u;
                }
                if (msgId == 0xA000u) {
                    uint8_t resp464[28];
                    const uint32_t respLen464 = buildBspA000Resp464(cid, txnId, a000Parsed464, a000Req464.segNum,
                                                                    a000Req464.totalSeg, resp464, sizeof(resp464), nullptr);
                    if (respLen464) deliverRxFrame(resp464, respLen464, nullptr, 0u);
                    if (a000Parsed464 && ((uint32_t)a000Req464.segNum + 1u == (uint32_t)a000Req464.totalSeg)) {
                        IOLockLock(st->qmuxLock);
                        uint16_t indTxn465 = (uint16_t)(++st->bspIndTxn);
                        if (indTxn465 == 0u) indTxn465 = (uint16_t)(++st->bspIndTxn);
                        IOLockUnlock(st->qmuxLock);
                        uint8_t ind465[24];
                        const uint32_t indLen465 = buildBspA001Ind465(cid, indTxn465, a000Req464.fileType, 0u,
                                                                     a000Req464.hasSlot, a000Req464.slot0,
                                                                     ind465, sizeof(ind465));
                        if (indLen465) {
                            deliverRxFrame(ind465, indLen465, nullptr, 0u);
                            const uint64_t indNs465 = bbMonoNs463();
                            IOLockLock(st->qmuxLock);
                            BspA001State465 &s465 = st->a001State465;
                            ++s465.sent;
                            if (a000Req464.hasSlot) ++s465.withSlot;
                            s465.lastTxn = indTxn465;
                            s465.lastType = a000Req464.fileType;
                            s465.lastResult = 0u;
                            s465.lastSlot = a000Req464.slot0;
                            s465.lastHasSlot = a000Req464.hasSlot ? 1u : 0u;
                            recordBspEvtLocked463(st, indNs465, kEvt463BspIndSync, kQmiSvcBsp, 0xA001u,
                                                  (uint16_t)indLen465,
                                                  (uint16_t)(a000Req464.hasSlot ? (0x100u | a000Req464.slot0) : 0u));
                            IOLockUnlock(st->qmuxLock);
                            bbLiveRec(st, "BSP-IND c=%u m=a001 l=%u t=%u r=0 hs=%u sl=%u",
                                      (unsigned)cid, indLen465, (unsigned)a000Req464.fileType,
                                      a000Req464.hasSlot ? 1u : 0u, (unsigned)a000Req464.slot0);
                            if (st->logFn && lg <= 600u) {
                                st->logFn("[q] BSP-IND c=%u m=a001 len=%u t=%u r=0 hs=%u sl=%u\n",
                                          (unsigned)cid, indLen465, (unsigned)a000Req464.fileType,
                                          a000Req464.hasSlot ? 1u : 0u, (unsigned)a000Req464.slot0);
                            }
                        }
                    }
                } else {
                    deliverRxFrame(resp, 20u, nullptr, 0u);
                }
                if (msgId == 0xB00Cu) {
                    bool hasIccSnap[2] = { false, false };
                    bool hasImsSnap[2] = { false, false };
                    uint8_t iccSnap[2][10];
                    uint8_t imsSnap[2][8];
                    bzero(iccSnap, sizeof(iccSnap));
                    bzero(imsSnap, sizeof(imsSnap));
                    uint16_t indTxn = 1u;
                    IOLockLock(st->qmuxLock);
                    int subIdx = -1;
                    for (uint32_t k = 0u; k < 8u; ++k) {
                        if (st->bspSubs[k].inUse && st->bspSubs[k].ownerUc == this && st->bspSubs[k].cid == cid) {
                            subIdx = (int)k;
                            break;
                        }
                        if (subIdx < 0 && !st->bspSubs[k].inUse) {
                            subIdx = (int)k;
                        }
                    }
                    if (subIdx >= 0) {
                        st->bspSubs[subIdx].inUse = true;
                        st->bspSubs[subIdx].cid = cid;
                        st->bspSubs[subIdx].ownerUc = this;
                    }
                    // F451: Include cached dual-slot TLV 0x42/0x43/0x46/0x47 alongside non-zero PRI 0x40/0x41 (1.0.1).
                    unsigned ready455=complete455(st);
                    unsigned want455=st->mapKnown ? st->presentMask : 3u;
                    if (ready455 && deferSlot2Identity462(st, want455)) {
                        queueIds455(st);
                        ready455 = 0;
                    } else if (ready455 && !mayPublish455(want455,ready455,false)) {
                        queueIds455(st); ready455 &= st->published455;
                    }
                    for (unsigned s=0;s<2;++s) {
                        if (ready455 & (1u<<s)) {
                            hasIccSnap[s] = true;
                            hasImsSnap[s] = true;
                            memcpy(iccSnap[s], st->bspIccid[s], 10u);
                            memcpy(imsSnap[s], st->bspImsi[s], 8u);
                            if (!st->bspIndSentWithSim[s]) queueIds455(st);
                        }
                    }
                    indTxn = (uint16_t)(++st->bspIndTxn);
                    if (indTxn == 0u) indTxn = (uint16_t)(++st->bspIndTxn);
                    IOLockUnlock(st->qmuxLock);

                    uint8_t ind[160];
                    uint32_t indLen = bbBuildBspB00cInd(cid, indTxn, hasIccSnap, iccSnap, hasImsSnap, imsSnap, ind, sizeof(ind));
                    if (indLen > 0u) {
                        deliverRxFrame(ind, indLen, nullptr, 0u);
                        const uint8_t syncSim463 = (uint8_t)(((hasIccSnap[0] && hasImsSnap[0]) ? 1u : 0u) |
                                                             ((hasIccSnap[1] && hasImsSnap[1]) ? 2u : 0u));
                        const uint64_t syncIndNs463 = bbMonoNs463();
                        IOLockLock(st->qmuxLock);
                        if (syncSim463 && !st->diag463.firstFullB00cNs) st->diag463.firstFullB00cNs = syncIndNs463;
                        recordBspEvtLocked463(st, syncIndNs463, kEvt463BspIndSync, kQmiSvcBsp, 0xB00Cu,
                                              (uint16_t)indLen, syncSim463);
                        IOLockUnlock(st->qmuxLock);
                        bbLiveRec(st, "BSP-IND c=%u m=b00c l=%u s1=%u/%u s2=%u/%u",
                                  (unsigned)cid, indLen,
                                  hasIccSnap[0] ? 1u : 0u, hasImsSnap[0] ? 1u : 0u,
                                  hasIccSnap[1] ? 1u : 0u, hasImsSnap[1] ? 1u : 0u);
                        if (st->logFn && lg <= 600u) {
                            st->logFn("[q] BSP-IND c=%u m=b00c len=%u (Activated + Slot1/2 + Gemini + 5G, s1=%u/%u s2=%u/%u)\n",
                                      (unsigned)cid, indLen,
                                      hasIccSnap[0] ? 1u : 0u, hasImsSnap[0] ? 1u : 0u,
                                      hasIccSnap[1] ? 1u : 0u, hasImsSnap[1] ? 1u : 0u);
                        }
                    }
                }
            }
            return;
        }

        // PERIDOT_F503_IMS_MS52: Virtual local QMI Media Service (svc=82 / 0x52) for QMIRTPCommandDriver.
        if (svc == kQmiSvcMs) {
            bool validClient = false;
            IOLockLock(st->qmuxLock);
            for (uint32_t i = 0u; i < kQmuxMaxClients; ++i) {
                if (st->clients[i].inUse && st->clients[i].ownerUc == this &&
                    st->clients[i].svc == kQmiSvcMs && st->clients[i].cid == cid) {
                    validClient = true;
                    break;
                }
            }
            IOLockUnlock(st->qmuxLock);
            if (!validClient) {
                if (st->logFn && __atomic_load_n(&st->ims500.ms52Req, __ATOMIC_RELAXED) < 64u) {
                    st->logFn("[q] F503 MS52 DROP c=%u m=%04x\n", (unsigned)cid, (unsigned)msgId);
                }
                return;
            }
            if (qmiType == 0x00u) {
                uint32_t reqCnt = __atomic_add_fetch(&st->ims500.ms52Req, 1u, __ATOMIC_RELAXED);
                bbLiveRec(st, "MS52 c=%u m=%04x x=%x l=%u", (unsigned)cid, (unsigned)msgId, (unsigned)txnId, sduLen);
                if (st->logFn && reqCnt <= 64u) {
                    st->logFn("[q] F503 MS52 RX c=%u m=%04x x=%x l=%u\n",
                              (unsigned)cid, (unsigned)msgId, (unsigned)txnId, sduLen);
                }
                uint8_t resp[20];
                uint32_t respLen = bbBuildMs52Resp503(cid, txnId, msgId, resp, sizeof(resp));
                if (respLen > 0u) {
                    deliverRxFrame(resp, respLen, nullptr, 0u);
                }
                if (msgId == 0x003Fu) {
                    uint16_t indTxn = (uint16_t)(__atomic_add_fetch(&st->ims500.ms52Txn, 1u, __ATOMIC_RELAXED) & 0xFFFFu);
                    if (indTxn == 0u) {
                        indTxn = (uint16_t)(__atomic_add_fetch(&st->ims500.ms52Txn, 1u, __ATOMIC_RELAXED) & 0xFFFFu);
                    }
                    uint32_t indCnt = __atomic_add_fetch(&st->ims500.ms52Ind, 1u, __ATOMIC_RELAXED);
                    uint8_t ind[20];
                    uint32_t indLen = bbBuildMs52InitInd503(cid, indTxn, 0u, ind, sizeof(ind));
                    if (indLen > 0u) {
                        deliverRxFrame(ind, indLen, nullptr, 0u);
                    }
                    if (st->logFn && indCnt <= 64u) {
                        st->logFn("[q] F503 MS52 INIT-IND c=%u txn=%u\n", (unsigned)cid, (unsigned)indTxn);
                    }
                } else if (msgId == 0x004Fu) {
                    uint32_t apnType = 0u;
                    if (sduLen > 7u) {
                        uint16_t al = 0u;
                        uint16_t rem = (uint16_t)((sduLen - 7u > 0xFFFFu) ? 0xFFFFu : (sduLen - 7u));
                        const uint8_t *av = findTlv(sdu + 7u, rem, 0x10u, &al);
                        if (av && al >= 4u) {
                            apnType = (uint32_t)av[0] | ((uint32_t)av[1] << 8) | ((uint32_t)av[2] << 16) | ((uint32_t)av[3] << 24);
                        } else if (av && al >= 1u) {
                            apnType = (uint32_t)av[0];
                        }
                    }
                    uint16_t indTxn = (uint16_t)(__atomic_add_fetch(&st->ims500.ms52Txn, 1u, __ATOMIC_RELAXED) & 0xFFFFu);
                    if (indTxn == 0u) {
                        indTxn = (uint16_t)(__atomic_add_fetch(&st->ims500.ms52Txn, 1u, __ATOMIC_RELAXED) & 0xFFFFu);
                    }
                    uint32_t indCnt = __atomic_add_fetch(&st->ims500.ms52Ind, 1u, __ATOMIC_RELAXED);
                    uint8_t ind[28];
                    uint32_t indLen = bbBuildMs52UninitAllInd504(cid, indTxn, 0u, apnType, ind, sizeof(ind));
                    if (indLen > 0u) {
                        deliverRxFrame(ind, indLen, nullptr, 0u);
                    }
                    if (st->logFn && indCnt <= 64u) {
                        st->logFn("[q] F504 MS52 UNINIT-IND c=%u apn=%u txn=%u\n", (unsigned)cid, apnType, (unsigned)indTxn);
                    }
                } else if (msgId == 0x0041u) {
                    uint32_t sessId = 0u;
                    if (sduLen > 7u) {
                        uint16_t sl = 0u;
                        uint16_t rem = (uint16_t)((sduLen - 7u > 0xFFFFu) ? 0xFFFFu : (sduLen - 7u));
                        const uint8_t *sv = findTlv(sdu + 7u, rem, 0x12u, &sl);
                        if (sv && sl >= 4u) {
                            sessId = (uint32_t)sv[0] | ((uint32_t)sv[1] << 8) | ((uint32_t)sv[2] << 16) | ((uint32_t)sv[3] << 24);
                        }
                    }
                    uint16_t indTxn = (uint16_t)(__atomic_add_fetch(&st->ims500.ms52Txn, 1u, __ATOMIC_RELAXED) & 0xFFFFu);
                    if (indTxn == 0u) {
                        indTxn = (uint16_t)(__atomic_add_fetch(&st->ims500.ms52Txn, 1u, __ATOMIC_RELAXED) & 0xFFFFu);
                    }
                    uint32_t indCnt = __atomic_add_fetch(&st->ims500.ms52Ind, 1u, __ATOMIC_RELAXED);
                    uint8_t qmiSessId = (uint8_t)((indTxn % 250u) + 1u);
                    uint8_t ind[32];
                    uint32_t indLen = bbBuildMs52SessInitInd505(cid, indTxn, 0u, qmiSessId, sessId, ind, sizeof(ind));
                    if (indLen > 0u) {
                        deliverRxFrame(ind, indLen, nullptr, 0u);
                    }
                    bbLiveRec(st, "MS52-SINIT c=%u qs=%u sid=%u", (unsigned)cid, (unsigned)qmiSessId, sessId);
                    if (st->logFn && indCnt <= 64u) {
                        st->logFn("[q] F505 MS52 SESS-INIT-IND c=%u qs=%u sid=%u txn=%u\n",
                                  (unsigned)cid, (unsigned)qmiSessId, sessId, (unsigned)indTxn);
                    }
                } else if (msgId == 0x0042u || msgId == 0x0043u) {
                    uint8_t qmiSessId = 1u;
                    if (sduLen > 7u) {
                        uint16_t ql = 0u;
                        uint16_t rem = (uint16_t)((sduLen - 7u > 0xFFFFu) ? 0xFFFFu : (sduLen - 7u));
                        const uint8_t *qv = findTlv(sdu + 7u, rem, 0x01u, &ql);
                        if (qv && ql >= 1u) {
                            qmiSessId = qv[0];
                        }
                    }
                    uint16_t indTxn = (uint16_t)(__atomic_add_fetch(&st->ims500.ms52Txn, 1u, __ATOMIC_RELAXED) & 0xFFFFu);
                    if (indTxn == 0u) {
                        indTxn = (uint16_t)(__atomic_add_fetch(&st->ims500.ms52Txn, 1u, __ATOMIC_RELAXED) & 0xFFFFu);
                    }
                    uint32_t indCnt = __atomic_add_fetch(&st->ims500.ms52Ind, 1u, __ATOMIC_RELAXED);
                    uint8_t ind[24];
                    uint32_t indLen = bbBuildMs52SessIdInd505(cid, indTxn, msgId, 0u, qmiSessId, ind, sizeof(ind));
                    if (indLen > 0u) {
                        deliverRxFrame(ind, indLen, nullptr, 0u);
                    }
                    if (st->logFn && indCnt <= 64u) {
                        st->logFn("[q] F505 MS52 SESS-IND c=%u m=%04x qs=%u txn=%u\n",
                                  (unsigned)cid, (unsigned)msgId, (unsigned)qmiSessId, (unsigned)indTxn);
                    }
                }
            }
            return;
        }

        if (svc == kQmiSvcRfs) {
            bool validClient = false;
            IOLockLock(st->qmuxLock);
            for (uint32_t i = 0u; i < kQmuxMaxClients; ++i) {
                if (st->clients[i].inUse && st->clients[i].ownerUc == this &&
                    st->clients[i].svc == kQmiSvcRfs && st->clients[i].cid == cid) {
                    validClient = true;
                    break;
                }
            }
            IOLockUnlock(st->qmuxLock);
            if (!validClient) return;
            if (qmiType == 0x00u) {
                uint32_t cnt524 = 0u;
                if (msgId == 0x0800u) cnt524 = __atomic_add_fetch(&st->rfs524.indCnt, 1u, __ATOMIC_RELAXED);
                else if (msgId == 0x0020u) cnt524 = __atomic_add_fetch(&st->rfs524.syncCnt, 1u, __ATOMIC_RELAXED);
                else cnt524 = __atomic_add_fetch(&st->rfs524.otherCnt, 1u, __ATOMIC_RELAXED);
                uint8_t resp524[32];
                uint32_t respLen524 = bbBuildRfs44Resp524(cid, txnId, msgId, resp524, sizeof(resp524));
                if (respLen524 > 0u) {
                    deliverRxFrame(resp524, respLen524, nullptr, 0u);
                }
                bbLiveRec(st, "F524-RFS44 c=%u m=%04x x=%x -> %s",
                          (unsigned)cid, (unsigned)msgId, (unsigned)txnId,
                          (msgId == 0x0020u) ? "NO_NEW_DATA(1f)" : "OK");
                if (st->logFn && cnt524 <= 32u) {
                    st->logFn("[q] F524 RFS44 c=%u m=%04x x=%x -> %s (#%u)\n",
                              (unsigned)cid, (unsigned)msgId, (unsigned)txnId,
                              (msgId == 0x0020u) ? "NO_NEW_DATA(1f)" : "OK", cnt524);
                }
            }
            return;
        }

        // F443: Stop CommCenter QMIDataContext WDS 0x0020 (START_NETWORK_INTERFACE) retry storm
        // AND prevent the hang/baseband-reset loop observed in F442.
        // startNetworkIfaceResult waits for WDS_PKT_SRVC_STATUS_IND (0x0022) when TLV 0x11 type=6 (3GPP).
        // Immediately follow the 32B CALL_FAILED response with a 30B DISCONNECTED indication (omitting
        // TLV 0x12 IP Family so handleWdsPacketSvcStatusInd matches the client's IPv4/IPv6 model).
        if (svc == 0x01u && msgId == 0x0020u && qmiType == 0x00u) {
            bool validWds = false;
            bool passIms500 = false;
            uint8_t w20Sub = 0u, w20Fam500 = 0u, w20CcMux500 = 0xFFu, w20IpaMux500 = 0xFFu, w20Prof500 = 0xFFu;
            char w20Apn500[32];
            w20Apn500[0] = '\0';
            Wds20Sub469 w20Snap{};
            IOLockLock(st->qmuxLock);
            for (uint32_t i = 0u; i < kQmuxMaxClients; ++i) {
                if (st->clients[i].inUse && st->clients[i].ownerUc == this &&
                    st->clients[i].svc == 0x01u && st->clients[i].cid == cid) {
                    ++st->route456.start[st->clients[i].bound456];
                    w20Sub = st->clients[i].bound456;
                    w20Fam500 = st->clients[i].wdsIpFam500;
                    w20CcMux500 = st->clients[i].wdsCcMux500;
                    w20IpaMux500 = st->clients[i].wdsIpaMux500;
                    if (7u + tlvLen <= sduLen) {
                        bbRecordWds20_469(st->diag469, w20Sub, sdu + 7u, (uint16_t)tlvLen);
                        w20Snap = st->diag469.wds20[w20Sub > 2u ? 0u : w20Sub];
                        uint16_t al = 0u, pl = 0u;
                        const uint8_t *av = findTlv(sdu + 7u, tlvLen, 0x14u, &al);
                        if (av && al > 0u) bbSanitizeApn500(av, al, w20Apn500);
                        const uint8_t *pv = findTlv(sdu + 7u, tlvLen, 0x31u, &pl);
                        if (pv && pl >= 1u) w20Prof500 = pv[0];
                        if (bbShouldPassWds20_500(st->ims500, w20Fam500, w20Prof500, w20Apn500)) {
                            st->clients[i].wdsIsIms500 = 1u;
                            ++st->ims500.w20Pass;
                            passIms500 = true;
                        }
                    }
                    validWds = true;
                    break;
                }
            }
            if (!validWds) ++st->route456.startMiss;
            IOLockUnlock(st->qmuxLock);
            if (!validWds) return;
            if (passIms500) {
                bbLiveRec(st, "WDS20-IMS c=%u p=%u m=%u->%u", (unsigned)cid, (unsigned)w20Prof500,
                          (unsigned)w20CcMux500, (unsigned)w20IpaMux500);
                if (st->logFn) {
                    st->logFn("[qmux] F500 PASS IMS WDS START_NET(0x0020) c=%u sub=%u p=%u fam=%u ccMux=%u ipaMux=%u apn=%s\n",
                              (unsigned)cid, (unsigned)w20Sub, (unsigned)w20Prof500, (unsigned)w20Fam500,
                              (unsigned)w20CcMux500, (unsigned)w20IpaMux500, w20Apn500);
                }
                /* fall through to forward IMS START_NETWORK_INTERFACE to MPSS */
            } else {
            uint32_t blk = __atomic_add_fetch(&st->qmuxBlocked, 1u, __ATOMIC_RELAXED);
            bbLiveRec(st, "WDS20+IND#%u c=%u x=%x", blk, (unsigned)cid, (unsigned)txnId);
            if (st->logFn && blk <= 32u) {
                st->logFn("[qmux] F470 GUARD WDS START_NET(0x0020) c=%u x=%x -> CALL_FAILED+MIP(1/1)+IND(0x0022,EHRPD 8/1) (#%u)\n",
                          (unsigned)cid, (unsigned)txnId, blk);
            }
            if (st->logFn && blk <= 32u) {
                st->logFn("[qmux] F469 WDS20 sub=%u p=%u ip=%u ct=%u apn=%s ims=%u (#%u)\n",
                          (unsigned)w20Sub, (unsigned)w20Snap.lastProf, (unsigned)w20Snap.lastIpFam,
                          (unsigned)w20Snap.lastCallType, w20Snap.lastApn, (unsigned)w20Snap.imsCnt, blk);
            }
            uint8_t wdsResp[32];
            uint8_t wdsInd[30];
            uint16_t indTxn = (uint16_t)((blk & 0x7FFFu) | 1u);
            bbBuildWdsGuard470(cid, txnId, indTxn, wdsResp, wdsInd);
            deliverRxFrame(wdsResp, 32u, nullptr, 0u);
            deliverRxFrame(wdsInd, 30u, nullptr, 0u);
            return;
            }
        }

        // F451: Emulate Apple-proprietary WDS AttachAPN commands (Mav20/Mav30QMIAttachApnCommandDriver:
            // F455: forward 0x00AF to the real WDS client. Only emulate 0xC8 and 0xD2
        // so SM8635 MPSS rejection does not trigger CommCenter "Resetting baseband after Failure to Push".
        if (svc == 0x01u && qmiType == 0x00u &&
                (msgId == 0x00C8u || msgId == 0x00D2u)) {
            bool validWds = false;
            IOLockLock(st->qmuxLock);
            for (uint32_t i = 0u; i < kQmuxMaxClients; ++i) {
                if (st->clients[i].inUse && st->clients[i].ownerUc == this &&
                    st->clients[i].svc == 0x01u && st->clients[i].cid == cid) {
                    validWds = true;
                    break;
                }
            }
            IOLockUnlock(st->qmuxLock);
            if (!validWds) return;
            uint32_t attN = __atomic_add_fetch(&st->wdsAttachApnCnt, 1u, __ATOMIC_RELAXED);
            bbLiveRec(st, "WDS-ATT#%u c=%u m=%04x x=%x -> OK", attN, (unsigned)cid, (unsigned)msgId, (unsigned)txnId);
            if (st->logFn && attN <= 32u) {
                st->logFn("[qmux] F451 WDS AttachAPN(0x%04x) c=%u x=%x l=%u -> OK (#%u)\n",
                          (unsigned)msgId, (unsigned)cid, (unsigned)txnId, sduLen, attN);
            }
            uint8_t attResp[20];
            attResp[0] = 0x01u;
            bbWr16le(attResp + 1u, 19u);
            attResp[3] = 0x80u;
            attResp[4] = 0x01u;
            attResp[5] = cid;
            attResp[6] = 0x02u; // QMI_RESPONSE
            bbWr16le(attResp + 7u, txnId);
            bbWr16le(attResp + 9u, msgId);
            bbWr16le(attResp + 11u, 7u);
            attResp[13] = 0x02u; // TLV ResultCode
            bbWr16le(attResp + 14u, 4u);
            attResp[16] = 0x00u; attResp[17] = 0x00u;
            attResp[18] = 0x00u; attResp[19] = 0x00u;
            deliverRxFrame(attResp, 20u, nullptr, 0u);
            return;
        }

        // F471: pass ONLINE(0) and LPM(1) through to real SM8635 MPSS for airplane mode;
        // keep blocking dangerous modes (FTM/OFFLINE/RESET/SHUT_DOWN/PLPM/MODE_ONLY_LPM).
        if (svc == 0x02u && msgId == 0x002Eu && qmiType == 0x00u) {
            uint16_t ml = 0u;
            const uint8_t *mv = (7u + tlvLen <= sduLen) ? findTlv(sdu + 7u, tlvLen, 0x01u, &ml) : nullptr;
            if (mv && ml >= 1u) {
                if (mv[0] == 0u || mv[0] == 1u) {
                    uint32_t passN = (mv[0] == 0u)
                        ? __atomic_add_fetch(&st->dmsPassOnline471, 1u, __ATOMIC_RELAXED)
                        : __atomic_add_fetch(&st->dmsPassLpm471, 1u, __ATOMIC_RELAXED);
                    bbLiveRec(st, "F471-DMS-PASS mode=%u c=%u", (unsigned)mv[0], (unsigned)cid);
                    if (st->logFn && passN <= 32u) {
                        st->logFn("[qmux] F471 DMS SET_OPERATING_MODE(%u) passthrough on %s (cid=%u)\n",
                                  (unsigned)mv[0], protoName, (unsigned)cid);
                    }
                } else {
                    uint32_t blk = __atomic_add_fetch(&st->dmsBlock471, 1u, __ATOMIC_RELAXED);
                    __atomic_add_fetch(&st->qmuxBlocked, 1u, __ATOMIC_RELAXED);
                    if (st->logFn && blk <= 32u) {
                        st->logFn("[qmux] GUARD blocked DMS SET_OPERATING_MODE(%u) on %s (cid=%u) -> synth OK\n",
                                  (unsigned)mv[0], protoName, (unsigned)cid);
                    }
                    uint8_t synth[20];
                    synth[0] = 0x01u;
                    bbWr16le(synth + 1u, 19u);
                    synth[3] = 0x80u;
                    synth[4] = 0x02u;
                    synth[5] = cid;
                    synth[6] = 0x02u; // QMI_RESPONSE
                    bbWr16le(synth + 7u, txnId);
                    bbWr16le(synth + 9u, 0x002Eu);
                    bbWr16le(synth + 11u, 7u);
                    synth[13] = 0x02u;
                    bbWr16le(synth + 14u, 4u);
                    synth[16] = 0u; synth[17] = 0u; synth[18] = 0u; synth[19] = 0u;
                    deliverRxFrame(synth, 20u, nullptr, 0u);
                    return;
                }
            }
        }

        uint32_t localPort = 0u;
        uint8_t  nasSub = 0u;
        int      slotIdx = -1;
        const bool switch456=svc==42u && msgId==0x004eu && qmiType==0;
        IOLockLock(st->qmuxLock);
        if (switch456) ++st->route456.seen;
        bool n33 = false;
        uint8_t n33Sub = 0u;
        Nas33Sub469 n33Snap{};
        for (uint32_t i = 0u; i < kQmuxMaxClients; ++i) {
            if (st->clients[i].inUse && st->clients[i].ownerUc == this &&
                st->clients[i].svc == svc && st->clients[i].cid == cid) {
                slotIdx = (int)i;
                localPort = kQmuxBasePort + i;
                nasSub = st->clients[i].nasSub;
                if (svc==1 && msgId==0x00afu && qmiType==0) {
                    auto &c=st->clients[i];
                    c.target456=7u+tlvLen<=sduLen ? sub456(sdu+7,tlvLen) : 0u;
                    c.bindTxn456=txnId; c.bindPending456=true; c.bound456=0;
                    ++st->route456.bind[c.target456];
                }
                if (svc == 3u && msgId == 0x0033u && qmiType == 0x00u && 7u + tlvLen <= sduLen) {
                    bbRecordNas33_469(st->diag469, nasSub, sdu + 7u, (uint16_t)tlvLen, (uint16_t)sduLen);
                    n33Sub = nasSub ? 1u : 0u;
                    n33Snap = st->diag469.nas33[n33Sub];
                    n33 = true;
                }
                if (svc == 3u && msgId == 0x0045u && qmiType == 0x00u) {
                    // NAS_BIND_SUBSCRIPTION: TLV 0x01 (1B) = 0 (Primary/Slot1) or 1 (Secondary/Slot2)
                    uint16_t sl = 0u;
                    const uint8_t *sv = (7u + tlvLen <= sduLen) ? findTlv(sdu + 7u, tlvLen, 0x01u, &sl) : nullptr;
                    if (sv && sl >= 1u) {
                        nasSub = (sv[0] == 1u) ? 1u : 0u;
                        st->clients[i].nasSub = nasSub;
                    }
                }
                break;
            }
        }

        uint16_t sendTxn = txnId;
        bool useNasMux = false;
        if (slotIdx >= 0 && svc == 3u && st->nasTxScratch && st->nasTxLock && sduLen <= kQmuxMaxFrame) {
            useNasMux = true;
            localPort = (nasSub == 1u) ? kNasMuxPort1 : kNasMuxPort0;
            uint16_t rt = (uint16_t)(st->nasNextTxn + 1u);
            if (rt == 0u || rt == 0xFFFFu) rt = 1u;
            st->nasNextTxn = rt;
            sendTxn = rt;

            int pIdx = -1;
            for (uint32_t k = 0u; k < kNasMuxPendSlots; ++k) {
                if (!st->nasPend[k].inUse) { pIdx = (int)k; break; }
            }
            if (pIdx < 0) {
                pIdx = (int)(st->nasEvictIdx % kNasMuxPendSlots);
                st->nasEvictIdx++;
            }
            st->nasPend[pIdx].inUse    = true;
            st->nasPend[pIdx].cid      = cid;
            st->nasPend[pIdx].realTxn  = rt;
            st->nasPend[pIdx].origTxn  = txnId;
            st->nasPend[pIdx].realPort = localPort;
            st->nasPend[pIdx].ownerUc  = this;
        } else if (slotIdx >= 0 && svc == 11u && qmiType == 0x00u && msgId == 0x0020u) {
            uint16_t uFid = 0u;
            uint8_t  uSlot = 0u;
            bool singleCardGw = false;
            if (bbParseUimReadTransparentReq(sdu, sduLen, &uFid, &uSlot, &singleCardGw, st)) {
                for (auto &p:st->uimPend) {
                    if (same456(p,localPort,cid,txnId)) p.inUse=false;
                    else if (p.inUse && p.cid==cid && p.txnId==txnId) ++st->route456.overlap;
                }
                uint32_t uIdx = st->uimPendNext % 32u;
                st->uimPendNext++;
                st->uimPend[uIdx].inUse   = true;
                st->uimPend[uIdx].port456=localPort;
                st->uimPend[uIdx].cid     = cid;
                st->uimPend[uIdx].slotIdx = uSlot;
                st->uimPend[uIdx].singleCardGw = singleCardGw;
                st->uimPend[uIdx].txnId   = txnId;
                st->uimPend[uIdx].fileId  = uFid;
                st->uimPend[uIdx].epoch = st->idEpoch[uSlot];
            }
        }
        if (switch456 && slotIdx<0) ++st->route456.miss;
        if (switch456 && slotIdx>=0) {
            st->ddsTarget=7u+tlvLen<=sduLen ? sub456(sdu+7,tlvLen) : 0u;
            if (!st->ddsTarget) ++st->route456.bad;
            st->ddsPort456=localPort;
            st->ddsLast455=st->ddsTarget;
            __atomic_store_n(&st->ddsAck,0u,__ATOMIC_RELEASE);
            __atomic_add_fetch(&st->ddsSeq455,1u,__ATOMIC_RELEASE);
            st->ddsTxn=txnId; st->ddsCid=cid;
        }
        IOLockUnlock(st->qmuxLock);

        if (n33) {
            bbLiveRec(st, "NAS33 s=%u mp=%04x/%u dom=%u", (unsigned)(n33Sub + 1u), (unsigned)n33Snap.modePref,
                      (unsigned)n33Snap.hasMode, (unsigned)n33Snap.dom);
            if (st->logFn && n33Snap.cnt <= 32u) {
                st->logFn("[q] F469 NAS33 sub=%u c=%u len=%u mp=%04x/%u dom=%u usg=%u vd=%u net=%u dur=%u\n",
                          (unsigned)(n33Sub + 1u), (unsigned)cid, (unsigned)n33Snap.lastLen, (unsigned)n33Snap.modePref,
                          (unsigned)n33Snap.hasMode, (unsigned)n33Snap.dom, (unsigned)n33Snap.usage,
                          (unsigned)n33Snap.voiceDom, (unsigned)n33Snap.netMode, (unsigned)n33Snap.dur);
            }
        }

        // F449: Lightweight observation for DSD SWITCH_DDS (0x004e), WDS SET_CLIENT_IP_FAMILY (0x004d),
        // and WDS BIND_SUBSCRIPTION (0x00A2).
        if (slotIdx >= 0 && qmiType == 0x00u && svc == 42u && msgId == 0x004eu) {
            uint32_t dCnt = __atomic_add_fetch(&st->dsdTxLogCnt, 1u, __ATOMIC_RELAXED);
            bbLiveRec(st, "DSD-DDS-TX#%u c=%u x=%x l=%u", dCnt, (unsigned)cid, (unsigned)txnId, sduLen);
            if (st->logFn && dCnt <= 32u) {
                char hx[64];
                const uint8_t *tlvPtr = (sduLen > 7u) ? (sdu + 7u) : sdu;
                uint32_t tlvBytes = (sduLen > 7u) ? (sduLen - 7u) : 0u;
                bbFmtHex(tlvPtr, tlvBytes, 16u, hx, sizeof(hx));
                st->logFn("[q] DSD-SWITCH-DDS TX c=%u x=%x len=%u [%s]\n",
                          (unsigned)cid, (unsigned)txnId, sduLen, hx);
            }
        } else if (slotIdx >= 0 && qmiType == 0x00u && svc == 1u && msgId == 0x004du) {
            uint32_t bCnt = __atomic_add_fetch(&st->wdsBindLogCnt, 1u, __ATOMIC_RELAXED);
            uint16_t bl = 0u;
            const uint8_t *bv = (7u + tlvLen <= sduLen) ? findTlv(sdu + 7u, tlvLen, 0x01u, &bl) : nullptr;
            uint32_t famVal = (bv && bl >= 1u) ? (uint32_t)bv[0] : 0xffu;
            if (famVal == 4u || famVal == 6u) {
                IOLockLock(st->qmuxLock);
                st->clients[slotIdx].wdsIpFam500 = (uint8_t)famVal;
                IOLockUnlock(st->qmuxLock);
            }
            bbLiveRec(st, "WDS-IP-FAM c=%u fam=%u", (unsigned)cid, famVal);
            if (st->logFn && bCnt <= 32u) {
                st->logFn("[q] WDS-IP-FAM c=%u fam=%u\n", (unsigned)cid, famVal);
            }
        } else if (slotIdx >= 0 && qmiType == 0x00u && svc == 1u && msgId == 0x00A2u) {
            // F500: WDS 0x00A2 is BIND_MUX_DATA_PORT (not BIND_SUBSCRIPTION).
            uint32_t aCnt = __atomic_add_fetch(&st->ims500.a2Tx, 1u, __ATOMIC_RELAXED);
            uint8_t ccMux500 = 0xFFu, ipaMux500 = 0xFFu;
            uint8_t a2Buf500[128];
            uint32_t a2NewLen500 = 0u;
            bool rw500 = bbRewriteWdsBindMux500(sdu, sduLen, a2Buf500, sizeof(a2Buf500), &a2NewLen500, &ccMux500, &ipaMux500);
            if (rw500) {
                __atomic_add_fetch(&st->ims500.a2Rewrite, 1u, __ATOMIC_RELAXED);
                IOLockLock(st->qmuxLock);
                st->clients[slotIdx].wdsCcMux500  = ccMux500;
                st->clients[slotIdx].wdsIpaMux500 = ipaMux500;
                IOLockUnlock(st->qmuxLock);
            }
            bbLiveRec(st, "WDS-A2 c=%u rw=%u m=%u->%u", (unsigned)cid, rw500 ? 1u : 0u, (unsigned)ccMux500, (unsigned)ipaMux500);
            if (st->logFn && aCnt <= 32u) {
                char hx[96];
                const uint8_t *tp = (sduLen > 7u) ? (sdu + 7u) : sdu;
                uint32_t tl = (sduLen > 7u) ? (sduLen - 7u) : 0u;
                bbFmtHex(tp, tl, 24u, hx, sizeof(hx));
                st->logFn("[q] F501 WDS-A2 TX c=%u l=%u rw=%u m=%u->%u [%s]\n",
                          (unsigned)cid, sduLen, rw500 ? 1u : 0u, (unsigned)ccMux500, (unsigned)ipaMux500, hx);
            }
            if (rw500 && st->qmuxTxFn) {
                int rc = st->qmuxTxFn(localPort, svc, a2Buf500, a2NewLen500);
                if (rc == 0) __atomic_add_fetch(&st->qmuxQmiFwd, 1u, __ATOMIC_RELAXED);
                else if (st->logFn && aCnt <= 32u) st->logFn("[qmux] F500 WDS-A2 TX-ERR c=%u rc=%d\n", (unsigned)cid, rc);
                return;
            }
        } else if (slotIdx >= 0 && qmiType == 0x00u && svc == 1u &&
                   (msgId == 0x0027u || msgId == 0x0028u || msgId == 0x00C7u)) {
            uint32_t cCnt = __atomic_add_fetch(&st->ims500.c7Cnt, 1u, __ATOMIC_RELAXED);
            uint8_t prof = 0xFFu, ipFam = 0u, cls = 0u;
            char apn[32]; apn[0] = '\0';
            if (7u + tlvLen <= sduLen) {
                uint16_t pl = 0u, al = 0u;
                const uint8_t *pv = findTlv(sdu + 7u, tlvLen, 0x01u, &pl);
                if (pv && pl >= 2u) prof = pv[1];
                else if (pv && pl == 1u) prof = pv[0];
                const uint8_t *av = findTlv(sdu + 7u, tlvLen, 0x14u, &al);
                if (av && al > 0u) bbSanitizeApn500(av, al, apn);
            }
            IOLockLock(st->qmuxLock);
            ipFam = st->clients[slotIdx].wdsIpFam500;
            if (msgId == 0x0027u) {
                st->clients[slotIdx].wdsC27Pend500 = 1u;
                memcpy(st->clients[slotIdx].wdsC27Apn500, apn, sizeof(apn));
            } else if (prof < 32u) {
                cls = bbClassifyWdsProfile500(st->ims500, prof, ipFam, apn);
            }
            IOLockUnlock(st->qmuxLock);
            if (st->logFn && cCnt <= 32u) {
                char hx[96];
                const uint8_t *tp = (sduLen > 7u) ? (sdu + 7u) : sdu;
                uint32_t tl = (sduLen > 7u) ? (sduLen - 7u) : 0u;
                bbFmtHex(tp, tl, 24u, hx, sizeof(hx));
                st->logFn("[q] F500 WDS-PROF m=%04x c=%u p=%u fam=%u cls=%u apn=%s [%s]\n",
                          (unsigned)msgId, (unsigned)cid, (unsigned)prof, (unsigned)ipFam, (unsigned)cls, apn, hx);
            }
        }

        uint32_t lg = __atomic_add_fetch(&st->qmuxTxLogCnt, 1u, __ATOMIC_RELAXED);
        bbLiveRec(st, "T#%u s=%u c=%u m=%04x x=%x l=%u%s", lg, (unsigned)svc, (unsigned)cid,
                  (unsigned)msgId, (unsigned)txnId, sduLen, (slotIdx < 0) ? " DROP" : "");
        if (slotIdx < 0 || localPort == 0u) {
            if (st->logFn && lg <= 600u) {
                st->logFn("[qmux] TX-DROP (%s) unmapped svc=%u cid=%u msg=0x%04x len=%u\n",
                          protoName, (unsigned)svc, (unsigned)cid, (unsigned)msgId, sduLen);
            }
            return;
        }
        if (st->logFn && lg <= 600u) {
            if (svc == 11u) {
                char hx[160];
                bbFmtHex(sdu, sduLen, 48u, hx, sizeof(hx));
                st->logFn("[q] T#%u s=%u c=%u m=%04x x=%x l=%u [%s]\n",
                          lg, (unsigned)svc, (unsigned)cid, (unsigned)msgId, (unsigned)txnId, sduLen, hx);
            } else if (svc == 3u) {
                st->logFn("[q] T#%u s=3 c=%u/%u m=%04x x=%x->%x l=%u\n",
                          lg, (unsigned)cid, (unsigned)nasSub, (unsigned)msgId, (unsigned)txnId, (unsigned)sendTxn, sduLen);
            } else {
                st->logFn("[q] T#%u s=%u c=%u m=%04x x=%x l=%u\n",
                          lg, (unsigned)svc, (unsigned)cid, (unsigned)msgId, (unsigned)txnId, sduLen);
            }
        }
        if (st->qmuxTxFn) {
            int rc = 0;
            if (useNasMux) {
                IOLockLock(st->nasTxLock);
                memcpy(st->nasTxScratch, sdu, sduLen);
                bbWr16le(st->nasTxScratch + 1u, sendTxn);
                if (msgId == 0x0003u && qmiType == 0x00u && 7u + tlvLen <= sduLen) {
                    uint8_t *tp = st->nasTxScratch + 7u;
                    uint32_t toff = 0u;
                    while (toff + 3u <= tlvLen) {
                        uint8_t tt = tp[toff];
                        uint16_t tl = bbRd16le(tp + toff + 1u);
                        if (toff + 3u + tl > tlvLen) break;
                        if (tt >= 0x10u && tt < 0x50u && tl == 1u) {
                            if (tp[toff + 3u] != 0u) {
                                st->nasIndEnabled[nasSub][tt] = 1u;
                            } else if (st->nasIndEnabled[nasSub][tt] != 0u) {
                                tp[toff + 3u] = 1u;
                            }
                        }
                        toff += 3u + tl;
                    }
                }
                rc = st->qmuxTxFn(localPort, svc, st->nasTxScratch, sduLen);
                IOLockUnlock(st->nasTxLock);
            } else {
                rc = st->qmuxTxFn(localPort, svc, sdu, sduLen);
                if (rc == 0 && svc == 9u && qmiType == 0x00u && bbIsVoiceSsGuardMsg524(msgId)) {
                    const uint64_t now524 = bbMonoNs463();
                    IOLockLock(st->qmuxLock);
                    int slot524 = -1;
                    for (uint32_t k = 0u; k < kVoiceSsSlots524; ++k) {
                        if (st->voiceSs524.pend[k].inUse && st->voiceSs524.pend[k].ownerUc == this &&
                            st->voiceSs524.pend[k].cid == cid && st->voiceSs524.pend[k].txnId == txnId) {
                            slot524 = (int)k; break;
                        }
                    }
                    if (slot524 < 0) {
                        for (uint32_t k = 0u; k < kVoiceSsSlots524; ++k) {
                            if (!st->voiceSs524.pend[k].inUse) { slot524 = (int)k; break; }
                        }
                    }
                    if (slot524 < 0) {
                        uint32_t oldest = 0u;
                        for (uint32_t k = 1u; k < kVoiceSsSlots524; ++k) {
                            if (st->voiceSs524.pend[k].deadlineNs < st->voiceSs524.pend[oldest].deadlineNs) oldest = k;
                        }
                        slot524 = (int)oldest;
                    }
                    st->voiceSs524.pend[slot524].inUse = true;
                    st->voiceSs524.pend[slot524].cid = cid;
                    st->voiceSs524.pend[slot524].txnId = txnId;
                    st->voiceSs524.pend[slot524].msgId = msgId;
                    st->voiceSs524.pend[slot524].deadlineNs = now524 + kVoiceSsTimeoutNs524;
                    st->voiceSs524.pend[slot524].ownerUc = this;
                    ++st->voiceSs524.txCnt;
                    voiceSsScheduleLocked524(st, now524);
                    IOLockUnlock(st->qmuxLock);
                }
            }
            if (switch456) {
                IOLockLock(st->qmuxLock);
                if (!rc) ++st->route456.queued;
                else {
                    ++st->route456.failed;
                    if (matchDds456(st,localPort,cid,txnId)) st->ddsTarget=0;
                }
                IOLockUnlock(st->qmuxLock);
            }
            if (rc == 0) {
                __atomic_add_fetch(&st->qmuxQmiFwd, 1u, __ATOMIC_RELAXED);
            } else if (st->logFn && lg <= 600u) {
                st->logFn("[qmux] TX-ERR (%s) svc=%u port=0x%x rc=%d\n", protoName, (unsigned)svc, localPort, rc);
            }
        }
    }

public:
    void deliverRxFrame(const uint8_t *hdr, uint32_t hdrLen, const uint8_t *body, uint32_t bodyLen) {
        uint32_t totalLen = hdrLen + bodyLen;
        if (!ioLock || !rxRing || totalLen == 0u || totalLen > kQmuxMaxFrame) return;
        BbBridgeState *st = __atomic_load_n(&gBb, __ATOMIC_ACQUIRE);
        if (st) __atomic_add_fetch(&st->qmuxRx, 1u, __ATOMIC_RELAXED);

        QmuxPendingRead pr;
        bool havePend = false;
        IOLockLock(ioLock);
        if (closing) {
            IOLockUnlock(ioLock);
            return;
        }
        for (uint32_t i = 0u; i < kQmuxPendReads; ++i) {
            if (pend[i].valid) {
                pr = pend[i];
                pend[i].valid = false;
                havePend = true;
                break;
            }
        }
        if (!havePend) {
            if (rxCount >= kQmuxRxSlots) {
                rxHead = (rxHead + 1u) % kQmuxRxSlots;
                rxCount--;
                if (st) __atomic_add_fetch(&st->qmuxRxDrop, 1u, __ATOMIC_RELAXED);
            }
            QmuxRxEntry &e = rxRing[rxTail];
            e.len = (uint16_t)totalLen;
            if (hdrLen > 0u && hdr) memcpy(e.data, hdr, hdrLen);
            if (bodyLen > 0u && body) memcpy(e.data + hdrLen, body, bodyLen);
            rxTail = (rxTail + 1u) % kQmuxRxSlots;
            rxCount++;
            IOLockWakeup(ioLock, &rxCond, false);
        }
        IOLockUnlock(ioLock);
        if (havePend) {
            completeRead(pr, hdr, hdrLen, body, bodyLen);
        }
    }

    bool initWithTask(task_t owningTask, void *securityToken, UInt32 type,
                      OSDictionary *properties) override {
        if (!IOUserClient::initWithTask(owningTask, securityToken, type, properties)) {
            return false;
        }
        owner = nullptr;
        clientTask = owningTask;
        ioLock = nullptr;
        txLock = nullptr;
        closing = false;
        chanIdx = 0u;
        bzero(protoName, sizeof(protoName));
        bzero(pend, sizeof(pend));
        rxRing = nullptr;
        rxHead = rxTail = rxCount = rxCond = 0u;
        txScratch = nullptr;
        ctlScratch = nullptr;
        return true;
    }

    bool start(IOService *provider) override {
        if (!IOUserClient::start(provider)) return false;
        owner = OSDynamicCast(AppleBasebandPCIInterface, provider);
        if (!owner) return false;
        owner->retain();
        chanIdx = (uint8_t)owner->unitIdx;
        if (OSString *ps = OSDynamicCast(OSString, owner->getProperty("ABPInterfaceProtocol"))) {
            strncpy(protoName, ps->getCStringNoCopy(), sizeof(protoName) - 1u);
        } else {
            strncpy(protoName, chanIdx == 0u ? "qmux1" : "qmux2", sizeof(protoName) - 1u);
        }
        ioLock = IOLockAlloc();
        txLock = IOLockAlloc();
        rxRing = static_cast<QmuxRxEntry *>(IOMallocData(sizeof(QmuxRxEntry) * kQmuxRxSlots));
        txScratch  = static_cast<uint8_t *>(IOMallocData(kQmuxMaxFrame));
        ctlScratch = static_cast<uint8_t *>(IOMallocData(kQmuxMaxFrame));
        if (!ioLock || !txLock || !rxRing || !txScratch || !ctlScratch) {
            return false;
        }
        bzero(rxRing, sizeof(QmuxRxEntry) * kQmuxRxSlots);
        BbBridgeState *st = __atomic_load_n(&gBb, __ATOMIC_ACQUIRE);
        if (st) {
            uint32_t n = __atomic_add_fetch(&st->pciIfOpens, 1u, __ATOMIC_RELAXED);
            bbLiveRec(st, "PCI-OPEN#%u (%s) pid=%d", n, protoName, proc_selfpid());
            if (st->logFn && n <= 32u) {
                char pn[32]; bzero(pn, sizeof(pn));
                int pid = proc_selfpid();
                proc_name(pid, pn, (int)sizeof(pn));
                st->logFn("[bb-pci] AppleBasebandPCIUserClient (%s) opened #%u by [%s:%d]\n",
                          protoName, n, pn[0] ? pn : "?", pid);
            }
        }
        return true;
    }

    IOReturn clientClose(void) override {
        BbBridgeState *st = __atomic_load_n(&gBb, __ATOMIC_ACQUIRE);
        if (st) {
            uint32_t cln = __atomic_add_fetch(&st->pciClosedLogCnt, 1u, __ATOMIC_RELAXED);
            int pid = proc_selfpid();
            bbLiveRec(st, "PCI-CLOSE#%u (%s) pid=%d", cln, protoName, pid);
            if (st->logFn && cln <= 24u) {
                char pn[32]; bzero(pn, sizeof(pn));
                proc_name(pid, pn, (int)sizeof(pn));
                st->logFn("[bb-pci] AppleBasebandPCIUserClient (%s) closed #%u by [%s:%d]\n",
                          protoName, cln, pn[0] ? pn : "?", pid);
            }
        }
        if (ioLock) {
            IOLockLock(ioLock);
            closing = true;
            IOLockUnlock(ioLock);
        }
        releaseAllQmuxClients();
        abortAllPendingReads();
        if (owner) { owner->release(); owner = nullptr; }
        terminate();
        return kIOReturnSuccess;
    }

    IOReturn clientDied(void) override { return clientClose(); }

    void free(void) override {
        releaseAllQmuxClients();
        if (rxRing)     { IOFreeData(rxRing, sizeof(QmuxRxEntry) * kQmuxRxSlots); rxRing = nullptr; }
        if (txScratch)  { IOFreeData(txScratch, kQmuxMaxFrame); txScratch = nullptr; }
        if (ctlScratch) { IOFreeData(ctlScratch, kQmuxMaxFrame); ctlScratch = nullptr; }
        if (txLock)     { IOLockFree(txLock); txLock = nullptr; }
        if (ioLock)     { IOLockFree(ioLock); ioLock = nullptr; }
        if (owner)      { owner->release(); owner = nullptr; }
        IOUserClient::free();
    }

    IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *args,
                            IOExternalMethodDispatch * /*dispatch*/,
                            OSObject * /*target*/, void * /*reference*/) override {
        if (!args) return kIOReturnBadArgument;
        bool async = (args->asyncWakePort != MACH_PORT_NULL);
        uint64_t inS0 = (args->scalarInput && args->scalarInputCount > 0u) ? args->scalarInput[0] : 0u;
        BbBridgeState *st = __atomic_load_n(&gBb, __ATOMIC_ACQUIRE);
        if (st && selector != 2u && selector != 3u) {
            uint32_t n = __atomic_add_fetch(&st->pciIfCalls, 1u, __ATOMIC_RELAXED);
            logUcCall("bb-pci", n, selector, args, inS0, 0u);
        }

        switch (selector) {
        case 0u: // open
        case 7u: // startChannelAsync (must NOT abort pending reads!)
            if (async) {
                OSAsyncReference64 aRef;
                copyAsyncRef(aRef, args);
                IOUserClient::sendAsyncResult64(aRef, kIOReturnSuccess, nullptr, 0u);
            }
            return kIOReturnSuccess;

        case 1u: // close
            releaseAllQmuxClients();
            abortAllPendingReads();
            if (async) {
                OSAsyncReference64 aRef;
                copyAsyncRef(aRef, args);
                IOUserClient::sendAsyncResult64(aRef, kIOReturnSuccess, nullptr, 0u);
            }
            return kIOReturnSuccess;

        case 6u: { // abortChannelAsync(direction: 0=RX, 1=TX, 2=BOTH)
            uint64_t dir = (args->scalarInput && args->scalarInputCount >= 1u) ? args->scalarInput[0] : 2u;
            if (dir != 1u) abortAllPendingReads();
            if (async) {
                OSAsyncReference64 aRef;
                copyAsyncRef(aRef, args);
                IOUserClient::sendAsyncResult64(aRef, kIOReturnSuccess, nullptr, 0u);
            }
            return kIOReturnSuccess;
        }

        case 2u: { // write / writeAsync
            auto *ingress = st ? &st->ingress460 : nullptr;
            if (ingress) __atomic_add_fetch(&ingress->writes, 1u, __ATOMIC_RELAXED);
            if (!txLock || !txScratch) {
                if (ingress) __atomic_add_fetch(&ingress->notReady, 1u, __ATOMIC_RELAXED);
                return kIOReturnNotReady;
            }
            IOLockLock(txLock);
            uint32_t cmdLen = 0u;
            uint64_t totalLen = 0u;
            if (async) {
                if (args->scalarInputCount < 2u) {
                    if (ingress) __atomic_add_fetch(&ingress->badArgs, 1u, __ATOMIC_RELAXED);
                    IOLockUnlock(txLock);
                    return kIOReturnBadArgument;
                }
                uint64_t userAddr = args->scalarInput[0];
                totalLen = args->scalarInput[1];
                uint32_t rl = (totalLen > kQmuxMaxFrame) ? kQmuxMaxFrame : (uint32_t)totalLen;
                if (rl > 0u) {
                    IOMemoryDescriptor *md = IOMemoryDescriptor::withAddressRange(
                        (mach_vm_address_t)userAddr, rl, kIODirectionOut, clientTask);
                    if (md) {
                        if (md->prepare(kIODirectionOut) == kIOReturnSuccess) {
                            cmdLen = (uint32_t)md->readBytes(0, txScratch, rl);
                            md->complete(kIODirectionOut);
                        }
                        md->release();
                    }
                }
                OSAsyncReference64 aRef;
                copyAsyncRef(aRef, args);
                io_user_reference_t wrOut = (io_user_reference_t)totalLen;
                IOUserClient::sendAsyncResult64(aRef, kIOReturnSuccess, &wrOut, 1u);
            } else if (args->structureInput && args->structureInputSize > 0u) {
                totalLen = args->structureInputSize;
                cmdLen = (totalLen > kQmuxMaxFrame) ? kQmuxMaxFrame : (uint32_t)totalLen;
                memcpy(txScratch, args->structureInput, cmdLen);
            } else if (args->structureInputDescriptor) {
                totalLen = args->structureInputDescriptor->getLength();
                cmdLen = (totalLen > kQmuxMaxFrame) ? kQmuxMaxFrame : (uint32_t)totalLen;
                if (cmdLen > 0u) cmdLen = (uint32_t)args->structureInputDescriptor->readBytes(0, txScratch, cmdLen);
            }
            if (ingress) {
                if (!cmdLen) __atomic_add_fetch(&ingress->empty, 1u, __ATOMIC_RELAXED);
                else if (cmdLen < totalLen) __atomic_add_fetch(&ingress->truncated, 1u, __ATOMIC_RELAXED);
            }
            if (cmdLen > 0u) handleQmuxTx(txScratch, cmdLen);
            IOLockUnlock(txLock);
            return kIOReturnSuccess;
        }

        case 3u: { // read / readAsync
            if (!ioLock || !rxRing) return kIOReturnNotReady;
            if (async) {
                if (args->scalarInputCount < 2u) return kIOReturnBadArgument;
                QmuxPendingRead pr;
                bzero(&pr, sizeof(pr));
                pr.userAddr = args->scalarInput[0];
                pr.maxLen   = args->scalarInput[1];
                copyAsyncRef(pr.asyncRef, args);

                uint8_t *localCopy = nullptr;
                uint32_t copyLen = 0u;
                bool haveFrame = false;
                IOLockLock(ioLock);
                if (rxCount > 0u) {
                    QmuxRxEntry &e = rxRing[rxHead];
                    copyLen = e.len;
                    localCopy = static_cast<uint8_t *>(IOMallocData(copyLen > 0u ? copyLen : 1u));
                    if (localCopy && copyLen > 0u) memcpy(localCopy, e.data, copyLen);
                    rxHead = (rxHead + 1u) % kQmuxRxSlots;
                    rxCount--;
                    haveFrame = true;
                } else {
                    bool placed = false;
                    for (uint32_t i = 0u; i < kQmuxPendReads; ++i) {
                        if (!pend[i].valid) {
                            pr.valid = true;
                            pend[i] = pr;
                            placed = true;
                            break;
                        }
                    }
                    if (!placed) {
                        IOLockUnlock(ioLock);
                        return kIOReturnNoResources;
                    }
                }
                IOLockUnlock(ioLock);
                if (haveFrame) {
                    completeRead(pr, localCopy, copyLen, nullptr, 0u);
                    if (localCopy) IOFreeData(localCopy, copyLen > 0u ? copyLen : 1u);
                }
                return kIOReturnSuccess;
            }
            // Sync read fallback
            uint8_t *localCopy = nullptr;
            uint32_t copyLen = 0u;
            bool haveFrame = false;
            IOLockLock(ioLock);
            while (rxCount == 0u && !closing) {
                uint64_t dl = 0ULL;
                clock_interval_to_deadline(200u, kMillisecondScale, &dl);
                int wr = IOLockSleepDeadline(ioLock, &rxCond, dl, THREAD_ABORTSAFE);
                if (wr == THREAD_TIMED_OUT || wr == THREAD_INTERRUPTED || wr == THREAD_RESTART) break;
            }
            if (rxCount > 0u) {
                QmuxRxEntry &e = rxRing[rxHead];
                copyLen = e.len;
                localCopy = static_cast<uint8_t *>(IOMallocData(copyLen > 0u ? copyLen : 1u));
                if (localCopy && copyLen > 0u) memcpy(localCopy, e.data, copyLen);
                rxHead = (rxHead + 1u) % kQmuxRxSlots;
                rxCount--;
                haveFrame = true;
            }
            IOLockUnlock(ioLock);
            if (!haveFrame) {
                args->structureOutputSize = 0u;
                return kIOReturnAborted;
            }
            if (args->structureOutput && args->structureOutputSize > 0u) {
                uint32_t cl = (copyLen > args->structureOutputSize) ? (uint32_t)args->structureOutputSize : copyLen;
                if (localCopy && cl > 0u) memcpy(args->structureOutput, localCopy, cl);
                args->structureOutputSize = cl;
            } else if (args->structureOutputDescriptor) {
                uint32_t cl = copyLen;
                if (cl > args->structureOutputDescriptorSize) cl = args->structureOutputDescriptorSize;
                if (localCopy && cl > 0u) args->structureOutputDescriptor->writeBytes(0, localCopy, cl);
                args->structureOutputDescriptorSize = cl;
            }
            if (localCopy) IOFreeData(localCopy, copyLen > 0u ? copyLen : 1u);
            return kIOReturnSuccess;
        }

        case 4u: { // sendImage / sendImageAsync
            uint64_t imgSize = (async && args->scalarInputCount >= 2u) ? args->scalarInput[1] : args->structureInputSize;
            if (async) {
                OSAsyncReference64 aRef;
                copyAsyncRef(aRef, args);
                io_user_reference_t out2[2] = { (io_user_reference_t)imgSize, 0u };
                IOUserClient::sendAsyncResult64(aRef, kIOReturnSuccess, out2, 2u);
            } else if (args->scalarOutput && args->scalarOutputCount >= 2u) {
                args->scalarOutput[0] = imgSize;
                args->scalarOutput[1] = 0u;
                args->scalarOutputCount = 2u;
            }
            return kIOReturnSuccess;
        }

        default:
            zeroOutArgs(args);
            if (async) {
                OSAsyncReference64 aRef;
                copyAsyncRef(aRef, args);
                IOUserClient::sendAsyncResult64(aRef, kIOReturnSuccess, nullptr, 0u);
            }
            return kIOReturnSuccess;
        }
    }
};
OSDefineMetaClassAndStructors(AppleBasebandPCIUserClient, IOUserClient)

extern "C" int peridot_baseband_init(PeridotBasebandLogFn logFn) {
    BbBridgeState *st = __atomic_load_n(&gBb, __ATOMIC_ACQUIRE);
    if (!st) {
        st = static_cast<BbBridgeState *>(IOMallocData(sizeof(BbBridgeState)));
        if (!st) return -12;
        bzero(st, sizeof(*st));
        st->logFn = logFn;
        st->qmuxLock = IOLockAlloc();
        st->nasRxLock = IOLockAlloc();
        st->nasTxLock = IOLockAlloc();
        st->liveRing  = static_cast<char *>(IOMallocData(kBbLiveSlots * kBbLiveLineLen));
        if (st->liveRing) bzero(st->liveRing, kBbLiveSlots * kBbLiveLineLen);
        st->nasRxScratch = static_cast<uint8_t *>(IOMallocData(kQmuxMaxFrame));
        st->nasTxScratch = static_cast<uint8_t *>(IOMallocData(kQmuxMaxFrame));
        if (!st->qmuxLock || !st->nasRxLock || !st->nasTxLock || !st->nasRxScratch || !st->nasTxScratch) {
            if (st->nasTxScratch) IOFreeData(st->nasTxScratch, kQmuxMaxFrame);
            if (st->nasRxScratch) IOFreeData(st->nasRxScratch, kQmuxMaxFrame);
            if (st->nasTxLock) IOLockFree(st->nasTxLock);
            if (st->nasRxLock) IOLockFree(st->nasRxLock);
            if (st->qmuxLock) IOLockFree(st->qmuxLock);
            IOFreeData(st, sizeof(BbBridgeState));
            return -12;
        }
        st->pulse458=thread_call_allocate(pulse458,st);
        st->voiceSsTimer524=thread_call_allocate(voiceSsTimerCb524,st);
        __atomic_store_n(&gBb, st, __ATOMIC_RELEASE);
    } else if (logFn) {
        st->logFn = logFn;
    }

    IOService *platform = IOService::getPlatform();
    if (!platform) return -19;

    if (!st->ipAppSvc) {
        AppleIPAppender *svc = OSTypeAlloc(AppleIPAppender);
        if (svc && svc->init()) {
            svc->setName("AppleIPAppender");
            if (svc->attach(platform)) {
                if (svc->start(platform)) {
                    st->ipAppSvc = svc;
                    if (st->logFn) st->logFn("[bb] Published AppleIPAppender (+AppleIPAppenderUserClient) ok\n");
                } else {
                    svc->detach(platform);
                    svc->release();
                }
            } else {
                svc->release();
            }
        } else if (svc) {
            svc->release();
        }
    }

    if (!st->abSvc) {
        AppleBaseband *bb = OSTypeAlloc(AppleBaseband);
        if (bb && bb->init()) {
            bool isV57ap = false;
            if (IORegistryEntry *prod = IORegistryEntry::fromPath("/product", gIODTPlane)) {
                if (OSObject *umObj = prod->copyProperty("unique-model")) {
                    if (OSData *umData = OSDynamicCast(OSData, umObj)) {
                        const char *s = reinterpret_cast<const char *>(umData->getBytesNoCopy());
                        if (s && umData->getLength() >= 5 && strncmp(s, "V57AP", 5) == 0) {
                            isV57ap = true;
                        }
                    } else if (OSString *umStr = OSDynamicCast(OSString, umObj)) {
                        const char *s = umStr->getCStringNoCopy();
                        if (s && strncmp(s, "V57AP", 5) == 0) {
                            isV57ap = true;
                        }
                    }
                    umObj->release();
                }
                prod->release();
            }
            bb->setName("baseband");
            const char compat[] = "baseband,n41";
            const char dtype[]  = "baseband";
            const uint32_t bbClass = 3u;
            const uint32_t defOpt  = 4u;
            if (isV57ap) {
                bb->setName("baseband", gIODTPlane);
                if (IORegistryEntry *chosen = IORegistryEntry::fromPath("/chosen", gIODTPlane)) {
                    const uint32_t one = 1u;
                    if (OSData *f = OSData::withBytes(&one, sizeof(one))) {
                        chosen->setProperty("coachz-baseband", f);
                        f->release();
                    }
                    chosen->release();
                }
                const char modelStr[] = "mav25";
                const char chipStr[]  = "mav25";
                const char xportStr[] = "pcie";
                const uint32_t imeisv = 13u;
                const uint32_t chipId = 2044129u;
                const uint32_t numSim = 2u;
                if (OSData *d = OSData::withBytes(compat, sizeof(compat))) { bb->setProperty("compatible", d); d->release(); }
                if (OSData *d = OSData::withBytes(dtype, sizeof(dtype))) { bb->setProperty("device_type", d); d->release(); }
                if (OSData *d = OSData::withBytes(modelStr, sizeof(modelStr))) { bb->setProperty("model", d); d->release(); }
                if (OSData *d = OSData::withBytes(chipStr, sizeof(chipStr))) { bb->setProperty("baseband-chipset", d); d->release(); }
                if (OSData *d = OSData::withBytes(xportStr, sizeof(xportStr))) { bb->setProperty("transport", d); d->release(); }
                if (OSData *d = OSData::withBytes(&chipId, sizeof(chipId))) { bb->setProperty("chip-id", d); d->release(); }
                if (OSData *d = OSData::withBytes(&chipId, sizeof(chipId))) { bb->setProperty("baseband-chip-id", d); d->release(); }
                if (OSData *d = OSData::withBytes(&bbClass, sizeof(bbClass))) { bb->setProperty("class", d); d->release(); }
                if (OSData *d = OSData::withBytes(&imeisv, sizeof(imeisv))) { bb->setProperty("imeisv", d); d->release(); }
                if (OSData *d = OSData::withBytes(&defOpt, sizeof(defOpt))) { bb->setProperty("default-options", d); d->release(); }
                if (OSData *d = OSData::withBytes(&numSim, sizeof(numSim))) { bb->setProperty("num-sim-slots", d); d->release(); }
                const uint8_t zeroImei[32] = {};
                const uint8_t zeroRegionSku[64] = {};
                if (OSData *d = OSData::withBytes(zeroImei, sizeof(zeroImei))) { bb->setProperty("device-imei", d); d->release(); }
                if (OSData *d = OSData::withBytes(zeroRegionSku, sizeof(zeroRegionSku))) { bb->setProperty("region-sku", d); d->release(); }
                bb->setProperty("BasebandChipset", "mav25");
            } else {
                const uint32_t imeisv = 43u;
                if (OSData *d = OSData::withBytes(compat, sizeof(compat))) { bb->setProperty("compatible", d); d->release(); }
                if (OSData *d = OSData::withBytes(dtype, sizeof(dtype))) { bb->setProperty("device_type", d); d->release(); }
                if (OSData *d = OSData::withBytes(&bbClass, sizeof(bbClass))) { bb->setProperty("class", d); d->release(); }
                if (OSData *d = OSData::withBytes(&imeisv, sizeof(imeisv))) { bb->setProperty("imeisv", d); d->release(); }
                if (OSData *d = OSData::withBytes(&defOpt, sizeof(defOpt))) { bb->setProperty("default-options", d); d->release(); }
                bb->setProperty("BasebandChipset", "mav21");
            }

            if (IORegistryEntry *dtRoot = IORegistryEntry::fromPath("/", gIODTPlane)) {
                bb->attachToParent(dtRoot, gIODTPlane);
                dtRoot->release();
            }
            if (bb->attach(platform)) {
                if (bb->start(platform)) {
                    st->abSvc = bb;
                    if (st->logFn) st->logFn("[bb] Published AppleBaseband (/baseband DT + UserClient) ok\n");
                } else {
                    bb->detach(platform);
                    bb->release();
                }
            } else {
                bb->release();
            }
        } else if (bb) {
            bb->release();
        }
    }

    // F429: Defer ApplePPM + AppleBasebandPCIControl + AppleBasebandPCIInterface publication
    // until peridot_baseband_publish_pci() is triggered after Home Screen renders (AGX op >= 5),
    // keeping early boot 100% identical to f422 to avoid MobileGestaltHelper <-> CommCenter deadlock.
    return (st->ipAppSvc && st->abSvc) ? 0 : -1;
}

extern "C" void peridot_baseband_set_qmux_ops(PeridotQmuxTxFn txFn,
                                              PeridotQmuxListSvcsFn listFn,
                                              PeridotQmuxHasSvcFn hasFn,
                                              PeridotQmuxReleasePortFn relFn) {
    BbBridgeState *st = __atomic_load_n(&gBb, __ATOMIC_ACQUIRE);
    if (!st) return;
    st->qmuxTxFn   = txFn;
    st->qmuxListFn = listFn;
    st->qmuxHasFn  = hasFn;
    st->qmuxRelFn  = relFn;
}

extern "C" int peridot_baseband_publish_pci(void) {
    BbBridgeState *st = __atomic_load_n(&gBb, __ATOMIC_ACQUIRE);
    if (!st) return -19;
    IOService *platform = IOService::getPlatform();
    if (!platform) return -19;

    __atomic_store_n(&st->latePublished, 1u, __ATOMIC_RELEASE);

    if (!st->ppmSvc) {
        ApplePPM *ppm = OSTypeAlloc(ApplePPM);
        if (ppm && ppm->init()) {
            ppm->setName("ApplePPM");
            if (ppm->attach(platform)) {
                if (ppm->start(platform)) {
                    st->ppmSvc = ppm;
                    if (st->logFn) st->logFn("[bb] F429 Late-published ApplePPM (CPMSSupported=[0,18] + ApplePPMUserClient) ok\n");
                } else {
                    ppm->detach(platform);
                    ppm->release();
                }
            } else {
                ppm->release();
            }
        } else if (ppm) {
            ppm->release();
        }
    }

    if (!st->pciCtrlSvc) {
        AppleBasebandPCIControl *ctrl = OSTypeAlloc(AppleBasebandPCIControl);
        if (ctrl && ctrl->init()) {
            ctrl->setName("AppleBasebandPCIControl");
            if (ctrl->attach(platform)) {
                if (ctrl->start(platform)) {
                    st->pciCtrlSvc = ctrl;
                    if (st->logFn) st->logFn("[bb] Published AppleBasebandPCIControl (bootstage=3/AMSS) ok\n");
                } else {
                    ctrl->detach(platform);
                    ctrl->release();
                }
            } else {
                ctrl->release();
            }
        } else if (ctrl) {
            ctrl->release();
        }
    }
    if (!st->pciCtrlSvc) return -1;

    const char *names[2] = { "qmux1", "qmux2" };
    for (uint32_t i = 0u; i < 2u; ++i) {
        if (st->pciIfSvc[i]) continue;
        AppleBasebandPCIInterface *iface = OSTypeAlloc(AppleBasebandPCIInterface);
        if (iface && iface->init()) {
            iface->unitIdx = i;
            iface->setName(names[i]);
            iface->setProperty("ABPInterfaceProtocol", names[i]);
            iface->setProperty("ABPInterfaceUnit", (unsigned long long)i, 32u);
            if (iface->attach(st->pciCtrlSvc)) {
                if (iface->start(st->pciCtrlSvc)) {
                    st->pciIfSvc[i] = iface;
                    if (st->logFn) {
                        st->logFn("[bb] Published AppleBasebandPCIInterface (%s unit=%u) ok\n", names[i], i);
                    }
                } else {
                    iface->detach(st->pciCtrlSvc);
                    iface->release();
                }
            } else {
                iface->release();
            }
        } else if (iface) {
            iface->release();
        }
    }

    if (st->ppmSvc && st->pciCtrlSvc && st->pciIfSvc[0] && st->pciIfSvc[1]) {
        if (st->abSvc) {
            st->abSvc->registerService();
            if (st->logFn) st->logFn("[bb] F429 Registered AppleBaseband atomically with PCIControl + qmux1/2\n");
        }
        int ccPid = __atomic_exchange_n(&st->earlyCcPid, 0, __ATOMIC_ACQ_REL);
        if (ccPid > 1) {
            char pn[32]; bzero(pn, sizeof(pn));
            proc_name(ccPid, pn, (int)sizeof(pn));
            if (strncmp(pn, "CommCenter", 10) == 0) {
                proc_signal(ccPid, 15);
                if (st->logFn) {
                    st->logFn("[bb] F429 nudged early CommCenter[%d] via SIGTERM -> respawn for F427+F444+qmux1/2\n", ccPid);
                }
            }
        }
        int abmPid = __atomic_exchange_n(&st->earlyAbmPid, 0, __ATOMIC_ACQ_REL);
        if (abmPid > 1) {
            char pn[32]; bzero(pn, sizeof(pn));
            proc_name(abmPid, pn, (int)sizeof(pn));
            if (strncmp(pn, "abm-helper", 10) == 0) {
                proc_signal(abmPid, 15);
                if (st->logFn) {
                    st->logFn("[bb] F429 nudged early abm-helper[%d] via SIGTERM\n", abmPid);
                }
            }
        }
    }

    return (st->ppmSvc && st->pciCtrlSvc && st->pciIfSvc[0] && st->pciIfSvc[1]) ? 0 : -1;
}


// F434: Sanitize QMI_UIM GET_CARD_STATUS (0x002f resp) / STATUS_CHANGE (0x0032 ind).
// On China Telecom 5G dual-mode SIMs, SM8635 returns Card[0] with App[0]=CSIM (type=4, state=1 DETECTED)
// and App[1]=USIM (type=2, state=7 READY), with gw_pri=[(1,0),(ff,ff)] and 1x_pri=[(ff,ff),(ff,ff)].
// CommCenter EURSimCommandDriver::GetCardStatus::Response checks 1x_pri via 0x2486ca070(w5=2) and clears
// has_overall_sim_state whenever a non-selected CSIM/RUIM app exists on the card, leaving Slot 1 unready.
static bool bbSanitizeUimCardStatus(const uint8_t *inSdu, uint32_t inLen,
                                    uint8_t *outSdu, uint32_t outCap,
                                    uint32_t *outLen, uint32_t *removedCnt) {
    if (!inSdu || !outSdu || !outLen || !removedCnt) return false;
    *outLen = 0u;
    *removedCnt = 0u;
    if (inLen < 7u || inLen > outCap) return false;

    uint8_t qt = inSdu[0];
    uint16_t mid = bbRd16le(inSdu + 3u);
    if (!((qt == 2u && mid == 0x002fu) || (qt == 4u && mid == 0x0032u))) return false;
    const uint8_t extTag = uimExtCardStatusTag471(mid);

    uint16_t declaredMsgLen = bbRd16le(inSdu + 5u);
    if (7u + (uint32_t)declaredMsgLen != inLen) return false;

    memcpy(outSdu, inSdu, 7u);
    uint32_t rp = 7u;
    uint32_t wp = 7u;
    uint32_t totalRemoved = 0u;

    while (rp < inLen) {
        if (rp + 3u > inLen) return false;
        uint8_t tlvType = inSdu[rp];
        uint16_t tlvLen = bbRd16le(inSdu + rp + 1u);
        uint32_t valStart = rp + 3u;
        uint32_t valEnd = valStart + (uint32_t)tlvLen;
        if (valEnd > inLen) return false;

        if (tlvType != extTag && tlvType != 0x10u) {
            uint32_t totalTlv = 3u + (uint32_t)tlvLen;
            if (wp + totalTlv > outCap) return false;
            memcpy(outSdu + wp, inSdu + rp, totalTlv);
            wp += totalTlv;
            rp = valEnd;
            continue;
        }

        // Parse TLV 0x13 (Extended Card Status) or TLV 0x10 (Legacy Card Status).
        uint32_t p = valStart;
        uint32_t gwCnt = 0u, c1xCnt = 0u;
        uint32_t outGwOff = 0u, outC1xOff = 0u;
        bool gwHasSlot[8];
        bool c1xHasSlot[8];
        for (uint32_t s = 0u; s < 8u; ++s) { gwHasSlot[s] = false; c1xHasSlot[s] = false; }

        if (wp + 3u > outCap) return false;
        outSdu[wp] = tlvType;
        uint32_t tlvLenOff = wp + 1u;
        outSdu[wp + 1u] = 0u;
        outSdu[wp + 2u] = 0u;
        wp += 3u;

        // Track legacy gw_sec/1x_sec positions inside TLV 0x10 (4 fixed pairs = 8 bytes).
        uint32_t outGwSecOff = 0u;
        bool isExt = (tlvType == extTag);

        if (isExt) {
            if (p + 1u > valEnd) return false;
            gwCnt = inSdu[p++];
            if (gwCnt > 16u || p + gwCnt * 2u > valEnd) return false;
            if (wp + 1u + gwCnt * 2u > outCap) return false;
            outSdu[wp++] = (uint8_t)gwCnt;
            outGwOff = wp;
            for (uint32_t i = 0u; i < gwCnt; ++i) {
                uint8_t appIdx = inSdu[p++];
                uint8_t slotIdx = inSdu[p++];
                outSdu[wp++] = appIdx;
                outSdu[wp++] = slotIdx;
                if (appIdx != 0xffu && slotIdx < 8u) gwHasSlot[slotIdx] = true;
            }

            if (p + 1u > valEnd) return false;
            c1xCnt = inSdu[p++];
            if (c1xCnt > 16u || p + c1xCnt * 2u > valEnd) return false;
            if (wp + 1u + c1xCnt * 2u > outCap) return false;
            outSdu[wp++] = (uint8_t)c1xCnt;
            outC1xOff = wp;
            for (uint32_t i = 0u; i < c1xCnt; ++i) {
                uint8_t appIdx = inSdu[p++];
                uint8_t slotIdx = inSdu[p++];
                outSdu[wp++] = appIdx;
                outSdu[wp++] = slotIdx;
                if (appIdx != 0xffu && slotIdx < 8u) c1xHasSlot[slotIdx] = true;
            }
        } else {
            // TLV 0x10: gw_pri(2) + 1x_pri(2) + gw_sec(2) + 1x_sec(2)
            if (p + 8u > valEnd || wp + 8u > outCap) return false;
            outGwOff = wp;
            uint8_t gwPriApp = inSdu[p + 0u], gwPriSlot = inSdu[p + 1u];
            uint8_t c1xPriApp = inSdu[p + 2u], c1xPriSlot = inSdu[p + 3u];
            uint8_t gwSecApp = inSdu[p + 4u], gwSecSlot = inSdu[p + 5u];
            uint8_t c1xSecApp = inSdu[p + 6u], c1xSecSlot = inSdu[p + 7u];
            memcpy(outSdu + wp, inSdu + p, 8u);
            outGwSecOff = wp + 4u;
            wp += 8u;
            p += 8u;
            if (gwPriApp != 0xffu && gwPriSlot < 8u) gwHasSlot[gwPriSlot] = true;
            if (gwSecApp != 0xffu && gwSecSlot < 8u) gwHasSlot[gwSecSlot] = true;
            if (c1xPriApp != 0xffu && c1xPriSlot < 8u) c1xHasSlot[c1xPriSlot] = true;
            if (c1xSecApp != 0xffu && c1xSecSlot < 8u) c1xHasSlot[c1xSecSlot] = true;
            (void)outC1xOff;
        }

        if (p + 1u > valEnd || wp + 1u > outCap) return false;
        uint32_t numCards = inSdu[p++];
        if (numCards > 8u) return false;
        outSdu[wp++] = (uint8_t)numCards;

        for (uint32_t ci = 0u; ci < numCards; ++ci) {
            if (p + 6u > valEnd || wp + 6u > outCap) return false;
            uint8_t cardState = inSdu[p + 0u];
            uint8_t origNumApps = inSdu[p + 5u];
            if (origNumApps > 16u) return false;

            uint32_t cardHdrOutOff = wp;
            memcpy(outSdu + wp, inSdu + p, 6u);
            wp += 6u;
            p += 6u;

            bool shouldFilter = (cardState == 1u) && gwHasSlot[ci] && !c1xHasSlot[ci];
            uint8_t mapIdx[16];
            for (uint32_t m = 0u; m < 16u; ++m) mapIdx[m] = 0xffu;
            uint8_t newAppCnt = 0u;
            uint32_t cardRemoved = 0u;

            for (uint32_t ai = 0u; ai < origNumApps; ++ai) {
                if (p + 7u > valEnd) return false;
                uint8_t appType = inSdu[p + 0u];
                uint8_t appState = inSdu[p + 1u];
                uint8_t aidLen = inSdu[p + 6u];
                uint32_t appSize = 14u + (uint32_t)aidLen;
                if (p + appSize > valEnd) return false;

                bool drop = shouldFilter && (appType == 3u || appType == 4u) && (appState != 7u);
                if (drop) {
                    mapIdx[ai] = 0xffu;
                    cardRemoved++;
                    totalRemoved++;
                } else {
                    if (wp + appSize > outCap) return false;
                    memcpy(outSdu + wp, inSdu + p, appSize);
                    wp += appSize;
                    mapIdx[ai] = newAppCnt++;
                }
                p += appSize;
            }

            if (cardRemoved > 0u) {
                outSdu[cardHdrOutOff + 5u] = newAppCnt;
                if (isExt) {
                    for (uint32_t i = 0u; i < gwCnt; ++i) {
                        uint8_t appIdx = outSdu[outGwOff + i * 2u];
                        uint8_t slotIdx = outSdu[outGwOff + i * 2u + 1u];
                        if (slotIdx == ci && appIdx < origNumApps && mapIdx[appIdx] != 0xffu) {
                            outSdu[outGwOff + i * 2u] = mapIdx[appIdx];
                        }
                    }
                } else {
                    uint8_t pApp = outSdu[outGwOff + 0u], pSlot = outSdu[outGwOff + 1u];
                    if (pSlot == ci && pApp < origNumApps && mapIdx[pApp] != 0xffu) {
                        outSdu[outGwOff + 0u] = mapIdx[pApp];
                    }
                    uint8_t sApp = outSdu[outGwSecOff + 0u], sSlot = outSdu[outGwSecOff + 1u];
                    if (sSlot == ci && sApp < origNumApps && mapIdx[sApp] != 0xffu) {
                        outSdu[outGwSecOff + 0u] = mapIdx[sApp];
                    }
                }
            }
        }

        if (p != valEnd) return false;
        uint32_t newTlvLen = wp - (tlvLenOff + 2u);
        if (newTlvLen > 0xffffu) return false;
        bbWr16le(outSdu + tlvLenOff, (uint16_t)newTlvLen);
        rp = valEnd;
    }

    if (totalRemoved == 0u) return false;
    bbWr16le(outSdu + 5u, (uint16_t)(wp - 7u));
    *outLen = wp;
    *removedCnt = totalRemoved;
    return true;
}

// F439: Only when modem reports genuinely AVAILABLE/REGISTERED PS_ONLY LTE/NR service,
// promote srv_domain/srv_capability 2 (PS_ONLY) -> 3 (CS_PS) (and cs_attach=1 on 0x0024)
// so CommCenter does not downgrade kRegisteredHome -> kEmergencyOnly ("No Service") before VoLTE/IMS.
static void voiceSsScheduleLocked524(BbBridgeState *st, uint64_t nowNs) {
    if (!st || !st->voiceSsTimer524 || st->voiceSs524.timerArmed) return;
    uint64_t earliest = 0u;
    for (uint32_t k = 0u; k < kVoiceSsSlots524; ++k) {
        if (!st->voiceSs524.pend[k].inUse) continue;
        if (!earliest || st->voiceSs524.pend[k].deadlineNs < earliest) {
            earliest = st->voiceSs524.pend[k].deadlineNs;
        }
    }
    if (!earliest) return;
    uint64_t waitMs = (earliest > nowNs) ? ((earliest - nowNs + 999999ull) / 1000000ull) : 1ull;
    if (waitMs < 10ull) waitMs = 10ull;
    if (waitMs > 30000ull) waitMs = 30000ull;
    uint64_t deadline = 0u;
    clock_interval_to_deadline((uint32_t)waitMs, kMillisecondScale, &deadline);
    st->voiceSs524.timerArmed = true;
    thread_call_enter_delayed(st->voiceSsTimer524, deadline);
}

static void voiceSsTimerCb524(thread_call_param_t ctx, thread_call_param_t) {
    BbBridgeState *st = (BbBridgeState *)ctx;
    if (!st || !st->qmuxLock) return;
    struct Due524 {
        AppleBasebandPCIUserClient *uc;
        uint8_t  cid;
        uint16_t txnId;
        uint16_t msgId;
    };
    Due524 due[kVoiceSsSlots524];
    uint32_t dueCnt = 0u;
    const uint64_t now524 = bbMonoNs463();

    IOLockLock(st->qmuxLock);
    st->voiceSs524.timerArmed = false;
    for (uint32_t k = 0u; k < kVoiceSsSlots524; ++k) {
        VoiceSsSlot524 &sl = st->voiceSs524.pend[k];
        if (!sl.inUse || !sl.ownerUc) continue;
        if (now524 >= sl.deadlineNs) {
            due[dueCnt].uc = sl.ownerUc;
            due[dueCnt].cid = sl.cid;
            due[dueCnt].txnId = sl.txnId;
            due[dueCnt].msgId = sl.msgId;
            sl.ownerUc->retain();
            dueCnt++;
            uint32_t ei = st->voiceSs524.expWr++ % kVoiceSsSlots524;
            st->voiceSs524.exp[ei].valid = true;
            st->voiceSs524.exp[ei].cid = sl.cid;
            st->voiceSs524.exp[ei].txnId = sl.txnId;
            st->voiceSs524.exp[ei].msgId = sl.msgId;
            st->voiceSs524.exp[ei].expireAtNs = now524;
            sl.inUse = false;
            sl.ownerUc = nullptr;
            ++st->voiceSs524.synthCnt;
        }
    }
    voiceSsScheduleLocked524(st, now524);
    IOLockUnlock(st->qmuxLock);

    for (uint32_t i = 0u; i < dueCnt; ++i) {
        uint8_t resp[24];
        uint32_t len = bbBuildVoiceSsUnsupResp524(due[i].cid, due[i].txnId, due[i].msgId, resp, sizeof(resp));
        if (len > 0u) {
            due[i].uc->deliverRxFrame(resp, len, nullptr, 0u);
        }
        bbLiveRec(st, "F524-VSS-GUARD c=%u m=%04x x=%x -> UNSUP(5e)",
                  (unsigned)due[i].cid, (unsigned)due[i].msgId, (unsigned)due[i].txnId);
        if (st->logFn) {
            st->logFn("[q] F524 VOICE-SS GUARD c=%u m=%04x x=%x -> UNSUP(5e)\n",
                      (unsigned)due[i].cid, (unsigned)due[i].msgId, (unsigned)due[i].txnId);
        }
        due[i].uc->release();
    }
}

static uint32_t bbPatchNasCsPs(uint8_t *sdu, uint32_t sduLen, uint16_t mid) {
    if (!sdu || sduLen < 7u) return 0u;
    uint32_t patched = 0u;
    if (mid == 0x004du || mid == 0x004eu) {
        const uint8_t nrSrvTag = (mid == 0x004du) ? 0x4au : 0x4cu;
        const uint8_t nrSysTag = (mid == 0x004du) ? 0x4bu : 0x4du;
        bool lteAvail = false;
        bool nrAvail  = false;
        uint32_t p = 7u;
        while (p + 3u <= sduLen) {
            uint8_t t = sdu[p];
            uint16_t l = bbRd16le(sdu + p + 1u);
            if (l > sduLen - (p + 3u)) break;
            if (t == 0x14u && l >= 1u && sdu[p + 3u] == 2u) lteAvail = true;
            if (t == nrSrvTag && l >= 1u && sdu[p + 3u] == 2u) nrAvail  = true;
            p += 3u + l;
        }
        p = 7u;
        while (p + 3u <= sduLen) {
            uint8_t t = sdu[p];
            uint16_t l = bbRd16le(sdu + p + 1u);
            if (l > sduLen - (p + 3u)) break;
            if ((lteAvail && t == 0x19u && l >= 4u) || (nrAvail && t == nrSysTag && l >= 4u)) {
                uint8_t *v = sdu + p + 3u;
                if (v[0] == 1u && v[1] == 2u) { v[1] = 3u; patched++; }
                if (v[2] == 1u && v[3] == 2u) { v[3] = 3u; patched++; }
            }
            p += 3u + l;
        }
    } else if (mid == 0x0024u) {
        uint32_t p = 7u;
        while (p + 3u <= sduLen) {
            uint8_t t = sdu[p];
            uint16_t l = bbRd16le(sdu + p + 1u);
            if (l > sduLen - (p + 3u)) break;
            if (t == 0x01u && l >= 3u) {
                uint8_t *v = sdu + p + 3u;
                if (v[0] == 1u && v[2] == 1u && v[1] != 1u) {
                    v[1] = 1u;
                    patched++;
                }
            }
            p += 3u + l;
        }
    }
    return patched;
}

extern "C" void peridot_baseband_qmux_rx(uint32_t localPort, const uint8_t *qmiSdu, uint32_t sduLen) {
    BbBridgeState *st = __atomic_load_n(&gBb, __ATOMIC_ACQUIRE);
    if (!st || !st->qmuxLock || !qmiSdu || sduLen == 0u || sduLen + 6u > kQmuxMaxFrame) return;

    // F431: Handle NAS (svc=3) 2-port multiplexer RX (0x40FE=sub0, 0x40FF=sub1)
    if (localPort == kNasMuxPort0 || localPort == kNasMuxPort1) {
        if (sduLen < 7u) return;
        uint8_t  qt     = qmiSdu[0];
        uint16_t rxTxn  = bbRd16le(qmiSdu + 1u);
        uint16_t mid    = bbRd16le(qmiSdu + 3u);
        uint8_t  subIdx = (localPort == kNasMuxPort1) ? 1u : 0u;
        if ((qt==2u || qt==4u) && (mid==0x24u || mid==0x4du || mid==0x4eu)) {
            const uint16_t n=bbRd16le(qmiSdu+5); uint16_t result=0, error=0;
            if (7u+n<=sduLen && (qt==4u || (bbExtractQmiResult(qmiSdu,sduLen,&result,&error) && !result && !error))) {
                IOLockLock(st->qmuxLock);
                observe456(st->route456,subIdx,mid,qmiSdu+7,n);
                IOLockUnlock(st->qmuxLock);
            }
        }

        if (qt == 2u) {
            // QMI Response: reverse-map (localPort, rxTxn) -> (ownerUc, cid, origTxn)
            AppleBasebandPCIUserClient *uc = nullptr;
            uint8_t  cid = 0u;
            uint16_t origTxn = rxTxn;
            IOLockLock(st->qmuxLock);
            for (uint32_t k = 0u; k < kNasMuxPendSlots; ++k) {
                if (st->nasPend[k].inUse && st->nasPend[k].realPort == localPort && st->nasPend[k].realTxn == rxTxn) {
                    uc      = st->nasPend[k].ownerUc;
                    cid     = st->nasPend[k].cid;
                    origTxn = st->nasPend[k].origTxn;
                    st->nasPend[k].inUse   = false;
                    st->nasPend[k].ownerUc = nullptr;
                    if (uc) uc->retain();
                    break;
                }
            }
            IOLockUnlock(st->qmuxLock);
            if (!uc || !st->nasRxScratch || !st->nasRxLock) {
                if (uc) uc->release();
                return;
            }
            uint32_t lg = __atomic_add_fetch(&st->qmuxRxLogCnt, 1u, __ATOMIC_RELAXED);
            if (st->logFn && lg <= 600u) {
                uint16_t qres = 0u, qerr = 0u;
                bool hasRes = bbExtractQmiResult(qmiSdu, sduLen, &qres, &qerr);
                if (hasRes && qres != 0u) {
                    char hx[192];
                    bbFmtHex(qmiSdu, sduLen, 56u, hx, sizeof(hx));
                    st->logFn("[q] R#%u s=3 c=%u/%u t=2 m=%04x x=%x l=%u r=%u/%x [%s]\n",
                              lg, (unsigned)cid, (unsigned)subIdx, (unsigned)mid, (unsigned)origTxn, sduLen,
                              (unsigned)qres, (unsigned)qerr, hx);
                } else {
                    st->logFn("[q] R#%u s=3 c=%u/%u t=2 m=%04x x=%x l=%u r=%u/%x\n",
                              lg, (unsigned)cid, (unsigned)subIdx, (unsigned)mid, (unsigned)origTxn, sduLen,
                              hasRes ? (unsigned)qres : 0u, hasRes ? (unsigned)qerr : 0u);
                }
            }
            IOLockLock(st->nasRxLock);
            memcpy(st->nasRxScratch, qmiSdu, sduLen);
            bbWr16le(st->nasRxScratch + 1u, origTxn);
            if (mid == 0x004du || mid == 0x0024u) {
                (void)bbPatchNasCsPs(st->nasRxScratch, sduLen, mid);
            }
            uint8_t hdr[6];
            hdr[0] = 0x01u;
            bbWr16le(hdr + 1u, (uint16_t)(5u + sduLen));
            hdr[3] = 0x80u;
            hdr[4] = 3u;
            hdr[5] = cid;
            uc->deliverRxFrame(hdr, 6u, st->nasRxScratch, sduLen);
            IOLockUnlock(st->nasRxLock);
            uc->release();
            return;
        }

        // QMI Indication (qt == 4): fan out to all active NAS clients bound to subIdx
        struct FanTarget { AppleBasebandPCIUserClient *uc; uint8_t cid; };
        FanTarget tgts[32];
        uint32_t nTgt = 0u;
        IOLockLock(st->qmuxLock);
        for (uint32_t i = 0u; i < kQmuxMaxClients && nTgt < 32u; ++i) {
            if (st->clients[i].inUse && st->clients[i].svc == 3u &&
                st->clients[i].nasSub == subIdx && st->clients[i].ownerUc) {
                tgts[nTgt].uc  = st->clients[i].ownerUc;
                tgts[nTgt].cid = st->clients[i].cid;
                tgts[nTgt].uc->retain();
                nTgt++;
            }
        }
        IOLockUnlock(st->qmuxLock);
        uint32_t lg = __atomic_add_fetch(&st->qmuxRxLogCnt, 1u, __ATOMIC_RELAXED);
        if (st->logFn && lg <= 60u) {
            st->logFn("[q] R#%u s=3 sub=%u t=%u m=%04x l=%u fan=%u\n",
                      lg, (unsigned)subIdx, (unsigned)qt, (unsigned)mid, sduLen, nTgt);
        }
        if ((mid == 0x004eu || mid == 0x0024u) && sduLen <= kQmuxMaxFrame && st->nasRxScratch && st->nasRxLock) {
            IOLockLock(st->nasRxLock);
            memcpy(st->nasRxScratch, qmiSdu, sduLen);
            (void)bbPatchNasCsPs(st->nasRxScratch, sduLen, mid);
            for (uint32_t t = 0u; t < nTgt; ++t) {
                uint8_t hdr[6];
                hdr[0] = 0x01u;
                bbWr16le(hdr + 1u, (uint16_t)(5u + sduLen));
                hdr[3] = 0x80u;
                hdr[4] = 3u;
                hdr[5] = tgts[t].cid;
                tgts[t].uc->deliverRxFrame(hdr, 6u, st->nasRxScratch, sduLen);
            }
            IOLockUnlock(st->nasRxLock);
            for (uint32_t t = 0u; t < nTgt; ++t) {
                tgts[t].uc->release();
            }
        } else {
            for (uint32_t t = 0u; t < nTgt; ++t) {
                uint8_t hdr[6];
                hdr[0] = 0x01u;
                bbWr16le(hdr + 1u, (uint16_t)(5u + sduLen));
                hdr[3] = 0x80u;
                hdr[4] = 3u;
                hdr[5] = tgts[t].cid;
                tgts[t].uc->deliverRxFrame(hdr, 6u, qmiSdu, sduLen);
                tgts[t].uc->release();
            }
        }
        return;
    }

    if (localPort < kQmuxBasePort || localPort >= kQmuxBasePort + kQmuxMaxClients) return;

    uint32_t idx = localPort - kQmuxBasePort;
    uint8_t svc = 0u, cid = 0u, wdsIsIms500 = 0u, wdsIpFam500 = 0u;
    AppleBasebandPCIUserClient *uc = nullptr;

    UimPendReq matched456={};
    bool dropLateVoiceSs524 = false;
    IOLockLock(st->qmuxLock);
    if (st->clients[idx].inUse && st->clients[idx].ownerUc) {
        svc = st->clients[idx].svc;
        cid = st->clients[idx].cid;
        wdsIsIms500 = st->clients[idx].wdsIsIms500;
        wdsIpFam500 = st->clients[idx].wdsIpFam500;
        uc  = st->clients[idx].ownerUc;
        uc->retain();
        if (sduLen>=7 && qmiSdu[0]==2u) {
            const uint16_t txn=bbRd16le(qmiSdu+1), mid=bbRd16le(qmiSdu+3);
            if (svc==11 && mid==0x20) {
                for (auto &p:st->uimPend) if (same456(p,localPort,cid,txn)) {
                    matched456=p; p.inUse=false; break;
                }
            } else if (svc==1 && mid==0xafu) {
                uint16_t qr=0,qe=0;
                bool valid=7u+bbRd16le(qmiSdu+5)<=sduLen && bbExtractQmiResult(qmiSdu,sduLen,&qr,&qe);
                reply456(st->clients[idx],st->route456,txn,valid && !qr && !qe,valid ? qe : 65535u);
            } else if (svc==9u && bbIsVoiceSsGuardMsg524(mid)) {
                bool cleared = false;
                for (uint32_t k = 0u; k < kVoiceSsSlots524; ++k) {
                    if (st->voiceSs524.pend[k].inUse && st->voiceSs524.pend[k].cid == cid &&
                        st->voiceSs524.pend[k].txnId == txn && st->voiceSs524.pend[k].msgId == mid) {
                        st->voiceSs524.pend[k].inUse = false;
                        st->voiceSs524.pend[k].ownerUc = nullptr;
                        ++st->voiceSs524.mpOkCnt;
                        cleared = true;
                        break;
                    }
                }
                if (!cleared) {
                    const uint64_t now524 = bbMonoNs463();
                    for (uint32_t k = 0u; k < kVoiceSsSlots524; ++k) {
                        if (st->voiceSs524.exp[k].valid && st->voiceSs524.exp[k].cid == cid &&
                            st->voiceSs524.exp[k].txnId == txn && st->voiceSs524.exp[k].msgId == mid &&
                            now524 >= st->voiceSs524.exp[k].expireAtNs &&
                            now524 - st->voiceSs524.exp[k].expireAtNs <= kVoiceSsLateDropNs524) {
                            st->voiceSs524.exp[k].valid = false;
                            ++st->voiceSs524.lateDropCnt;
                            dropLateVoiceSs524 = true;
                            break;
                        }
                    }
                }
            }
        }
    }
    IOLockUnlock(st->qmuxLock);

    if (!uc) return;
    if (dropLateVoiceSs524) {
        uc->release();
        return;
    }

    uint32_t lg = __atomic_add_fetch(&st->qmuxRxLogCnt, 1u, __ATOMIC_RELAXED);
    bool    sendRtDad504 = false;
    uint8_t rtDadIp6_504[16];
    uint8_t rtDadPlen504 = 0u;
    // PERIDOT_F519_IMS_WDS20_FAIL_IND
    bool     sendWds20FailInd519 = false;
    uint16_t wds20FailCer519 = 1u;
    uint16_t wds20FailVt519 = 0u;
    uint16_t wds20FailVc519 = 0u;
    if (sduLen >= 7u) {
        uint8_t  qt0 = qmiSdu[0];
        uint16_t txn0 = bbRd16le(qmiSdu + 1u);
        uint16_t mid0 = bbRd16le(qmiSdu + 3u);
        uint16_t qr0 = 0u, qe0 = 0u;
        bool hr0 = (qt0 == 2u) && bbExtractQmiResult(qmiSdu, sduLen, &qr0, &qe0);
        bbLiveRec(st, "R#%u s=%u c=%u t=%u m=%04x x=%x l=%u r=%u/%x", lg, (unsigned)svc, (unsigned)cid,
                  (unsigned)qt0, (unsigned)mid0, (unsigned)txn0, sduLen, hr0 ? (unsigned)qr0 : 0u, hr0 ? (unsigned)qe0 : 0u);
        if (svc == 1u && 7u + bbRd16le(qmiSdu + 5u) <= sduLen) {
            const uint8_t *rtlv = qmiSdu + 7u;
            const uint16_t rtlen = bbRd16le(qmiSdu + 5u);
            if (qt0 == 2u && mid0 == 0x00A2u) {
                if (hr0 && qr0 == 0u && qe0 == 0u) __atomic_add_fetch(&st->ims500.a2Ok, 1u, __ATOMIC_RELAXED);
                else __atomic_add_fetch(&st->ims500.a2Err, 1u, __ATOMIC_RELAXED);
                if (st->logFn && __atomic_add_fetch(&st->ims500.logCnt, 1u, __ATOMIC_RELAXED) <= 96u) {
                    st->logFn("[q] F500 WDS-A2 RESP c=%u r=%u/%x\n", (unsigned)cid, (unsigned)qr0, (unsigned)qe0);
                }
            } else if (qt0 == 2u && mid0 == 0x0027u && hr0 && qr0 == 0u && qe0 == 0u) {
                uint16_t pl = 0u;
                const uint8_t *pv = findTlv(rtlv, rtlen, 0x01u, &pl);
                uint8_t prof = (pv && pl >= 2u) ? pv[1] : ((pv && pl == 1u) ? pv[0] : 0xFFu);
                uint8_t cls = 0u;
                char capn[32]; capn[0] = '\0';
                IOLockLock(st->qmuxLock);
                if (st->clients[idx].inUse && st->clients[idx].wdsC27Pend500) {
                    memcpy(capn, st->clients[idx].wdsC27Apn500, sizeof(capn));
                    st->clients[idx].wdsC27Pend500 = 0u;
                    if (prof < 32u) cls = bbClassifyWdsProfile500(st->ims500, prof, wdsIpFam500, capn);
                }
                IOLockUnlock(st->qmuxLock);
                if (st->logFn && __atomic_add_fetch(&st->ims500.logCnt, 1u, __ATOMIC_RELAXED) <= 96u) {
                    st->logFn("[q] F500 WDS-C27 RESP c=%u p=%u fam=%u cls=%u apn=%s\n",
                              (unsigned)cid, (unsigned)prof, (unsigned)wdsIpFam500, (unsigned)cls, capn);
                }
            } else if (qt0 == 2u && mid0 == 0x0020u && wdsIsIms500) {
                if (hr0 && qr0 == 0u && qe0 == 0u) {
                    IOLockLock(st->qmuxLock);
                    if (st->clients[idx].inUse && st->clients[idx].ownerUc == uc) {
                        st->clients[idx].wdsConn502 = 1u;
                    }
                    IOLockUnlock(st->qmuxLock);
                    __atomic_add_fetch(&st->ims500.w20Ok, 1u, __ATOMIC_RELAXED);
                    uint16_t hl = 0u;
                    const uint8_t *hv = findTlv(rtlv, rtlen, 0x01u, &hl);
                    uint32_t hdl = (hv && hl >= 4u) ? ((uint32_t)hv[0] | ((uint32_t)hv[1] << 8) | ((uint32_t)hv[2] << 16) | ((uint32_t)hv[3] << 24)) : 0u;
                    if (st->logFn) st->logFn("[q] F500 IMS WDS20 OK c=%u hdl=0x%x\n", (unsigned)cid, hdl);
                } else {
                    __atomic_add_fetch(&st->ims500.w20Fail, 1u, __ATOMIC_RELAXED);
                    uint16_t cl = 0u, vl = 0u;
                    const uint8_t *cv = findTlv(rtlv, rtlen, 0x10u, &cl);
                    const uint8_t *vv = findTlv(rtlv, rtlen, 0x11u, &vl);
                    uint16_t cer = (cv && cl >= 2u) ? bbRd16le(cv) : 0xFFFFu;
                    uint16_t vt  = (vv && vl >= 4u) ? bbRd16le(vv) : 0xFFFFu;
                    uint16_t vc  = (vv && vl >= 4u) ? bbRd16le(vv + 2u) : 0xFFFFu;
                    if (st->logFn) st->logFn("[q] F500 IMS WDS20 FAIL c=%u r=%u/%x cer=%u verb=%u/%u\n",
                                             (unsigned)cid, (unsigned)qr0, (unsigned)qe0, (unsigned)cer, (unsigned)vt, (unsigned)vc);
                    // PERIDOT_F519_IMS_WDS20_FAIL_IND: SM8635 MPSS omits 0x0022 after 0x0020 CALL_FAILED
                    // for MobileIP(1) / 3GPP(6, e.g. 6/51 PDP_TYPE_IPV6_ONLY_ALLOWED), stalling dual-stack IMS.
                    if (vt == 1u || vt == 6u) {
                        sendWds20FailInd519 = true;
                        wds20FailCer519 = (cer != 0xFFFFu) ? cer : 1u;
                        wds20FailVt519  = vt;
                        wds20FailVc519  = (vc != 0xFFFFu) ? vc : 1u;
                    }
                }
            } else if (qt0 == 4u && mid0 == 0x0022u && wdsIsIms500) {
                uint16_t sl = 0u;
                const uint8_t *sv = findTlv(rtlv, rtlen, 0x01u, &sl);
                uint8_t cst = (sv && sl >= 1u) ? sv[0] : 0xFFu;
                if (cst == 2u || cst == 1u) {
                    IOLockLock(st->qmuxLock);
                    if (st->clients[idx].inUse && st->clients[idx].ownerUc == uc) {
                        st->clients[idx].wdsConn502 = (cst == 2u) ? 1u : 0u;
                    }
                    IOLockUnlock(st->qmuxLock);
                }
                if (cst == 2u) __atomic_add_fetch(&st->ims500.w22Conn, 1u, __ATOMIC_RELAXED);
                else if (cst == 1u) __atomic_add_fetch(&st->ims500.w22Disc, 1u, __ATOMIC_RELAXED);
                if (st->logFn) st->logFn("[q] F500 IMS WDS22 IND c=%u st=%u\n", (unsigned)cid, (unsigned)cst);
            } else if (qt0 == 2u && mid0 == 0x002Du && hr0 && qr0 == 0u && qe0 == 0u) {
                __atomic_add_fetch(&st->ims500.rt2dOk, 1u, __ATOMIC_RELAXED);
                bool hasV4 = false, hasV6 = false, hasP4 = false, hasP6 = false;
                uint8_t v6Len = 0u; uint16_t p4Len = 0u, p6Len = 0u; uint32_t mtu = 0u;
                bbInspectWdsRuntime500(rtlv, rtlen, &hasV4, &hasV6, &v6Len, &hasP4, &p4Len, &hasP6, &p6Len, &mtu);
                if (wdsIsIms500 && bbExtractWdsRuntimeIpv6_504(rtlv, rtlen, rtDadIp6_504, &rtDadPlen504)) {
                    sendRtDad504 = true;
                }
                if (hasP4 || hasP6) __atomic_add_fetch(&st->ims500.pcscfCnt, 1u, __ATOMIC_RELAXED);
                if (st->logFn && __atomic_add_fetch(&st->ims500.logCnt, 1u, __ATOMIC_RELAXED) <= 96u) {
                    st->logFn("[q] F500 WDS-RT2D c=%u ims=%u v4=%u v6=%u(%uB) p4=%u(%uB) p6=%u(%uB) mtu=%u\n",
                              (unsigned)cid, (unsigned)wdsIsIms500, hasV4 ? 1u : 0u, hasV6 ? 1u : 0u, (unsigned)v6Len,
                              hasP4 ? 1u : 0u, (unsigned)p4Len, hasP6 ? 1u : 0u, (unsigned)p6Len, mtu);
                }
            }
        }
        if (svc == 42u && mid0 == 0x004eu) {
            if (qt0==2) {
                IOLockLock(st->qmuxLock);
                unsigned sub=0;
                if (matchDds456(st,localPort,cid,txn0) && st->clients[idx].inUse && st->clients[idx].ownerUc==uc) {
                    ++st->ddsReplies455; st->ddsError455=hr0 ? qe0 : 65535u;
                    if (hr0 && !qr0 && !qe0 && 7u+bbRd16le(qmiSdu+5)<=sduLen) sub=st->ddsTarget;
                    st->ddsTarget=0;
                    if (sub) __atomic_store_n(&st->ddsAck,sub,__ATOMIC_RELEASE);
                    __atomic_add_fetch(&st->ddsSeq455,1u,__ATOMIC_RELEASE);
                }
                IOLockUnlock(st->qmuxLock);
                if (st->logFn) st->logFn("[q] F454 DDS ACK sub=%u txn=%u result=%u/%u\n",sub,(unsigned)txn0,(unsigned)qr0,(unsigned)qe0);
            }
            bbLiveRec(st, "DSD-DDS-RX c=%u t=%u r=%u/%x",
                      (unsigned)cid, (unsigned)qt0,
                      hr0 ? (unsigned)qr0 : 0u, hr0 ? (unsigned)qe0 : 0u);
        }
    }
    if (st->logFn && lg <= 60u && sduLen >= 7u) {
        uint8_t  qt  = qmiSdu[0];
        uint16_t txn = bbRd16le(qmiSdu + 1u);
        uint16_t mid = bbRd16le(qmiSdu + 3u);
        uint16_t qres = 0u, qerr = 0u;
        bool hasRes = (qt == 2u) && bbExtractQmiResult(qmiSdu, sduLen, &qres, &qerr);
        if (svc == 11u && mid == 0x002fu && qt == 2u) {
            st->logFn("[q] R#%u s=11 c=%u t=2 m=002f x=%x l=%u r=%u/%x\n",
                      lg, (unsigned)cid, (unsigned)txn, sduLen,
                      hasRes ? (unsigned)qres : 0u, hasRes ? (unsigned)qerr : 0u);
        } else if (svc == 2u && mid == 0x0025u && qt == 2u) {
            char hx[224];
            bbFmtHex(qmiSdu, sduLen, 72u, hx, sizeof(hx));
            st->logFn("[q] R#%u s=2 c=%u t=2 m=0025 x=%x l=%u r=%u/%x [%s]\n",
                      lg, (unsigned)cid, (unsigned)txn, sduLen,
                      hasRes ? (unsigned)qres : 0u, hasRes ? (unsigned)qerr : 0u, hx);
        } else if (svc == 11u || (hasRes && qres != 0u)) {
            char hx[192];
            bbFmtHex(qmiSdu, sduLen, 56u, hx, sizeof(hx));
            st->logFn("[q] R#%u s=%u c=%u t=%u m=%04x x=%x l=%u r=%u/%x [%s]\n",
                      lg, (unsigned)svc, (unsigned)cid, (unsigned)qt, (unsigned)mid, (unsigned)txn, sduLen,
                      hasRes ? (unsigned)qres : 0u, hasRes ? (unsigned)qerr : 0u, hx);
        } else if (hasRes) {
            st->logFn("[q] R#%u s=%u c=%u t=%u m=%04x x=%x l=%u r=%u/%x\n",
                      lg, (unsigned)svc, (unsigned)cid, (unsigned)qt, (unsigned)mid, (unsigned)txn, sduLen,
                      (unsigned)qres, (unsigned)qerr);
        } else {
            st->logFn("[q] R#%u s=%u c=%u t=%u m=%04x x=%x l=%u\n",
                      lg, (unsigned)svc, (unsigned)cid, (unsigned)qt, (unsigned)mid, (unsigned)txn, sduLen);
        }
    }

    const uint8_t *deliverSdu = qmiSdu;
    uint32_t deliverLen = sduLen;
    uint8_t uimFixBuf[512];
    if (svc == 11u && sduLen >= 7u && sduLen <= sizeof(uimFixBuf)) {
        uint8_t  uqt  = qmiSdu[0];
        uint16_t umid = bbRd16le(qmiSdu + 3u);
        if ((uqt == 2u && umid == 0x002fu) || (uqt == 4u && umid == 0x0032u)) {
            updateMap454(st,qmiSdu,sduLen);
            uint32_t fixedLen = 0u, remCnt = 0u;
            if (bbSanitizeUimCardStatus(qmiSdu, sduLen, uimFixBuf, sizeof(uimFixBuf), &fixedLen, &remCnt)) {
                deliverSdu = uimFixBuf;
                deliverLen = fixedLen;
                bbLiveRec(st, "UIM-FIX m=%04x rem=%u %u->%u", (unsigned)umid, remCnt, sduLen, fixedLen);
                if (st->logFn && lg <= 60u) {
                    st->logFn("[q] UIM-FIX: m=%04x rem=%u len=%u->%u\n",
                              (unsigned)umid, remCnt, sduLen, fixedLen);
                }
            }
        }
    }

    uint8_t hdr[6];
    hdr[0] = 0x01u;
    bbWr16le(hdr + 1u, (uint16_t)(5u + deliverLen));
    hdr[3] = 0x80u;
    hdr[4] = svc;
    hdr[5] = cid;

    uc->deliverRxFrame(hdr, 6u, deliverSdu, deliverLen);
    if (sendRtDad504) {
        uint16_t dadTxn504 = (uint16_t)(__atomic_add_fetch(&st->ims500.dadTxn, 1u, __ATOMIC_RELAXED) & 0x7fffu);
        if (dadTxn504 == 0u) dadTxn504 = 1u;
        uint8_t dadSdu504[32];
        uint32_t dadSduLen504 = bbBuildWdsDadCompleteInd502(dadTxn504, rtDadIp6_504, rtDadPlen504, dadSdu504, sizeof(dadSdu504));
        if (dadSduLen504 == 27u) {
            uint8_t dadHdr504[6];
            dadHdr504[0] = 0x01u;
            bbWr16le(dadHdr504 + 1u, (uint16_t)(5u + dadSduLen504));
            dadHdr504[3] = 0x80u;
            dadHdr504[4] = 0x01u;
            dadHdr504[5] = cid;
            uc->deliverRxFrame(dadHdr504, 6u, dadSdu504, dadSduLen504);
            uint32_t dcnt504 = __atomic_add_fetch(&st->ims500.dadTx, 1u, __ATOMIC_RELAXED);
            bbLiveRec(st, "DAD5561-RT2D c=%u p=%u x=%u", (unsigned)cid, (unsigned)rtDadPlen504, (unsigned)dadTxn504);
            if (st->logFn && dcnt504 <= 128u) {
                st->logFn("[q] F504 WDS-DAD5561-RT2D c=%u plen=%u txn=%u\n",
                          (unsigned)cid, (unsigned)rtDadPlen504, (unsigned)dadTxn504);
            }
        }
    }
    if (sendWds20FailInd519) {
        uint16_t indTxn519 = (uint16_t)(__atomic_add_fetch(&st->ims500.dadTxn, 1u, __ATOMIC_RELAXED) & 0x7fffu);
        if (indTxn519 == 0u) indTxn519 = 1u;
        uint8_t ind519[30];
        ind519[0] = 0x01u; ind519[1] = 29u; ind519[2] = 0x00u;
        ind519[3] = 0x80u; ind519[4] = 0x01u; ind519[5] = cid;
        ind519[6] = 0x04u;
        bbWr16le(ind519 + 7u, indTxn519);
        bbWr16le(ind519 + 9u, 0x0022u);
        bbWr16le(ind519 + 11u, 17u);
        // TLV 0x01: Packet Data Connection Status = 1 (DISCONNECTED), reconfig_required = 0
        ind519[13] = 0x01u; ind519[14] = 0x02u; ind519[15] = 0x00u;
        ind519[16] = 0x01u; ind519[17] = 0x00u;
        // TLV 0x10: Call End Reason
        ind519[18] = 0x10u; ind519[19] = 0x02u; ind519[20] = 0x00u;
        bbWr16le(ind519 + 21u, wds20FailCer519);
        // TLV 0x11: Verbose Call End Reason (preserve MPSS type/code; omit TLV 0x12 IP Family)
        ind519[23] = 0x11u; ind519[24] = 0x04u; ind519[25] = 0x00u;
        bbWr16le(ind519 + 26u, wds20FailVt519);
        bbWr16le(ind519 + 28u, wds20FailVc519);
        uc->deliverRxFrame(ind519, 30u, nullptr, 0u);
        bbLiveRec(st, "WDS20-FIND519 c=%u v=%u/%u x=%u",
                  (unsigned)cid, (unsigned)wds20FailVt519, (unsigned)wds20FailVc519, (unsigned)indTxn519);
        if (st->logFn) {
            st->logFn("[q] F519 IMS WDS20-FAIL-IND c=%u cer=%u verb=%u/%u txn=%u\n",
                      (unsigned)cid, (unsigned)wds20FailCer519, (unsigned)wds20FailVt519,
                      (unsigned)wds20FailVc519, (unsigned)indTxn519);
        }
    }
    uc->release();

    // F447: Sniff QMI_UIM_READ_TRANSPARENT responses for Slot 1 (0x00/0x06) & Slot 2 (0x02/0x07)
    // EF_ICCID (0x2FE2) / EF_IMSI (0x6F07), and push updated BSP 0xB00C indication once a slot is complete.
    if (svc == 11u && sduLen >= 7u && qmiSdu[0] == 0x02u && bbRd16le(qmiSdu + 3u) == 0x0020u) {
        uint16_t qres = 0u, qerr = 0u;
        if (bbExtractQmiResult(qmiSdu, sduLen, &qres, &qerr) && qres == 0u) {
            const uint16_t matchedFid=matched456.fileId;
            const uint8_t matchedSlot=matched456.slotIdx;
            const uint32_t epoch=matched456.epoch;

            if (matchedFid != 0u && matchedSlot < 2u) {
                uint8_t parsed[10];
                bool isIccid = false;
                const bool parsedIdentity = bbSniffUimReadTransparentResp(
                    qmiSdu, sduLen, matchedFid, parsed, &isIccid);
                if (matched456.singleCardGw && st->logFn) {
                    st->logFn("[q] F461 UIM single-card GW slot=%u file=%04x parsed=%u\n",
                        (unsigned)matchedSlot + 1u, (unsigned)matchedFid, (unsigned)parsedIdentity);
                }
                if (parsedIdentity) {
                    bool updated = false;

                    IOLockLock(st->qmuxLock);
                    if (epoch != st->idEpoch[matchedSlot] ||
                        (matched456.singleCardGw && (st->presentMask != (1u << matchedSlot) ||
                         st->gwSlot[0] != matchedSlot || st->gwSlot[1] != 255u))) {
                        IOLockUnlock(st->qmuxLock);
                        return;
                    }
                    if ((isIccid && st->hasBspIccid[matchedSlot] && memcmp(st->bspIccid[matchedSlot],parsed,10)) ||
                        (!isIccid && st->hasBspImsi[matchedSlot] && memcmp(st->bspImsi[matchedSlot],parsed,8)))
                        clearId454(st,matchedSlot);
                    if (isIccid) {
                        if (!st->hasBspIccid[matchedSlot] || memcmp(st->bspIccid[matchedSlot], parsed, 10u) != 0) {
                            memcpy(st->bspIccid[matchedSlot], parsed, 10u);
                            st->hasBspIccid[matchedSlot] = true;
                            st->bspIndSentWithSim[matchedSlot] = false;
                            updated = true;
                        }
                    } else {
                        if (!st->hasBspImsi[matchedSlot] || memcmp(st->bspImsi[matchedSlot], parsed, 8u) != 0) {
                            memcpy(st->bspImsi[matchedSlot], parsed, 8u);
                            st->hasBspImsi[matchedSlot] = true;
                            st->bspIndSentWithSim[matchedSlot] = false;
                            updated = true;
                        }
                    }
                    const unsigned ready=complete455(st);
                    if (updated) {
                        queueIds455(st);
                        recordBspEvtLocked463(st, bbMonoNs463(), kEvt463UimId, 11u, matchedFid,
                                              (uint16_t)(sduLen > 0xFFFFu ? 0xFFFFu : sduLen),
                                              (uint16_t)(matchedSlot + 1u));
                    }
                    IOLockUnlock(st->qmuxLock);
                    if (updated && st->logFn) st->logFn("[q] BSP-SIM s%u cached %s ready=%u\n",
                        (unsigned)matchedSlot+1u,isIccid ? "ICCID" : "IMSI",ready);
                }
            }
        }
    }
}

// Called by the MPSS worker, never block an outstanding QMI request.
extern "C" void peridot_bsp_tick455(uint64_t now) {
    BbBridgeState *st=__atomic_load_n(&gBb,__ATOMIC_ACQUIRE);
    if (!st || !st->qmuxLock || !__atomic_load_n(&st->idsPending455,__ATOMIC_ACQUIRE)) return;
    struct Target { AppleBasebandPCIUserClient *uc; uint8_t cid; } targets[8];
    unsigned count=0; bool have[2]={}; uint8_t ic[2][10]={}, im[2][8]={};
    IOLockLock(st->qmuxLock);
    const unsigned ready=complete455(st), present=st->mapKnown ? st->presentMask : 3u;
    unsigned dirty=0;
    for (unsigned i=0;i<2;++i) if (!st->bspIndSentWithSim[i]) dirty|=ready & (1u<<i);
    if (!dirty) {
        st->idsDue455=0; __atomic_store_n(&st->idsPending455,0u,__ATOMIC_RELEASE);
        IOLockUnlock(st->qmuxLock); return;
    }
    const bool slot2First = deferSlot2Identity462(st, present);
    bool started = false;
    if (slot2First && waitSlot2Identity462(st, now, started)) {
        if (started) {
            st->diag463.holdNs = now;
            recordBspEvtLocked463(st, now, kEvt463BspHold, kQmiSvcBsp, 0xB00Cu, 0u, (uint16_t)ready);
        }
        const unsigned resets = __atomic_load_n(&st->abResetSel0Cnt, __ATOMIC_RELAXED);
        IOLockUnlock(st->qmuxLock);
        if (started && st->logFn) {
            st->logFn("[q] F462 BSP hold slot=2 ms=15000 resets=%u\n", resets);
        }
        return;
    }
    if (!st->idsDue455) st->idsDue455=now+3000000000ull;
    const bool expired=now>=st->idsDue455;
    if (!mayPublish455(present,ready,expired)) { IOLockUnlock(st->qmuxLock); return; }
    for (const auto &sub: st->bspSubs) if (sub.inUse && sub.ownerUc && count<8u) {
        sub.ownerUc->retain(); targets[count++]={sub.ownerUc,sub.cid};
    }
    unsigned resetsBeforePublish = 0;
    if (count) {
        if (slot2First) {
            resetsBeforePublish = __atomic_load_n(&st->abResetSel0Cnt, __ATOMIC_RELAXED);
            st->slot2Published462 = true;
        }
        for (unsigned i=0;i<2;++i) if (ready & (1u<<i)) {
            have[i]=true; memcpy(ic[i],st->bspIccid[i],10); memcpy(im[i],st->bspImsi[i],8);
            st->bspIndSentWithSim[i]=true;
        }
        st->published455=ready; ++st->pushCount455;
        if (slot2First && !st->diag463.releaseNs) st->diag463.releaseNs = now;
        if (ready && !st->diag463.firstFullB00cNs) st->diag463.firstFullB00cNs = now;
        recordBspEvtLocked463(st, now, kEvt463BspPush, kQmiSvcBsp, 0xB00Cu, 0u, (uint16_t)ready);
    }
    uint16_t txn=(uint16_t)++st->bspIndTxn; if (!txn) txn=(uint16_t)++st->bspIndTxn;
    st->idsDue455=0; __atomic_store_n(&st->idsPending455,0u,__ATOMIC_RELEASE);
    IOLockUnlock(st->qmuxLock);
    if (count && slot2First && st->logFn) {
        st->logFn("[q] F462 BSP release slot=2 resets=%u\n", resetsBeforePublish);
    }
    for (unsigned i=0;i<count;++i) {
        uint8_t ind[160];
        uint32_t len=bbBuildBspB00cInd(targets[i].cid,txn,have,ic,have,im,ind,sizeof(ind));
        if (len) targets[i].uc->deliverRxFrame(ind,len,nullptr,0u);
        targets[i].uc->release();
    }
    if (count && st->logFn) st->logFn("[q] BSP-IND-PUSH F455 present=%u ready=%u expired=%u clients=%u\n",present,ready,(unsigned)expired,count);
}

extern "C" void peridot_baseband_set_imei(const char *imei15) {
    BbBridgeState *st = __atomic_load_n(&gBb, __ATOMIC_ACQUIRE);
    if (!st || !st->abSvc || !imei15 || !imei15[0]) return;
    size_t len = strnlen(imei15, 31u) + 1u;
    if (OSData *d = OSData::withBytes(imei15, (unsigned int)len)) {
        st->abSvc->setProperty("device-imei", d);
        d->release();
    }
}

extern "C" void peridot_baseband_get_stats(struct PeridotBasebandStats *out) {
    if (!out) return;
    bzero(out, sizeof(*out));
    BbBridgeState *st = __atomic_load_n(&gBb, __ATOMIC_ACQUIRE);
    if (!st) return;
    out->ipAppPublished = st->ipAppSvc ? 1u : 0u;
    out->ipAppOpens     = __atomic_load_n(&st->ipAppOpens, __ATOMIC_RELAXED);
    out->ipAppCalls     = __atomic_load_n(&st->ipAppCalls, __ATOMIC_RELAXED);
    out->abPublished    = st->abSvc ? 1u : 0u;
    out->abOpens        = __atomic_load_n(&st->abOpens, __ATOMIC_RELAXED);
    out->abCalls        = __atomic_load_n(&st->abCalls, __ATOMIC_RELAXED);
    out->ppmPublished   = st->ppmSvc ? 1u : 0u;
    out->ppmOpens       = __atomic_load_n(&st->ppmOpens, __ATOMIC_RELAXED);
    out->ppmCalls       = __atomic_load_n(&st->ppmCalls, __ATOMIC_RELAXED);
    out->pciPublished   = (st->pciCtrlSvc && st->pciIfSvc[0] && st->pciIfSvc[1]) ? 1u : 0u;
    out->pciCtrlOpens   = __atomic_load_n(&st->pciCtrlOpens, __ATOMIC_RELAXED);
    out->pciIfOpens     = __atomic_load_n(&st->pciIfOpens, __ATOMIC_RELAXED);
    out->qmuxTx         = __atomic_load_n(&st->qmuxTx, __ATOMIC_RELAXED);
    out->qmuxRx         = __atomic_load_n(&st->qmuxRx, __ATOMIC_RELAXED);
    out->qmuxCtlReq     = __atomic_load_n(&st->qmuxCtlReq, __ATOMIC_RELAXED);
    out->qmuxQmiFwd     = __atomic_load_n(&st->qmuxQmiFwd, __ATOMIC_RELAXED);
    out->qmuxBlocked    = __atomic_load_n(&st->qmuxBlocked, __ATOMIC_RELAXED);
    out->qmuxPeak       = __atomic_load_n(&st->qmuxPeak, __ATOMIC_RELAXED);
    out->qmuxExhausted  = __atomic_load_n(&st->qmuxExhausted, __ATOMIC_RELAXED);
    out->qmuxRxDrop     = __atomic_load_n(&st->qmuxRxDrop, __ATOMIC_RELAXED);
}

/* ---- F437: On-demand all-thread (incl. TH_WAIT) BT dump for CommCenter / abm-helper / MobileGestalt / Preferences / lockdownd ---- */
struct PeridotBtThr {
    uint32_t state;
    uint32_t pri;
    uint32_t nframes;
    uint32_t _pad;
    uint64_t pc;
    uint64_t lr;
    uint64_t fp;
    uint64_t frames[20];
};

extern "C" uint32_t peridot_sample_task_bt(void *task_ptr, void *out_ptr, uint32_t max_thr, uint64_t *out_slide);

extern "C" int      peridot_k_lck_mtx_try_lock(void *lck)            __asm__("_lck_mtx_try_lock");
extern "C" void     peridot_k_lck_mtx_unlock(void *lck)              __asm__("_lck_mtx_unlock");
extern "C" int      peridot_k_lck_spin_try_lock(void *lck)           __asm__("_lck_spin_try_lock");
extern "C" void     peridot_k_lck_spin_unlock(void *lck)             __asm__("_lck_spin_unlock");
extern "C" int      peridot_k_ml_set_interrupts_enabled(int enable)  __asm__("_ml_set_interrupts_enabled");
extern "C" void    *peridot_k_get_task_map_reference(void *task)     __asm__("_get_task_map_reference");
extern "C" int      peridot_k_vm_map_read_user(void *map, uint64_t src, void *dst, uint64_t sz) __asm__("_vm_map_read_user");
extern "C" void     peridot_k_vm_map_deallocate(void *map)           __asm__("_vm_map_deallocate");

#if defined(__ARM_AMP__) && __ARM_AMP__
constexpr uintptr_t kPeridotAmpThreadOff = 0x8u;
#else
constexpr uintptr_t kPeridotAmpThreadOff = 0x0u;
#endif

static uintptr_t peridot_auth_upcb_safe(uintptr_t th) {
    uintptr_t slot = th + 0x108u + kPeridotAmpThreadOff;
    uint64_t raw = *reinterpret_cast<const uint64_t *>(slot);
    if (raw == 0u) return 0u;
    uint64_t salt = (static_cast<uint64_t>(slot) & 0x0000ffffffffffffULL) | (0x1e91ULL << 48);
    uint64_t aut = raw;
    uint64_t stripped = 0u;
    __asm__ volatile(
        "autda %0, %2\n"
        "mov %1, %0\n"
        "xpacd %1\n"
        : "+r"(aut), "=r"(stripped)
        : "r"(salt)
    );
    if (aut != stripped || (aut >> 48) != 0xffffu) return 0u;
    return static_cast<uintptr_t>(aut);
}

static uint32_t peridot_sample_task_all_bt(void *task_ptr, PeridotBtThr *out, uint32_t max_thr, uint64_t *out_slide) {
    if (!task_ptr || !out || max_thr == 0u) return 0u;
    if (max_thr > 24u) max_thr = 24u;

    if (!peridot_k_lck_mtx_try_lock(task_ptr)) return 0u;

    if (out_slide) {
        *out_slide = static_cast<uint64_t>(
            *reinterpret_cast<const uint32_t *>(reinterpret_cast<uintptr_t>(task_ptr) + 0x634u));
    }

    uintptr_t head_addr = reinterpret_cast<uintptr_t>(task_ptr) + 0x50u;
    uintptr_t th = *reinterpret_cast<const uintptr_t *>(head_addr);
    uint32_t seen = 0u;
    uint32_t n = 0u;

    while (th != 0u && th != head_addr && (th >> 48) == 0xffffu && seen < 64u && n < max_thr) {
        int prev_ie = peridot_k_ml_set_interrupts_enabled(0);
        if (peridot_k_lck_spin_try_lock(reinterpret_cast<void *>(th + 0x98u + kPeridotAmpThreadOff))) {
            uint32_t st = *reinterpret_cast<const uint32_t *>(th + 0x1f0u + kPeridotAmpThreadOff);
            int16_t pri = *reinterpret_cast<const int16_t *>(th + 0x20cu + kPeridotAmpThreadOff);
            PeridotBtThr *dst = &out[n++];
            dst->state = st;
            dst->pri = static_cast<uint32_t>(static_cast<int32_t>(pri));
            dst->nframes = 0u;
            dst->_pad = 0u;

            uintptr_t upcb = peridot_auth_upcb_safe(th);
            if (upcb != 0u) {
                uint32_t flavor = *reinterpret_cast<const uint32_t *>(upcb);
                if (flavor == 20u) {
                    dst->pc = static_cast<uint64_t>(*reinterpret_cast<const uint32_t *>(upcb + 0x44u));
                    dst->lr = static_cast<uint64_t>(*reinterpret_cast<const uint32_t *>(upcb + 0x40u));
                    dst->fp = static_cast<uint64_t>(*reinterpret_cast<const uint32_t *>(upcb + 0x24u));
                } else {
                    dst->pc = *reinterpret_cast<const uint64_t *>(upcb + 0x108u);
                    dst->lr = *reinterpret_cast<const uint64_t *>(upcb + 0xf8u);
                    dst->fp = *reinterpret_cast<const uint64_t *>(upcb + 0xf0u);
                }
            } else {
                dst->pc = 0u;
                dst->lr = 0u;
                dst->fp = 0u;
            }
            peridot_k_lck_spin_unlock(reinterpret_cast<void *>(th + 0x98u + kPeridotAmpThreadOff));
        }
        peridot_k_ml_set_interrupts_enabled(prev_ie);
        th = *reinterpret_cast<const uintptr_t *>(th + 0x400u + kPeridotAmpThreadOff);
        seen++;
    }

    peridot_k_lck_mtx_unlock(task_ptr);

    void *map = peridot_k_get_task_map_reference(task_ptr);
    if (map) {
        for (uint32_t i = 0u; i < n; ++i) {
            uint64_t cur_fp = out[i].fp & 0x0000000fffffffffULL;
            uint32_t nf = 0u;
            for (uint32_t d = 0u; d < 20u; ++d) {
                if (cur_fp < 0x100000000ULL || cur_fp > 0x700000000ULL || (cur_fp & 7ULL) != 0ULL) {
                    break;
                }
                uint64_t pair[2] = { 0u, 0u };
                if (peridot_k_vm_map_read_user(map, cur_fp, pair, sizeof(pair)) != 0) {
                    break;
                }
                uint64_t next_fp = pair[0] & 0x0000000fffffffffULL;
                uint64_t ret_lr  = pair[1] & 0x0000000fffffffffULL;
                if (ret_lr < 0x100000000ULL) {
                    break;
                }
                out[i].frames[nf++] = ret_lr;
                if (next_fp <= cur_fp) {
                    break;
                }
                cur_fp = next_fp;
            }
            out[i].nframes = nf;
        }
        peridot_k_vm_map_deallocate(map);
    }

    return n;
}

static uint32_t peridot_append_fmt(char *out, uint32_t cap, uint32_t pos, const char *fmt, ...) __printflike(4, 5);
static uint32_t peridot_append_fmt(char *out, uint32_t cap, uint32_t pos, const char *fmt, ...) {
    if (pos + 1u >= cap) return pos;
    uint32_t rem = cap - pos;
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(out + pos, rem, fmt, ap);
    va_end(ap);
    if (n <= 0) return pos;
    uint32_t un = static_cast<uint32_t>(n);
    return (un < rem) ? (pos + un) : (cap - 1u);
}

static void sampleCallerBt463(void *task_ptr, FirstResetSnap463 &dst) {
    if (!task_ptr) return;
    uintptr_t self_th = 0u;
#if defined(__aarch64__)
    __asm__ volatile("mrs %0, tpidr_el1" : "=r"(self_th));
#endif
    if (!self_th || (self_th >> 48) != 0xffffu) return;
    if (!peridot_k_lck_mtx_try_lock(task_ptr)) return;

    uint64_t slide = static_cast<uint64_t>(
        *reinterpret_cast<const uint32_t *>(reinterpret_cast<uintptr_t>(task_ptr) + 0x634u));
    uintptr_t head_addr = reinterpret_cast<uintptr_t>(task_ptr) + 0x50u;
    uintptr_t th = *reinterpret_cast<const uintptr_t *>(head_addr);
    uint64_t raw_pc = 0u, raw_lr = 0u, raw_fp = 0u;
    bool matched = false;
    uint32_t seen = 0u;

    while (th != 0u && th != head_addr && (th >> 48) == 0xffffu && seen < 64u) {
        if (th == self_th) {
            int prev_ie = peridot_k_ml_set_interrupts_enabled(0);
            if (peridot_k_lck_spin_try_lock(reinterpret_cast<void *>(th + 0x98u + kPeridotAmpThreadOff))) {
                uintptr_t upcb = peridot_auth_upcb_safe(th);
                if (upcb != 0u) {
                    uint32_t flavor = *reinterpret_cast<const uint32_t *>(upcb);
                    if (flavor == 20u) {
                        raw_pc = static_cast<uint64_t>(*reinterpret_cast<const uint32_t *>(upcb + 0x44u));
                        raw_lr = static_cast<uint64_t>(*reinterpret_cast<const uint32_t *>(upcb + 0x40u));
                        raw_fp = static_cast<uint64_t>(*reinterpret_cast<const uint32_t *>(upcb + 0x24u));
                    } else {
                        raw_pc = *reinterpret_cast<const uint64_t *>(upcb + 0x108u);
                        raw_lr = *reinterpret_cast<const uint64_t *>(upcb + 0xf8u);
                        raw_fp = *reinterpret_cast<const uint64_t *>(upcb + 0xf0u);
                    }
                    matched = true;
                }
                peridot_k_lck_spin_unlock(reinterpret_cast<void *>(th + 0x98u + kPeridotAmpThreadOff));
            }
            peridot_k_ml_set_interrupts_enabled(prev_ie);
            break;
        }
        th = *reinterpret_cast<const uintptr_t *>(th + 0x400u + kPeridotAmpThreadOff);
        seen++;
    }
    peridot_k_lck_mtx_unlock(task_ptr);
    if (!matched) return;

    auto unslide = [slide](uint64_t addr) -> uint64_t {
        uint64_t clean = addr & 0x0000000fffffffffULL;
        return (clean >= 0x100000000ULL && clean >= slide) ? (clean - slide) : clean;
    };
    dst.slide    = slide;
    dst.unslidPc = unslide(raw_pc);
    dst.unslidLr = unslide(raw_lr);

    void *map = peridot_k_get_task_map_reference(task_ptr);
    if (map) {
        uint64_t cur_fp = raw_fp & 0x0000000fffffffffULL;
        uint8_t nf = 0u;
        for (uint32_t d = 0u; d < 16u; ++d) {
            if (cur_fp < 0x100000000ULL || cur_fp > 0x700000000ULL || (cur_fp & 7ULL) != 0ULL) break;
            uint64_t pair[2] = { 0u, 0u };
            if (peridot_k_vm_map_read_user(map, cur_fp, pair, sizeof(pair)) != 0) break;
            uint64_t next_fp = pair[0] & 0x0000000fffffffffULL;
            uint64_t ret_lr  = pair[1] & 0x0000000fffffffffULL;
            if (ret_lr < 0x100000000ULL) break;
            dst.unslidBt[nf++] = unslide(ret_lr);
            if (next_fp <= cur_fp) break;
            cur_fp = next_fp;
        }
        dst.nframes = nf;
        peridot_k_vm_map_deallocate(map);
    }
}

static void recordAbResetEntry463(BbBridgeState *st, void *task_ptr, uint32_t selector,
                                  const IOExternalMethodArguments *args, uint64_t inS0) {
    if (!st || !st->qmuxLock) return;
    const uint64_t nowNs = bbMonoNs463();
    const int32_t pid = proc_selfpid();
    const uint32_t inSCnt = args ? args->scalarInputCount : 0u;
    const uint32_t inBLen = args ? static_cast<uint32_t>(args->structureInputSize) : 0u;

    FirstResetSnap463 btTmp{};
    if (__atomic_load_n(&st->diag463.totalSel06, __ATOMIC_RELAXED) < 2u) {
        sampleCallerBt463(task_ptr, btTmp);
    }

    FirstResetSnap463 logged{};
    IOLockLock(st->qmuxLock);
    const uint8_t present = st->mapKnown ? st->presentMask : 0u;
    const uint8_t ready   = static_cast<uint8_t>(complete455(st));
    const uint8_t sent    = static_cast<uint8_t>(st->published455);
    const uint8_t pushes  = static_cast<uint8_t>(st->pushCount455 > 255u ? 255u : st->pushCount455);
    freezeResetSnap463(
        st->diag463, nowNs, pid, selector, inSCnt, inBLen, inS0,
        __atomic_load_n(&st->abState752, __ATOMIC_RELAXED),
        present, ready, sent, pushes, st->gwSlot[0], st->gwSlot[1],
        __atomic_load_n(&st->bspB00cCnt, __ATOMIC_RELAXED),
        __atomic_load_n(&st->bspA000Cnt, __ATOMIC_RELAXED),
        __atomic_load_n(&st->bspB001Cnt, __ATOMIC_RELAXED),
        &btTmp, &logged);
    IOLockUnlock(st->qmuxLock);

    if (logged.valid && st->logFn) {
        st->logFn("[bb-ctrl] F463 FIRST-RESET#%u tMs=%llu pid=%d sel=%u in=%u/%u:0x%llx"
                  " dtRelUs=%lld dtB00cUs=%lld dtA000Us=%lld dtE001Us=%lld"
                  " sim=%u/%u/%u/%u gw=%u/%u pc=0x%llx lr=0x%llx nf=%u\n",
                  logged.seq, (unsigned long long)(logged.monoNs / 1000000ull),
                  (int)logged.pid, logged.selector, logged.inSCnt, logged.inBLen,
                  (unsigned long long)logged.inS0,
                  (long long)logged.dtRelUs, (long long)logged.dtB00cUs,
                  (long long)logged.dtA000Us, (long long)logged.dtE001Us,
                  (unsigned)logged.present, (unsigned)logged.ready,
                  (unsigned)logged.sent, (unsigned)logged.pushes,
                  (unsigned)logged.gw0, (unsigned)logged.gw1,
                  (unsigned long long)logged.unslidPc, (unsigned long long)logged.unslidLr,
                  (unsigned)logged.nframes);
    }
}

static uint32_t appendDiag463(char *out, uint32_t cap, uint32_t pos, const Diag463 &d) {
    pos = peridot_append_fmt(out, cap, pos, "F463 FIRST-RESET cnt=%u",
                             __atomic_load_n(&d.totalSel06, __ATOMIC_RELAXED));
    for (unsigned i = 0u; i < 2u; ++i) {
        const FirstResetSnap463 &s = d.snaps[i];
        if (!s.valid) continue;
        pos = peridot_append_fmt(
            out, cap, pos,
            " r%u(tMs=%llu pid=%d sel=%u in=%u/%u:0x%llx st752=0x%x"
            " dtHoldUs=%lld dtRelUs=%lld dtB00cUs=%lld dtA000Us=%lld dtE001Us=%lld dtB001Us=%lld"
            " sim=%u/%u/%u/%u gw=%u/%u bsp=%u/%u/%u)",
            i + 1u, (unsigned long long)(s.monoNs / 1000000ull),
            (int)s.pid, s.selector, s.inSCnt, s.inBLen, (unsigned long long)s.inS0, s.abState752,
            (long long)s.dtHoldUs, (long long)s.dtRelUs, (long long)s.dtB00cUs,
            (long long)s.dtA000Us, (long long)s.dtE001Us, (long long)s.dtB001Us,
            (unsigned)s.present, (unsigned)s.ready, (unsigned)s.sent, (unsigned)s.pushes,
            (unsigned)s.gw0, (unsigned)s.gw1, s.b00cCnt, s.a000Cnt, s.b001Cnt);
    }
    pos = peridot_append_fmt(out, cap, pos, "\r\n");

    const FirstResetSnap463 &s0 = d.snaps[0];
    pos = peridot_append_fmt(
        out, cap, pos,
        "F463 FIRST-BT r1(valid=%u slide=0x%llx pc=0x%llx lr=0x%llx n=%u bt=",
        s0.valid ? 1u : 0u, (unsigned long long)s0.slide,
        (unsigned long long)s0.unslidPc, (unsigned long long)s0.unslidLr, (unsigned)s0.nframes);
    for (unsigned k = 0u; k < s0.nframes && k < 16u; ++k) {
        pos = peridot_append_fmt(out, cap, pos, "%s%llx", k ? "," : "", (unsigned long long)s0.unslidBt[k]);
    }
    pos = peridot_append_fmt(out, cap, pos, ")\r\n");

    unsigned shapeCnt = 0u;
    for (unsigned i = 0u; i < 12u; ++i) if (d.shapes[i].used) shapeCnt++;
    pos = peridot_append_fmt(out, cap, pos, "F463 BSP-SHAPE n=%u", shapeCnt);
    for (unsigned i = 0u; i < 12u; ++i) {
        const BspMsgShape463 &sh = d.shapes[i];
        if (!sh.used) continue;
        pos = peridot_append_fmt(out, cap, pos, " m=%04x(c=%u l=%u t=%u%s[",
                                 (unsigned)sh.msgId, sh.count, (unsigned)sh.firstSduLen,
                                 (unsigned)sh.tlvTotal, sh.malformed ? "!" : "");
        for (unsigned j = 0u; j < sh.tlvStored; ++j) {
            const BspTlvItem463 &it = sh.items[j];
            if (it.valKind == 0u) {
                pos = peridot_append_fmt(out, cap, pos, "%s%02x:0", j ? "," : "", (unsigned)it.type);
            } else if (it.valKind == 1u) {
                pos = peridot_append_fmt(out, cap, pos, "%s%02x:%u=0x%x",
                                         j ? "," : "", (unsigned)it.type, (unsigned)it.len, it.preview);
            } else {
                pos = peridot_append_fmt(out, cap, pos, "%s%02x:%u#0x%04x",
                                         j ? "," : "", (unsigned)it.type, (unsigned)it.len, it.preview);
            }
        }
        pos = peridot_append_fmt(out, cap, pos, "])");
    }
    pos = peridot_append_fmt(out, cap, pos, "\r\n");

    const BspEvt463 *evts = d.frozenDone ? d.frozenEvts : d.liveEvts;
    uint32_t head = d.frozenDone ? d.frozenHead : d.evtHead;
    uint32_t cnt  = d.frozenDone ? d.frozenCnt  : ((head < 16u) ? head : 16u);
    uint32_t start = (head >= cnt) ? (head - cnt) : 0u;
    uint64_t baseNs = cnt ? evts[start % 16u].monoNs : 0ull;
    pos = peridot_append_fmt(out, cap, pos, "F463 BSP-FROZEN frozen=%u n=%u baseMs=%llu",
                             d.frozenDone ? 1u : 0u, cnt, (unsigned long long)(baseNs / 1000000ull));
    static const char kKindTag[7][4] = { "REQ", "IND", "HLD", "PSH", "MAP", "UID", "RST" };
    for (uint32_t i = 0u; i < cnt; ++i) {
        const BspEvt463 &e = evts[(start + i) % 16u];
        const char *kt = (e.kind < 7u) ? kKindTag[e.kind] : "UNK";
        uint64_t dMs = (e.monoNs >= baseNs) ? ((e.monoNs - baseNs) / 1000000ull) : 0ull;
        pos = peridot_append_fmt(out, cap, pos, " +%llums:%s:%04x:%u:%x:g%u/%u",
                                 (unsigned long long)dMs, kt, (unsigned)e.msgId,
                                 (unsigned)e.sduLen, (unsigned)e.aux,
                                 (unsigned)e.gw0, (unsigned)e.gw1);
    }
    pos = peridot_append_fmt(out, cap, pos, "\r\n");
    return pos;
}

extern "C" uint32_t peridot_report457(char *out,uint32_t cap);
extern "C" uint32_t peridot_baseband_trace_dump(char *out, uint32_t cap) {
    if (!out || cap < 256u) return 0u;
    int pids[6] = { 0, 0, 0, 0, 0, 0 };
    char names[6][24];
    bzero(names, sizeof(names));

    for (int pid = 1; pid <= 1024; ++pid) {
        char pn[24];
        bzero(pn, sizeof(pn));
        proc_name(pid, pn, (int)sizeof(pn));
        if (!pn[0]) continue;
        int role = -1;
        if (strcmp(pn, "CommCenter") == 0) {
            role = 0;
        } else if (strcmp(pn, "abm-helper") == 0) {
            role = 1;
        } else if (strncmp(pn, "MobileGestalt", 13) == 0) {
            role = 2;
        } else if (strcmp(pn, "Preferences") == 0) {
            role = 3;
        } else if (strcmp(pn, "SpringBoard") == 0) {
            role = 4;
        } else if (strcmp(pn, "lockdownd") == 0) {
            role = 5;
        }
        if (role >= 0 && pid > pids[role]) {
            pids[role] = pid;
            strncpy(names[role], pn, sizeof(names[role]) - 1u);
        }
    }

    uint32_t pos = 0u;
    BbBridgeState *bbSt = __atomic_load_n(&gBb, __ATOMIC_ACQUIRE);
    pos = peridot_append_fmt(out, cap, pos,
        "CC_BT_F459 pids: CC=%d ABM=%d MG=%d PREF=%d SB=%d LKD=%d rfs=%u/%u bsp=%u/%u/%u att=%u ab3=%u ab0=%u/%u\r\n",
                             pids[0], pids[1], pids[2], pids[3], pids[4], pids[5],
                             bbSt ? (unsigned)bbSt->rfsAutoSyncSigOk : 0u,
                             bbSt ? (unsigned)bbSt->rfsAutoSyncArmed : 0u,
                             bbSt ? (unsigned)__atomic_load_n(&bbSt->bspB00cCnt, __ATOMIC_RELAXED) : 0u,
                             bbSt ? (unsigned)__atomic_load_n(&bbSt->bspA000Cnt, __ATOMIC_RELAXED) : 0u,
                             bbSt ? (unsigned)__atomic_load_n(&bbSt->bspB001Cnt, __ATOMIC_RELAXED) : 0u,
                             bbSt ? (unsigned)__atomic_load_n(&bbSt->wdsAttachApnCnt, __ATOMIC_RELAXED) : 0u,
                             bbSt ? (unsigned)__atomic_load_n(&bbSt->abResetSel3Cnt, __ATOMIC_RELAXED) : 0u,
                             bbSt ? (unsigned)__atomic_load_n(&bbSt->abResetSel0Cnt, __ATOMIC_RELAXED) : 0u,
                             bbSt ? (unsigned)__atomic_load_n(&bbSt->abResetMsgCnt, __ATOMIC_RELAXED) : 0u);
    if (bbSt && bbSt->qmuxLock) {
        IOLockLock(bbSt->qmuxLock);
        unsigned present=bbSt->presentMask, ready=complete455(bbSt), sent=bbSt->published455, pushes=bbSt->pushCount455;
        unsigned last=bbSt->ddsLast455, replies=bbSt->ddsReplies455, err=bbSt->ddsError455;
        unsigned ack=__atomic_load_n(&bbSt->ddsAck,__ATOMIC_ACQUIRE);
        const Reset458 pulse=bbSt->reset458;
        const Route456 r=bbSt->route456;
        const unsigned gw0=bbSt->gwSlot[0], gw1=bbSt->gwSlot[1];
        IOLockUnlock(bbSt->qmuxLock);
        pos=peridot_append_fmt(out,cap,pos,"F458 RESET joined=%u deferred=%u busy=%u delayMs=%u failed=%u fallback=%u\r\n",
            pulse.joined,pulse.deferred,(unsigned)pulse.busy,pulse.delay,pulse.failed,pulse.fallback);
        pos=peridot_append_fmt(out,cap,pos,"F455 SIM present=%u ready=%u sent=%u pushes=%u DDS tx=%u last=%u replies=%u ack=%u err=%u\r\n",
            present,ready,sent,pushes,(unsigned)__atomic_load_n(&bbSt->dsdTxLogCnt,__ATOMIC_RELAXED),last,replies,ack,err);
        pos=peridot_append_fmt(out,cap,pos,"F456 DDS seen=%u miss=%u bad=%u queued=%u failed=%u UIM overlap=%u gw=%u/%u\r\n",
            r.seen,r.miss,r.bad,r.queued,r.failed,r.overlap,gw0,gw1);
        const auto &ingress = bbSt->ingress460;
        pos = peridot_append_fmt(out, cap, pos,
            "F460 QMUX write=%u notReady=%u badArgs=%u empty=%u truncated=%u\r\n",
            __atomic_load_n(&ingress.writes, __ATOMIC_RELAXED),
            __atomic_load_n(&ingress.notReady, __ATOMIC_RELAXED),
            __atomic_load_n(&ingress.badArgs, __ATOMIC_RELAXED),
            __atomic_load_n(&ingress.empty, __ATOMIC_RELAXED),
            __atomic_load_n(&ingress.truncated, __ATOMIC_RELAXED));
        pos = peridot_append_fmt(out, cap, pos,
            "F460 QMUX shortFrame=%u marker=%u length=%u trailing=%u shortSdu=%u dsd=%u switchNonRequest=%u\r\n",
            __atomic_load_n(&ingress.shortFrame, __ATOMIC_RELAXED),
            __atomic_load_n(&ingress.marker, __ATOMIC_RELAXED),
            __atomic_load_n(&ingress.length, __ATOMIC_RELAXED),
            __atomic_load_n(&ingress.trailing, __ATOMIC_RELAXED),
            __atomic_load_n(&ingress.shortSdu, __ATOMIC_RELAXED),
            __atomic_load_n(&ingress.dsd, __ATOMIC_RELAXED),
            __atomic_load_n(&ingress.switchNonRequest, __ATOMIC_RELAXED));
        if (Diag463 *d463 = static_cast<Diag463 *>(IOMallocData(sizeof(Diag463)))) {
            IOLockLock(bbSt->qmuxLock);
            *d463 = bbSt->diag463;
            IOLockUnlock(bbSt->qmuxLock);
            pos = appendDiag463(out, cap, pos, *d463);
            IOFreeData(d463, sizeof(Diag463));
        }
        {
            IOLockLock(bbSt->qmuxLock);
            const BspA000State464 a464 = bbSt->a000State464;
            IOLockUnlock(bbSt->qmuxLock);
            pos = peridot_append_fmt(out, cap, pos,
                "F464 BSP-A000 reqs=%u ok=%u done=%u bad=%u type=%u flags=0x%x seg=%u/%u err=0x%x\r\n",
                a464.reqs, a464.ok, a464.done, a464.bad,
                (unsigned)a464.lastType, (unsigned)a464.lastFlags,
                (unsigned)a464.lastSeg, (unsigned)a464.lastTotal, (unsigned)a464.lastErr);
        }
        {
            IOLockLock(bbSt->qmuxLock);
            const BspA001State465 a465 = bbSt->a001State465;
            IOLockUnlock(bbSt->qmuxLock);
            pos = peridot_append_fmt(out, cap, pos,
                "F465 BSP-A001 sent=%u withSlot=%u txn=%u type=%u res=%u hs=%u slot=%u\r\n",
                a465.sent, a465.withSlot, (unsigned)a465.lastTxn, (unsigned)a465.lastType,
                (unsigned)a465.lastResult, (unsigned)a465.lastHasSlot, (unsigned)a465.lastSlot);
        }
        {
            IOLockLock(bbSt->qmuxLock);
            const BspE00dState466 e466 = bbSt->e00dState466;
            IOLockUnlock(bbSt->qmuxLock);
            pos = peridot_append_fmt(out, cap, pos,
                "F466 BSP-E00D ok=%u lastLen=%u priHeadLen=%u priHead=%02x%02x%02x%02x%02x%02x%02x%02x\r\n",
                e466.ok, (unsigned)e466.lastLen, (unsigned)e466.priHeadLen,
                (unsigned)e466.priHead[0], (unsigned)e466.priHead[1], (unsigned)e466.priHead[2], (unsigned)e466.priHead[3],
                (unsigned)e466.priHead[4], (unsigned)e466.priHead[5], (unsigned)e466.priHead[6], (unsigned)e466.priHead[7]);
        }
        {
            IOLockLock(bbSt->qmuxLock);
            const Diag469 d469 = bbSt->diag469;
            IOLockUnlock(bbSt->qmuxLock);
            const Nas33Sub469 &a33 = d469.nas33[0];
            const Nas33Sub469 &b33 = d469.nas33[1];
            pos = peridot_append_fmt(out, cap, pos,
                "F469 NAS33 s1=%u(mp=%04x/%u dom=%u usg=%u vd=%u net=%u dur=%u len=%u) "
                "s2=%u(mp=%04x/%u dom=%u usg=%u vd=%u net=%u dur=%u len=%u)\r\n",
                a33.cnt, (unsigned)a33.modePref, (unsigned)a33.hasMode, (unsigned)a33.dom, (unsigned)a33.usage,
                (unsigned)a33.voiceDom, (unsigned)a33.netMode, (unsigned)a33.dur, (unsigned)a33.lastLen,
                b33.cnt, (unsigned)b33.modePref, (unsigned)b33.hasMode, (unsigned)b33.dom, (unsigned)b33.usage,
                (unsigned)b33.voiceDom, (unsigned)b33.netMode, (unsigned)b33.dur, (unsigned)b33.lastLen);
            const Wds20Sub469 &w0 = d469.wds20[0];
            const Wds20Sub469 &w1 = d469.wds20[1];
            const Wds20Sub469 &w2 = d469.wds20[2];
            pos = peridot_append_fmt(out, cap, pos,
                "F469 WDS20 s0=%u/%u s1=%u/%u(p=%u,ip=%u,ct=%u,apn=%s) s2=%u/%u(p=%u,ip=%u,ct=%u,apn=%s)\r\n",
                w0.cnt, w0.imsCnt,
                w1.cnt, w1.imsCnt, (unsigned)w1.lastProf, (unsigned)w1.lastIpFam, (unsigned)w1.lastCallType, w1.lastApn,
                w2.cnt, w2.imsCnt, (unsigned)w2.lastProf, (unsigned)w2.lastIpFam, (unsigned)w2.lastCallType, w2.lastApn);
        }
        pos=peridot_append_fmt(out,cap,pos,"F456 CC-WDS 0/1/2 bind=%u/%u/%u ok=%u/%u/%u fail=%u err=%u stale=%u start=%u/%u/%u miss=%u\r\n",
            r.bind[0],r.bind[1],r.bind[2],r.ok[0],r.ok[1],r.ok[2],r.bindFail,r.lastError,r.stale,r.start[0],r.start[1],r.start[2],r.startMiss);
        for (unsigned i=0;i<2;++i) pos=peridot_append_fmt(out,cap,pos,"F456 NAS mux=%u reports=%u reg/ps=%u/%u rat=%u sys=%u lte/nr=%u/%u\r\n",
            i+1,r.reports[i],r.reg[i],r.ps[i],r.rat[i],r.sys[i],r.lte[i],r.nr[i]);
        pos=peridot_append_fmt(out,cap,pos,"F471 BB dms(on=%u lpm=%u blk=%u) uim32=%u\r\n",
            __atomic_load_n(&bbSt->dmsPassOnline471,__ATOMIC_RELAXED),
            __atomic_load_n(&bbSt->dmsPassLpm471,__ATOMIC_RELAXED),
            __atomic_load_n(&bbSt->dmsBlock471,__ATOMIC_RELAXED),
            __atomic_load_n(&bbSt->uim0032Parsed471,__ATOMIC_RELAXED));
        pos=peridot_append_fmt(out,cap,pos,"F524 RFS44 ind=%u sync=%u oth=%u VOICE-SS tx=%u mp=%u grd=%u drop=%u cnl=%u\r\n",
            __atomic_load_n(&bbSt->rfs524.indCnt,__ATOMIC_RELAXED),
            __atomic_load_n(&bbSt->rfs524.syncCnt,__ATOMIC_RELAXED),
            __atomic_load_n(&bbSt->rfs524.otherCnt,__ATOMIC_RELAXED),
            bbSt->voiceSs524.txCnt, bbSt->voiceSs524.mpOkCnt,
            bbSt->voiceSs524.synthCnt, bbSt->voiceSs524.lateDropCnt, bbSt->voiceSs524.cancelCnt);
    }
        {
            uint32_t imsMask = 0u;
            for (uint32_t pi = 0u; pi < 32u; ++pi) {
                if (bbSt->ims500.profIsIms[pi]) imsMask |= (1u << pi);
            }
            uint32_t pdpMask = 0u, pdpTx = 0u, pdpRx = 0u, pdpDr = 0u;
            peridot_cellnet_get_pdp_stats(&pdpMask, &pdpTx, &pdpRx, &pdpDr);
            pos = peridot_append_fmt(out, cap, pos,
                "F500 IMS a2=%u/%u/%u/%u c7=%u imsProf=0x%x w20=%u/%u/%u w22=%u/%u rt2d=%u pcscf=%u pdp=0x%x:%u/%u/%u dad=%u/%u ms52=%u/%u\r\n",
                __atomic_load_n(&bbSt->ims500.a2Tx, __ATOMIC_RELAXED),
                __atomic_load_n(&bbSt->ims500.a2Rewrite, __ATOMIC_RELAXED),
                __atomic_load_n(&bbSt->ims500.a2Ok, __ATOMIC_RELAXED),
                __atomic_load_n(&bbSt->ims500.a2Err, __ATOMIC_RELAXED),
                __atomic_load_n(&bbSt->ims500.c7Cnt, __ATOMIC_RELAXED),
                imsMask,
                __atomic_load_n(&bbSt->ims500.w20Pass, __ATOMIC_RELAXED),
                __atomic_load_n(&bbSt->ims500.w20Ok, __ATOMIC_RELAXED),
                __atomic_load_n(&bbSt->ims500.w20Fail, __ATOMIC_RELAXED),
                __atomic_load_n(&bbSt->ims500.w22Conn, __ATOMIC_RELAXED),
                __atomic_load_n(&bbSt->ims500.w22Disc, __ATOMIC_RELAXED),
                __atomic_load_n(&bbSt->ims500.rt2dOk, __ATOMIC_RELAXED),
                __atomic_load_n(&bbSt->ims500.pcscfCnt, __ATOMIC_RELAXED),
                pdpMask, pdpTx, pdpRx, pdpDr,
                __atomic_load_n(&bbSt->ims500.dadTx, __ATOMIC_RELAXED),
                __atomic_load_n(&bbSt->ims500.dadSkip, __ATOMIC_RELAXED),
                __atomic_load_n(&bbSt->ims500.ms52Req, __ATOMIC_RELAXED),
                __atomic_load_n(&bbSt->ims500.ms52Ind, __ATOMIC_RELAXED));
        }
    if (pos<cap) pos+=peridot_report457(out+pos,cap-pos);

    constexpr uint32_t kMaxThr = 24u;
    PeridotBtThr *thrs = static_cast<PeridotBtThr *>(IOMallocData(sizeof(PeridotBtThr) * kMaxThr));
    if (!thrs) return pos;

    for (unsigned r = 0u; r < 6u && pos + 200u < cap; ++r) {
        if (pids[r] <= 0) continue;
        proc_t p = proc_find(pids[r]);
        if (!p) continue;
        task_t tk = proc_task(p);
        uint64_t slide = 0u;
        uint32_t nthr = 0u;
        if (tk) {
            bzero(thrs, sizeof(PeridotBtThr) * kMaxThr);
            if (r == 4u) {
                nthr = peridot_sample_task_bt((void *)tk, (void *)thrs, kMaxThr, &slide);
            } else {
                nthr = peridot_sample_task_all_bt((void *)tk, thrs, kMaxThr, &slide);
            }
        }
        proc_rele(p);

        pos = peridot_append_fmt(out, cap, pos, "%s[%d] slide=0x%llx (%u thr):\r\n",
                                 names[r], pids[r], (unsigned long long)slide, nthr);
        for (uint32_t j = 0u; j < nthr && pos + 180u < cap; ++j) {
            const PeridotBtThr *tr = &thrs[j];
            pos = peridot_append_fmt(out, cap, pos,
                                     "  t%u(st=%x,p=%u) pc=%llx lr=%llx fp=%llx bt=",
                                     j, tr->state, tr->pri,
                                     (unsigned long long)(tr->pc & 0x0000000fffffffffULL),
                                     (unsigned long long)(tr->lr & 0x0000000fffffffffULL),
                                     (unsigned long long)(tr->fp & 0x0000000fffffffffULL));
            for (uint32_t k = 0u; k < tr->nframes && k < 20u && pos + 24u < cap; ++k) {
                pos = peridot_append_fmt(out, cap, pos, "%s%llx",
                                         k ? "," : "", (unsigned long long)tr->frames[k]);
            }
            pos = peridot_append_fmt(out, cap, pos, "\r\n");
        }
    }

    IOFreeData(thrs, sizeof(PeridotBtThr) * kMaxThr);

    BbBridgeState *st = __atomic_load_n(&gBb, __ATOMIC_ACQUIRE);
    if (st && st->liveRing && pos + 256u < cap) {
        uint32_t head = __atomic_load_n(&st->liveHead, __ATOMIC_RELAXED);
        uint32_t cnt = (head < kBbLiveSlots) ? head : kBbLiveSlots;
        uint32_t start = (head >= cnt) ? (head - cnt) : 0u;
        pos = peridot_append_fmt(out, cap, pos, "--- LIVE QMUX/BB RING (last %u of %u) ---\r\n", cnt, head);
        for (uint32_t i = 0u; i < cnt && pos + kBbLiveLineLen + 8u < cap; ++i) {
            const char *ln = st->liveRing + ((start + i) % kBbLiveSlots) * kBbLiveLineLen;
            pos = peridot_append_fmt(out, cap, pos, "  %s\r\n", ln);
        }
    }
    return pos;
}

extern "C" void peridot_baseband_on_pdp_ipv6_dad(uint8_t ipaMux, const uint8_t ipv6[16], uint8_t prefixLen) {
    BbBridgeState *st = __atomic_load_n(&gBb, __ATOMIC_ACQUIRE);
    if (!st || !st->qmuxLock || !bbIsGlobalIpv6DadAddr502(ipv6) || prefixLen == 0u || prefixLen > 128u) {
        if (st) __atomic_add_fetch(&st->ims500.dadSkip, 1u, __ATOMIC_RELAXED);
        return;
    }
    struct DadTarget { AppleBasebandPCIUserClient *uc; uint8_t cid; };
    DadTarget tgts[4];
    uint32_t nTgt = 0u;
    IOLockLock(st->qmuxLock);
    for (uint32_t pass = 0u; pass < 2u && nTgt == 0u; ++pass) {
        for (uint32_t i = 0u; i < kQmuxMaxClients && nTgt < 4u; ++i) {
            const QmuxClientSlot &c = st->clients[i];
            if (!c.inUse || !c.ownerUc || c.svc != 1u) continue;
            if (c.wdsIpaMux500 != ipaMux || c.wdsIsIms500 == 0u || c.wdsIpFam500 != 6u) continue;
            if (pass == 0u && c.wdsConn502 == 0u) continue;
            c.ownerUc->retain();
            tgts[nTgt].uc = c.ownerUc;
            tgts[nTgt].cid = c.cid;
            nTgt++;
        }
    }
    IOLockUnlock(st->qmuxLock);
    if (nTgt == 0u) {
        __atomic_add_fetch(&st->ims500.dadSkip, 1u, __ATOMIC_RELAXED);
        return;
    }
    for (uint32_t t = 0u; t < nTgt; ++t) {
        uint16_t txn = (uint16_t)(__atomic_add_fetch(&st->ims500.dadTxn, 1u, __ATOMIC_RELAXED) & 0x7fffu);
        if (txn == 0u) txn = 1u;
        uint8_t sdu[32];
        uint32_t sduLen = bbBuildWdsDadCompleteInd502(txn, ipv6, prefixLen, sdu, sizeof(sdu));
        if (sduLen == 27u) {
            uint8_t hdr[6];
            hdr[0] = 0x01u;
            bbWr16le(hdr + 1u, (uint16_t)(5u + sduLen));
            hdr[3] = 0x80u;
            hdr[4] = 0x01u;
            hdr[5] = tgts[t].cid;
            tgts[t].uc->deliverRxFrame(hdr, 6u, sdu, sduLen);
            __atomic_add_fetch(&st->ims500.dadTx, 1u, __ATOMIC_RELAXED);
            if (st->logFn && __atomic_add_fetch(&st->ims500.logCnt, 1u, __ATOMIC_RELAXED) <= 96u) {
                st->logFn("[q] F502 WDS-DAD5561 c=%u mux=%u plen=%u txn=%u\n",
                          (unsigned)tgts[t].cid, (unsigned)ipaMux, (unsigned)prefixLen, (unsigned)txn);
            }
        }
        tgts[t].uc->release();
    }
}
