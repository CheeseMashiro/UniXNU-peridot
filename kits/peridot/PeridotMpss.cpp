// SPDX-License-Identifier: BSD-2-Clause-Patent
// PERIDOT_F394_MPSS_BRINGUP: Qualcomm SM8635 (Peridot / Cliffs) MPSS Modem Bring-up
//
// Hardware facts (verified from stock HyperOS 3 OS3.0.305.0.WNPCNXM vendor_boot DTB,
// qcom_q6v5_pas.ko cliffs_mpss_resource, and MODEM-FW.bin ELF32 headers):
// - remoteproc-mss@04080000 (qcom,cliffs-modem-pas)
// - dsm_partition_1_region@86b00000 size 0x3700000 (55 MiB) -> hyp_assign HLOS(3) -> MSS_MSA(15) RW
// - mpss_region@8bc00000 size 0xcd00000 (205 MiB), PAS_ID = 4, firmware = modem.mdt (modemfirmware_a)
// - q6_mpss_dtb_region@98900000 size 0x80000 (512 KiB), PAS_ID = 38, firmware = modem_dtb.mdt
// - Proxy rails: cx.lvl + mx.lvl via shared RPMh RSC
// - AOSS QMP load_state: "{class: image, res: load_state, name: modem, val: on}"
// - SMEM remote-pid = 1 (APPS<->MPSS private partition); global crash reason item = 421 (0x1a5)
// - SMP2P: in = 435 (0x1b3, MPSS->APPS slave-kernel), out = 428 (0x1ac, APPS->MPSS master-kernel)
// - IPCC client = 2 (QCOM_IPCC_CLIENT_MPSS), signal 0 = GLINK, signal 2 = SMP2P (shared SPI 229)
// - GLINK SMEM items: 478 (desc), 479 (APPS->MPSS tx), 480 (MPSS->APPS rx), channel "IPCRTR"
// - RMTFS (QMI svc 14): 4 MiB physical buffer hyp_assigned to HLOS(3)+MSS_MSA(15) RW;
//   UFS partitions modemst1/modemst2/fsg/fsc are READ-ONLY from UFS with RAM write-overlay
//   so native phone EFS partitions are NEVER modified!
// - Zero __DATA,__data: all mutable state is heap-allocated via IOMallocData().

#include "PeridotMpss.h"
#include "PeridotIpa.h"
#include "PeridotCellNet.h"
#include "PeridotBaseband.h"

struct PeridotAgxDiagHead {
    uint32_t opens, busy, bad, closes, reports, property_reads, foreign_opens, foreign_type, name_reads, calls;
};
extern struct PeridotAgxDiagHead native_adreno_metal_diag __attribute__((weak_import));
#include "PeridotQcomBus.h"

#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOService.h>
#include <libkern/c++/OSData.h>
#include <sys/vnode.h>
#include <sys/uio.h>
#include <sys/dirent.h>
#include <sys/fcntl.h>
#include <sys/errno.h>
#include <kern/thread.h>
#include <kern/clock.h>
#include <pexpert/pexpert.h>
#include <stdarg.h>
#include <stdint.h>
#include <stddef.h>
#include <string.h>

extern "C" {
#include "qcom/FatVolume.h"
#include "qcom/QcomMdt.h"
#include "qcom/QcomRpmh.h"
#include "qcom/QcomScm.h"
#include "qcom/QcomSmem.h"
#include "qcom/QcomSmp2p.h"
#include "qcom/QcomGlink.h"
#include "qcom/QcomQrtr.h"

int mpss_snprintf(char *buf, size_t sz, const char *fmt, ...) __asm("_snprintf");
int mpss_vsnprintf(char *buf, size_t sz, const char *fmt, va_list ap) __asm("_vsnprintf");
extern int native_ufs_part_find(const char *name, uint32_t *lun, uint64_t *first, uint64_t *blocks) __attribute__((weak_import));
extern int native_ufs_part_read(uint32_t lun, uint64_t lba, uint32_t blocks, void *dst) __attribute__((weak_import));
}

extern "C" unsigned peridot_dds_seq455(void);
extern "C" void peridot_bsp_tick455(uint64_t now);
namespace {

enum Stage : uint32_t {
    StInit       = 0,
    StBusReady   = 1,
    StFirmware   = 2,
    StSmp2p      = 3,
    StDoorbells  = 4,
    StHypAssign  = 5,
    StLoadState  = 6,
    StRails      = 7,
    StDtb        = 8,
    StLoaded     = 9,
    StStarted    = 10,
    StReady      = 11,
    StGlink      = 12,
    StQrtr       = 13,
    StQmiActive  = 14,
};

constexpr uint64_t kCmdDbBase       = 0x81c60000ull;
constexpr uint64_t kCmdDbSize       = 0x20000ull;

constexpr uint64_t kDsmBase         = 0x86b00000ull;
constexpr uint64_t kDsmSize         = 0x3700000ull;  // 55 MiB
constexpr uint64_t kMpssBase        = 0x8bc00000ull;
constexpr uint64_t kMpssSize        = 0xcd00000ull;  // 205 MiB
constexpr uint64_t kDtbBase         = 0x98900000ull;
constexpr uint64_t kDtbSize         = 0x80000ull;    // 512 KiB
constexpr uint64_t kIpaGsiBase      = 0x98990000ull; // ipa_gsi_region (phandle 0x29d, 40 KiB)
constexpr uint64_t kIpaGsiSize      = 0xa000ull;
constexpr uint64_t kIpaFwBase       = 0x98980000ull; // ipa_fw_region (phandle 0x29c, 64 KiB fallback)
constexpr uint64_t kIpaFwSize       = 0x10000ull;
constexpr uint64_t kMetaPhys32Dtb   = 0xAF800000ull; // 64 KiB free 32-bit low-DRAM for DTB metadata
constexpr uint64_t kMetaPhys32Modem = 0xAF810000ull; // 64 KiB free 32-bit low-DRAM for modem metadata
constexpr uint64_t kMetaPhys32Ipa   = 0xAF820000ull; // 64 KiB free 32-bit low-DRAM for IPA FW metadata
constexpr uint64_t kRmtfsPhys32     = 0xB0000000ull; // 4 MiB 32-bit low-DRAM for RMTFS (MPSS rmts_api.c truncates >4GB!)
// IMEM removed in f400 (0x14680000 is TZ/XPU-protected Device memory)
constexpr uint32_t kRmtfsBufSize    = 0x400000u;     // 4 MiB

constexpr uint32_t kPasMpss         = 4u;
constexpr uint32_t kPasIpaFws       = 15u;           // qcom,ipa@3e00000 pas-ids = <0x0f>
constexpr uint32_t kPasMpssDtb      = 38u;
constexpr uint16_t kRemotePid       = 1u;   // MPSS
constexpr uint16_t kItemSmp2pIn     = 435u; // 0x1b3 (MPSS->APPS slave-kernel)
constexpr uint16_t kItemSmp2pOut    = 428u; // 0x1ac (APPS->MPSS master-kernel)
constexpr uint16_t kItemCrash       = 421u; // 0x1a5 (MPSS global crash reason)
constexpr uint16_t kItemGlinkDesc   = 478u;
constexpr uint16_t kItemGlinkTx     = 479u;
constexpr uint16_t kItemGlinkRx     = 480u;
constexpr uint32_t kGlinkFifoSz     = 0x4000u;

constexpr uint32_t kFatalBit        = 1u << 0;
constexpr uint32_t kReadyBit        = 1u << 1;
constexpr uint32_t kHandoverBit     = 1u << 2;

constexpr uint32_t kEvSmp2p         = 1u << 0;
constexpr uint32_t kEvGlink         = 1u << 1;
constexpr uint32_t kEvKick          = 1u << 2;
constexpr uint32_t kEvOnlineReq     = 1u << 3;
constexpr uint32_t kEvStep1         = 1u << 4;
constexpr uint32_t kEvStep2         = 1u << 5;
constexpr uint32_t kEvStep3         = 1u << 6;
constexpr uint32_t kEvStep4         = 1u << 7;
constexpr uint32_t kEvIpaIrq        = 1u << 8;
constexpr uint32_t kEvCellNet       = 1u << 9;

constexpr uint32_t kLogCap          = 65536u;
constexpr uint32_t kIpcrtrIntentSz  = 4096u;
constexpr uint32_t kIpcrtrIntentCnt = 8u;
constexpr uint32_t kTxQueueSlots    = 128u;
constexpr uint32_t kTxMsgMax        = 4096u;

// QMI / QRTR service IDs
constexpr uint32_t kQmiSvcWds       = 1u;
constexpr uint32_t kQmiSvcDms       = 2u;
constexpr uint32_t kQmiSvcNas       = 3u;
constexpr uint32_t kQmiSvcWms       = 5u;
constexpr uint32_t kQmiSvcVoice     = 9u;
constexpr uint32_t kQmiSvcUim       = 11u;
constexpr uint32_t kQmiSvcRmtfs     = 14u;
constexpr uint32_t kQmiSvcWda       = 26u; // 0x1a Wireless Data Administrative
constexpr uint32_t kQmiSvcImsa      = 33u;
constexpr uint32_t kQmiSvcImsDcm    = 34u;
constexpr uint32_t kQmiSvcPdc       = 36u;
constexpr uint32_t kQmiSvcImsSet    = 41u;
constexpr uint32_t kQmiSvcDpm       = 47u; // 0x2f Data Port Mapper
constexpr uint32_t kQmiSvcIpa       = 49u; // 0x31 IP Accelerator
constexpr uint32_t kQrtrSvcTftp     = 4096u;

// Local QRTR ports (QCOM_QRTR_MAX_LOCAL = 8; all 8 used cleanly)
constexpr uint32_t kPortServloc     = 1u;
constexpr uint32_t kPortRmtfs       = 2u;
constexpr uint32_t kPortTftp        = 3u;
constexpr uint32_t kPortIpaSrv      = 4u;  // Host QMI_IPA server (svc=0x31, inst=0x101)
constexpr uint32_t kPortDms         = 10u;
constexpr uint32_t kPortUim         = 11u;
constexpr uint32_t kPortNas         = 12u;
constexpr uint32_t kPortDataCli     = 13u; // Shared QMI client for WDS/WDA/IPA/DPM (dispatched by fromPort)
constexpr uint32_t kPortWds         = kPortDataCli;
constexpr uint32_t kPortWda         = kPortDataCli;

// RMTFS QMI messages
constexpr uint16_t kRmtfsMsgOpen        = 0x0001u;
constexpr uint16_t kRmtfsMsgClose       = 0x0002u;
constexpr uint16_t kRmtfsMsgRwIovec     = 0x0003u;
constexpr uint16_t kRmtfsMsgAllocBuff   = 0x0004u;
constexpr uint16_t kRmtfsMsgGetDevErr   = 0x0005u;

// DMS / UIM / NAS / PDC QMI messages
constexpr uint16_t kDmsGetDevCap        = 0x0020u;
constexpr uint16_t kDmsGetRevId         = 0x0023u;
constexpr uint16_t kDmsGetSerial        = 0x0025u;
constexpr uint16_t kDmsSetEventReport   = 0x0001u;
constexpr uint16_t kDmsEventReportInd   = 0x0001u;
constexpr uint16_t kDmsGetOpMode        = 0x002Du;
constexpr uint16_t kDmsSetOpMode        = 0x002Eu;
constexpr uint16_t kDmsGetSwVersion     = 0x0051u;

constexpr uint16_t kUimReadTransparent  = 0x0020u;
constexpr uint16_t kUimEventReg         = 0x002Eu;
constexpr uint16_t kUimGetCardStatus    = 0x002Fu;
constexpr uint16_t kUimStatusChangeInd  = 0x0032u;
constexpr uint16_t kUimChangeProvSess   = 0x0038u;

constexpr uint16_t kNasGetServingSys    = 0x0024u;
constexpr uint16_t kNasGetHomeNet       = 0x0025u;
constexpr uint16_t kNasGetRfBandInfo    = 0x0031u;
constexpr uint16_t kNasGetSysSelPref    = 0x0034u;
constexpr uint16_t kNasGetSignalInfo    = 0x004Fu;
constexpr uint16_t kNasGetSysInfo       = 0x004Du;

// WDS (svc 1) & WDA (svc 26) QMI messages for 5G/4G cellular data bring-up
constexpr uint16_t kWdsStartNetIf       = 0x0020u;
constexpr uint16_t kWdsGetPktSrvcSt     = 0x0022u;
constexpr uint16_t kWdsGetPktStats      = 0x0024u;
constexpr uint16_t kWdsGetDataBearer    = 0x0044u;
constexpr uint16_t kWdsGetProfileList   = 0x002Au;
constexpr uint16_t kWdsGetProfileSet    = 0x002Bu;
constexpr uint16_t kWdsGetCurSettings   = 0x002Du;
constexpr uint16_t kWdsSetIpFamilyPref  = 0x004Du;
constexpr uint16_t kWdsBindMuxDataPort  = 0x00A2u;
constexpr uint16_t kWdsBindSubscription = 0x00AFu;
constexpr uint16_t kWdsGetBindSub       = 0x00B0u;

constexpr uint16_t kWdaSetDataFormat    = 0x0020u;
[[maybe_unused]] constexpr uint16_t kWdaGetDataFormat    = 0x0021u;
[[maybe_unused]] constexpr uint16_t kWdaSetLoopback      = 0x002Fu;

constexpr uint16_t kIpaIndRegister      = 0x0020u; // modem -> AP req
constexpr uint16_t kIpaInitDriver       = 0x0021u; // AP -> modem req
constexpr uint16_t kIpaInitCompleteInd  = 0x0022u; // AP -> modem ind
constexpr uint16_t kIpaDrvInitComplete  = 0x0035u; // modem -> AP req
constexpr uint16_t kDpmOpenPort         = 0x0020u; // AP -> modem req

// TFTP (RFC 1350 + 2347/2348/2349) over QRTR (service 4096)
constexpr uint16_t kTftpOpRrq           = 1u;
constexpr uint16_t kTftpOpWrq           = 2u;
constexpr uint16_t kTftpOpData          = 3u;
constexpr uint16_t kTftpOpAck           = 4u;
constexpr uint16_t kTftpOpErr           = 5u;
constexpr uint16_t kTftpOpOack          = 6u;
constexpr uint32_t kTftpMaxSessions     = 8u;
constexpr uint32_t kTftpMaxBlkSize      = 1024u; // fits well inside QcomQrtr MAX_PACKET (2048B)
constexpr uint32_t kTftpMaxRamFiles     = 32u;
constexpr uint32_t kTftpMaxRamFileBytes = 256u * 1024u; // RAM-only /readwrite shadow, UFS untouched

constexpr uint32_t kRmtfsMaxParts       = 4u;
constexpr uint32_t kRmtfsMaxPartBytes   = 8u * 1024u * 1024u; // modemst1/2/fsg are 8 MiB max

struct Window {
    IODeviceMemory *mem;
    IOMemoryMap *map;
    volatile uint8_t *va;
};

struct UfsPartCtx {
    uint32_t lun;
    uint64_t first;
    uint64_t blocks;
    uint64_t cachedLba;
    uint8_t  buf[4096];
};

struct ModemFwFs {
    UfsPartCtx ufs;
    FatVolume  vol;
    bool       mounted;
};

struct MpssImage {
    ModemFwFs *fs;
    bool       splitMode;
    FatFile    monoFile;
    QcomMdtSplit split;
    FatFile    pieces[QCOM_MDT_MAX_SEGMENTS];
    uint8_t    pieceOk[QCOM_MDT_MAX_SEGMENTS];
    QcomMdtImage mdt;
    uint64_t   fileSize;
    IOBufferMemoryDescriptor *meta;
};

struct RmtfsPart {
    const char *ufsName;
    const char *aliasPath;
    bool        found;
    uint32_t    lun;
    uint64_t    firstLba;
    uint64_t    blocks;      // 4096 B UFS blocks
    uint32_t    byteSize;    // clamped <= kRmtfsMaxPartBytes
    uint8_t    *ramImg;      // lazy RO-loaded from UFS; writes go ONLY here!
    bool        ramLoaded;
    bool        open;
    uint32_t    rdOps;
    uint32_t    wrOps;
    uint64_t    rdBytes;
    uint64_t    wrBytes;
};

struct TxMsg {
    uint32_t len;
    uint8_t  data[kTxMsgMax];
};

struct SimSlotInfo {
    uint8_t cardState;   // 0=ABSENT, 1=PRESENT, 2=ERROR
    uint8_t upinState;
    uint8_t numApps;
    uint8_t appType;     // 1=SIM, 2=USIM, 3=RUIM, 4=CSIM
    uint8_t appState;
    uint8_t usimAidLen;
    uint8_t usimAid[32];
    char    iccid[24];
};

struct TftpRamFile {
    bool     used;
    char     path[128];
    uint8_t *data;
    uint32_t size;
    uint32_t cap;
};

struct TftpSession {
    bool     active;
    bool     isWrite;
    bool     fromRam;
    uint32_t node;
    uint32_t port;
    FatFile  file;
    int32_t  ramIdx;
    uint32_t blkSize;
    uint32_t seekOff;
    uint32_t rsizeLimit; // 0 = no limit (read until file end)
    uint32_t writeOff;
    uint32_t lastSentBytes;
    uint16_t nextBlock;
    bool     eofSent;
    char     path[128];
};

// F457: dedicated NAS clients outside the bridge allocator and its shared NAS pair.
constexpr uint32_t kWatch457=0x40fcu;
constexpr uint64_t kSec457=1000000000ull;
struct SysInfo467 {
    uint8_t lteSrv, lteTrueSrv, lteDomValid, lteDom, lteLen;
    uint8_t nrSrv, nrTrueSrv, nrDomValid, nrDom, nrLen;
    uint8_t hasPlmn, activeRat;
    uint8_t cdmaSrv, hdrSrv, gsmSrv, wcdmaSrv;
    uint16_t mcc, mnc;
    bool psReady;
};
struct SelPref469 {
    uint64_t due, stamp;
    unsigned samples, err;
    uint16_t modePref, disModes;
    uint8_t hasMode, hasDis, emg, netMode, dom, usage, voiceDom, regRestr;
};
struct Watch457 {
    uint64_t due, deadline, prefDue, stamp[3], issued458[2];
    uint16_t pending, op, next;
    bool bound;
    unsigned bindErr, err[3], samples[3], timeout, rejected;
    unsigned reg, ps, rat, mcc, mnc, lte, nr;
    unsigned mode, priority, active, data, mask;
    SysInfo467 sys467;
    SelPref469 sel469;
};
struct Recovery458 {
    // PERIDOT_F524_WEAK_SIGNAL_RECOVERY: track silent OOS bearer health probes
    uint64_t dropped, retryAfter, connectedAt, statusDue, sampleAfter;
    uint64_t oosSince, oosProbeAfter;
    unsigned epoch, attempts, duplicates, ignored, gate, drops, statusTimeouts, oosProbes;
    uint16_t statusTxn;
};
struct View457 {
    Recovery458 recovery;
    Watch457 sub[2];
    unsigned epoch, maxData, capKnown;
    SysInfo467 probeSys467;
    unsigned probeSub467, probeSamples467;
};

struct MpssState {
    View457 scan457, published457;
    bool watchStarted457;
    uint32_t stage;
    int32_t  err;
    uint32_t bootMs;
    uint32_t ipccIrqs;
    uint32_t smp2pSlave;
    uint32_t smemSurvey;
    int32_t  dsmAssignRc;
    int32_t  rmtfsAssignRc;
    uint64_t rmtfsPhys;
    bool     railsHeld;
    bool     glinkStarted;
    bool     ipcrtrUp;
    bool     qrtrStarted;
    bool     step1Done;
    bool     step2Done;
    bool     step3Done;
    bool     step4Done;
    IOBufferMemoryDescriptor *mpssMetaHold;

    // RPMh proxy resources
    QcomRpmhResource cx;
    QcomRpmhResource mx;
    bool     cxOk;
    bool     mxOk;

    // Shared memory / transport
    QcomSmp2p smp2p;
    int       smp2pStopIdx;
    int       smp2pSlaveIdx;
    int       smp2pIpaOutIdx;
    int       smp2pIpaInIdx;
    uint32_t  smp2pIpaIn;
    int32_t   ipaFwRc;
    uint32_t  ipaHwVer;
    bool      ipaBringupDone;
    QcomGlink glink;
    QcomGlinkChannel *ipcrtrCh;
    uint8_t  *ipcrtrStorage;
    QcomQrtr  qrtr;

    // TX queue for GLINK IPCRTR
    TxMsg    *txQueue;
    uint32_t  txHead;
    uint32_t  txCount;
    uint32_t  txDrop;

    // RMTFS shared physical buffer (4 MiB, Non-Cacheable WC mapped)
    IOBufferMemoryDescriptor *rmtfsDesc;
    IOMemoryMap *rmtfsMap;
    Window rmtfsWin;
    volatile uint8_t *rmtfsVa;
    RmtfsPart rmtfsParts[kRmtfsMaxParts];
    uint32_t  rmtfsOpenCnt;
    uint32_t  rmtfsAllocCnt;
    uint32_t  rmtfsRdCnt;
    uint32_t  rmtfsWrCnt;
    uint32_t  servlocCnt;

    // Read-only mounted modemfirmware_a/b + RAM-only /readwrite shadow for tqftpserv (svc 4096)
    ModemFwFs   *modemFwFs;
    TftpSession  tftpSess[kTftpMaxSessions];
    TftpRamFile  tftpRam[kTftpMaxRamFiles];
    uint32_t     tftpRrqCnt;
    uint32_t     tftpWrqCnt;
    uint32_t     tftpOkCnt;
    uint32_t     tftpWrOkCnt;
    uint32_t     tftpErrCnt;
    uint32_t     qrtrLookupCnt;
    uint64_t     tftpReprobeNs;
    uint32_t     tftpReprobeDone;

    // QMI service discovery & state
    uint32_t  qmiTxn;
    uint32_t  loggedRemoteCount;
    bool      dmsFound, uimFound, nasFound, pdcFound;
    bool      wdsFound, wdaFound, wmsFound, voiceFound, imsaFound;
    uint32_t  dmsNode, dmsPort;
    uint32_t  uimNode, uimPort;
    uint32_t  nasNode, nasPort;
    uint32_t  wdsNode, wdsPort;
    uint32_t  wdaNode, wdaPort;
    bool      ipaModemFound, dpmFound;
    uint32_t  ipaModemNode, ipaModemPort;
    uint32_t  dpmNode, dpmPort;
    uint32_t  ipaMemOffset, ipaMemSize;
    bool      ipaHwReady, ipaInitDriverSent, ipaModemReady;
    bool      ipaUcReady, ipaIndReq, ipaIndSent, ipaQmiReady;
    uint32_t  ipaSrvCliNode, ipaSrvCliPort;
    uint64_t  ipaInitSentNs, dpmSentNs;
    bool      dpmSent, dpmDone;
    bool      wdaGetSent, wdaSetSent, wdaReady;
    uint64_t  wdaSentNs;
    uint32_t  pingSent, pingPong, rxIpCnt, pingRemain;
    uint64_t  pingNextNs;
    uint64_t  diagAfterPingNs;
    uint64_t  diagSecondNs;
    uint32_t  usimActRetries;
    bool      cellNetInitDone;
    bool      cellNetUp;
    bool      ccCrashDumped;
    uint64_t  cellDhcpNudgeNs;
    uint32_t  cellDhcpNudges;
    bool      autoBootEnabled;
    bool      autoBootDone;
    uint64_t  autoBootAtNs;
    unsigned requested454, verified454;
    // F455: only the MPSS worker updates these fields. Zero DDS means unknown.
    uint32_t dNode455, dPort455, seq455, candidate455, dds455, dCount455, dErr455;
    uint16_t dTxn455, nTxn455;
    uint64_t dNext455, dUntil455, nNext455, nUntil455;
    unsigned nTarget455, nBound455, nReg455, nPs455, nMcc455, nMnc455, nErr455;
    unsigned raw455, bindErr455, readErr455, active455, stops455;
    uint16_t bindTxn454, readTxn454, startTxn454, settingsTxn454, stopTxn454;
    uint64_t bindDeadline454, startDeadline454, stopDeadline454;
    bool wasReady454;
    uint32_t  wdsDialAttempt;
    uint64_t  wdsNextAttemptNs;
    bool      wdsPrepDone;
    bool      dmsQueried, uimQueried, nasQueried;
    bool      wdaQueried, wdsDialSent, wdsConnected;
    uint32_t  wdsHandle;
    uint32_t  wdsIpv4;
    uint32_t  wdsMask;
    uint32_t  wdsGw;
    uint32_t  wdsDns1;
    uint32_t  wdsDns2;
    uint32_t  wdsMtu;
    uint32_t  wdsLastErr;
    uint64_t  wdsDialRetryNs;
    bool      iccidQueried[2];
    bool      usimActSent;
    bool      autoOnlineSent;
    uint32_t  nasRepollLeft;
    uint64_t  nextNasPollNs;
    uint64_t  dmsVerifyNs;
    uint64_t  uimVerifyNs;

    // Decoded DMS/UIM/NAS telemetry
    int32_t   dmsOpMode;      // -1 unknown, 0=ONLINE, 1=LPM, 2=FTM, 3=OFFLINE, 5=PLPM
    uint16_t  dmsOfflineReason;
    uint8_t   dmsHwCtrl;
    uint8_t   dmsRadios;
    uint16_t  uimGw1Idx;
    uint16_t  uimGw2Idx;
    bool      usimActSentSlot[2];
    uint8_t   usimActRetriesSlot[2];
    uint8_t   prevCardState471[2];
    bool      dmsLpmSeen471;
    uint32_t  dmsIndCnt471;
    uint32_t  uimIndCnt471;
    uint32_t  hotswapCnt471;
    uint32_t  gwActCnt471[2];
    bool      iccidCacheChecked471;
    uint8_t   iccidCacheState471;
    int32_t   iccidCacheErr471;
    uint32_t  iccidCachePrevLen471;
    char      fwRev[48];
    char      imei[24];
    uint8_t   numSlots;
    SimSlotInfo slots[2];
    int32_t   nasRegState;    // -1 unknown, 0=NOT_REG, 1=REG, 2=SEARCH, 3=DENIED
    uint8_t   nasCsAttach;
    uint8_t   nasPsAttach;
    uint8_t   nasRadioIf;     // 4=GSM, 5=UMTS, 8=LTE, 12=NR5G
    uint16_t  nasMcc;
    uint16_t  nasMnc;
    char      nasPlmn[32];
    bool      nasLoggedOnce;
    int32_t   lastLoggedNasReg;
    uint8_t   lastLoggedNasCs;
    uint8_t   lastLoggedNasPs;
    uint8_t   lastLoggedNasRat;
    uint16_t  lastLoggedNasMcc;
    uint16_t  lastLoggedNasMnc;
    int16_t   lteRsrp;
    int16_t   lteRsrq;
    int16_t   nrRsrp;
    bool      hasLteSig;
    bool      hasNrSig;
    bool      bbPciPublished;
    char      crashMsg[96];

    // Ring log
    char     *logBuf;
    uint32_t  logLen;
    uint32_t  logTotal;
};

// Strictly uninitialized BSS globals (__DATA,__data == 0 B)
static MpssState *gMpss;
static IOLock    *gMpssLock;
static volatile uint32_t gMpssPending;
static volatile uint32_t gMpssStarted;

// ---- Helpers ----

static inline uint16_t rd16le(const uint8_t *p) {
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}
static inline uint32_t rd32le(const uint8_t *p) {
    return (uint32_t)rd16le(p) | ((uint32_t)rd16le(p + 2) << 16);
}
static inline void wr16le(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)(v & 0xffu);
    p[1] = (uint8_t)((v >> 8) & 0xffu);
}
static inline void wr32le(uint8_t *p, uint32_t v) {
    wr16le(p, (uint16_t)(v & 0xffffu));
    wr16le(p + 2, (uint16_t)(v >> 16));
}
static inline void wr64le(uint8_t *p, uint64_t v) {
    wr32le(p, (uint32_t)(v & 0xffffffffu));
    wr32le(p + 4, (uint32_t)(v >> 32));
}

static uint64_t nowNs() {
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns;
}

static void cleanInvalidateToPoc(const void *ptr, size_t len) {
    uintptr_t p = reinterpret_cast<uintptr_t>(ptr) & ~63ull;
    uintptr_t end = reinterpret_cast<uintptr_t>(ptr) + len;
    while (p < end) {
        __asm__ volatile("dc civac, %0" :: "r"(p) : "memory");
        p += 64u;
    }
    __asm__ volatile("dsb sy" ::: "memory");
}

static void logf(const char *fmt, ...) {
    MpssState *s = gMpss;
    if (!s || !s->logBuf) return;
    char tmp[256];
    va_list ap;
    va_start(ap, fmt);
    int n = mpss_vsnprintf(tmp, sizeof(tmp), fmt, ap);
    va_end(ap);
    if (n <= 0) return;
    uint32_t len = (uint32_t)n;
    if (len >= sizeof(tmp)) len = sizeof(tmp) - 1u;

    if (gMpssLock) IOLockLock(gMpssLock);
    if (s->logLen + len >= kLogCap - 1u) {
        uint32_t keep = kLogCap / 2u;
        if (s->logLen > keep) {
            uint32_t drop = s->logLen - keep;
            while (drop < s->logLen && s->logBuf[drop] != '\n') drop++;
            if (drop < s->logLen) drop++;
            uint32_t rem = s->logLen - drop;
            if (rem > 0) memmove(s->logBuf, s->logBuf + drop, rem);
            s->logLen = rem;
        }
    }
    if (s->logLen + len < kLogCap - 1u) {
        memcpy(s->logBuf + s->logLen, tmp, len);
        s->logLen += len;
        s->logBuf[s->logLen] = '\0';
    }
    s->logTotal += len;
    if (gMpssLock) IOLockUnlock(gMpssLock);
}

static bool mapWindow(Window &w, uint64_t pa, uint64_t size, IOOptionBits opts) {
    w.mem = IODeviceMemory::withRange(pa, size);
    if (!w.mem) return false;
    w.map = w.mem->map(opts);
    if (!w.map) {
        w.mem->release();
        w.mem = nullptr;
        return false;
    }
    w.va = reinterpret_cast<volatile uint8_t *>(w.map->getVirtualAddress());
    return w.va != nullptr;
}

static void unmapWindow(Window &w) {
    if (w.map) { w.map->release(); w.map = nullptr; }
    if (w.mem) { w.mem->release(); w.mem = nullptr; }
    w.va = nullptr;
}

static void wakeMpss(uint32_t bits) {
    __atomic_fetch_or(&gMpssPending, bits, __ATOMIC_RELEASE);
    thread_wakeup((event_t)&gMpssPending);
}

static void onIpaIrqWake(void *) { wakeMpss(kEvIpaIrq); }
static void onCellNetWake(void *) { wakeMpss(kEvCellNet); }

static uint32_t waitEvents(uint32_t ms) {
    uint32_t bits = __atomic_exchange_n(&gMpssPending, 0u, __ATOMIC_ACQ_REL);
    if (bits) return bits;
    assert_wait_timeout((event_t)&gMpssPending, THREAD_UNINT, ms, kMillisecondScale);
    bits = __atomic_exchange_n(&gMpssPending, 0u, __ATOMIC_ACQ_REL);
    if (bits) {
        clear_wait(current_thread(), THREAD_AWAKENED);
        return bits;
    }
    thread_block(THREAD_CONTINUE_NULL);
    return __atomic_exchange_n(&gMpssPending, 0u, __ATOMIC_ACQ_REL);
}

static void ipccCb(uint32_t evMask, void *) {
    if (gMpss) __atomic_fetch_add(&gMpss->ipccIrqs, 1u, __ATOMIC_RELAXED);
    uint32_t bits = 0;
    if (evMask & PERIDOT_MPSS_EV_SMP2P) bits |= kEvSmp2p;
    if (evMask & PERIDOT_MPSS_EV_GLINK) bits |= kEvGlink;
    if (bits) wakeMpss(bits);
}

static void kickGlink(void *) {
    peridot_qcom_ipcc_send(QCOM_IPCC_CLIENT_MPSS, QCOM_IPCC_SIGNAL_GLINK_QMP);
}

// ---- TrustZone SCM (PIL + 7-arg Memory Protection Assign) ----

struct ScmRes {
    int64_t x0, x1, x2, x3;
};

static ScmRes scmCallRaw(uint32_t svc, uint32_t cmd, uint32_t arginfo,
                         uint64_t a0, uint64_t a1, uint64_t a2, uint64_t a3) {
    ScmRes r = { -1, 0, 0, 0 };
    for (unsigned attempt = 0; attempt < 25u; ++attempt) {
        uint64_t fn = qcom_scm_fn(svc, cmd);
        uint64_t sess = 0;
        unsigned resumes = 0;
        for (;;) {
            register uint64_t x0 __asm__("x0") = fn;
            register uint64_t x1 __asm__("x1") = arginfo;
            register uint64_t x2 __asm__("x2") = a0;
            register uint64_t x3 __asm__("x3") = a1;
            register uint64_t x4 __asm__("x4") = a2;
            register uint64_t x5 __asm__("x5") = a3;
            register uint64_t x6 __asm__("x6") = sess;
            register uint64_t x7 __asm__("x7") = 0;
            __asm__ volatile("smc #0"
                             : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3), "+r"(x4), "+r"(x5), "+r"(x6), "+r"(x7)
                             :: "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "memory");
            r.x0 = (int64_t)x0; r.x1 = (int64_t)x1; r.x2 = (int64_t)x2; r.x3 = (int64_t)x3;
            if (r.x0 != QCOM_SCM_INTERRUPTED || ++resumes > 100000u) break;
            fn = QCOM_SCM_INTERRUPTED;
            sess = x6;
        }
        if (r.x0 != QCOM_SCM_V2_EBUSY) break;
        IOSleep(30);
    }
    return r;
}

static bool scmOk(const ScmRes &r) { return r.x0 == 0 && r.x1 == 0; }

struct ScmMemRegion {
    uint64_t addr;
    uint64_t size;
};

struct ScmVmPerm {
    uint32_t vmid;
    uint32_t perm;
};

struct ScmCurrentPermInfo {
    uint32_t vmid;
    uint32_t perm;
    uint64_t ctx;
    uint32_t ctx_size;
    uint32_t unused;
};
static_assert(sizeof(ScmCurrentPermInfo) == 24u, "TZ hyp_assign requires 24B qcom_scm_current_perm_info");

static int32_t scmAssignMem(uint64_t physAddr, uint64_t size,
                            const uint32_t *srcVms, uint32_t srcCount,
                            const ScmVmPerm *dstVms, uint32_t dstCount) {
    IOBufferMemoryDescriptor *pg = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
        kernel_task, (IOOptionBits)kIODirectionInOut | (IOOptionBits)kIOMemoryPhysicallyContiguous,
        4096u, 0xfffffffffffff000ull);
    if (!pg || pg->prepare() != kIOReturnSuccess) {
        if (pg) pg->release();
        return -12;
    }
    uint8_t *va = static_cast<uint8_t *>(pg->getBytesNoCopy());
    bzero(va, 4096u);
    uint64_t pa = pg->getPhysicalSegment(0, nullptr, kIOMemoryMapperNone);

    // +0x000: ScmMemRegion[1], +0x040: src_vms[], +0x080: ScmCurrentPermInfo[] (24B each), +0x200: ext_args[4]
    ScmMemRegion *reg = reinterpret_cast<ScmMemRegion *>(va + 0x000u);
    reg->addr = physAddr;
    reg->size = size;

    uint32_t *src = reinterpret_cast<uint32_t *>(va + 0x040u);
    for (uint32_t i = 0; i < srcCount && i < 8u; ++i) src[i] = srcVms[i];

    ScmCurrentPermInfo *dst = reinterpret_cast<ScmCurrentPermInfo *>(va + 0x080u);
    for (uint32_t i = 0; i < dstCount && i < 8u; ++i) {
        dst[i].vmid = dstVms[i].vmid;
        dst[i].perm = dstVms[i].perm;
        dst[i].ctx = 0ull;
        dst[i].ctx_size = 0u;
        dst[i].unused = 0u;
    }

    uint64_t *ext = reinterpret_cast<uint64_t *>(va + 0x200u);
    uint32_t srcBytes = srcCount * (uint32_t)sizeof(uint32_t);
    uint32_t dstBytes = dstCount * (uint32_t)sizeof(ScmCurrentPermInfo);
    ext[0] = (uint64_t)srcBytes;
    ext[1] = pa + 0x080u;
    ext[2] = (uint64_t)dstBytes;
    ext[3] = 0ull;

    cleanInvalidateToPoc(va, 1024u);

    constexpr uint32_t kArgInfo7 =
        7u | (QCOM_SCM_RO << 4) | (QCOM_SCM_VAL << 6) |
        (QCOM_SCM_RO << 8) | (QCOM_SCM_VAL << 10) |
        (QCOM_SCM_RO << 12) | (QCOM_SCM_VAL << 14) | (QCOM_SCM_VAL << 16);

    ScmRes r = scmCallRaw(QCOM_SCM_SVC_MP, QCOM_SCM_MP_ASSIGN, kArgInfo7,
                          pa + 0x000u, (uint64_t)sizeof(ScmMemRegion),
                          pa + 0x040u, pa + 0x200u);
    pg->complete();
    pg->release();
    if (!scmOk(r)) {
        logf("[mpss] hyp_assign(0x%llx, 0x%llx) failed x0=%lld x1=%lld x2=%lld\n",
             physAddr, size, r.x0, r.x1, r.x2);
        return (r.x0 != 0) ? (int32_t)r.x0 : (int32_t)r.x1;
    }
    return 0;
}

// ---- UFS FAT reader for modemfirmware_a ----

static int ufsPartReadCb(void *ctx, uint64_t off, void *to, size_t len) {
    UfsPartCtx *u = reinterpret_cast<UfsPartCtx *>(ctx);
    uint8_t *dst = static_cast<uint8_t *>(to);
    if (!native_ufs_part_read) return -1;
    while (len > 0) {
        const uint64_t lba = off >> 12;
        const size_t inBlk = (size_t)(off & 4095ull);
        if (lba >= u->blocks) return -1;
        if (inBlk == 0 && len >= 4096u && (((uintptr_t)dst & 63u) == 0)) {
            uint32_t n = (uint32_t)(len >> 12);
            if (n > 64u) n = 64u;
            if (lba + n > u->blocks) n = (uint32_t)(u->blocks - lba);
            if (!native_ufs_part_read(u->lun, u->first + lba, n, dst)) return -1;
            const size_t take = (size_t)n << 12;
            dst += take;
            off += take;
            len -= take;
        } else {
            const size_t take = (4096u - inBlk < len) ? (4096u - inBlk) : len;
            if (u->cachedLba != lba) {
                if (!native_ufs_part_read(u->lun, u->first + lba, 1u, u->buf)) {
                    u->cachedLba = UINT64_MAX;
                    return -1;
                }
                u->cachedLba = lba;
            }
            memcpy(dst, u->buf + inBlk, take);
            dst += take;
            off += take;
            len -= take;
        }
    }
    return 0;
}

static bool mountModemFwPart(ModemFwFs *fs, const char *partName) {
    if (!native_ufs_part_find || !native_ufs_part_read) return false;
    bzero(fs, sizeof(*fs));
    uint64_t blocks = 0;
    if (!native_ufs_part_find(partName, &fs->ufs.lun, &fs->ufs.first, &blocks)) {
        logf("[mpss] part %s not found\n", partName);
        return false;
    }
    fs->ufs.blocks = blocks;
    fs->ufs.cachedLba = UINT64_MAX;
    int frc = fat_mount(&fs->vol, blocks * 4096ull, ufsPartReadCb, &fs->ufs);
    if (frc == FatOk) {
        fs->mounted = true;
        logf("[mpss] mounted %s (lun=%u lba=%llu blks=%llu)\n", partName, fs->ufs.lun, fs->ufs.first, blocks);
        return true;
    }
    logf("[mpss] fat_mount(%s, lun=%u lba=%llu blks=%llu) rc=%d\n", partName, fs->ufs.lun, fs->ufs.first, blocks, frc);
    return false;
}

static bool mountModemFwFs(ModemFwFs *fs) {
    if (mountModemFwPart(fs, "modemfirmware_a")) return true;
    return mountModemFwPart(fs, "modemfirmware_b");
}

static int pieceReadCb(void *ctx, unsigned piece, uint64_t off, void *to, size_t len) {
    MpssImage *img = reinterpret_cast<MpssImage *>(ctx);
    if (piece >= QCOM_MDT_MAX_SEGMENTS || !img->pieceOk[piece]) return -1;
    return fat_read(&img->fs->vol, &img->pieces[piece], off, to, len) == FatOk ? 0 : -1;
}

static int imgMdtRead(void *ctx, uint64_t off, void *to, size_t len) {
    MpssImage *img = reinterpret_cast<MpssImage *>(ctx);
    if (img->splitMode) {
        return qcom_mdt_split_read(&img->split, pieceReadCb, img, off, to, len) == QcomMdtOk ? 0 : -1;
    }
    return fat_read(&img->fs->vol, &img->monoFile, off, to, len) == FatOk ? 0 : -1;
}

static int openMpssImage(ModemFwFs *fs, const char *baseName, MpssImage *img) {
    bzero(img, sizeof(*img));
    img->fs = fs;
    char path[96];
    FatFile hdrFile = {};
    bool haveSplit = false;

    mpss_snprintf(path, sizeof(path), "image/%s.b00", baseName);
    if (fat_open(&fs->vol, path, &hdrFile) == FatOk && hdrFile.size >= 64u && hdrFile.size <= 131072u) {
        haveSplit = true;
    } else {
        mpss_snprintf(path, sizeof(path), "image/%s.mdt", baseName);
        if (fat_open(&fs->vol, path, &hdrFile) == FatOk && hdrFile.size >= 64u && hdrFile.size <= 131072u) {
            haveSplit = true;
        }
    }

    if (haveSplit) {
        uint8_t *hdr = static_cast<uint8_t *>(IOMallocData(hdrFile.size));
        if (!hdr) return -12;
        int rc = (fat_read(&fs->vol, &hdrFile, 0, hdr, hdrFile.size) == FatOk) ? 0 : -5;
        if (!rc && qcom_mdt_split(&img->split, hdr, hdrFile.size) != QcomMdtOk) rc = -6;
        IOFreeData(hdr, hdrFile.size);
        if (!rc) {
            img->splitMode = true;
            img->pieces[0] = hdrFile;
            img->pieceOk[0] = 1;
            for (unsigned i = 1; i < img->split.count; ++i) {
                if (!img->split.piece[i].size) continue;
                mpss_snprintf(path, sizeof(path), "image/%s.b%02u", baseName, i);
                if (fat_open(&fs->vol, path, &img->pieces[i]) != FatOk) {
                    logf("[mpss] missing split piece %s\n", path);
                    return -4;
                }
                img->pieceOk[i] = 1;
            }
            img->fileSize = img->split.size;
            int prc = qcom_mdt_parse(&img->mdt, img->fileSize, imgMdtRead, img);
            return (prc == QcomMdtOk) ? 0 : (1000 - prc);
        }
    }

    mpss_snprintf(path, sizeof(path), "image/%s.mbn", baseName);
    if (fat_open(&fs->vol, path, &img->monoFile) == FatOk) {
        img->fileSize = img->monoFile.size;
        int prc = qcom_mdt_parse(&img->mdt, img->fileSize, imgMdtRead, img);
        return (prc == QcomMdtOk) ? 0 : (1000 - prc);
    }
    return -2;
}

static void releaseImage(MpssImage *img) {
    if (img && img->meta) {
        img->meta->complete();
        img->meta->release();
        img->meta = nullptr;
    }
}

static uint64_t fnv1a64(const uint8_t *p, uint64_t n) {
    uint64_t h = 0xcbf29ce484222325ull;
    for (uint64_t i = 0; i < n; ++i) {
        h ^= p[i];
        h *= 0x100000001b3ull;
    }
    return h;
}

static void dumpCertStrings(const char *tag, const uint8_t *buf, uint64_t len, uint64_t hdrSz) {
    if (hdrSz + 48u <= len) {
        uint32_t w[12];
        memcpy(w, buf + hdrSz, 48u);
        logf("[mpss] %s MBN@+%llu: %08x %08x %08x %08x | %08x %08x %08x %08x | %08x %08x %08x %08x\n",
             tag, hdrSz, w[0], w[1], w[2], w[3], w[4], w[5], w[6], w[7], w[8], w[9], w[10], w[11]);
    }
    char out[220];
    uint32_t opos = 0;
    uint32_t run = 0;
    uint64_t runStart = 0;
    for (uint64_t i = hdrSz; i <= len && opos + 4u < sizeof(out); ++i) {
        bool ok = (i < len) && (buf[i] >= 0x20u && buf[i] <= 0x7eu);
        if (ok) {
            if (run == 0) runStart = i;
            run++;
        } else {
            if (run >= 10u) {
                uint32_t copyLen = (run > 32u) ? 32u : run;
                if (opos > 0 && opos + 2u < sizeof(out)) { out[opos++] = '|'; }
                if (opos + copyLen >= sizeof(out)) copyLen = (uint32_t)(sizeof(out) - 1u - opos);
                memcpy(out + opos, buf + runStart, copyLen);
                opos += copyLen;
            }
            run = 0;
        }
    }
    out[opos] = '\0';
    logf("[mpss] %s CERT: %s\n", tag, opos ? out : "(none)");
}

// dumpImemDiagOnce removed in f400

static void probeModemFwBOnce(void) {
    static uint32_t probed = 0;
    if (__atomic_exchange_n(&probed, 1u, __ATOMIC_ACQ_REL) != 0u) return;
    ModemFwFs *fsB = static_cast<ModemFwFs *>(IOMallocData(sizeof(ModemFwFs)));
    if (!fsB) return;
    if (mountModemFwPart(fsB, "modemfirmware_b")) {
        static const char *const kFiles[2] = { "image/modem_dtb.mdt", "image/modem.mdt" };
        for (unsigned i = 0; i < 2u; ++i) {
            FatFile f = {};
            if (fat_open(&fsB->vol, kFiles[i], &f) == FatOk && f.size > 0 && f.size <= 65536u) {
                uint8_t *b = static_cast<uint8_t *>(IOMallocData(f.size));
                if (b) {
                    if (fat_read(&fsB->vol, &f, 0, b, f.size) == FatOk) {
                        logf("[mpss] SLOT-B %s: sz=%llu fnv64=0x%016llx\n",
                             kFiles[i], f.size, fnv1a64(b, f.size));
                        if (i == 0) dumpCertStrings("SLOT-B-DTB", b, f.size, 148u);
                    }
                    IOFreeData(b, f.size);
                }
            }
        }
    }
    IOFreeData(fsB, sizeof(ModemFwFs));
}

static int authenticateHeader(MpssImage *img, uint32_t pas, uint64_t base, const char *baseName) {
    const uint64_t bytes = qcom_mdt_metadata_size(&img->mdt);
    const uint64_t allocBytes = (bytes + 4095ull) & ~4095ull;
    img->meta = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
        kernel_task, (IOOptionBits)kIODirectionInOut | (IOOptionBits)kIOMemoryPhysicallyContiguous,
        allocBytes, 0xfffffffffffff000ull);
    if (!img->meta || img->meta->prepare() != kIOReturnSuccess) return -12;
    uint8_t *va = static_cast<uint8_t *>(img->meta->getBytesNoCopy());
    bzero(va, allocBytes);
    if (qcom_mdt_metadata(&img->mdt, imgMdtRead, img, va, bytes) != QcomMdtOk) return -5;
    cleanInvalidateToPoc(va, allocBytes);
    IOByteCount segLen = 0;
    const uint64_t phys = img->meta->getPhysicalSegment(0, &segLen, kIOMemoryMapperNone);
    uint64_t hMeta = fnv1a64(va, bytes);
    uint32_t headW = 0, tailW = 0;
    if (bytes >= 8u) {
        memcpy(&headW, va, 4u);
        memcpy(&tailW, va + bytes - 4u, 4u);
    }
    logf("[mpss] AUTH diag pas=%u bytes=%llu(alloc=%llu) phys=0x%llx segLen=%llu fnv64=0x%016llx h=0x%08x t=0x%08x reloc=%u\n",
         pas, bytes, allocBytes, phys, (uint64_t)segLen, hMeta, headW, tailW, (unsigned)img->mdt.relocatable);
    dumpCertStrings(baseName ? baseName : "img", va, bytes, img->mdt.header_size);

    // Try 32-bit low-DRAM WC buffer FIRST (matches stock DT remoteproc-mss linux,cma <4GB requirement!)
    const uint64_t phys32 = (pas == kPasMpssDtb) ? kMetaPhys32Dtb :
                            (pas == kPasIpaFws)  ? kMetaPhys32Ipa : kMetaPhys32Modem;
    bool okInit = false;
    Window w32 = {};
    if (allocBytes <= 0x10000u && mapWindow(w32, phys32, 0x10000u, kIOMapWriteCombineCache)) {
        volatile uint8_t *dst32 = w32.va;
        for (uint64_t i = 0; i < bytes; ++i) dst32[i] = va[i];
        for (uint64_t i = bytes; i < allocBytes; ++i) dst32[i] = 0u;
        __asm__ volatile("dsb sy" ::: "memory");
        unmapWindow(w32);
        ScmRes r32 = scmCallRaw(QCOM_SCM_SVC_PIL, QCOM_SCM_PAS_INIT_IMAGE,
                                qcom_scm_args(2, QCOM_SCM_VAL, QCOM_SCM_RW, 0), pas, phys32, 0, 0);
        if (scmOk(r32)) {
            logf("[mpss] PAS_INIT_IMAGE(pas=%u, phys32=0x%llx) PASS!!\n", pas, phys32);
            okInit = true;
        } else {
            logf("[mpss] PAS_INIT_IMAGE(pas=%u, phys32=0x%llx) err x0=0x%llx(%lld) x1=0x%llx\n",
                 pas, phys32, (uint64_t)r32.x0, r32.x0, (uint64_t)r32.x1);
        }
    }

    if (!okInit) {
        ScmRes r1 = scmCallRaw(QCOM_SCM_SVC_PIL, QCOM_SCM_PAS_INIT_IMAGE,
                               qcom_scm_args(2, QCOM_SCM_VAL, QCOM_SCM_RW, 0), pas, phys, 0, 0);
        if (!scmOk(r1)) {
            logf("[mpss] PAS_INIT_IMAGE(pas=%u, phys64=0x%llx) err x0=0x%llx(%lld) x1=0x%llx\n",
                 pas, phys, (uint64_t)r1.x0, r1.x0, (uint64_t)r1.x1);
            return -1;
        }
        logf("[mpss] PAS_INIT_IMAGE(pas=%u, phys64=0x%llx) PASS!\n", pas, phys);
    }

    if (img->mdt.relocatable) {
        uint64_t span = qcom_mdt_span(&img->mdt);
        ScmRes r2 = scmCallRaw(QCOM_SCM_SVC_PIL, QCOM_SCM_PAS_MEM_SETUP,
                               qcom_scm_args(3, 0, 0, 0), pas, base, span, 0);
        if (!scmOk(r2)) {
            logf("[mpss] PAS_MEM_SETUP(pas=%u base=0x%llx span=0x%llx) err x0=0x%llx x1=0x%llx\n",
                 pas, base, span, (uint64_t)r2.x0, (uint64_t)r2.x1);
            return -2;
        }
        logf("[mpss] PAS_MEM_SETUP(pas=%u base=0x%llx span=0x%llx) PASS!\n", pas, base, span);
    }
    return 0;
}

static int loadSegments(MpssImage *img, uint64_t base, uint64_t size) {
    constexpr size_t kChunk = 256u * 1024u;
    constexpr uint64_t kWinMax = 4u * 1024u * 1024u; // Max 4 MiB VA mapping at any time!
    uint8_t *bounce = static_cast<uint8_t *>(IOMallocData(kChunk));
    if (!bounce) return -12;
    int rc = 0;
    uint32_t loadedSegs = 0;
    uint64_t loadedBytes = 0;
    for (unsigned i = 0; !rc && i < img->mdt.count; ++i) {
        const QcomMdtSegment &seg = img->mdt.segment[i];
        uint64_t at = 0;
        if (!seg.load) continue;
        if (qcom_mdt_place(&img->mdt, i, base, size, &at) != QcomMdtOk) { rc = -7; break; }
        uint64_t segPa = base + at;
        uint64_t rem = seg.memory_size;
        uint64_t segOff = 0;
        while (!rc && rem > 0) {
            uint64_t mapPa = (segPa + segOff) & ~4095ull;
            uint64_t lead  = (segPa + segOff) - mapPa;
            uint64_t take  = (rem < (kWinMax - lead)) ? rem : (kWinMax - lead);
            uint64_t mapSz = (lead + take + 4095ull) & ~4095ull;
            Window w = {};
            if (!mapWindow(w, mapPa, mapSz, kIOMapWriteCombineCache)) {
                logf("[mpss] loadSegments mapWindow FAIL seg=%u pa=0x%llx sz=0x%llx\n", i, mapPa, mapSz);
                rc = -12;
                break;
            }
            uint8_t *dst = const_cast<uint8_t *>(w.va) + lead;
            uint64_t wDone = 0;
            while (!rc && wDone < take) {
                uint64_t curOff = segOff + wDone;
                if (curOff < seg.file_size) {
                    uint64_t fRem = seg.file_size - curOff;
                    uint64_t wRem = take - wDone;
                    size_t n = (fRem < wRem) ? (size_t)fRem : (size_t)wRem;
                    if (n > kChunk) n = kChunk;
                    if (imgMdtRead(img, seg.file_offset + curOff, bounce, n) != 0) { rc = -5; break; }
                    memcpy(dst + wDone, bounce, n);
                    wDone += n;
                    loadedBytes += n;
                } else {
                    size_t z = (size_t)(take - wDone);
                    bzero(dst + wDone, z);
                    wDone += z;
                }
            }
            __asm__ volatile("dsb sy" ::: "memory");
            unmapWindow(w);
            segOff += take;
            rem -= take;
        }
        loadedSegs++;
    }
    IOFreeData(bounce, kChunk);
    logf("[mpss] loadSegments(0x%llx) rc=%d segs=%u fileBytes=%lluKB\n", base, rc, loadedSegs, loadedBytes / 1024ull);
    return rc;
}

// ---- RPMh proxy rails (cx.lvl + mx.lvl) ----

static bool loadProxyRails(MpssState *s) {
    Window cmdDb = {};
    if (!mapWindow(cmdDb, kCmdDbBase, kCmdDbSize, kIOMapInhibitCache)) return false;
    uint8_t *copy = static_cast<uint8_t *>(IOMallocData(kCmdDbSize));
    if (!copy) { unmapWindow(cmdDb); return false; }
    for (uint32_t o = 0; o < kCmdDbSize; o += 4u) {
        uint32_t v = *reinterpret_cast<const volatile uint32_t *>(cmdDb.va + o);
        memcpy(copy + o, &v, 4u);
    }
    unmapWindow(cmdDb);
    s->cxOk = (qcom_cmd_db_find(copy, kCmdDbSize, "cx.lvl", &s->cx) == QcomRpmhOk);
    s->mxOk = (qcom_cmd_db_find(copy, kCmdDbSize, "mx.lvl", &s->mx) == QcomRpmhOk);
    IOFreeData(copy, kCmdDbSize);
    logf("[mpss] cmd-db rails: cx=%d(0x%x) mx=%d(0x%x)\n",
         s->cxOk, s->cxOk ? s->cx.address : 0u, s->mxOk, s->mxOk ? s->mx.address : 0u);
    return s->cxOk && s->mxOk;
}

static int setProxyRails(MpssState *s, bool on) {
    if (!on) {
        // Keep shared cx/mx vote intact during bring-up to avoid clobbering other DRV2 users
        s->railsHeld = false;
        return 0;
    }
    if (!s->cxOk || !s->mxOk) return -1;
    uint32_t cxIdx = 0, mxIdx = 0;
    if (qcom_rpmh_level_index(&s->cx, 0xffffffffu, &cxIdx) != QcomRpmhOk ||
        qcom_rpmh_level_index(&s->mx, 0xffffffffu, &mxIdx) != QcomRpmhOk) return -2;
    uint32_t addrs[2] = { s->cx.address, s->mx.address };
    uint32_t vals[2]  = { cxIdx, mxIdx };
    int rc = peridot_qcom_rpmh_send(addrs, vals, 2u);
    if (rc == 0) s->railsHeld = true;
    return rc;
}

// ---- Read-Only UFS EFS + RAM Write-Overlay for RMTFS ----

static void initRmtfsParts(MpssState *s) {
    static const char *const kUfsNames[kRmtfsMaxParts]   = { "modemst1", "modemst2", "fsg", "fsc" };
    static const char *const kAliasPaths[kRmtfsMaxParts] = { "modem_fs1", "modem_fs2", "modem_fsg", "modem_fsc" };
    for (uint32_t i = 0; i < kRmtfsMaxParts; ++i) {
        RmtfsPart &p = s->rmtfsParts[i];
        p.ufsName = kUfsNames[i];
        p.aliasPath = kAliasPaths[i];
        uint64_t blks = 0;
        if (native_ufs_part_find && native_ufs_part_find(p.ufsName, &p.lun, &p.firstLba, &blks)) {
            p.found = true;
            p.blocks = blks;
            uint64_t bytes = blks * 4096ull;
            if (bytes > kRmtfsMaxPartBytes) bytes = kRmtfsMaxPartBytes;
            p.byteSize = (uint32_t)bytes;
            logf("[mpss] EFS-RO part %s: lun=%u lba=%llu size=%uKB\n",
                 p.ufsName, p.lun, p.firstLba, p.byteSize / 1024u);
        } else {
            logf("[mpss] EFS-RO part %s: NOT FOUND\n", p.ufsName);
        }
    }
}

static bool ensurePartRamLoaded(RmtfsPart &p) {
    if (p.ramLoaded) return true;
    if (!p.found || p.byteSize == 0 || !native_ufs_part_read) return false;
    uint8_t *buf = static_cast<uint8_t *>(IOMallocData(p.byteSize));
    if (!buf) return false;
    uint32_t totalBlks = p.byteSize / 4096u;
    uint32_t done = 0;
    while (done < totalBlks) {
        uint32_t step = (totalBlks - done > 64u) ? 64u : (totalBlks - done);
        if (!native_ufs_part_read(p.lun, p.firstLba + done, step, buf + (size_t)done * 4096u)) {
            IOFreeData(buf, p.byteSize);
            logf("[mpss] EFS-RO load %s failed at blk %u\n", p.ufsName, done);
            return false;
        }
        done += step;
    }
    p.ramImg = buf;
    p.ramLoaded = true;
    logf("[mpss] EFS-RO loaded %s (%uKB) into RAM shadow (UFS untouched)\n", p.ufsName, p.byteSize / 1024u);
    return true;
}

static bool containsSubstr(const char *hay, const char *needle) {
    if (!hay || !needle || !needle[0]) return false;
    size_t nlen = strlen(needle);
    for (size_t i = 0; hay[i]; ++i) {
        if (strncmp(hay + i, needle, nlen) == 0) return true;
    }
    return false;
}

static int findRmtfsPartByPath(MpssState *s, const char *path) {
    for (uint32_t i = 0; i < kRmtfsMaxParts; ++i) {
        if (containsSubstr(path, s->rmtfsParts[i].aliasPath) ||
            containsSubstr(path, s->rmtfsParts[i].ufsName)) {
            return (int)i;
        }
    }
    return -1;
}

// ---- GLINK TX queue & QRTR transport ----

static int enqueueIpcrtrTx(MpssState *s, const uint8_t *pkt, uint32_t len) {
    if (!s || !s->txQueue || len == 0 || len > kTxMsgMax) return -1;
    IOLockLock(gMpssLock);
    if (s->txCount >= kTxQueueSlots) {
        s->txDrop++;
        IOLockUnlock(gMpssLock);
        return -1;
    }
    uint32_t idx = (s->txHead + s->txCount) % kTxQueueSlots;
    memcpy(s->txQueue[idx].data, pkt, len);
    s->txQueue[idx].len = len;
    s->txCount++;
    IOLockUnlock(gMpssLock);
    wakeMpss(kEvKick);
    return 0;
}

static int qrtrSendCb(void *ctx, const uint8_t *pkt, uint32_t len) {
    return enqueueIpcrtrTx(reinterpret_cast<MpssState *>(ctx), pkt, len);
}

static void pumpIpcrtrTx(MpssState *s) {
    if (!s->ipcrtrCh || !s->ipcrtrCh->up) return;
    for (;;) {
        IOLockLock(gMpssLock);
        if (s->txCount == 0) { IOLockUnlock(gMpssLock); break; }
        TxMsg *m = &s->txQueue[s->txHead];
        IOLockUnlock(gMpssLock);
        int rc = qcom_glink_send(&s->glink, s->ipcrtrCh, m->data, m->len);
        if (rc != QcomGlinkOk) break;
        IOLockLock(gMpssLock);
        s->txHead = (s->txHead + 1u) % kTxQueueSlots;
        s->txCount--;
        IOLockUnlock(gMpssLock);
    }
}

// ---- QMI builder helper ----

static uint32_t qmiAddTlv(uint8_t *buf, uint32_t off, uint32_t cap, uint8_t tag, const void *val, uint16_t len) {
    if (off + 3u + len > cap) return off;
    buf[off] = tag;
    wr16le(buf + off + 1u, len);
    if (len > 0 && val) memcpy(buf + off + 3u, val, len);
    return off + 3u + len;
}

static uint32_t qmiAddResultTlv(uint8_t *buf, uint32_t off, uint32_t cap, uint16_t result, uint16_t err) {
    uint8_t v[4];
    wr16le(v, result);
    wr16le(v + 2, err);
    return qmiAddTlv(buf, off, cap, 0x02u, v, 4u);
}

static int sendQmiReq(MpssState *s, uint32_t localPort, uint32_t dstNode, uint32_t dstPort,
                      uint16_t msgId, const uint8_t *tlvs, uint16_t tlvLen, uint16_t *issued=nullptr) {
    uint8_t pkt[256];
    if (QCOM_QMI_HEADER + tlvLen > sizeof(pkt)) return -1;
    uint16_t txn = (uint16_t)(++s->qmiTxn);
    if (txn == 0) txn = (uint16_t)(++s->qmiTxn);
    if (issued) *issued=txn;
    pkt[0] = QCOM_QMI_REQUEST;
    wr16le(pkt + 1, txn);
    wr16le(pkt + 3, msgId);
    wr16le(pkt + 5, tlvLen);
    if (tlvLen > 0 && tlvs) memcpy(pkt + QCOM_QMI_HEADER, tlvs, tlvLen);
    return qcom_qrtr_send_data(&s->qrtr, localPort, dstNode, dstPort, pkt, QCOM_QMI_HEADER + tlvLen);
}

static int sendQmiResp(QcomQrtr *q, uint32_t localPort, uint32_t dstNode, uint32_t dstPort,
                       uint16_t txn, uint16_t msgId, const uint8_t *tlvs, uint16_t tlvLen) {
    uint8_t pkt[256];
    if (QCOM_QMI_HEADER + tlvLen > sizeof(pkt)) return -1;
    pkt[0] = QCOM_QMI_RESPONSE;
    wr16le(pkt + 1, txn);
    wr16le(pkt + 3, msgId);
    wr16le(pkt + 5, tlvLen);
    if (tlvLen > 0 && tlvs) memcpy(pkt + QCOM_QMI_HEADER, tlvs, tlvLen);
    return qcom_qrtr_send_data(q, localPort, dstNode, dstPort, pkt, QCOM_QMI_HEADER + tlvLen);
}

static int sendQmiInd(MpssState *s, uint32_t localPort, uint32_t dstNode, uint32_t dstPort,
                      uint16_t msgId, const uint8_t *tlvs, uint16_t tlvLen) {
    uint8_t pkt[256];
    if (QCOM_QMI_HEADER + tlvLen > sizeof(pkt)) return -1;
    uint16_t txn = (uint16_t)(++s->qmiTxn);
    if (txn == 0) txn = (uint16_t)(++s->qmiTxn);
    pkt[0] = QCOM_QMI_INDICATION;
    wr16le(pkt + 1, txn);
    wr16le(pkt + 3, msgId);
    wr16le(pkt + 5, tlvLen);
    if (tlvLen > 0 && tlvs) memcpy(pkt + QCOM_QMI_HEADER, tlvs, tlvLen);
    return qcom_qrtr_send_data(&s->qrtr, localPort, dstNode, dstPort, pkt, QCOM_QMI_HEADER + tlvLen);
}

// ---- Local QRTR Services: SERVLOC (0x40) + RMTFS (14) ----

static void onServlocRx(void *ctx, QcomQrtr *q, uint32_t port, uint32_t node, uint32_t fromPort,
                        const uint8_t *data, uint32_t len) {
    MpssState *s = reinterpret_cast<MpssState *>(ctx);
    s->servlocCnt++;
    QcomQmiMessage m = {};
    char qname[64];
    qname[0] = '\0';
    if (qcom_qmi_parse(data, len, &m) == 0) {
        uint32_t nsz = 0;
        const uint8_t *nv = qcom_qmi_tlv(&m, 0x01u, &nsz);
        if (nv && nsz > 0) {
            uint32_t cp = (nsz < sizeof(qname) - 1u) ? nsz : (sizeof(qname) - 1u);
            memcpy(qname, nv, cp);
            qname[cp] = '\0';
        }
    }
    static const char *const kModemSvcs[] = { "gps/gps_service", nullptr };
    static const QcomPdDomain kDomains[] = {
        { "msm/modem/root_pd", 180u, kModemSvcs },
    };
    uint8_t ans[256];
    uint32_t n = qcom_servloc_answer(kDomains, 1u, data, len, ans, sizeof(ans));
    logf("[mpss] SERVLOC req msg=0x%04x svc='%s' from %u:%u -> ans=%uB\n",
         (unsigned)m.message, qname, node, fromPort, n);
    if (n > 0) qcom_qrtr_send_data(q, port, node, fromPort, ans, n);
}

// ---- Local QRTR Service: tqftpserv (service 4096, inst 1) ----
// /readonly/* -> read-only modemfirmware_a FAT32; /readwrite/* & /shared/* -> RAM-only shadow (UFS untouched!)

static uint16_t rd16be(const uint8_t *p) {
    return (uint16_t)(((uint16_t)p[0] << 8) | (uint16_t)p[1]);
}
static void wr16be(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)(v >> 8);
    p[1] = (uint8_t)(v & 0xffu);
}

static bool asciiEqI(const char *a, const char *b) {
    while (*a && *b) {
        char ca = (*a >= 'A' && *a <= 'Z') ? (char)(*a + 32) : *a;
        char cb = (*b >= 'A' && *b <= 'Z') ? (char)(*b + 32) : *b;
        if (ca != cb) return false;
        ++a; ++b;
    }
    return *a == '\0' && *b == '\0';
}

static uint32_t parseDecU32(const char *p) {
    uint32_t v = 0;
    while (*p >= '0' && *p <= '9') {
        v = v * 10u + (uint32_t)(*p - '0');
        ++p;
    }
    return v;
}

static void tftpSendError(QcomQrtr *q, uint32_t localPort, uint32_t node, uint32_t fromPort,
                          uint16_t errCode, const char *msg) {
    uint8_t pkt[96];
    wr16be(pkt + 0, kTftpOpErr);
    wr16be(pkt + 2, errCode);
    size_t mlen = msg ? strlen(msg) : 0;
    if (mlen > sizeof(pkt) - 5u) mlen = sizeof(pkt) - 5u;
    if (mlen > 0) memcpy(pkt + 4, msg, mlen);
    pkt[4 + mlen] = 0;
    qcom_qrtr_send_data(q, localPort, node, fromPort, pkt, (uint32_t)(5u + mlen));
}

static void tftpSendAck(QcomQrtr *q, uint32_t localPort, uint32_t node, uint32_t fromPort, uint16_t blk) {
    uint8_t pkt[4];
    wr16be(pkt + 0, kTftpOpAck);
    wr16be(pkt + 2, blk);
    qcom_qrtr_send_data(q, localPort, node, fromPort, pkt, 4u);
}

static void tftpNormPath(const char *reqPath, char *outPath, size_t outCap) {
    if (!outPath || outCap == 0) return;
    outPath[0] = '\0';
    if (!reqPath) return;
    const char *p = reqPath;
    while (*p == '/') ++p;
    size_t len = strlen(p);
    if (len >= outCap) len = outCap - 1u;
    memcpy(outPath, p, len);
    outPath[len] = '\0';
}

static int32_t tftpFindRamFile(MpssState *s, const char *normPath) {
    for (uint32_t i = 0; i < kTftpMaxRamFiles; ++i) {
        if (s->tftpRam[i].used && strcmp(s->tftpRam[i].path, normPath) == 0) {
            return (int32_t)i;
        }
    }
    return -1;
}

static int32_t tftpAllocRamFile(MpssState *s, const char *normPath, bool keepExisting) {
    int32_t idx = tftpFindRamFile(s, normPath);
    if (idx >= 0) {
        if (!keepExisting) s->tftpRam[idx].size = 0;
        return idx;
    }
    for (uint32_t i = 0; i < kTftpMaxRamFiles; ++i) {
        if (!s->tftpRam[i].used) {
            TftpRamFile &rf = s->tftpRam[i];
            bzero(&rf, sizeof(rf));
            rf.used = true;
            strncpy(rf.path, normPath, sizeof(rf.path) - 1u);
            return (int32_t)i;
        }
    }
    return -1;
}

static bool tftpRamEnsureCap(TftpRamFile &rf, uint32_t need) {
    if (need > kTftpMaxRamFileBytes) return false;
    if (need <= rf.cap) return true;
    uint32_t newCap = rf.cap ? rf.cap : 4096u;
    while (newCap < need) {
        newCap *= 2u;
        if (newCap > kTftpMaxRamFileBytes) { newCap = kTftpMaxRamFileBytes; break; }
    }
    uint8_t *nb = static_cast<uint8_t *>(IOMallocData(newCap));
    if (!nb) return false;
    bzero(nb, newCap);
    if (rf.data && rf.size > 0) memcpy(nb, rf.data, rf.size);
    if (rf.data) IOFreeData(rf.data, rf.cap);
    rf.data = nb;
    rf.cap = newCap;
    return true;
}

static bool tftpMapFirmwarePath(const char *reqPath, char *outPath, size_t outCap) {
    if (!reqPath || !outPath || outCap < 8u) return false;
    const char *p = reqPath;
    while (*p == '/') ++p;
    static const char *const kPrefixes[] = {
        "readonly/firmware/",
        "readonly/vendor/firmware_mnt/",
        "readonly/",
        "vendor/firmware_mnt/",
        "firmware/",
        nullptr
    };
    for (unsigned i = 0; kPrefixes[i]; ++i) {
        size_t plen = strlen(kPrefixes[i]);
        if (strncmp(p, kPrefixes[i], plen) == 0) {
            p += plen;
            break;
        }
    }
    while (*p == '/') ++p;
    if (!*p) return false;
    size_t len = strlen(p);
    if (len + 1u > outCap) return false;
    memcpy(outPath, p, len + 1u);
    return true;
}

static TftpSession *tftpFindSession(MpssState *s, uint32_t node, uint32_t port) {
    for (uint32_t i = 0; i < kTftpMaxSessions; ++i) {
        if (s->tftpSess[i].active && s->tftpSess[i].node == node && s->tftpSess[i].port == port) {
            return &s->tftpSess[i];
        }
    }
    return nullptr;
}

static TftpSession *tftpAllocSession(MpssState *s, uint32_t node, uint32_t port) {
    TftpSession *ts = tftpFindSession(s, node, port);
    if (!ts) {
        for (uint32_t i = 0; i < kTftpMaxSessions; ++i) {
            if (!s->tftpSess[i].active) { ts = &s->tftpSess[i]; break; }
        }
    }
    if (!ts) ts = &s->tftpSess[0];
    bzero(ts, sizeof(*ts));
    ts->active = true;
    ts->node = node;
    ts->port = port;
    ts->ramIdx = -1;
    return ts;
}

static bool tftpSendDataBlock(MpssState *s, QcomQrtr *q, uint32_t localPort, TftpSession *ts) {
    uint32_t totalSize = 0;
    if (ts->fromRam) {
        if (ts->ramIdx < 0 || ts->ramIdx >= (int32_t)kTftpMaxRamFiles || !s->tftpRam[ts->ramIdx].used) return false;
        totalSize = s->tftpRam[ts->ramIdx].size;
    } else {
        if (!s->modemFwFs || !s->modemFwFs->mounted) return false;
        totalSize = ts->file.size;
    }
    uint64_t endLimit = (uint64_t)totalSize;
    if (ts->rsizeLimit > 0 && (uint64_t)ts->seekOff + (uint64_t)ts->rsizeLimit < endLimit) {
        endLimit = (uint64_t)ts->seekOff + (uint64_t)ts->rsizeLimit;
    }
    uint32_t blkIdx = (uint32_t)ts->nextBlock - 1u;
    uint64_t off = (uint64_t)ts->seekOff + (uint64_t)blkIdx * (uint64_t)ts->blkSize;
    uint32_t chunk = 0;
    if (off < endLimit) {
        uint64_t rem = endLimit - off;
        chunk = (rem > ts->blkSize) ? ts->blkSize : (uint32_t)rem;
    }
    uint8_t pkt[4u + kTftpMaxBlkSize];
    wr16be(pkt + 0, kTftpOpData);
    wr16be(pkt + 2, ts->nextBlock);
    if (chunk > 0) {
        if (ts->fromRam) {
            const TftpRamFile &rf = s->tftpRam[ts->ramIdx];
            if (rf.data && off + chunk <= rf.size) {
                memcpy(pkt + 4u, rf.data + off, chunk);
            } else {
                bzero(pkt + 4u, chunk);
            }
        } else {
            if (fat_read(&s->modemFwFs->vol, &ts->file, off, pkt + 4u, chunk) != FatOk) {
                tftpSendError(q, localPort, ts->node, ts->port, 0u, "FAT read error");
                ts->active = false;
                s->tftpErrCnt++;
                return false;
            }
        }
    }
    ts->lastSentBytes = chunk;
    ts->eofSent = (chunk < ts->blkSize);
    qcom_qrtr_send_data(q, localPort, ts->node, ts->port, pkt, 4u + chunk);
    return true;
}

static void onTftpRx(void *ctx, QcomQrtr *q, uint32_t port, uint32_t node, uint32_t fromPort,
                     const uint8_t *data, uint32_t len) {
    MpssState *s = reinterpret_cast<MpssState *>(ctx);
    if (len < 2u) return;
    uint16_t op = rd16be(data);

    if (op == kTftpOpRrq || op == kTftpOpWrq) {
        bool isWrite = (op == kTftpOpWrq);
        if (isWrite) s->tftpWrqCnt++; else s->tftpRrqCnt++;

        uint32_t pos = 2u;
        const char *fname = reinterpret_cast<const char *>(data + pos);
        while (pos < len && data[pos] != 0) ++pos;
        if (pos >= len) { s->tftpErrCnt++; tftpSendError(q, port, node, fromPort, 4u, "Bad req"); return; }
        ++pos;
        while (pos < len && data[pos] != 0) ++pos;
        if (pos < len) ++pos;

        uint32_t reqBlk = 512u, reqTimeout = 0u, reqTimeoutMs = 0u, reqSeek = 0u, reqRsize = 0u, reqTsize = 0u, reqAppend = 0u;
        bool hasBlk = false, hasTsize = false, hasWsize = false, hasRsize = false, hasTimeout = false, hasTimeoutMs = false, hasSeek = false, hasAppend = false, hasUnlink = false;
        char optLog[128];
        uint32_t optLogLen = 0;
        optLog[0] = '\0';
        while (pos < len) {
            const char *opt = reinterpret_cast<const char *>(data + pos);
            while (pos < len && data[pos] != 0) ++pos;
            if (pos >= len) break;
            ++pos;
            const char *val = reinterpret_cast<const char *>(data + pos);
            while (pos < len && data[pos] != 0) ++pos;
            if (pos >= len) break;
            ++pos;
            if (optLogLen + 4u < sizeof(optLog)) {
                int an = mpss_snprintf(optLog + optLogLen, sizeof(optLog) - optLogLen, "%s%s=%s",
                                       optLogLen ? "," : "", opt, val);
                if (an > 0) optLogLen += (uint32_t)an;
            }
            if (asciiEqI(opt, "blksize"))        { reqBlk = parseDecU32(val); hasBlk = true; }
            else if (asciiEqI(opt, "tsize"))     { reqTsize = parseDecU32(val); hasTsize = true; }
            else if (asciiEqI(opt, "wsize"))     { hasWsize = true; }
            else if (asciiEqI(opt, "rsize"))     { reqRsize = parseDecU32(val); hasRsize = true; }
            else if (asciiEqI(opt, "timeout"))   { reqTimeout = parseDecU32(val); hasTimeout = true; }
            else if (asciiEqI(opt, "timeoutms")) { reqTimeoutMs = parseDecU32(val); hasTimeoutMs = true; }
            else if (asciiEqI(opt, "seek"))      { reqSeek = parseDecU32(val); hasSeek = true; }
            else if (asciiEqI(opt, "do_append")) { reqAppend = parseDecU32(val); hasAppend = true; }
            else if (asciiEqI(opt, "unlink"))    { hasUnlink = true; }
        }
        uint32_t blk = reqBlk;
        if (blk < 64u) blk = 512u;
        if (blk > kTftpMaxBlkSize) blk = kTftpMaxBlkSize;

        char norm[128];
        tftpNormPath(fname, norm, sizeof(norm));

        if (isWrite) {
            if (hasUnlink) {
                int32_t existing = tftpFindRamFile(s, norm);
                if (existing >= 0) {
                    TftpRamFile &rf = s->tftpRam[existing];
                    if (rf.data) IOFreeData(rf.data, rf.cap);
                    bzero(&rf, sizeof(rf));
                }
                logf("[mpss] TFTP UNLINK '%s' (RAM-only, existed=%d)\n", fname, existing >= 0 ? 1 : 0);
                uint8_t oack[96];
                uint32_t olen = 2u;
                wr16be(oack, kTftpOpOack);
                auto addOptU = [&](const char *k, uint32_t v) {
                    char num[16];
                    int n = mpss_snprintf(num, sizeof(num), "%u", v);
                    if (n <= 0) return;
                    size_t kl = strlen(k);
                    if (olen + kl + 1u + (size_t)n + 1u > sizeof(oack)) return;
                    memcpy(oack + olen, k, kl + 1u); olen += (uint32_t)(kl + 1u);
                    memcpy(oack + olen, num, (size_t)n + 1u); olen += (uint32_t)(n + 1u);
                };
                if (hasBlk)       addOptU("blksize", blk);
                if (hasTimeoutMs) addOptU("timeoutms", reqTimeoutMs ? reqTimeoutMs : 5000u);
                addOptU("unlink", 0u);
                qcom_qrtr_send_data(q, port, node, fromPort, oack, olen);
                s->tftpWrOkCnt++;
                return;
            }
            bool keepExisting = (hasSeek && reqSeek > 0) || (hasAppend && reqAppend != 0);
            int32_t ridx = tftpAllocRamFile(s, norm, keepExisting);
            logf("[mpss] TFTP WRQ '%s' (opts=[%s]) -> ramIdx=%d blk=%u (RAM-only, UFS untouched)\n",
                 fname, optLog, ridx, blk);
            if (ridx < 0) {
                s->tftpErrCnt++;
                tftpSendError(q, port, node, fromPort, 3u, "RAM full");
                return;
            }
            TftpSession *ts = tftpAllocSession(s, node, fromPort);
            ts->isWrite = true;
            ts->fromRam = true;
            ts->ramIdx = ridx;
            ts->blkSize = blk;
            ts->seekOff = reqSeek;
            ts->writeOff = (hasAppend && reqAppend != 0) ? s->tftpRam[ridx].size : reqSeek;
            ts->nextBlock = 1u;
            strncpy(ts->path, norm, sizeof(ts->path) - 1u);

            if (hasBlk || hasTsize || hasWsize || hasRsize || hasTimeout || hasTimeoutMs || hasSeek || hasAppend) {
                uint8_t oack[192];
                uint32_t olen = 2u;
                wr16be(oack, kTftpOpOack);
                auto addOpt = [&](const char *k, uint32_t v) {
                    char num[16];
                    int n = mpss_snprintf(num, sizeof(num), "%u", v);
                    if (n <= 0) return;
                    size_t kl = strlen(k);
                    if (olen + kl + 1u + (size_t)n + 1u > sizeof(oack)) return;
                    memcpy(oack + olen, k, kl + 1u); olen += (uint32_t)(kl + 1u);
                    memcpy(oack + olen, num, (size_t)n + 1u); olen += (uint32_t)(n + 1u);
                };
                if (hasBlk)       addOpt("blksize", blk);
                if (hasTsize)     addOpt("tsize", reqTsize);
                if (hasRsize)     addOpt("rsize", reqRsize);
                if (hasWsize)     addOpt("wsize", 1u);
                if (hasTimeout)   addOpt("timeout", reqTimeout ? reqTimeout : 5u);
                if (hasTimeoutMs) addOpt("timeoutms", reqTimeoutMs ? reqTimeoutMs : 5000u);
                if (hasSeek)      addOpt("seek", reqSeek);
                if (hasAppend)    addOpt("do_append", reqAppend);
                qcom_qrtr_send_data(q, port, node, fromPort, oack, olen);
            } else {
                tftpSendAck(q, port, node, fromPort, 0u);
            }
            return;
        }

        // RRQ: first check RAM virtual files, then read-only modemfirmware_a FAT32
        int32_t ramHit = tftpFindRamFile(s, norm);
        FatFile ff = {};
        bool found = false;
        bool fromRam = false;
        uint32_t fileSize = 0;
        char mapped[140];
        mapped[0] = '\0';

        if (ramHit >= 0) {
            found = true;
            fromRam = true;
            fileSize = s->tftpRam[ramHit].size;
            strncpy(mapped, norm, sizeof(mapped) - 1u);
        } else {
            bool okMap = tftpMapFirmwarePath(fname, mapped, sizeof(mapped));
            if (okMap && s->modemFwFs && s->modemFwFs->mounted) {
                if (fat_open(&s->modemFwFs->vol, mapped, &ff) == FatOk) {
                    found = true;
                } else if (strncmp(mapped, "image/", 6) != 0) {
                    char alt[140];
                    mpss_snprintf(alt, sizeof(alt), "image/%s", mapped);
                    if (fat_open(&s->modemFwFs->vol, alt, &ff) == FatOk) {
                        found = true;
                        strncpy(mapped, alt, sizeof(mapped) - 1u);
                        mapped[sizeof(mapped) - 1u] = '\0';
                    } else if (strncmp(mapped, "modem_pr/", 9) != 0) {
                        mpss_snprintf(alt, sizeof(alt), "image/modem_pr/%s", mapped);
                        if (fat_open(&s->modemFwFs->vol, alt, &ff) == FatOk) {
                            found = true;
                            strncpy(mapped, alt, sizeof(mapped) - 1u);
                            mapped[sizeof(mapped) - 1u] = '\0';
                        }
                    }
                }
                if (found) fileSize = ff.size;
            }
        }
        logf("[mpss] TFTP RRQ '%s' (opts=[%s]) -> '%s' found=%d(ram=%d) sz=%u blk=%u\n",
             fname, optLog, mapped[0] ? mapped : "?", found ? 1 : 0, fromRam ? 1 : 0, fileSize, blk);
        if (!found) {
            s->tftpErrCnt++;
            tftpSendError(q, port, node, fromPort, 1u, "File not found");
            return;
        }

        TftpSession *ts = tftpAllocSession(s, node, fromPort);
        ts->isWrite = false;
        ts->fromRam = fromRam;
        ts->ramIdx = ramHit;
        ts->file = ff;
        ts->blkSize = blk;
        ts->seekOff = reqSeek;
        ts->rsizeLimit = hasRsize ? reqRsize : 0u;
        ts->nextBlock = 1u;
        strncpy(ts->path, mapped, sizeof(ts->path) - 1u);

        uint32_t effTsize = fileSize;
        if (hasSeek && reqSeek < effTsize) effTsize -= reqSeek; else if (hasSeek) effTsize = 0;
        if (hasRsize && reqRsize > 0 && reqRsize < effTsize) effTsize = reqRsize;

        if (hasBlk || hasTsize || hasWsize || hasRsize || hasTimeout || hasTimeoutMs || hasSeek) {
            uint8_t oack[192];
            uint32_t olen = 2u;
            wr16be(oack, kTftpOpOack);
            auto addOpt = [&](const char *k, uint32_t v) {
                char num[16];
                int n = mpss_snprintf(num, sizeof(num), "%u", v);
                if (n <= 0) return;
                size_t kl = strlen(k);
                if (olen + kl + 1u + (size_t)n + 1u > sizeof(oack)) return;
                memcpy(oack + olen, k, kl + 1u); olen += (uint32_t)(kl + 1u);
                memcpy(oack + olen, num, (size_t)n + 1u); olen += (uint32_t)(n + 1u);
            };
            if (hasBlk)       addOpt("blksize", blk);
            if (hasTsize)     addOpt("tsize", effTsize);
            if (hasRsize)     addOpt("rsize", effTsize);
            if (hasWsize)     addOpt("wsize", 1u);
            if (hasTimeout)   addOpt("timeout", reqTimeout ? reqTimeout : 5u);
            if (hasTimeoutMs) addOpt("timeoutms", reqTimeoutMs ? reqTimeoutMs : 5000u);
            if (hasSeek)      addOpt("seek", reqSeek);
            qcom_qrtr_send_data(q, port, node, fromPort, oack, olen);
        } else {
            tftpSendDataBlock(s, q, port, ts);
        }
        return;
    }

    if (op == kTftpOpData && len >= 4u) {
        uint16_t blk = rd16be(data + 2);
        TftpSession *ts = tftpFindSession(s, node, fromPort);
        if (!ts || !ts->isWrite || ts->ramIdx < 0 || ts->ramIdx >= (int32_t)kTftpMaxRamFiles) {
            tftpSendError(q, port, node, fromPort, 5u, "Unknown TID");
            return;
        }
        if (blk == (uint16_t)(ts->nextBlock - 1u)) {
            tftpSendAck(q, port, node, fromPort, blk);
            return;
        }
        if (blk != ts->nextBlock) return;
        uint32_t dlen = len - 4u;
        TftpRamFile &rf = s->tftpRam[ts->ramIdx];
        if (dlen > 0) {
            if (!tftpRamEnsureCap(rf, ts->writeOff + dlen)) {
                s->tftpErrCnt++;
                tftpSendError(q, port, node, fromPort, 3u, "RAM limit");
                ts->active = false;
                return;
            }
            memcpy(rf.data + ts->writeOff, data + 4u, dlen);
            ts->writeOff += dlen;
            if (ts->writeOff > rf.size) rf.size = ts->writeOff;
        }
        tftpSendAck(q, port, node, fromPort, blk);
        if (dlen < ts->blkSize) {
            s->tftpWrOkCnt++;
            logf("[mpss] TFTP WR DONE '%s' (%uB RAM-only)\n", ts->path, rf.size);
            ts->active = false;
            if (s->tftpReprobeNs == 0) {
                s->tftpReprobeNs = nowNs() + 3000000000ull;
            }
        } else {
            ts->nextBlock = (uint16_t)(ts->nextBlock + 1u);
        }
        return;
    }

    if (op == kTftpOpAck && len >= 4u) {
        uint16_t ackBlk = rd16be(data + 2);
        TftpSession *ts = tftpFindSession(s, node, fromPort);
        if (!ts || ts->isWrite) return;
        if (ackBlk == 0u) {
            ts->nextBlock = 1u;
            tftpSendDataBlock(s, q, port, ts);
        } else if (ackBlk == ts->nextBlock) {
            if (ts->eofSent) {
                s->tftpOkCnt++;
                logf("[mpss] TFTP RD DONE '%s' (%uB)\n", ts->path, ts->fromRam ? s->tftpRam[ts->ramIdx].size : ts->file.size);
                ts->active = false;
                if (s->tftpReprobeNs == 0) {
                    s->tftpReprobeNs = nowNs() + 3000000000ull;
                }
            } else {
                ts->nextBlock = (uint16_t)(ts->nextBlock + 1u);
                tftpSendDataBlock(s, q, port, ts);
            }
        }
        return;
    }

    if (op == kTftpOpErr && len >= 4u) {
        uint16_t ec = rd16be(data + 2);
        logf("[mpss] TFTP ERR code=%u from %u:%u\n", ec, node, fromPort);
        if (TftpSession *ts = tftpFindSession(s, node, fromPort)) {
            ts->active = false;
        }
    }
}

static void onRmtfsRx(void *ctx, QcomQrtr *q, uint32_t port, uint32_t node, uint32_t fromPort,
                      const uint8_t *data, uint32_t len) {
    MpssState *s = reinterpret_cast<MpssState *>(ctx);
    QcomQmiMessage m = {};
    if (qcom_qmi_parse(data, len, &m) != 0 || m.type != QCOM_QMI_REQUEST) return;

    uint8_t tlvs[128];
    uint32_t tlen = 0;

    if (m.message == kRmtfsMsgOpen) {
        uint32_t psz = 0;
        const uint8_t *p = qcom_qmi_tlv(&m, 0x01u, &psz);
        char path[64];
        bzero(path, sizeof(path));
        if (p && psz > 0) {
            uint32_t cp = (psz < sizeof(path) - 1u) ? psz : (sizeof(path) - 1u);
            memcpy(path, p, cp);
        }
        int idx = findRmtfsPartByPath(s, path);
        s->rmtfsOpenCnt++;
        if (idx >= 0 && s->rmtfsParts[idx].found) {
            s->rmtfsParts[idx].open = true;
            uint32_t cid = (uint32_t)(idx + 1);
            uint8_t cidBuf[4];
            wr32le(cidBuf, cid);
            tlen = qmiAddResultTlv(tlvs, tlen, sizeof(tlvs), 0u, 0u);
            tlen = qmiAddTlv(tlvs, tlen, sizeof(tlvs), 0x10u, cidBuf, 4u);
            logf("[mpss] RMTFS OPEN '%s' -> cid=%u (%s)\n", path, cid, s->rmtfsParts[idx].ufsName);
        } else {
            tlen = qmiAddResultTlv(tlvs, tlen, sizeof(tlvs), 1u, 1u);
            logf("[mpss] RMTFS OPEN '%s' -> ERR not found\n", path);
        }
        sendQmiResp(q, port, node, fromPort, m.transaction, m.message, tlvs, (uint16_t)tlen);
        return;
    }

    if (m.message == kRmtfsMsgClose) {
        uint32_t csz = 0;
        const uint8_t *cp = qcom_qmi_tlv(&m, 0x01u, &csz);
        uint32_t cid = (cp && csz >= 4u) ? rd32le(cp) : 0u;
        if (cid >= 1u && cid <= kRmtfsMaxParts) s->rmtfsParts[cid - 1u].open = false;
        tlen = qmiAddResultTlv(tlvs, tlen, sizeof(tlvs), 0u, 0u);
        sendQmiResp(q, port, node, fromPort, m.transaction, m.message, tlvs, (uint16_t)tlen);
        return;
    }

    if (m.message == kRmtfsMsgAllocBuff) {
        uint32_t bsz = 0;
        const uint8_t *bp = qcom_qmi_tlv(&m, 0x02u, &bsz);
        uint32_t reqSize = (bp && bsz >= 4u) ? rd32le(bp) : 0u;
        s->rmtfsAllocCnt++;
        if (s->rmtfsPhys != 0 && reqSize <= kRmtfsBufSize) {
            uint8_t abuf[8];
            wr64le(abuf, s->rmtfsPhys);
            tlen = qmiAddResultTlv(tlvs, tlen, sizeof(tlvs), 0u, 0u);
            tlen = qmiAddTlv(tlvs, tlen, sizeof(tlvs), 0x10u, abuf, 8u);
            logf("[mpss] RMTFS ALLOC_BUFF req=%uB -> 0x%llx\n", reqSize, s->rmtfsPhys);
        } else {
            tlen = qmiAddResultTlv(tlvs, tlen, sizeof(tlvs), 1u, 1u);
            logf("[mpss] RMTFS ALLOC_BUFF req=%uB FAILED\n", reqSize);
        }
        sendQmiResp(q, port, node, fromPort, m.transaction, m.message, tlvs, (uint16_t)tlen);
        return;
    }

    if (m.message == kRmtfsMsgGetDevErr) {
        uint8_t zero4[4] = { 0, 0, 0, 0 };
        tlen = qmiAddResultTlv(tlvs, tlen, sizeof(tlvs), 0u, 0u);
        tlen = qmiAddTlv(tlvs, tlen, sizeof(tlvs), 0x10u, zero4, 4u);
        sendQmiResp(q, port, node, fromPort, m.transaction, m.message, tlvs, (uint16_t)tlen);
        return;
    }

    if (m.message == kRmtfsMsgRwIovec) {
        uint32_t csz = 0, dsz = 0, isz = 0;
        const uint8_t *cp = qcom_qmi_tlv(&m, 0x01u, &csz);
        const uint8_t *dp = qcom_qmi_tlv(&m, 0x02u, &dsz);
        const uint8_t *ip = qcom_qmi_tlv(&m, 0x03u, &isz);
        uint32_t cid = (cp && csz >= 4u) ? rd32le(cp) : 0u;
        uint8_t dir  = (dp && dsz >= 1u) ? dp[0] : 0xffu; // 0=READ, 1=WRITE
        bool ok = false;

        if (cid >= 1u && cid <= kRmtfsMaxParts && (dir == 0u || dir == 1u) &&
            ip && isz >= 1u && s->rmtfsVa != nullptr) {
            RmtfsPart &part = s->rmtfsParts[cid - 1u];
            if (ensurePartRamLoaded(part)) {
                uint8_t cnt = ip[0];
                if (isz >= 1u + (uint32_t)cnt * 12u) {
                    ok = true;
                    uint64_t totalXfer = 0;
                    for (uint8_t k = 0; k < cnt; ++k) {
                        const uint8_t *ent = ip + 1u + (uint32_t)k * 12u;
                        uint32_t secAddr = rd32le(ent + 0);
                        uint32_t bufOff  = rd32le(ent + 4);
                        uint32_t numSec  = rd32le(ent + 8);
                        if (bufOff >= (uint32_t)s->rmtfsPhys && bufOff < (uint32_t)s->rmtfsPhys + kRmtfsBufSize) {
                            bufOff -= (uint32_t)s->rmtfsPhys;
                        }
                        uint64_t partOff = (uint64_t)secAddr * 512ull;
                        uint64_t bytes   = (uint64_t)numSec * 512ull;
                        if (partOff + bytes > part.byteSize || (uint64_t)bufOff + bytes > kRmtfsBufSize) {
                            logf("[mpss] RMTFS range err cid=%u dir=%u sec=%u off=0x%x nsec=%u\n",
                                 cid, dir, secAddr, bufOff, numSec);
                            ok = false;
                            break;
                        }
                        if (dir == 0u) {
                            memcpy(const_cast<uint8_t *>(s->rmtfsVa) + bufOff, part.ramImg + partOff, (size_t)bytes);
                            __asm__ volatile("dsb sy" ::: "memory");
                            part.rdOps++;
                            part.rdBytes += bytes;
                            s->rmtfsRdCnt++;
                        } else {
                            // WRITE -> RAM shadow ONLY (UFS native EFS untouched!)
                            __asm__ volatile("dsb sy" ::: "memory");
                            memcpy(part.ramImg + partOff, const_cast<const uint8_t *>(s->rmtfsVa) + bufOff, (size_t)bytes);
                            part.wrOps++;
                            part.wrBytes += bytes;
                            s->rmtfsWrCnt++;
                        }
                        totalXfer += bytes;
                    }
                    if ((s->rmtfsRdCnt + s->rmtfsWrCnt) <= 12u) {
                        logf("[mpss] RMTFS %s cid=%u(%s) iov=%u bytes=%llu (RAM-only=%u)\n",
                             dir == 0u ? "RD" : "WR", cid, part.ufsName, cnt, totalXfer, dir == 1u ? 1u : 0u);
                    }
                }
            }
        }
        tlen = qmiAddResultTlv(tlvs, tlen, sizeof(tlvs), ok ? 0u : 1u, ok ? 0u : 1u);
        sendQmiResp(q, port, node, fromPort, m.transaction, m.message, tlvs, (uint16_t)tlen);
        return;
    }

    logf("[mpss] RMTFS unknown msg=0x%04x len=%u\n", m.message, m.length);
    tlen = qmiAddResultTlv(tlvs, tlen, sizeof(tlvs), 1u, 1u);
    sendQmiResp(q, port, node, fromPort, m.transaction, m.message, tlvs, (uint16_t)tlen);
}

// ---- QMI Client Handlers: DMS (2), UIM (11), NAS (3) ----

static void parseQmiResult(const QcomQmiMessage &m, uint16_t &res, uint16_t &err) {
    res = 0xffffu; err = 0xffffu;
    uint32_t sz = 0;
    const uint8_t *v = qcom_qmi_tlv(&m, 0x02u, &sz);
    if (v && sz >= 4u) { res = rd16le(v); err = rd16le(v + 2); }
}

// F471: pure helpers for ICCIDCache scrub and UIM 0x002F/0x0032 dual-slot reactivation.
static bool iccidCacheNeedsScrub471(const uint8_t *buf, uint32_t len) {
    if (!buf || len == 0u) return false;
    if (len >= 8u && memcmp(buf, "bplist00", 8u) == 0) return true;
    if (len > 256u) return true;
    static const char kKey1[] = "StoredBundleIdAndIccids";
    static const char kKey2[] = "<key>";
    const uint32_t n1 = (uint32_t)(sizeof(kKey1) - 1u);
    const uint32_t n2 = (uint32_t)(sizeof(kKey2) - 1u);
    for (uint32_t i = 0u; i < len; ++i) {
        if (i + n1 <= len && memcmp(buf + i, kKey1, n1) == 0) return true;
        if (i + n2 <= len && memcmp(buf + i, kKey2, n2) == 0) return true;
    }
    return false;
}

struct UimSlotParsed471 {
    uint8_t cardState;
    uint8_t upinState;
    uint8_t errCode;
    uint8_t numApps;
    uint8_t bestAppType;
    uint8_t bestAppState;
    uint8_t usimAidLen;
    uint8_t usimAid[32];
};

struct UimCardParsed471 {
    uint16_t gw1Raw;
    uint16_t x1Raw;
    uint16_t gw2Raw;
    uint16_t x2Raw;
    uint8_t  gw1Slot;
    uint8_t  gw2Slot;
    uint8_t  numCards;
    UimSlotParsed471 slots[2];
};

static uint8_t uimProvSlot471(uint16_t raw) {
    uint8_t appIdx = (uint8_t)(raw & 0x00ffu);
    uint8_t slotIdx = (uint8_t)((raw >> 8) & 0x00ffu);
    return (appIdx != 0xffu && slotIdx < 2u) ? slotIdx : 255u;
}

static bool parseUimCardStatus471(const uint8_t *v, uint32_t sz, bool isExt, UimCardParsed471 &out) {
    bzero(&out, sizeof(out));
    out.gw1Raw = out.x1Raw = out.gw2Raw = out.x2Raw = 0xffffu;
    out.gw1Slot = out.gw2Slot = 255u;
    if (!v || sz < 9u) return false;
    uint32_t p = 0u;
    if (isExt) {
        uint8_t gwCnt = v[p++];
        if (gwCnt > 16u || p + 2u * (uint32_t)gwCnt >= sz) return false;
        if (gwCnt >= 1u) out.gw1Raw = rd16le(v + p);
        if (gwCnt >= 2u) out.gw2Raw = rd16le(v + p + 2u);
        p += 2u * (uint32_t)gwCnt;
        if (p + 1u > sz) return false;
        uint8_t xCnt = v[p++];
        if (xCnt > 16u || p + 2u * (uint32_t)xCnt >= sz) return false;
        if (xCnt >= 1u) out.x1Raw = rd16le(v + p);
        if (xCnt >= 2u) out.x2Raw = rd16le(v + p + 2u);
        p += 2u * (uint32_t)xCnt;
    } else {
        out.gw1Raw = rd16le(v + 0u);
        out.x1Raw  = rd16le(v + 2u);
        out.gw2Raw = rd16le(v + 4u);
        out.x2Raw  = rd16le(v + 6u);
        p = 8u;
    }
    if (p + 1u > sz) return false;
    uint8_t nCards = v[p++];
    if (nCards > 8u) return false;
    out.gw1Slot = uimProvSlot471(out.gw1Raw);
    out.gw2Slot = uimProvSlot471(out.gw2Raw);
    out.numCards = nCards;
    for (uint8_t i = 0u; i < nCards && p + 6u <= sz; ++i) {
        uint8_t cardState = v[p + 0u];
        uint8_t upinState = v[p + 1u];
        uint8_t errCode   = v[p + 4u];
        uint8_t numApps   = v[p + 5u];
        p += 6u;
        uint8_t bestAppType = 0u, bestAppState = 0u;
        uint8_t savedAidLen = 0u;
        uint8_t savedAid[32];
        bzero(savedAid, sizeof(savedAid));
        for (uint8_t a = 0u; a < numApps; ++a) {
            if (p + 7u > sz) return false;
            uint8_t appType  = v[p + 0u];
            uint8_t appState = v[p + 1u];
            uint8_t aidLen   = v[p + 6u];
            uint32_t appSize = 7u + (uint32_t)aidLen + 7u;
            if (p + appSize > sz) return false;
            if (a == 0u || appType == 2u) { bestAppType = appType; bestAppState = appState; }
            if ((appType == 2u || (appType == 1u && savedAidLen == 0u)) &&
                aidLen > 0u && aidLen <= sizeof(savedAid)) {
                savedAidLen = aidLen;
                memcpy(savedAid, v + p + 7u, aidLen);
            }
            p += appSize;
        }
        if (i < 2u) {
            out.slots[i].cardState = cardState;
            out.slots[i].upinState = upinState;
            out.slots[i].errCode = errCode;
            out.slots[i].numApps = numApps;
            out.slots[i].bestAppType = bestAppType;
            out.slots[i].bestAppState = bestAppState;
            out.slots[i].usimAidLen = savedAidLen;
            if (savedAidLen > 0u) memcpy(out.slots[i].usimAid, savedAid, savedAidLen);
        }
    }
    return true;
}

struct UimPlan471 {
    uint8_t sessType[2];
    bool    send[2];
};

static UimPlan471 planUimActivation471(const uint8_t cardPresent[2],
                                       const uint8_t hasAid[2],
                                       const bool actSent[2],
                                       uint8_t gw1Slot,
                                       uint8_t gw2Slot) {
    UimPlan471 plan{};
    bool gw1Busy = (gw1Slot < 2u && cardPresent[gw1Slot]);
    bool gw2Busy = (gw2Slot < 2u && cardPresent[gw2Slot]);
    const bool dualPresent = (cardPresent[0] != 0u && cardPresent[1] != 0u);
    for (uint8_t i = 0u; i < 2u; ++i) {
        if (!cardPresent[i] || !hasAid[i] || actSent[i]) continue;
        if (gw1Slot == i || gw2Slot == i) continue;
        uint8_t pref = (dualPresent && i == 1u) ? 2u : 0u;
        uint8_t alt  = (pref == 0u) ? 2u : 0u;
        bool prefBusy = (pref == 0u) ? gw1Busy : gw2Busy;
        bool altBusy  = (alt == 0u) ? gw1Busy : gw2Busy;
        if (!prefBusy) {
            plan.send[i] = true;
            plan.sessType[i] = pref;
            if (pref == 0u) gw1Busy = true; else gw2Busy = true;
        } else if (!altBusy) {
            plan.send[i] = true;
            plan.sessType[i] = alt;
            if (alt == 0u) gw1Busy = true; else gw2Busy = true;
        }
    }
    return plan;
}

static void onDmsRx(void *ctx, QcomQrtr *, uint32_t, uint32_t, uint32_t, const uint8_t *data, uint32_t len) {
    MpssState *s = reinterpret_cast<MpssState *>(ctx);
    QcomQmiMessage m = {};
    if (qcom_qmi_parse(data, len, &m) != 0) return;
    uint16_t res = 0, err = 0;
    parseQmiResult(m, res, err);

    if (m.message == kDmsGetRevId && res == 0) {
        uint32_t sz = 0;
        const uint8_t *v = qcom_qmi_tlv(&m, 0x01u, &sz);
        if (v && sz > 0) {
            uint32_t cp = (sz < sizeof(s->fwRev) - 1u) ? sz : (sizeof(s->fwRev) - 1u);
            memcpy(s->fwRev, v, cp);
            s->fwRev[cp] = '\0';
            logf("[mpss] DMS rev='%s'\n", s->fwRev);
        }
    } else if (m.message == kDmsGetSerial && res == 0) {
        uint32_t sz = 0;
        const uint8_t *v = qcom_qmi_tlv(&m, 0x11u, &sz);
        if (v && sz > 0) {
            uint32_t cp = (sz < sizeof(s->imei) - 1u) ? sz : (sizeof(s->imei) - 1u);
            memcpy(s->imei, v, cp);
            s->imei[cp] = '\0';
            logf("[mpss] DMS IMEI len=%u (%.4s...%s)\n", cp, s->imei, cp >= 4 ? (s->imei + cp - 4) : "");
            peridot_baseband_set_imei(s->imei);
        }
    } else if (m.message == kDmsGetOpMode && res == 0) {
        uint32_t sz = 0;
        const uint8_t *v = qcom_qmi_tlv(&m, 0x01u, &sz);
        if (v && sz >= 1u) s->dmsOpMode = (int32_t)v[0];
        uint32_t rsz = 0;
        const uint8_t *rv = qcom_qmi_tlv(&m, 0x10u, &rsz);
        if (rv && rsz >= 2u) s->dmsOfflineReason = rd16le(rv);
        uint32_t hsz = 0;
        const uint8_t *hv = qcom_qmi_tlv(&m, 0x11u, &hsz);
        if (hv && hsz >= 1u) s->dmsHwCtrl = hv[0];
        logf("[mpss] DMS op_mode=%d (0=ON,1=LPM,2=FTM,3=OFFLINE,6=PLPM) offline_reason=0x%04x(has=%d) hw_ctrl=%u(has=%d)\n",
             s->dmsOpMode, (unsigned)s->dmsOfflineReason, (rv && rsz >= 2u) ? 1 : 0,
             (unsigned)s->dmsHwCtrl, (hv && hsz >= 1u) ? 1 : 0);
        if (s->dmsOpMode == 0 || s->bbPciPublished) {
            s->autoOnlineSent = true;
        }
        if (!s->bbPciPublished &&
            (s->dmsOpMode == 1 || s->dmsOpMode == 5 || s->dmsOpMode == 6 || s->dmsOpMode == 7) &&
            !s->autoOnlineSent && s->dmsFound) {
            s->autoOnlineSent = true;
            uint8_t modeTlv[8];
            uint8_t modeVal = 0u;
            uint32_t mlen = qmiAddTlv(modeTlv, 0u, sizeof(modeTlv), 0x01u, &modeVal, 1u);
            logf("[mpss] DMS in LPM/PLPM(%d) -> auto SET_OPERATING_MODE=ONLINE\n", s->dmsOpMode);
            sendQmiReq(s, kPortDms, s->dmsNode, s->dmsPort, kDmsSetOpMode, modeTlv, (uint16_t)mlen);
        }
        uint32_t tp = 0;
        while (tp + 3u <= m.length) {
            uint8_t tag = m.tlvs[tp];
            uint16_t tlen = rd16le(m.tlvs + tp + 1u);
            if (tp + 3u + tlen > m.length) break;
            const uint8_t *tv = m.tlvs + tp + 3u;
            if (tag != 0x02u) {
                uint32_t b0 = (tlen >= 1u) ? tv[0] : 0u;
                uint32_t b1 = (tlen >= 2u) ? tv[1] : 0u;
                uint32_t b2 = (tlen >= 3u) ? tv[2] : 0u;
                uint32_t b3 = (tlen >= 4u) ? tv[3] : 0u;
                logf("[mpss] DMS OP_MODE tlv=0x%02x len=%u bytes=%02x %02x %02x %02x\n",
                     tag, tlen, b0, b1, b2, b3);
            }
            tp += 3u + tlen;
        }
    } else if (m.message == kDmsGetDevCap && res == 0) {
        uint32_t maxLen457=0;
        const uint8_t *max457=qcom_qmi_tlv(&m,0x18u,&maxLen457);
        s->scan457.capKnown=(max457 && maxLen457==1u) ? 1u : 0u;
        s->scan457.maxData=s->scan457.capKnown ? max457[0] : 255u;
        uint32_t sz = 0;
        const uint8_t *v = qcom_qmi_tlv(&m, 0x01u, &sz);
        if (v && sz >= 11u) {
            uint32_t maxTx = rd32le(v + 0);
            uint32_t maxRx = rd32le(v + 4);
            uint8_t dataCap = v[8];
            uint8_t simCap = v[9];
            uint8_t nRad = v[10];
            s->dmsRadios = nRad;
            logf("[mpss] DMS dev_cap: tx=%u rx=%u data=%u sim=%u radios=%u\n",
                 maxTx, maxRx, dataCap, simCap, nRad);
        }
    } else if (m.message == kDmsSetOpMode) {
        logf("[mpss] DMS SET_OP_MODE resp res=%u err=%u\n", res, err);
        s->dmsVerifyNs = nowNs() + 2500000000ull;
        if (res == 0) {
            s->nasRepollLeft = 12u;
            s->nextNasPollNs = nowNs() + 2500000000ull;
        }
    } else if (m.message == kDmsEventReportInd && m.type == 0x04u) {
        uint32_t sz = 0u;
        const uint8_t *v = qcom_qmi_tlv(&m, 0x14u, &sz);
        if (v && sz >= 1u) {
            int32_t prev = s->dmsOpMode;
            s->dmsOpMode = (int32_t)v[0];
            s->dmsIndCnt471++;
            logf("[mpss] F471 DMS IND op_mode=%d (prev=%d, 0=ONLINE,1=LPM)\n", s->dmsOpMode, prev);
            if (s->dmsOpMode == 0) {
                s->autoOnlineSent = true;
                if (s->dmsLpmSeen471) {
                    s->dmsLpmSeen471 = false;
                    s->uimVerifyNs = nowNs() + 500000000ull;
                    if (s->nasFound) {
                        s->nasRepollLeft = 8u;
                        s->nextNasPollNs = nowNs() + 1500000000ull;
                    }
                    if (!s->wdsConnected) {
                        s->wdsNextAttemptNs = nowNs() + 1500000000ull;
                    }
                }
            } else if (s->dmsOpMode == 1 || s->dmsOpMode == 5 || s->dmsOpMode == 6 || s->dmsOpMode == 7) {
                s->dmsLpmSeen471 = true;
                s->autoOnlineSent = true;
            }
        }
    } else {
        logf("[mpss] DMS msg=0x%04x type=%u res=%u err=%u tlvLen=%u\n", m.message, m.type, res, err, m.length);
    }
}

static void requestUimIccid(MpssState *s, uint8_t slotIdx) {
    if (!s->uimFound || slotIdx >= 2u || s->iccidQueried[slotIdx]) return;
    s->iccidQueried[slotIdx] = true;
    uint8_t tlvs[64];
    uint32_t off = 0;
    uint8_t sess[2] = { (uint8_t)(6u + slotIdx), 0u };
    off = qmiAddTlv(tlvs, off, sizeof(tlvs), 0x01u, sess, 2u);
    uint8_t fid[5] = { 0xE2u, 0x2Fu, 0x02u, 0x00u, 0x3Fu };
    off = qmiAddTlv(tlvs, off, sizeof(tlvs), 0x02u, fid, 5u);
    uint8_t rd[4] = { 0x00u, 0x00u, 0x0Au, 0x00u };
    off = qmiAddTlv(tlvs, off, sizeof(tlvs), 0x03u, rd, 4u);
    sendQmiReq(s, kPortUim, s->uimNode, s->uimPort, kUimReadTransparent, tlvs, (uint16_t)off);
}

static void activateUsimSession(MpssState *s, uint8_t slotIdx, uint8_t sessType) {
    if (!s->uimFound || slotIdx >= 2u) return;
    const SimSlotInfo &sl = s->slots[slotIdx];
    if (sl.usimAidLen == 0 || sl.usimAidLen > sizeof(sl.usimAid)) return;
    uint8_t tlvs[64];
    uint32_t off = 0;
    // TLV 0x01: Session Change { session_type(u8), activate(u8=1) }
    uint8_t sc[2] = { sessType, 1u };
    off = qmiAddTlv(tlvs, off, sizeof(tlvs), 0x01u, sc, 2u);
    // TLV 0x10: Application Info { slot(u8 1-based), aid_len(u8), aid[...] }
    uint8_t appInfo[36];
    appInfo[0] = (uint8_t)(slotIdx + 1u);
    appInfo[1] = sl.usimAidLen;
    memcpy(appInfo + 2u, sl.usimAid, sl.usimAidLen);
    off = qmiAddTlv(tlvs, off, sizeof(tlvs), 0x10u, appInfo, (uint16_t)(2u + sl.usimAidLen));
    logf("[mpss] UIM ACTIVATE USIM: slot=%u sessType=%u(0=GW_PRI,2=GW_SEC) aidLen=%u aid=%02x%02x%02x%02x%02x%02x%02x...\n",
         slotIdx + 1u, sessType, sl.usimAidLen,
         sl.usimAid[0], sl.usimAid[1], sl.usimAid[2], sl.usimAid[3],
         sl.usimAid[4], sl.usimAid[5], sl.usimAid[6]);
    sendQmiReq(s, kPortUim, s->uimNode, s->uimPort, kUimChangeProvSess, tlvs, (uint16_t)off);
}

static void onUimRx(void *ctx, QcomQrtr *, uint32_t, uint32_t, uint32_t, const uint8_t *data, uint32_t len) {
    MpssState *s = reinterpret_cast<MpssState *>(ctx);
    QcomQmiMessage m = {};
    if (qcom_qmi_parse(data, len, &m) != 0) return;
    uint16_t res = 0, err = 0;
    parseQmiResult(m, res, err);

    if ((m.message == kUimGetCardStatus && res == 0) ||
        (m.message == kUimStatusChangeInd && m.type == 0x04u)) {
        const bool isInd = (m.message == kUimStatusChangeInd);
        if (isInd) s->uimIndCnt471++;
        uint32_t sz = 0u;
        bool isExt = false;
        const uint8_t *v = qcom_qmi_tlv(&m, 0x10u, &sz);
        if (!v || sz < 9u) {
            uint8_t extTag = isInd ? 0x12u : 0x13u;
            v = qcom_qmi_tlv(&m, extTag, &sz);
            isExt = true;
        }
        UimCardParsed471 parsed{};
        if (v && parseUimCardStatus471(v, sz, isExt, parsed)) {
            s->uimGw1Idx = parsed.gw1Raw;
            s->uimGw2Idx = parsed.gw2Raw;
            logf("[mpss] UIM prov(%s): gw1=0x%04x 1x1=0x%04x gw2=0x%04x 1x2=0x%04x cards=%u\n",
                 isInd ? "ind" : "rsp", parsed.gw1Raw, parsed.x1Raw, parsed.gw2Raw, parsed.x2Raw, parsed.numCards);
            s->numSlots = (parsed.numCards > 2u) ? 2u : parsed.numCards;
            bool anyPresent = false;
            uint8_t cardPresent[2] = { 0u, 0u };
            uint8_t hasAid[2] = { 0u, 0u };
            for (uint8_t i = 0u; i < 2u; ++i) {
                const UimSlotParsed471 &ps = parsed.slots[i];
                if (i < parsed.numCards) {
                    logf("[mpss] UIM slot%u: state=%u(1=PRESENT) err=%u upin=%u apps=%u appType=%u appSt=%u aidLen=%u\n",
                         i + 1u, ps.cardState, ps.errCode, ps.upinState, ps.numApps,
                         ps.bestAppType, ps.bestAppState, ps.usimAidLen);
                }
                if (ps.cardState != 1u) {
                    if (s->prevCardState471[i] == 1u) {
                        logf("[mpss] F471 UIM slot%u REMOVED (st=%u)\n", i + 1u, ps.cardState);
                    }
                    s->iccidQueried[i] = false;
                    s->slots[i].iccid[0] = '\0';
                    s->slots[i].usimAidLen = 0u;
                    s->usimActSentSlot[i] = false;
                    s->usimActRetriesSlot[i] = 0u;
                    s->slots[i].cardState = ps.cardState;
                    s->slots[i].upinState = ps.upinState;
                    s->slots[i].numApps   = ps.numApps;
                    s->slots[i].appType   = 0u;
                    s->slots[i].appState  = 0u;
                } else {
                    anyPresent = true;
                    cardPresent[i] = 1u;
                    if (s->prevCardState471[i] != 1u) {
                        if (s->bbPciPublished) {
                            s->hotswapCnt471++;
                            logf("[mpss] F471 UIM slot%u INSERTED (hotswap#%u)\n", i + 1u, s->hotswapCnt471);
                        }
                        s->iccidQueried[i] = false;
                        s->slots[i].iccid[0] = '\0';
                        s->usimActSentSlot[i] = false;
                        s->usimActRetriesSlot[i] = 0u;
                    }
                    s->slots[i].cardState = ps.cardState;
                    s->slots[i].upinState = ps.upinState;
                    s->slots[i].numApps   = ps.numApps;
                    s->slots[i].appType   = ps.bestAppType;
                    s->slots[i].appState  = ps.bestAppState;
                    if (ps.usimAidLen > 0u) {
                        s->slots[i].usimAidLen = ps.usimAidLen;
                        memcpy(s->slots[i].usimAid, ps.usimAid, ps.usimAidLen);
                        hasAid[i] = 1u;
                    } else if (s->slots[i].usimAidLen > 0u) {
                        hasAid[i] = 1u;
                    }
                    requestUimIccid(s, i);
                }
                if (parsed.gw1Slot == i || parsed.gw2Slot == i) {
                    s->usimActRetriesSlot[i] = 0u;
                }
                s->prevCardState471[i] = ps.cardState;
            }
            UimPlan471 plan = planUimActivation471(cardPresent, hasAid, s->usimActSentSlot, parsed.gw1Slot, parsed.gw2Slot);
            for (uint8_t i = 0u; i < 2u; ++i) {
                if (plan.send[i]) {
                    s->usimActSent = true;
                    s->usimActSentSlot[i] = true;
                    s->gwActCnt471[i]++;
                    activateUsimSession(s, i, plan.sessType[i]);
                }
            }
            if (!s->bbPciPublished && anyPresent && !s->autoOnlineSent && s->dmsFound &&
                (s->dmsOpMode == 1 || s->dmsOpMode == 5 || s->dmsOpMode == 6 || s->dmsOpMode == 7)) {
                s->autoOnlineSent = true;
                uint8_t modeTlv[8];
                uint8_t modeVal = 0u;
                uint32_t mlen = qmiAddTlv(modeTlv, 0u, sizeof(modeTlv), 0x01u, &modeVal, 1u);
                logf("[mpss] SIM present in LPM/PLPM(%d) -> auto DMS SET_OPERATING_MODE=ONLINE\n", s->dmsOpMode);
                sendQmiReq(s, kPortDms, s->dmsNode, s->dmsPort, kDmsSetOpMode, modeTlv, (uint16_t)mlen);
            }
        }
    } else if (m.message == kUimReadTransparent && res == 0) {
        uint32_t sz = 0;
        const uint8_t *v = qcom_qmi_tlv(&m, 0x11u, &sz);
        if (v && sz >= 2u) {
            uint16_t rlen = rd16le(v);
            if (2u + rlen <= sz && rlen >= 8u && rlen <= 10u) {
                char hex[24];
                uint32_t pos = 0;
                for (uint16_t i = 0; i < rlen && pos + 2u < sizeof(hex); ++i) {
                    uint8_t b = v[2u + i];
                    uint8_t lo = b & 0x0fu, hi = (b >> 4) & 0x0fu;
                    hex[pos++] = (lo < 10u) ? (char)('0' + lo) : (char)('A' + lo - 10u);
                    if (hi != 0x0fu) hex[pos++] = (hi < 10u) ? (char)('0' + hi) : (char)('A' + hi - 10u);
                }
                hex[pos] = '\0';
                for (uint8_t i = 0; i < 2u; ++i) {
                    if (s->slots[i].cardState == 1u && s->slots[i].iccid[0] == '\0') {
                        memcpy(s->slots[i].iccid, hex, pos + 1u);
                        break;
                    }
                }
                logf("[mpss] UIM ICCID prefix=%.6s len=%u (898601=CU,898603/11=CT)\n", hex, pos);
            }
        }
    } else if (m.message == kUimChangeProvSess) {
        logf("[mpss] UIM CHANGE_PROV_SESSION resp res=%u err=%u\n", res, err);
        if (res != 0) {
            bool anyRetry = false;
            for (uint8_t i = 0u; i < 2u; ++i) {
                bool bound = (uimProvSlot471(s->uimGw1Idx) == i || uimProvSlot471(s->uimGw2Idx) == i);
                if (s->slots[i].cardState == 1u && !bound && s->usimActRetriesSlot[i] < 5u) {
                    s->usimActRetriesSlot[i]++;
                    s->usimActSentSlot[i] = false;
                    s->usimActSent = false;
                    anyRetry = true;
                }
            }
            if (anyRetry) {
                s->usimActRetries++;
                s->uimVerifyNs = nowNs() + 1500000000ull;
                logf("[mpss] UIM CHANGE_PROV_SESSION retry#%u scheduled in 1.5s\n", s->usimActRetries);
            }
        } else {
            s->uimVerifyNs = nowNs() + 1500000000ull;
            if (s->nasFound && s->dmsOpMode == 0) {
                s->nasRepollLeft = 12u;
                s->nextNasPollNs = nowNs() + 2500000000ull;
            }
        }
    } else {
        logf("[mpss] UIM msg=0x%04x res=%u err=%u\n", m.message, res, err);
    }
}

static void onNasRx(void *ctx, QcomQrtr *, uint32_t, uint32_t, uint32_t, const uint8_t *data, uint32_t len) {
    MpssState *s = reinterpret_cast<MpssState *>(ctx);
    QcomQmiMessage m = {};
    if (qcom_qmi_parse(data, len, &m) != 0) return;
    uint16_t res = 0, err = 0;
    parseQmiResult(m, res, err);

    if (m.message == kNasGetServingSys && (m.type == QCOM_QMI_INDICATION || res == 0)) {
        uint32_t sz = 0;
        const uint8_t *v = qcom_qmi_tlv(&m, 0x01u, &sz);
        if (v && sz >= 6u) {
            s->nasRegState = (int32_t)v[0];
            s->nasCsAttach = v[1];
            s->nasPsAttach = v[2];
            uint8_t numIf  = v[4];
            s->nasRadioIf  = (numIf > 0 && sz >= 6u) ? v[5] : 0u;
        }
        uint32_t psz = 0;
        const uint8_t *p = qcom_qmi_tlv(&m, 0x12u, &psz);
        if (p && psz >= 5u) {
            s->nasMcc = rd16le(p + 0);
            s->nasMnc = rd16le(p + 2);
            uint8_t dlen = p[4];
            if (5u + dlen <= psz) {
                bool asciiOk = (dlen > 0);
                for (uint8_t k = 0; k < dlen; ++k) {
                    if (p[5u + k] < 0x20u || p[5u + k] > 0x7eu) { asciiOk = false; break; }
                }
                if (asciiOk) {
                    uint32_t cp = (dlen < sizeof(s->nasPlmn) - 1u) ? dlen : (sizeof(s->nasPlmn) - 1u);
                    memcpy(s->nasPlmn, p + 5u, cp);
                    s->nasPlmn[cp] = '\0';
                } else if (s->nasMcc == 460u && (s->nasMnc == 3u || s->nasMnc == 5u || s->nasMnc == 11u)) {
                    strncpy(s->nasPlmn, "ChinaTelecom", sizeof(s->nasPlmn) - 1u);
                } else if (s->nasMcc == 460u && (s->nasMnc == 1u || s->nasMnc == 6u || s->nasMnc == 9u)) {
                    strncpy(s->nasPlmn, "ChinaUnicom", sizeof(s->nasPlmn) - 1u);
                } else if (s->nasMcc == 460u && (s->nasMnc == 0u || s->nasMnc == 2u || s->nasMnc == 4u || s->nasMnc == 7u || s->nasMnc == 8u)) {
                    strncpy(s->nasPlmn, "ChinaMobile", sizeof(s->nasPlmn) - 1u);
                } else if (s->nasMcc == 460u && s->nasMnc == 15u) {
                    strncpy(s->nasPlmn, "ChinaBroadnet", sizeof(s->nasPlmn) - 1u);
                } else {
                    mpss_snprintf(s->nasPlmn, sizeof(s->nasPlmn), "UCS2(%uB)", dlen);
                }
            }
        }
        if (!s->nasLoggedOnce ||
            s->nasRegState != s->lastLoggedNasReg ||
            s->nasCsAttach != s->lastLoggedNasCs ||
            s->nasPsAttach != s->lastLoggedNasPs ||
            s->nasRadioIf  != s->lastLoggedNasRat ||
            s->nasMcc      != s->lastLoggedNasMcc ||
            s->nasMnc      != s->lastLoggedNasMnc) {
            s->nasLoggedOnce    = true;
            s->lastLoggedNasReg = s->nasRegState;
            s->lastLoggedNasCs  = s->nasCsAttach;
            s->lastLoggedNasPs  = s->nasPsAttach;
            s->lastLoggedNasRat = s->nasRadioIf;
            s->lastLoggedNasMcc = s->nasMcc;
            s->lastLoggedNasMnc = s->nasMnc;
            logf("[mpss] NAS serving: reg=%d(1=REG) cs=%u ps=%u rat=%u(8=LTE,12=NR) plmn=%u-%02u '%s'\n",
                 s->nasRegState, s->nasCsAttach, s->nasPsAttach, s->nasRadioIf,
                 s->nasMcc, s->nasMnc, s->nasPlmn);
        }
    } else if (m.message == kNasGetSignalInfo && res == 0) {
        uint32_t sz = 0;
        const uint8_t *lte = qcom_qmi_tlv(&m, 0x14u, &sz);
        if (lte && sz >= 6u) {
            int16_t r = (int16_t)rd16le(lte + 2);
            if (r > -200 && r < 0) {
                s->lteRsrq = (int8_t)lte[1];
                s->lteRsrp = r;
                s->hasLteSig = true;
                logf("[mpss] NAS LTE sig: rsrp=%d dBm rsrq=%d dB\n", s->lteRsrp, s->lteRsrq);
            } else {
                s->hasLteSig = false;
            }
        }
        const uint8_t *nr = qcom_qmi_tlv(&m, 0x17u, &sz);
        if (nr && sz >= 4u) {
            int16_t r = (int16_t)rd16le(nr + 0);
            if (r > -200 && r < 0) {
                s->nrRsrp = r;
                s->hasNrSig = true;
                logf("[mpss] NAS NR5G sig: rsrp=%d dBm\n", s->nrRsrp);
            } else {
                s->hasNrSig = false;
            }
        }
    } else if (m.message == kNasGetHomeNet && res == 0) {
        uint32_t sz = 0;
        const uint8_t *v = qcom_qmi_tlv(&m, 0x01u, &sz);
        if (v && sz >= 5u) {
            uint16_t hmcc = rd16le(v + 0), hmnc = rd16le(v + 2);
            uint8_t dlen = v[4];
            char hname[32];
            bzero(hname, sizeof(hname));
            if (5u + dlen <= sz) {
                uint32_t cp = (dlen < sizeof(hname) - 1u) ? dlen : (sizeof(hname) - 1u);
                memcpy(hname, v + 5u, cp);
            }
            logf("[mpss] NAS home_net: %u-%02u '%s'\n", hmcc, hmnc, hname);
        }
    } else if (m.message == kNasGetSysSelPref && res == 0) {
        uint32_t sz = 0;
        const uint8_t *mp = qcom_qmi_tlv(&m, 0x11u, &sz);
        uint16_t modePref = (mp && sz >= 2u) ? rd16le(mp) : 0u;
        const uint8_t *ep = qcom_qmi_tlv(&m, 0x10u, &sz);
        uint8_t emg = (ep && sz >= 1u) ? ep[0] : 0xffu;
        logf("[mpss] NAS sys_sel_pref: mode_pref=0x%04x emergency=%u\n", modePref, emg);
    } else if (m.message == kNasGetRfBandInfo && res == 0) {
        uint32_t sz = 0;
        const uint8_t *v = qcom_qmi_tlv(&m, 0x01u, &sz);
        if (v && sz >= 5u) {
            logf("[mpss] NAS rf_band: cnt=%u radio=%u band=%u ch=%u\n",
                 v[0], (sz >= 6u) ? v[1] : 0u, (sz >= 6u) ? rd16le(v + 2) : 0u, (sz >= 6u) ? rd16le(v + 4) : 0u);
        } else {
            logf("[mpss] NAS rf_band: tlv01 len=%u\n", sz);
        }
    } else {
        logf("[mpss] NAS msg=0x%04x res=%u err=%u\n", m.message, res, err);
    }
}

static void fmtIpv4(uint32_t v, char *out, size_t cap) {
    mpss_snprintf(out, cap, "%u.%u.%u.%u",
                  (unsigned)((v >> 24) & 0xffu), (unsigned)((v >> 16) & 0xffu),
                  (unsigned)((v >> 8) & 0xffu), (unsigned)(v & 0xffu));
}

static uint16_t inetChecksum(const uint8_t *buf, uint32_t len) {
    uint32_t sum = 0;
    for (uint32_t i = 0; i + 1u < len; i += 2u) {
        sum += ((uint32_t)buf[i] << 8) | buf[i + 1u];
    }
    if (len & 1u) sum += ((uint32_t)buf[len - 1u] << 8);
    while (sum >> 16) sum = (sum & 0xffffu) + (sum >> 16);
    return (uint16_t)(~sum & 0xffffu);
}

static void send5gIcmpPing(MpssState *s, uint32_t dstIpv4, uint16_t seq) {
    if (!s->wdsConnected || s->wdsIpv4 == 0u) return;
    uint8_t pkt[60];
    bzero(pkt, sizeof(pkt));
    // IPv4 header (20 bytes)
    pkt[0] = 0x45u; // v4, IHL=5
    pkt[1] = 0x00u;
    pkt[2] = 0x00u; pkt[3] = 60u;
    pkt[4] = (uint8_t)((seq >> 8) & 0xffu); pkt[5] = (uint8_t)(seq & 0xffu);
    pkt[6] = 0x40u; pkt[7] = 0x00u; // DF
    pkt[8] = 64u;   // TTL
    pkt[9] = 1u;    // ICMP
    pkt[12] = (uint8_t)((s->wdsIpv4 >> 24) & 0xffu);
    pkt[13] = (uint8_t)((s->wdsIpv4 >> 16) & 0xffu);
    pkt[14] = (uint8_t)((s->wdsIpv4 >> 8) & 0xffu);
    pkt[15] = (uint8_t)(s->wdsIpv4 & 0xffu);
    pkt[16] = (uint8_t)((dstIpv4 >> 24) & 0xffu);
    pkt[17] = (uint8_t)((dstIpv4 >> 16) & 0xffu);
    pkt[18] = (uint8_t)((dstIpv4 >> 8) & 0xffu);
    pkt[19] = (uint8_t)(dstIpv4 & 0xffu);
    uint16_t ipCsum = inetChecksum(pkt, 20u);
    pkt[10] = (uint8_t)(ipCsum >> 8);
    pkt[11] = (uint8_t)(ipCsum & 0xffu);
    // ICMP Echo Request (40 bytes: 8B hdr + 32B payload)
    pkt[20] = 8u;   // Echo Request
    pkt[21] = 0u;
    pkt[24] = 0x04u; pkt[25] = 0x08u; // ID=0x0408
    pkt[26] = (uint8_t)(seq >> 8); pkt[27] = (uint8_t)(seq & 0xffu);
    for (uint32_t i = 0; i < 32u; ++i) pkt[28u + i] = (uint8_t)('A' + (i % 26u));
    uint16_t icCsum = inetChecksum(pkt + 20u, 40u);
    pkt[22] = (uint8_t)(icCsum >> 8);
    pkt[23] = (uint8_t)(icCsum & 0xffu);

    char srcS[20], dstS[20];
    fmtIpv4(s->wdsIpv4, srcS, sizeof(srcS));
    fmtIpv4(dstIpv4, dstS, sizeof(dstS));
    int rc = peridot_ipa_tx_ipv4(1u /*mux_id=1*/, pkt, sizeof(pkt));
    if (rc == 0) s->pingSent++;
    logf("[mpss] 5G PING TX #%u: %s -> %s (60B, mux=1) rc=%d\n", seq, srcS, dstS, rc);
}

static uint16_t inetL4Checksum(uint32_t srcIp, uint32_t dstIp, uint8_t proto, const uint8_t *l4, uint32_t l4Len) {
    uint32_t sum = ((srcIp >> 16) & 0xffffu) + (srcIp & 0xffffu) +
                   ((dstIp >> 16) & 0xffffu) + (dstIp & 0xffffu) +
                   (uint32_t)proto + l4Len;
    for (uint32_t i = 0; i + 1u < l4Len; i += 2u) {
        sum += ((uint32_t)l4[i] << 8) | l4[i + 1u];
    }
    if (l4Len & 1u) sum += ((uint32_t)l4[l4Len - 1u] << 8);
    while (sum >> 16) sum = (sum & 0xffffu) + (sum >> 16);
    uint16_t res = (uint16_t)(~sum & 0xffffu);
    return (proto == 17u && res == 0u) ? 0xffffu : res;
}

static void send5gUdpDns(MpssState *s, uint32_t dstIpv4, uint16_t srcPort, uint16_t txId) {
    if (!s->wdsConnected || s->wdsIpv4 == 0u) return;
    // DNS query for www.baidu.com (type A, class IN): 31 bytes
    static const uint8_t kDnsBody[31] = {
        0x00, 0x00, 0x01, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        3, 'w', 'w', 'w', 5, 'b', 'a', 'i', 'd', 'u', 3, 'c', 'o', 'm', 0,
        0x00, 0x01, 0x00, 0x01
    };
    constexpr uint32_t kUdpLen = 8u + sizeof(kDnsBody);
    constexpr uint32_t kTotLen = 20u + kUdpLen;
    uint8_t pkt[kTotLen];
    bzero(pkt, sizeof(pkt));
    pkt[0] = 0x45u;
    pkt[2] = (uint8_t)(kTotLen >> 8); pkt[3] = (uint8_t)(kTotLen & 0xffu);
    pkt[4] = (uint8_t)(txId >> 8);    pkt[5] = (uint8_t)(txId & 0xffu);
    pkt[6] = 0x40u; pkt[8] = 64u; pkt[9] = 17u; // UDP
    pkt[12] = (uint8_t)(s->wdsIpv4 >> 24); pkt[13] = (uint8_t)(s->wdsIpv4 >> 16);
    pkt[14] = (uint8_t)(s->wdsIpv4 >> 8);  pkt[15] = (uint8_t)(s->wdsIpv4);
    pkt[16] = (uint8_t)(dstIpv4 >> 24);    pkt[17] = (uint8_t)(dstIpv4 >> 16);
    pkt[18] = (uint8_t)(dstIpv4 >> 8);     pkt[19] = (uint8_t)(dstIpv4);
    uint16_t ipCs = inetChecksum(pkt, 20u);
    pkt[10] = (uint8_t)(ipCs >> 8); pkt[11] = (uint8_t)(ipCs & 0xffu);
    uint8_t *u = pkt + 20u;
    u[0] = (uint8_t)(srcPort >> 8); u[1] = (uint8_t)(srcPort & 0xffu);
    u[2] = 0u; u[3] = 53u;
    u[4] = (uint8_t)(kUdpLen >> 8); u[5] = (uint8_t)(kUdpLen & 0xffu);
    memcpy(u + 8u, kDnsBody, sizeof(kDnsBody));
    u[8] = (uint8_t)(txId >> 8); u[9] = (uint8_t)(txId & 0xffu);
    uint16_t uCs = inetL4Checksum(s->wdsIpv4, dstIpv4, 17u, u, kUdpLen);
    u[6] = (uint8_t)(uCs >> 8); u[7] = (uint8_t)(uCs & 0xffu);
    char srcS[20], dstS[20];
    fmtIpv4(s->wdsIpv4, srcS, sizeof(srcS));
    fmtIpv4(dstIpv4, dstS, sizeof(dstS));
    int rc = peridot_ipa_tx_ipv4(1u, pkt, sizeof(pkt));
    if (rc == 0) s->pingSent++;
    logf("[mpss] 5G DNS TX #%u: %s:%u -> %s:53 (%uB, mux=1) rc=%d\n",
         txId, srcS, srcPort, dstS, (unsigned)sizeof(pkt), rc);
}

static void send5gTcpSyn(MpssState *s, uint32_t dstIpv4, uint16_t srcPort, uint16_t dstPort, uint16_t seqId) {
    if (!s->wdsConnected || s->wdsIpv4 == 0u) return;
    uint8_t pkt[40];
    bzero(pkt, sizeof(pkt));
    pkt[0] = 0x45u; pkt[2] = 0u; pkt[3] = 40u;
    pkt[4] = (uint8_t)(seqId >> 8); pkt[5] = (uint8_t)(seqId & 0xffu);
    pkt[6] = 0x40u; pkt[8] = 64u; pkt[9] = 6u; // TCP
    pkt[12] = (uint8_t)(s->wdsIpv4 >> 24); pkt[13] = (uint8_t)(s->wdsIpv4 >> 16);
    pkt[14] = (uint8_t)(s->wdsIpv4 >> 8);  pkt[15] = (uint8_t)(s->wdsIpv4);
    pkt[16] = (uint8_t)(dstIpv4 >> 24);    pkt[17] = (uint8_t)(dstIpv4 >> 16);
    pkt[18] = (uint8_t)(dstIpv4 >> 8);     pkt[19] = (uint8_t)(dstIpv4);
    uint16_t ipCs = inetChecksum(pkt, 20u);
    pkt[10] = (uint8_t)(ipCs >> 8); pkt[11] = (uint8_t)(ipCs & 0xffu);
    uint8_t *t = pkt + 20u;
    t[0] = (uint8_t)(srcPort >> 8); t[1] = (uint8_t)(srcPort & 0xffu);
    t[2] = (uint8_t)(dstPort >> 8); t[3] = (uint8_t)(dstPort & 0xffu);
    t[4] = 0x12u; t[5] = 0x34u; t[6] = (uint8_t)(seqId >> 8); t[7] = (uint8_t)(seqId & 0xffu);
    t[12] = 0x50u; // data offset = 5 (20B)
    t[13] = 0x02u; // SYN
    t[14] = 0xffu; t[15] = 0xffu; // window
    uint16_t tCs = inetL4Checksum(s->wdsIpv4, dstIpv4, 6u, t, 20u);
    t[16] = (uint8_t)(tCs >> 8); t[17] = (uint8_t)(tCs & 0xffu);
    char srcS[20], dstS[20];
    fmtIpv4(s->wdsIpv4, srcS, sizeof(srcS));
    fmtIpv4(dstIpv4, dstS, sizeof(dstS));
    int rc = peridot_ipa_tx_ipv4(1u, pkt, sizeof(pkt));
    if (rc == 0) s->pingSent++;
    logf("[mpss] 5G TCP SYN #%u: %s:%u -> %s:%u (40B, mux=1) rc=%d\n",
         seqId, srcS, srcPort, dstS, dstPort, rc);
}

static void onIpaRxIpv4(void *ctx, uint8_t muxId, const uint8_t *ip, uint32_t len) {
    MpssState *s = reinterpret_cast<MpssState *>(ctx);
    s->rxIpCnt++;
    peridot_cellnet_rx_ipv4(muxId, ip, len);
    if (s->rxIpCnt > 16u) return;
    if (len < 20u) {
        logf("[mpss] 5G RX mux=%u short len=%u\n", muxId, len);
        return;
    }
    uint8_t ver = ip[0] >> 4;
    if (ver != 4u) {
        logf("[mpss] 5G RX mux=%u ver=%u len=%u\n", muxId, ver, len);
        return;
    }
    uint32_t ihl = (uint32_t)(ip[0] & 0x0fu) * 4u;
    uint8_t proto = ip[9];
    uint32_t srcIp = ((uint32_t)ip[12] << 24) | ((uint32_t)ip[13] << 16) | ((uint32_t)ip[14] << 8) | ip[15];
    uint32_t dstIp = ((uint32_t)ip[16] << 24) | ((uint32_t)ip[17] << 16) | ((uint32_t)ip[18] << 8) | ip[19];
    char srcS[20], dstS[20];
    fmtIpv4(srcIp, srcS, sizeof(srcS));
    fmtIpv4(dstIp, dstS, sizeof(dstS));
    if (proto == 1u && ihl + 8u <= len) {
        uint8_t icType = ip[ihl];
        uint8_t icCode = ip[ihl + 1u];
        uint16_t icId  = ((uint16_t)ip[ihl + 4u] << 8) | ip[ihl + 5u];
        uint16_t icSeq = ((uint16_t)ip[ihl + 6u] << 8) | ip[ihl + 7u];
        if (icType == 0u) {
            s->pingPong++;
            logf("[mpss] *** 5G ICMP PONG!! mux=%u %s -> %s id=0x%04x seq=%u len=%u (pongs=%u) ***\n",
                 muxId, srcS, dstS, icId, icSeq, len, s->pingPong);
            return;
        }
        logf("[mpss] 5G RX ICMP mux=%u %s -> %s type=%u code=%u seq=%u len=%u\n",
             muxId, srcS, dstS, icType, icCode, icSeq, len);
    } else if (proto == 17u && ihl + 8u <= len) {
        uint16_t sp = ((uint16_t)ip[ihl] << 8) | ip[ihl + 1u];
        uint16_t dp = ((uint16_t)ip[ihl + 2u] << 8) | ip[ihl + 3u];
        s->pingPong++;
        logf("[mpss] *** 5G UDP RX!! mux=%u %s:%u -> %s:%u len=%u (pongs=%u) ***\n",
             muxId, srcS, sp, dstS, dp, len, s->pingPong);
    } else if (proto == 6u && ihl + 20u <= len) {
        uint16_t sp = ((uint16_t)ip[ihl] << 8) | ip[ihl + 1u];
        uint16_t dp = ((uint16_t)ip[ihl + 2u] << 8) | ip[ihl + 3u];
        uint8_t fl = ip[ihl + 13u];
        s->pingPong++;
        logf("[mpss] *** 5G TCP RX!! mux=%u %s:%u -> %s:%u flags=0x%02x len=%u (pongs=%u) ***\n",
             muxId, srcS, sp, dstS, dp, fl, len, s->pingPong);
    } else if (s->rxIpCnt <= 2u) {
        logf("[mpss] 5G RX IPv4 mux=%u %s -> %s proto=%u len=%u\n", muxId, srcS, dstS, proto, len);
    }
}

// DSD and NAS use distinct remote endpoints on the existing port 13.
// Never send SWITCH_DDS here: only CommCenter chooses a subscription.
// MPSS worker owns scan457; trace readers only see the locked published copy.
static void publish457(MpssState *s) {
    IOLockLock(gMpssLock);
    s->published457=s->scan457;
    IOLockUnlock(gMpssLock);
}
static unsigned field457(const QcomQmiMessage &m,uint8_t tag,bool aggregate=false) {
    uint32_t n=0; const uint8_t *v=qcom_qmi_tlv(&m,tag,&n);
    return v && (aggregate ? n>=1 : n==1) ? v[0] : 255u;
}
static bool parsePlmnAscii467(const uint8_t *p,uint32_t sz,uint16_t &mccOut,uint16_t &mncOut) {
    if (!p || sz<26u || p[19]!=1u) return false;
    for (unsigned i=20;i<25;++i) if (p[i]<'0' || p[i]>'9') return false;
    unsigned mnc=(unsigned)(p[23]-'0')*10u+(unsigned)(p[24]-'0');
    if (p[25]>='0' && p[25]<='9') mnc=mnc*10u+(unsigned)(p[25]-'0');
    else if (p[25]!=0xffu && p[25]!=0u && p[25]!=' ') return false;
    mccOut=(uint16_t)((unsigned)(p[20]-'0')*100u+(unsigned)(p[21]-'0')*10u+(unsigned)(p[22]-'0'));
    mncOut=(uint16_t)mnc;
    return true;
}
static bool parseSysInfo467(const QcomQmiMessage &m,SysInfo467 &out) {
    out=SysInfo467{};
    out.lteSrv=out.lteTrueSrv=out.lteDom=255u;
    out.nrSrv=out.nrTrueSrv=out.nrDom=255u;
    out.cdmaSrv=out.hdrSrv=out.gsmSrv=out.wcdmaSrv=255u;
    bool any=false;
    uint32_t n=0;
    const uint8_t *v=qcom_qmi_tlv(&m,0x14,&n);
    if (v && n>=1u) { out.lteSrv=v[0]; out.lteTrueSrv=n>=2u ? v[1] : v[0]; any=true; }
    n=0; const uint8_t *lteP=qcom_qmi_tlv(&m,0x19,&n); uint32_t lteN=lteP ? n : 0u;
    if (lteP && lteN>=2u) { out.lteLen=(uint8_t)(lteN>255u ? 255u : lteN); out.lteDomValid=lteP[0]; out.lteDom=lteP[1]; }
    n=0; v=qcom_qmi_tlv(&m,0x4a,&n);
    if (v && n>=1u) { out.nrSrv=v[0]; out.nrTrueSrv=n>=2u ? v[1] : v[0]; any=true; }
    n=0; const uint8_t *nrP=qcom_qmi_tlv(&m,0x4b,&n); uint32_t nrN=nrP ? n : 0u;
    if (nrP && nrN>=2u) { out.nrLen=(uint8_t)(nrN>255u ? 255u : nrN); out.nrDomValid=nrP[0]; out.nrDom=nrP[1]; }
    n=0; v=qcom_qmi_tlv(&m,0x10,&n); if (v && n>=1u) out.cdmaSrv=v[0];
    n=0; v=qcom_qmi_tlv(&m,0x11,&n); if (v && n>=1u) out.hdrSrv=v[0];
    n=0; v=qcom_qmi_tlv(&m,0x12,&n); if (v) { any=true; if (n>=1u) out.gsmSrv=v[0]; }
    n=0; v=qcom_qmi_tlv(&m,0x13,&n); if (v) { any=true; if (n>=1u) out.wcdmaSrv=v[0]; }
    const bool lteOk=(out.lteSrv==2u || out.lteTrueSrv==2u) && out.lteDomValid==1u && (out.lteDom==2u || out.lteDom==3u);
    const bool nrOk=(out.nrSrv==2u || out.nrTrueSrv==2u) && out.nrDomValid==1u && (out.nrDom==2u || out.nrDom==3u);
    out.psReady=nrOk || lteOk;
    out.activeRat=nrOk ? 12u : (lteOk ? 8u : 0u);
    const uint8_t *first=nrOk ? nrP : (lteOk ? lteP : nullptr);
    const uint32_t firstN=nrOk ? nrN : (lteOk ? lteN : 0u);
    if (first && parsePlmnAscii467(first,firstN,out.mcc,out.mnc)) out.hasPlmn=1u;
    else if (lteP && parsePlmnAscii467(lteP,lteN,out.mcc,out.mnc)) out.hasPlmn=1u;
    else if (nrP && parsePlmnAscii467(nrP,nrN,out.mcc,out.mnc)) out.hasPlmn=1u;
    return any;
}
static void parseSelPref469(const QcomQmiMessage &m,SelPref469 &sp) {
    sp.emg=sp.netMode=sp.dom=sp.usage=sp.voiceDom=sp.regRestr=255u;
    sp.hasMode=sp.hasDis=0u; sp.modePref=sp.disModes=0u;
    uint32_t n=0; const uint8_t *t=qcom_qmi_tlv(&m,0x10,&n);
    if (t && n>=1u) sp.emg=t[0];
    n=0; t=qcom_qmi_tlv(&m,0x11,&n); if (t && n>=2u) { sp.modePref=rd16le(t); sp.hasMode=1u; }
    n=0; t=qcom_qmi_tlv(&m,0x16,&n); if (t && n>=1u) sp.netMode=t[0];
    n=0; t=qcom_qmi_tlv(&m,0x18,&n); if (t && n>=4u) sp.dom=t[0];
    n=0; t=qcom_qmi_tlv(&m,0x1d,&n); if (t && n>=4u) sp.regRestr=t[0];
    n=0; t=qcom_qmi_tlv(&m,0x1f,&n); if (t && n>=4u) sp.usage=t[0];
    n=0; t=qcom_qmi_tlv(&m,0x20,&n); if (t && n>=4u) sp.voiceDom=t[0];
    n=0; t=qcom_qmi_tlv(&m,0x22,&n); if (t && n>=2u) { sp.disModes=rd16le(t); sp.hasDis=1u; }
}
static int sysTxt467(char *b,uint32_t c,const SysInfo467 &s) {
    return mpss_snprintf(b,c,"%u(%u/%u/%u:%u/%u,%u/%u/%u:%u/%u,%u-%02u)",
        (unsigned)s.psReady,(unsigned)s.lteSrv,(unsigned)s.lteTrueSrv,(unsigned)s.lteDomValid,(unsigned)s.lteDom,(unsigned)s.lteLen,
        (unsigned)s.nrSrv,(unsigned)s.nrTrueSrv,(unsigned)s.nrDomValid,(unsigned)s.nrDom,(unsigned)s.nrLen,
        s.hasPlmn ? (unsigned)s.mcc : 0u,s.hasPlmn ? (unsigned)s.mnc : 0u);
}
static void finish457(Watch457 &w,unsigned error,uint64_t now) {
    w.pending=0;
    if (w.op==0x45) {
        w.bound=!error; w.bindErr=error; w.next=0x24;
        w.due=now+(error ? 12*kSec457 : 0); return;
    }
    if (w.op==0x34) {
        w.sel469.err=error;
        if (!error) { w.sel469.stamp=now; ++w.sel469.samples; }
        w.sel469.due=now+(error ? 60 : 12)*kSec457;
        w.next=0x24; w.due=now+6*kSec457; return;
    }
    unsigned i=w.op==0x24 ? 0u : (w.op==0x4d ? 1u : 2u);
    w.err[i]=error;
    if (!error) {
        w.stamp[i]=now; ++w.samples[i];
        if (i<2) w.issued458[i]=w.deadline-3*kSec457;
    }
    if (i==2) w.prefDue=now+(error ? 90 : 30)*kSec457;
    w.next=i==0 ? 0x4d : (i==1 ? (now>=w.prefDue ? 0x5c : (now>=w.sel469.due ? 0x34 : 0x24))
                              : (now>=w.sel469.due ? 0x34 : 0x24));
    w.due=now+(w.next==0x24 ? 6*kSec457 : kSec457/5);
    if (w.err[0] && w.err[1] && i==1) { w.bound=false; w.due=now+12*kSec457; }
}
static void poll457(MpssState *s,uint64_t now) {
    if (!s->nasFound) return;
    View457 &v=s->scan457; const unsigned epoch=peridot_dds_seq455();
    if (!s->watchStarted457 || epoch!=v.epoch) {
        s->watchStarted457=true; v.epoch=epoch;
        for (unsigned i=0;i<2;++i) {
            v.sub[i]=Watch457{}; v.sub[i].due=now+(i+1u)*kSec457;
        }
        publish457(s);
    }
    for (unsigned i=0;i<2;++i) {
        Watch457 &w=v.sub[i];
        if (w.pending) {
            if (now<w.deadline) continue;
            ++w.timeout; finish457(w,65534u,now); publish457(s); continue;
        }
        if (now<w.due) continue;
        w.op=w.bound ? w.next : 0x45u;
        uint8_t bind[4]={1,1,0,(uint8_t)i};
        w.deadline=now+3*kSec457;
        int rc=sendQmiReq(s,kWatch457+i,s->nasNode,s->nasPort,w.op,
            w.bound ? nullptr : bind,w.bound ? 0 : 4,&w.pending);
        if (rc) finish457(w,65532u,now);
        publish457(s);
    }
}
static void receive457(MpssState *s,unsigned i,uint32_t node,uint32_t port,const uint8_t *p,uint32_t size) {
    if (i>=2 || !s->nasFound || node!=s->nasNode || port!=s->nasPort ||
        s->scan457.epoch!=peridot_dds_seq455()) return;
    Watch457 &w=s->scan457.sub[i]; QcomQmiMessage m={};
    if (qcom_qmi_parse(p,size,&m) || m.type!=QCOM_QMI_RESPONSE) return;
    uint64_t now=nowNs();
    if (!w.pending || w.pending!=m.transaction || m.message!=w.op || now>=w.deadline) {
        ++w.rejected; publish457(s); return;
    }
    uint16_t res,err; parseQmiResult(m,res,err);
    unsigned status=err ? err : (res ? 65535u : 0u);
    uint32_t n=0;
    if (!status && w.op==0x24) {
        const uint8_t *a=qcom_qmi_tlv(&m,1,&n);
        if (!a || n<5 || n<5u+a[4]) status=65533u;
        else {
            w.reg=a[0]; w.ps=a[2]; w.rat=a[4] ? a[5] : 0;
            const uint8_t *b=qcom_qmi_tlv(&m,0x12,&n);
            bool valid=b && n>=5 && n>=5u+b[4];
            w.mcc=valid ? rd16le(b) : 0; w.mnc=valid ? rd16le(b+2) : 0;
        }
    } else if (!status && w.op==0x4d) {
        unsigned l=field457(m,0x14,true), nr=field457(m,0x4a,true);
        SysInfo467 si{}; const bool okSi=parseSysInfo467(m,si);
        if (l==255 && nr==255) status=65533u;
        else { w.lte=l; w.nr=nr; if (okSi) w.sys467=si; }
    } else if (!status && w.op==0x34) {
        parseSelPref469(m,w.sel469);
    } else if (!status && w.op==0x5c) {
        w.mode=field457(m,0x10); w.priority=field457(m,0x11);
        w.active=field457(m,0x12); w.data=field457(m,0x13);
        const uint8_t *mask=qcom_qmi_tlv(&m,0x15,&n);
        w.mask=mask && n==8 ? (mask[0]&3u) : 255u;
        if (w.mode==255 && w.mask==255 && w.active==255 && w.data==255) status=65533u;
    }
    finish457(w,status,now); publish457(s);
}

static unsigned current455(const MpssState *s, uint64_t now) {
    if (s->seq455!=peridot_dds_seq455() || now>=s->dUntil455) return 0;
    return s->dds455;
}
static bool ready455(const MpssState *s, unsigned sub, uint64_t now) {
    return sub && sub==s->nBound455 && sub==s->nTarget455 && now<s->nUntil455 &&
           s->nReg455==1 && s->nPs455==1;
}
// Gate 1 is the original registered path. Gate 2 is for a dropped session
// only, never STOP or first attach. Both NAS clients must agree on PS attach.
static unsigned gate458(const MpssState *s,unsigned sub,uint64_t now) {
    if (sub<1 || sub>2 || sub!=current455(s,now) || s->nErr455) return 0;
    if (ready455(s,sub,now)) return 1;
    const Recovery458 &r=s->scan457.recovery;
    if (!r.dropped || r.epoch!=s->seq455 || s->scan457.epoch!=s->seq455 ||
        s->wdsConnected || s->nReg455!=2 || s->nPs455!=1 || s->nBound455!=sub ||
        s->nTarget455!=sub || now>=s->nUntil455) return 0;
    const Watch457 &w=s->scan457.sub[sub-1];
    if (!w.bound || w.bindErr || w.err[0] || w.err[1]) return 0;
    if (!w.sys467.psReady && (w.ps!=1 || (w.reg!=1 && w.reg!=2) || (w.lte!=2 && w.nr!=2))) return 0;
    for (unsigned k=0;k<2;++k) {
        if (w.issued458[k]<=r.sampleAfter || w.stamp[k]<w.issued458[k] ||
            now<w.stamp[k] || now-w.stamp[k]>=10*kSec457) return 0;
    }
    if (r.attempts>=2 || now<r.retryAfter) return 0;
    return 2;
}
static void resetNas455(MpssState *s, unsigned sub) {
    s->nTarget455=sub; s->nBound455=0; s->nTxn455=0; s->nNext455=s->nUntil455=0;
    s->nReg455=s->nPs455=s->nMcc455=s->nMnc455=0; s->wasReady454=false;
    s->scan457.probeSys467=SysInfo467{}; s->scan457.probeSub467=0u;
}
static void sample455(MpssState *s,unsigned sub,uint64_t now) {
    if (sub!=1 && sub!=2) sub=0;
    unsigned old=s->dds455;
    s->dds455=(sub && s->candidate455==sub && now<s->dUntil455) ? sub : 0;
    s->candidate455=sub; s->dUntil455=sub ? now+8000000000ull : 0;
    if (s->nTarget455!=s->dds455) resetNas455(s,s->dds455);
    s->dNext455=now+(s->dds455 ? 3000000000ull : (sub ? 600000000ull : 3000000000ull));
    if (old!=s->dds455 || s->dCount455<4) logf("[mpss] F455 DDS sample=%u confirmed=%u err=%u\n",sub,s->dds455,s->dErr455);
}
static void probe455(MpssState *s,uint64_t now) {
    unsigned seq=peridot_dds_seq455();
    if (s->seq455!=seq) {
        s->seq455=seq; s->dTxn455=0; s->candidate455=s->dds455=0;
        s->dNext455=s->dUntil455=0; resetNas455(s,0);
        if (!s->wdsConnected && !s->startTxn454) {
            s->requested454=s->verified454=0; s->bindTxn454=s->readTxn454=0;
        }
    }
    if (!s->dPort455) return;
    if (now>=s->dNext455) {
        if (s->dTxn455) { s->dErr455=65534; sample455(s,0,now); }
        ++s->dCount455; s->dNext455=now+3000000000ull;
        sendQmiReq(s,kPortDataCli,s->dNode455,s->dPort455,0x004fu,nullptr,0,&s->dTxn455);
    }
    unsigned sub=current455(s,now);
    if (!sub || !s->nasFound || now<s->nNext455) return;
    if (s->nTxn455) { s->nErr455=65534; s->nUntil455=0; s->nBound455=0; }
    s->nNext455=now+4000000000ull;
    if (s->nBound455!=sub) {
        uint8_t tlv[4]={1,1,0,(uint8_t)(sub-1)};
        sendQmiReq(s,kPortDataCli,s->nasNode,s->nasPort,0x0045u,tlv,4,&s->nTxn455);
    } else {
        sendQmiReq(s,kPortDataCli,s->nasNode,s->nasPort,kNasGetSysInfo,nullptr,0,&s->nTxn455);
    }
}
static void sampleRx455(MpssState *s,bool dsd,const uint8_t *data,uint32_t len) {
    QcomQmiMessage m={};
    if (qcom_qmi_parse(data,len,&m)!=0 || m.type!=QCOM_QMI_RESPONSE ||
        s->seq455!=peridot_dds_seq455()) return;
    uint16_t res,err; parseQmiResult(m,res,err);
    unsigned status=err ? err : (res ? 65535u : 0u);
    uint64_t now=nowNs(); uint32_t sz=0;
    if (dsd) {
        if (m.message!=0x004fu || !s->dTxn455 || m.transaction!=s->dTxn455) return;
        s->dTxn455=0;
        const uint8_t *v=qcom_qmi_tlv(&m,0x10,&sz);
        unsigned sub=(!status && v && sz==4) ? rd32le(v) : 0;
        s->dErr455=status ? status : ((sub==1 || sub==2) ? 0u : 65533u);
        sample455(s,sub,now); return;
    }
    if (!s->nTxn455 || m.transaction!=s->nTxn455 || !s->nTarget455 ||
        current455(s,now)!=s->nTarget455) return;
    const bool binding=!s->nBound455;
    if (m.message!=(binding ? 0x0045u : kNasGetSysInfo)) return;
    s->nTxn455=0; s->nErr455=status; s->nUntil455=0;
    s->nNext455=now+3000000000ull;
    if (status) { s->nBound455=0; return; }
    if (binding) { s->nBound455=s->nTarget455; s->nNext455=now; return; }
    SysInfo467 si{};
    if (!parseSysInfo467(m,si)) { s->nErr455=65533; return; }
    View457 &pv=s->scan457;
    const bool prevReady=(s->nReg455==1u && s->nPs455==1u);
    const unsigned prevSub=pv.probeSub467;
    if (si.psReady) { s->nReg455=1u; s->nPs455=1u; }
    else {
        s->nReg455=(si.lteSrv==1u || si.lteSrv==3u || si.nrSrv==1u || si.nrSrv==3u) ? 2u : 0u;
        s->nPs455=2u;
    }
    s->nUntil455=now+7000000000ull;
    s->nMcc455=si.hasPlmn ? (unsigned)si.mcc : 0u; s->nMnc455=si.hasPlmn ? (unsigned)si.mnc : 0u;
    pv.probeSys467=si; pv.probeSub467=s->nBound455; ++pv.probeSamples467;
    if (prevSub!=s->nBound455 || prevReady!=si.psReady || pv.probeSamples467<=2u)
        logf("[mpss] F468 NAS sub=%u psReady=%u rat=%u lte=%u/%u/%u:%u(%u) nr=%u/%u/%u:%u(%u) plmn=%u-%02u\n",
             (unsigned)s->nBound455,(unsigned)si.psReady,(unsigned)si.activeRat,
             (unsigned)si.lteSrv,(unsigned)si.lteTrueSrv,(unsigned)si.lteDomValid,(unsigned)si.lteDom,(unsigned)si.lteLen,
             (unsigned)si.nrSrv,(unsigned)si.nrTrueSrv,(unsigned)si.nrDomValid,(unsigned)si.nrDom,(unsigned)si.nrLen,
             si.hasPlmn ? (unsigned)si.mcc : 0u,si.hasPlmn ? (unsigned)si.mnc : 0u);
    publish457(s);
}
static void disconnected454(MpssState *s) {
    Recovery458 &r=s->scan457.recovery;
    if (!s->wdsConnected) { ++r.duplicates; return; }
    const uint64_t now=nowNs();
    ++r.drops; r.epoch=peridot_dds_seq455(); r.dropped=r.sampleAfter=now;
    r.attempts=0; r.retryAfter=0; r.statusTxn=0; r.gate=0; r.oosSince=0; r.oosProbeAfter=0;
    // Do not reuse a serving-system response requested before the drop.
    s->nUntil455=0; s->nTxn455=0; s->nNext455=now;
    s->bindTxn454=s->readTxn454=0;
    logf("[mpss] F458 WDS DISCONNECTED active=%u epoch=%u; waiting for fresh NAS\n",s->active455,r.epoch);
    s->active455=0; s->requested454=s->verified454=0; s->wasReady454=false;
    s->wdsConnected=false; s->wdsHandle=0; s->stopTxn454=0;
    s->settingsTxn454=0; s->wdsIpv4=s->wdsMask=s->wdsGw=0;
    s->wdsDns1=s->wdsDns2=0; s->cellDhcpNudgeNs=0;
    if (s->cellNetUp) { s->cellNetUp=false; peridot_cellnet_link_down(); }
    s->wdsDialAttempt=0; s->wdsNextAttemptNs=now+1500000000ull;
}
// IPv4 on this client only. A delayed indication from the previous session
// can cross a new START response. Confirm a close-in drop before tearing down.
static void dropInd458(MpssState *s,unsigned family) {
    Recovery458 &r=s->scan457.recovery;
    if (family==6u) { ++r.ignored; return; }
    if (!s->wdsConnected || r.statusTxn) { ++r.duplicates; return; }
    const uint64_t now=nowNs();
    if (!s->stopTxn454 && now-r.connectedAt<5*kSec457) {
        r.statusDue=now+2*kSec457;
        if (!sendQmiReq(s,kPortWds,s->wdsNode,s->wdsPort,kWdsGetPktSrvcSt,nullptr,0,&r.statusTxn)) return;
    }
    disconnected454(s);
}
// serviceGlink drains responses before service454 checks the timer. Enforce
// the same deadline in both paths, even when the worker wakes up late.
static void statusTimeout459(MpssState *s) {
    ++s->scan457.recovery.statusTimeouts;
    logf("[mpss] F459 WDS status timeout\n");
    disconnected454(s);
}
static void status458(MpssState *s,uint16_t txn,bool ok,unsigned state) {
    Recovery458 &r=s->scan457.recovery;
    if (!r.statusTxn || txn!=r.statusTxn || !s->wdsConnected) return;
    if (nowNs()>=r.statusDue) { statusTimeout459(s); return; }
    if (ok && state==2) { r.statusTxn=0; ++r.ignored; }
    else if (ok && state==1) disconnected454(s);
}
static void bind454(MpssState *s, unsigned sub) {
    uint8_t tlv[7]={1,4,0,0,0,0,0}; wr32le(tlv+3,sub);
    s->requested454=sub; s->verified454=0; s->readTxn454=0;
    s->raw455=0xffffffffu; s->bindErr455=s->readErr455=65535u;
    s->bindDeadline454=nowNs()+4000000000ull;
    sendQmiReq(s,kPortWds,s->wdsNode,s->wdsPort,kWdsBindSubscription,tlv,7,&s->bindTxn454);
    logf("[mpss] F454 WDS bind target=%u txn=%u\n",sub,(unsigned)s->bindTxn454);
}
static void sendWdsStartAttempt(MpssState *s, uint32_t attempt) {
    if (!s->wdsFound || s->wdsConnected) return;
    const char *apn = nullptr;
    if (s->nMcc455 == 460u && (s->nMnc455 == 3u || s->nMnc455 == 5u || s->nMnc455 == 11u)) apn = "ctnet";
    else if (s->nMcc455 == 460u && (s->nMnc455 == 1u || s->nMnc455 == 6u || s->nMnc455 == 9u)) apn = "3gnet";
    else if (s->nMcc455 == 460u && (s->nMnc455 == 0u || s->nMnc455 == 2u || s->nMnc455 == 4u || s->nMnc455 == 7u || s->nMnc455 == 8u)) apn = "cmnet";
    else if (s->nMcc455 == 460u && s->nMnc455 == 15u) apn = "cbnet";

    uint8_t dtlv[96];
    uint32_t doff = 0;
    uint8_t tech3gpp = 1u;  // QMI_WDS_TECHNOLOGY_PREFERENCE_ALLOW_3GPP
    uint8_t ipPref4  = 4u;  // IPv4
    uint8_t callEmb  = 1u;  // QMI_WDS_CALL_TYPE_EMBEDDED
    uint8_t prof1    = 1u;  // 3GPP Profile Index 1
    uint8_t epc16[2];
    wr16le(epc16, 0x8880u); // QMI_WDS_EXTENDED_TECHNOLOGY_PREFERENCE_EPC (34944)

    (void)ipPref4; (void)callEmb; (void)epc16;
    if (attempt == 0u) {
        // Attempt 0 (proven instant-connect in f411): 3GPP Profile 1 + ALLOW_3GPP
        doff = qmiAddTlv(dtlv, doff, sizeof(dtlv), 0x31u, &prof1, 1u);
        doff = qmiAddTlv(dtlv, doff, sizeof(dtlv), 0x30u, &tech3gpp, 1u);
        logf("[mpss] WDS START_NET_IF attempt#0: prof3gpp=1 tech=3GPP\n");
    } else {
        // Attempt 1 fallback: explicit APN + ALLOW_3GPP
        if (apn) doff = qmiAddTlv(dtlv, doff, sizeof(dtlv), 0x14u, apn, (uint16_t)strlen(apn));
        doff = qmiAddTlv(dtlv, doff, sizeof(dtlv), 0x30u, &tech3gpp, 1u);
        logf("[mpss] WDS START_NET_IF attempt#1: apn='%s' tech=3GPP\n", apn ? apn : "");
    }
    s->startDeadline454=nowNs()+30000000000ull;
    if (sendQmiReq(s, kPortWds, s->wdsNode, s->wdsPort, kWdsStartNetIf, dtlv, (uint16_t)doff,&s->startTxn454)) {
        s->startTxn454=0; s->wdsNextAttemptNs=nowNs()+5*kSec457;
    }
}

static void service454(MpssState *s) {
    if (!s->wdsPrepDone || !s->wdsFound) return;
    if (s->dmsOpMode == 1 || s->dmsOpMode == 5 || s->dmsOpMode == 6 || s->dmsOpMode == 7) {
        s->wasReady454 = false;
        return;
    }
    const uint64_t now=nowNs();
    const unsigned target=current455(s,now);
    Recovery458 &r=s->scan457.recovery;
    if (r.statusTxn) {
        if (now<r.statusDue) return;
        statusTimeout459(s);
        return;
    }
    if (s->startTxn454) {
        if (now<s->startDeadline454) return;
        s->startTxn454=0; s->wdsNextAttemptNs=now+5000000000ull;
        logf("[mpss] F454 start timeout; backing off\n");
    }
    if (s->stopTxn454 && now>=s->stopDeadline454) s->stopTxn454=0;
    if (s->wdsConnected) {
        if (target==s->active455 && !s->stopTxn454 && !r.statusTxn && s->wdsHandle) {
            const bool freshOos524=(s->nBound455==target && s->nTarget455==target && now<s->nUntil455 &&
                                    !s->nErr455 && s->nReg455==0u && s->nPs455==0u);
            if (freshOos524) {
                if (!r.oosSince) r.oosSince=now;
                if (now>=r.oosSince+10*kSec457 && now>=r.oosProbeAfter) {
                    r.oosProbeAfter=now+15*kSec457; r.statusDue=now+2*kSec457;
                    if (!sendQmiReq(s,kPortWds,s->wdsNode,s->wdsPort,kWdsGetPktSrvcSt,nullptr,0,&r.statusTxn)) {
                        ++r.oosProbes;
                        logf("[mpss] F524 OOS bearer probe #%u (oos=%llus)\n",r.oosProbes,(unsigned long long)((now-r.oosSince)/kSec457));
                    }
                }
            } else if (ready455(s,target,now) && r.oosSince) {
                const uint64_t oosDur=now>=r.oosSince ? (now-r.oosSince) : 0ull;
                r.oosSince=0;
                if (oosDur>=5*kSec457 && now>=r.oosProbeAfter) {
                    r.oosProbeAfter=now+15*kSec457; r.statusDue=now+2*kSec457;
                    if (!sendQmiReq(s,kPortWds,s->wdsNode,s->wdsPort,kWdsGetPktSrvcSt,nullptr,0,&r.statusTxn)) {
                        ++r.oosProbes;
                        logf("[mpss] F524 post-OOS bearer probe #%u (oos=%llus)\n",r.oosProbes,(unsigned long long)(oosDur/kSec457));
                    }
                }
            }
        }
        if (!ready455(s,target,now) || target==s->active455 || !s->wdsHandle || s->stopTxn454 || now<s->stopDeadline454) return;
        ++s->stops455;
        uint8_t tlv[7]={1,4,0,0,0,0,0}; wr32le(tlv+3,s->wdsHandle);
        s->stopDeadline454=now+12000000000ull;
        sendQmiReq(s,kPortWds,s->wdsNode,s->wdsPort,0x0021u,tlv,7,&s->stopTxn454);
        logf("[mpss] F454 DDS change %u -> %u; stopping owned session\n",s->requested454,target);
        return;
    }
    if (s->bindTxn454 || s->readTxn454) {
        if (now<s->bindDeadline454) return;
        s->bindTxn454=s->readTxn454=0;
    }
    unsigned gate=gate458(s,target,now);
    if (r.gate!=gate) {
        r.gate=gate;
        logf("[mpss] F458 dial gate=%u target=%u reg/ps=%u/%u extra=%u\n",
             gate,target,s->nReg455,s->nPs455,r.attempts);
    }
    if (!gate) { s->wasReady454=false; return; }
    if (s->requested454!=target) {
        s->wdsDialAttempt=0;
        if (s->wdsNextAttemptNs<now+500000000ull) s->wdsNextAttemptNs=now+500000000ull;
        bind454(s,target); return;
    }
    // DEFAULT (0) is not proof of an explicit binding.
    if (s->verified454!=target || s->bindErr455 || s->readErr455) {
        if (now>=s->bindDeadline454) bind454(s,target);
        return;
    }
    if (!s->wasReady454) {
        s->wasReady454=true;
        if (gate==1u) {
            s->wdsDialAttempt=0;
            if (!s->wdsNextAttemptNs || s->wdsNextAttemptNs>now+1500000000ull)
                s->wdsNextAttemptNs=now+1500000000ull;
        } else if (!s->wdsNextAttemptNs) {
            s->wdsNextAttemptNs=now+1500000000ull;
        }
    }
    if (s->wdsNextAttemptNs && now>=s->wdsNextAttemptNs) {
        if (gate==2) {
            ++r.attempts; r.retryAfter=now+15*kSec457; r.sampleAfter=now;
        }
        s->wdsNextAttemptNs=0; sendWdsStartAttempt(s,s->wdsDialAttempt & 1u);
    }
}
static void startWdsDial(MpssState *s, const char *reason) {
    if (!s->wdsFound || s->wdsPrepDone || s->wdsConnected) return;
    logf("[mpss] === WDS 5G/4G DIAL PREP (%s, plmn=%u-%02u, ep_type=4/EMBEDDED iface=1) ===\n",
         reason ? reason : "auto", s->nasMcc, s->nasMnc);

    // 0. Inspect 3GPP Profiles 1..4 so we see exact carrier APNs/PDP types
    for (uint8_t idx = 1u; idx <= 4u; ++idx) {
        uint8_t ptlv[8];
        uint8_t pid[2] = { 0u /*3GPP*/, idx };
        uint32_t poff = qmiAddTlv(ptlv, 0u, sizeof(ptlv), 0x01u, pid, 2u);
        sendQmiReq(s, kPortWds, s->wdsNode, s->wdsPort, kWdsGetProfileSet, ptlv, (uint16_t)poff);
    }

    // 1. WDA format is already negotiated serially right after DPM_OPEN_PORT (ModemManager sequence).

    // Bind only after DDS and the subscription-specific NAS probe agree.

    // 3. Bind WDS client to IPA embedded MUX data port (ep_type=4, iface=1, mux_id=1)
    {
        uint8_t btlv[32];
        uint32_t boff = 0;
        uint8_t ep[8];
        wr32le(ep + 0, 4u);
        wr32le(ep + 4, 1u);
        boff = qmiAddTlv(btlv, boff, sizeof(btlv), 0x10u, ep, 8u);
        uint8_t muxId = 1u;
        boff = qmiAddTlv(btlv, boff, sizeof(btlv), 0x11u, &muxId, 1u);
        sendQmiReq(s, kPortWds, s->wdsNode, s->wdsPort, kWdsBindMuxDataPort, btlv, (uint16_t)boff);
    }

    // 4. Set IP family preference = IPv4 (4)
    {
        uint8_t ftlv[8];
        uint8_t fam = 4u;
        uint32_t foff = qmiAddTlv(ftlv, 0u, sizeof(ftlv), 0x01u, &fam, 1u);
        sendQmiReq(s, kPortWds, s->wdsNode, s->wdsPort, kWdsSetIpFamilyPref, ftlv, (uint16_t)foff);
    }

    // 5. Delay START_NETWORK_INTERFACE by 300ms so BIND_SUB + BIND_MUX + WDA settle cleanly!
    s->wdsPrepDone = true;
    s->wdsDialAttempt = 0u;
    s->wdsNextAttemptNs = nowNs() + 300000000ull;
}

static void sendWdaGetDataFormat(MpssState *s) {
    if (!s->wdaFound) {
        s->wdaReady = true;
        return;
    }
    uint8_t ep[8];
    wr32le(ep + 0, 4u); // QMI_DATA_ENDPOINT_TYPE_EMBEDDED = 4
    wr32le(ep + 4, 1u); // iface_id = 1
    uint8_t gtlv[16];
    uint32_t goff = qmiAddTlv(gtlv, 0u, sizeof(gtlv), 0x10u, ep, 8u);
    s->wdaGetSent = true;
    s->wdaSentNs = nowNs();
    logf("[mpss] QMI_WDA GET_DATA_FORMAT(0x0021): ep=(4,1) -> %u:%u\n", s->wdaNode, s->wdaPort);
    sendQmiReq(s, kPortWda, s->wdaNode, s->wdaPort, kWdaGetDataFormat, gtlv, (uint16_t)goff);
}

static void sendWdaSetDataFormat(MpssState *s) {
    if (!s->wdaFound) {
        s->wdaReady = true;
        return;
    }
    // Exact ModemManager mm-port-qmi.c sync_wda_data_format() TLVs for driver="ipa":
    //   0x11=RAW_IP(2), 0x12=QMAPV5(9), 0x13=QMAPV5(9), 0x15=32, 0x16=32768, 0x17=ep(4,1)
    //   (no 0x1B/0x1C UL overrides)
    uint8_t ep[8];
    wr32le(ep + 0, 4u);
    wr32le(ep + 4, 1u);
    uint8_t stlv[80];
    uint32_t soff = 0;
    uint8_t u32[4];
    wr32le(u32, 2u);     soff = qmiAddTlv(stlv, soff, sizeof(stlv), 0x11u, u32, 4u);
    wr32le(u32, 9u);     soff = qmiAddTlv(stlv, soff, sizeof(stlv), 0x12u, u32, 4u);
    wr32le(u32, 9u);     soff = qmiAddTlv(stlv, soff, sizeof(stlv), 0x13u, u32, 4u);
    wr32le(u32, 32u);    soff = qmiAddTlv(stlv, soff, sizeof(stlv), 0x15u, u32, 4u);
    wr32le(u32, 32768u); soff = qmiAddTlv(stlv, soff, sizeof(stlv), 0x16u, u32, 4u);
    soff = qmiAddTlv(stlv, soff, sizeof(stlv), 0x17u, ep, 8u);
    s->wdaSetSent = true;
    s->wdaSentNs = nowNs();
    logf("[mpss] QMI_WDA SET_DATA_FORMAT(0x0020): RAW_IP QMAPV5 dl_dgrams=32 dl_sz=32768 ep=(4,1) -> %u:%u\n",
         s->wdaNode, s->wdaPort);
    sendQmiReq(s, kPortWda, s->wdaNode, s->wdaPort, kWdaSetDataFormat, stlv, (uint16_t)soff);
}

static void sendDpmOpenPort(MpssState *s) {
    if (!s->dpmFound) {
        logf("[mpss] DPM svc(0x2f) not found -> dialing WDS directly\n");
        s->dpmDone = true;
        startWdsDial(s, "no-dpm");
        return;
    }
    // QMI_DPM_OPEN_PORT (0x0020), TLV 0x11 = hw_data_port_list (guint8 count + struct{ep_type, iface, rx_ep, tx_ep})
    // Verified from ModemManager mm-port-qmi.c + Linux ipa_sysfs.c:
    //   ep_type = 4 (EMBEDDED), iface = 1, rx_ep = AP_MODEM_TX (2), tx_ep = AP_MODEM_RX (23)
    uint8_t buf[32];
    uint8_t elem[17];
    elem[0] = 1u; // count = 1
    wr32le(elem + 1, 4u);  // QMI_DATA_ENDPOINT_TYPE_EMBEDDED
    wr32le(elem + 5, 1u);  // interface_number = 1
    wr32le(elem + 9, 2u);  // rx_endpoint_number = AP_MODEM_TX (2)
    wr32le(elem + 13, 24u);// tx_endpoint_number = AP_MODEM_RX (24, SM8635 ver=22)
    uint32_t off = qmiAddTlv(buf, 0u, sizeof(buf), 0x11u, elem, sizeof(elem));
    s->dpmSent = true;
    s->dpmSentNs = nowNs();
    logf("[mpss] QMI_DPM OPEN_PORT(0x0020): ep_type=4 iface=1 rx_ep=2 tx_ep=24 -> %u:%u\n",
         s->dpmNode, s->dpmPort);
    sendQmiReq(s, kPortDataCli, s->dpmNode, s->dpmPort, kDpmOpenPort, buf, (uint16_t)off);
}

static void sendIpaInitDriver(MpssState *s) {
    if (!s->ipaModemFound || !s->ipaHwReady || s->ipaInitDriverSent) return;
    // Exact TLV encoding matching mainline Linux drivers/net/ipa/ipa_qmi.c + ipa_qmi_msg.c
    uint8_t tlv[220];
    uint32_t off = 0;
    uint8_t b8[8];
    uint32_t mo = s->ipaMemOffset;

    auto addU32 = [&](uint8_t tag, uint32_t v) {
        wr32le(b8, v);
        off = qmiAddTlv(tlv, off, sizeof(tlv), tag, b8, 4u);
    };
    auto addPair = [&](uint8_t tag, uint32_t a, uint32_t b) {
        wr32le(b8 + 0, a);
        wr32le(b8 + 4, b);
        off = qmiAddTlv(tlv, off, sizeof(tlv), tag, b8, 8u);
    };

    addU32(0x10u, 3u);                                  // platform_type = MSM_ANDROID (3)
    addPair(0x11u, mo + 0x1708u, mo + 0x1708u + 0x240u - 1u); // hdr_tbl_info (MODEM_HEADER)
    addPair(0x12u, mo + 0x1528u, 10u);                  // v4_route_tbl_info (modem_route_count-1 = 10)
    addPair(0x13u, mo + 0x1668u, 10u);                  // v6_route_tbl_info
    addU32(0x14u, mo + 0x1308u);                        // v4_filter_tbl_start
    addU32(0x15u, mo + 0x1408u);                        // v6_filter_tbl_start
    addPair(0x16u, mo + 0x3898u, 0x0d48u);              // modem_mem_info (start, size)
    addU32(0x17u, 24u);                                 // ctrl_comm_dest_end_pt = AP_MODEM_RX (24, SM8635 ver=22)
    uint8_t skipUc = 0u;
    off = qmiAddTlv(tlv, off, sizeof(tlv), 0x18u, &skipUc, 1u); // skip_uc_load = 0
    addPair(0x19u, mo + 0x1b40u, mo + 0x1b40u + 0x0b20u - 1u); // hdr_proc_ctx_tbl_info
    addPair(0x1bu, mo + 0x1488u, 10u);                  // v4_hash_route_tbl_info
    addPair(0x1cu, mo + 0x15c8u, 10u);                  // v6_hash_route_tbl_info
    addU32(0x1du, mo + 0x1288u);                        // v4_hash_filter_tbl_start
    addU32(0x1eu, mo + 0x1388u);                        // v6_hash_filter_tbl_start
    addU32(0x1fu, mo + 0x2868u);                        // hw_stats_quota_base_addr
    addU32(0x20u, mo + 0x0060u);                        // hw_stats_quota_size
    addU32(0x21u, mo + 0x3870u);                        // hw_stats_drop_base_addr
    addU32(0x22u, mo + 0x0020u);                        // hw_stats_drop_size

    s->ipaInitDriverSent = true;
    s->ipaInitSentNs = nowNs();
    logf("[mpss] QMI_IPA INIT_MODEM_DRIVER(0x21) sent (%uB, memOff=0x%x) -> %u:%u\n",
         off, mo, s->ipaModemNode, s->ipaModemPort);
    sendQmiReq(s, kPortDataCli, s->ipaModemNode, s->ipaModemPort, kIpaInitDriver, tlv, (uint16_t)off);
}

static void maybeFinishIpaQmi(MpssState *s, bool forceUcTimeout) {
    if (s->ipaQmiReady || !s->ipaHwReady || !s->ipaModemReady) return;
    if (!s->ipaUcReady && !forceUcTimeout) return;

    if (s->ipaIndReq && !s->ipaIndSent) {
        uint8_t ind[8];
        uint8_t ok[4] = { 0, 0, 0, 0 };
        uint32_t ioff = qmiAddTlv(ind, 0u, sizeof(ind), 0x02u, ok, 4u);
        uint32_t dstN = s->ipaSrvCliPort ? s->ipaSrvCliNode : s->ipaModemNode;
        uint32_t dstP = s->ipaSrvCliPort ? s->ipaSrvCliPort : s->ipaModemPort;
        sendQmiInd(s, kPortIpaSrv, dstN, dstP, kIpaInitCompleteInd, ind, (uint16_t)ioff);
        s->ipaIndSent = true;
        logf("[mpss] QMI_IPA INIT_COMPLETE_IND(0x22) sent -> %u:%u\n", dstN, dstP);
    }

    s->ipaQmiReady = true;
    logf("[mpss] *** QMI_IPA HANDSHAKE COMPLETE (ucReady=%u indSent=%u forced=%u)!! ***\n",
         s->ipaUcReady ? 1u : 0u, s->ipaIndSent ? 1u : 0u, forceUcTimeout ? 1u : 0u);

    int prc = peridot_ipa_start_modem_pipes();
    logf("[mpss] peridot_ipa_start_modem_pipes rc=%d\n", prc);
    if (s->dpmFound && !s->dpmSent) sendDpmOpenPort(s);
}

static void onIpaSrvRx(void *ctx, QcomQrtr *q, uint32_t port, uint32_t node, uint32_t fromPort,
                       const uint8_t *data, uint32_t len) {
    MpssState *s = reinterpret_cast<MpssState *>(ctx);
    QcomQmiMessage m = {};
    if (qcom_qmi_parse(data, len, &m) != 0) return;
    s->ipaSrvCliNode = node;
    s->ipaSrvCliPort = fromPort;
    logf("[mpss] QMI_IPA SRV RX msg=0x%04x type=%u txn=%u from %u:%u tlvLen=%u\n",
         m.message, m.type, m.transaction, node, fromPort, m.length);

    if (m.type == QCOM_QMI_REQUEST) {
        if (m.message == kIpaIndRegister || m.message == kIpaDrvInitComplete) {
            uint8_t rsp[16];
            uint8_t ok[4] = { 0, 0, 0, 0 };
            uint32_t roff = qmiAddTlv(rsp, 0u, sizeof(rsp), 0x02u, ok, 4u);
            sendQmiResp(q, port, node, fromPort, m.transaction, m.message, rsp, (uint16_t)roff);
            if (m.message == kIpaIndRegister) {
                s->ipaIndReq = true;
                logf("[mpss] QMI_IPA INDICATION_REGISTER(0x20) -> replied OK\n");
                maybeFinishIpaQmi(s, false);
            } else {
                s->ipaUcReady = true;
                logf("[mpss] *** QMI_IPA DRIVER_INIT_COMPLETE(0x35) from Modem -> uC READY! ***\n");
                maybeFinishIpaQmi(s, false);
            }
        } else {
            // Mainline Linux drivers/soc/qcom/qmi_interface.c ignores unregistered QMI_IPA requests
            // (no handler for 0x0027 CONFIG_REQ or 0x0023 INSTALL_FILTER_RULE_REQ).
            uint8_t h[32]; bzero(h, sizeof(h));
            uint32_t cp = (m.length < 32u) ? m.length : 32u;
            if (cp) memcpy(h, m.tlvs, cp);
            logf("[mpss] QMI_IPA SRV req msg=0x%04x len=%u -> ignored (mainline behavior); "
                 "h0=%02x%02x%02x%02x %02x%02x%02x%02x %02x%02x%02x%02x %02x%02x%02x%02x "
                 "h1=%02x%02x%02x%02x %02x%02x%02x%02x %02x%02x%02x%02x %02x%02x%02x%02x\n",
                 m.message, m.length,
                 h[0], h[1], h[2], h[3], h[4], h[5], h[6], h[7],
                 h[8], h[9], h[10], h[11], h[12], h[13], h[14], h[15],
                 h[16], h[17], h[18], h[19], h[20], h[21], h[22], h[23],
                 h[24], h[25], h[26], h[27], h[28], h[29], h[30], h[31]);
        }
    }
}

static void onIpaCliRx(MpssState *s, const uint8_t *data, uint32_t len) {
    QcomQmiMessage m = {};
    if (qcom_qmi_parse(data, len, &m) != 0) return;
    uint16_t res = 0, err = 0;
    parseQmiResult(m, res, err);
    uint32_t sz = 0, ctrlEp = 0, defEp = 0;
    uint8_t pend = 0;
    if (const uint8_t *v = qcom_qmi_tlv(&m, 0x10u, &sz); v && sz >= 4u) ctrlEp = rd32le(v);
    if (const uint8_t *v = qcom_qmi_tlv(&m, 0x11u, &sz); v && sz >= 4u) defEp  = rd32le(v);
    if (const uint8_t *v = qcom_qmi_tlv(&m, 0x12u, &sz); v && sz >= 1u) pend   = v[0];
    logf("[mpss] QMI_IPA CLI msg=0x%04x res=%u err=%u ctrlEp=%u defEp=%u pending=%u\n",
         m.message, res, err, ctrlEp, defEp, pend);
    if (m.message == kIpaInitDriver && res == 0) {
        s->ipaModemReady = true;
        maybeFinishIpaQmi(s, false);
    }
}

static void onDpmRx(MpssState *s, const uint8_t *data, uint32_t len) {
    QcomQmiMessage m = {};
    if (qcom_qmi_parse(data, len, &m) != 0) return;
    uint16_t res = 0, err = 0;
    parseQmiResult(m, res, err);
    logf("[mpss] QMI_DPM msg=0x%04x res=%u err=%u tlvLen=%u\n", m.message, res, err, m.length);
    if (m.message == kDpmOpenPort && !s->dpmDone) {
        s->dpmDone = true;
        if (s->wdaFound && !s->wdaGetSent) {
            logf("[mpss] DPM OPEN_PORT done (res=%u) -> querying WDA GET_DATA_FORMAT\n", res);
            sendWdaGetDataFormat(s);
        } else {
            logf("[mpss] DPM OPEN_PORT done (res=%u) -> awaiting WDA svc(0x1a) before GET_DATA_FORMAT\n", res);
        }
    }
}

static void onWdaRx(void *ctx, QcomQrtr *, uint32_t, uint32_t, uint32_t, const uint8_t *data, uint32_t len) {
    MpssState *s = reinterpret_cast<MpssState *>(ctx);
    QcomQmiMessage m = {};
    if (qcom_qmi_parse(data, len, &m) != 0) return;
    uint16_t res = 0, err = 0;
    parseQmiResult(m, res, err);
    logf("[mpss] WDA msg=0x%04x res=%u err=%u tlvLen=%u\n", m.message, res, err, m.length);
    uint32_t llp = 0, ulDap = 0, dlDap = 0, dlMaxSz = 0;
    uint32_t tp = 0;
    while (tp + 3u <= m.length) {
        uint8_t tag = m.tlvs[tp];
        uint16_t tlen = rd16le(m.tlvs + tp + 1u);
        if (tp + 3u + tlen > m.length) break;
        const uint8_t *tv = m.tlvs + tp + 3u;
        if (tag != 0x02u) {
            uint32_t v32 = (tlen >= 4u) ? rd32le(tv) : (tlen >= 1u ? tv[0] : 0u);
            if (tag == 0x11u) llp = v32;
            else if (tag == 0x12u) ulDap = v32;
            else if (tag == 0x13u) dlDap = v32;
            else if (tag == 0x16u) dlMaxSz = v32;
            logf("[mpss]   WDA tlv=0x%02x len=%u val=0x%x(%u)\n", tag, tlen, v32, v32);
        }
        tp += 3u + tlen;
    }
    if (m.message == kWdaGetDataFormat) {
        if (res == 0 && llp == 2u && ulDap == 9u && dlDap == 9u) {
            logf("[mpss] WDA default already RAW_IP+QMAPV5 (dlMaxSz=%u) -> keeping modem default!\n", dlMaxSz);
            s->wdaReady = true;
        } else if (!s->wdaSetSent) {
            sendWdaSetDataFormat(s);
        } else {
            s->wdaReady = true;
        }
    } else if (m.message == kWdaSetDataFormat) {
        s->wdaReady = true;
        logf("[mpss] WDA SET_DATA_FORMAT complete (res=%u llp=%u ul=%u dl=%u dlSz=%u) -> wdaReady=1\n",
             res, llp, ulDap, dlDap, dlMaxSz);
    }
}

static void onWdsRx(void *ctx, QcomQrtr *, uint32_t, uint32_t, uint32_t, const uint8_t *data, uint32_t len) {
    MpssState *s = reinterpret_cast<MpssState *>(ctx);
    QcomQmiMessage m = {};
    if (qcom_qmi_parse(data, len, &m) != 0) return;
    uint16_t res = 0, err = 0;
    parseQmiResult(m, res, err);

    if (m.message==0x0021u && m.type==QCOM_QMI_RESPONSE) {
        if (s->stopTxn454 && m.transaction==s->stopTxn454) {
            s->stopTxn454=0;
            if (!res) disconnected454(s);
            else logf("[mpss] F454 STOP rejected err=%u\n",(unsigned)err);
        }
        return;
    }
    if (m.message == kWdsStartNetIf) {
        if (!s->startTxn454 || m.transaction!=s->startTxn454 || m.type!=QCOM_QMI_RESPONSE) return;
        s->startTxn454=0;
        if (res == 0) {
            uint32_t sz = 0;
            const uint8_t *hv = qcom_qmi_tlv(&m, 0x01u, &sz);
            s->wdsHandle = (hv && sz >= 4u) ? rd32le(hv) : 0u;
            s->active455=s->verified454;
            s->wdsConnected = true;
            Recovery458 &r=s->scan457.recovery;
            r.connectedAt=nowNs(); r.dropped=0; r.statusTxn=0; r.gate=0; r.oosSince=0; r.oosProbeAfter=0;
            s->wdsNextAttemptNs=0; s->stopDeadline454=0;
            s->wdsLastErr = 0;
            logf("[mpss] *** WDS CONNECTED!! pkt_handle=0x%08x *** -> querying IP/GW/DNS\n", s->wdsHandle);
            uint8_t stlv[8];
            uint8_t mask[4];
            wr32le(mask, 0x00003fffu); // request IPv4, GW, Subnet, DNS1, DNS2, MTU, APN
            uint32_t soff = qmiAddTlv(stlv, 0u, sizeof(stlv), 0x10u, mask, 4u);
            sendQmiReq(s, kPortWds, s->wdsNode, s->wdsPort, kWdsGetCurSettings, stlv, (uint16_t)soff,&s->settingsTxn454);
        } else {
            s->wdsLastErr = err;
            uint32_t csz = 0, vsz = 0;
            const uint8_t *cv = qcom_qmi_tlv(&m, 0x10u, &csz);
            const uint8_t *vv = qcom_qmi_tlv(&m, 0x11u, &vsz);
            uint16_t cer = (cv && csz >= 2u) ? rd16le(cv) : 0u;
            uint16_t vtype = (vv && vsz >= 4u) ? rd16le(vv) : 0u;
            uint16_t vcode = (vv && vsz >= 4u) ? rd16le(vv + 2) : 0u;
            logf("[mpss] WDS START_NET_IF FAIL(try=%u) res=%u err=%u cer=%u verbose=(type=%u code=%u)\n",
                 s->wdsDialAttempt, res, err, cer, vtype, vcode);
            if (s->wdsDialAttempt<24u) ++s->wdsDialAttempt;
            else s->wdsDialAttempt=23u; // alternate profile and APN even after prolonged failure
            s->wdsNextAttemptNs=nowNs()+(s->wdsDialAttempt>=23u ? 30000000000ull : 2000000000ull);
        }
    } else if (m.message == kWdsGetCurSettings && res == 0) {
        if (!s->wdsConnected || !s->settingsTxn454 || s->settingsTxn454!=m.transaction) return;
        s->settingsTxn454=0;
        uint32_t sz = 0;
        if (const uint8_t *v = qcom_qmi_tlv(&m, 0x1Eu, &sz); v && sz >= 4u) s->wdsIpv4 = rd32le(v);
        if (const uint8_t *v = qcom_qmi_tlv(&m, 0x21u, &sz); v && sz >= 4u) s->wdsMask = rd32le(v);
        if (const uint8_t *v = qcom_qmi_tlv(&m, 0x20u, &sz); v && sz >= 4u) s->wdsGw   = rd32le(v);
        if (const uint8_t *v = qcom_qmi_tlv(&m, 0x15u, &sz); v && sz >= 4u) s->wdsDns1 = rd32le(v);
        if (const uint8_t *v = qcom_qmi_tlv(&m, 0x16u, &sz); v && sz >= 4u) s->wdsDns2 = rd32le(v);
        if (const uint8_t *v = qcom_qmi_tlv(&m, 0x29u, &sz); v && sz >= 4u) s->wdsMtu  = rd32le(v);
        char ipS[20], mkS[20], gwS[20], d1S[20], d2S[20];
        fmtIpv4(s->wdsIpv4, ipS, sizeof(ipS));
        fmtIpv4(s->wdsMask, mkS, sizeof(mkS));
        fmtIpv4(s->wdsGw,   gwS, sizeof(gwS));
        fmtIpv4(s->wdsDns1, d1S, sizeof(d1S));
        fmtIpv4(s->wdsDns2, d2S, sizeof(d2S));
        logf("[mpss] *** WDS IPv4=%s mask=%s gw=%s dns1=%s dns2=%s mtu=%u ***\n",
             ipS, mkS, gwS, d1S, d2S, s->wdsMtu);
        if (s->wdsIpv4 != 0u && s->ipaQmiReady) {
            if (!s->cellNetInitDone) {
                if (peridot_cellnet_init(logf) == 0) {
                    peridot_cellnet_set_wake(onCellNetWake, nullptr);
                    s->cellNetInitDone = true;
                }
            }
            if (s->cellNetInitDone) {
                peridot_cellnet_link_up(s->wdsIpv4, s->wdsDns1, s->wdsDns2, s->wdsMtu);
                s->cellNetUp = true;
                s->cellDhcpNudges = 0u;
                s->cellDhcpNudgeNs = nowNs() + 3500000000ull;
            }
            s->pingRemain = 0u;
            s->pingNextNs = 0ull;
        }
    } else if (m.message == kWdsGetProfileList && res == 0) {
        uint32_t sz = 0;
        const uint8_t *v = qcom_qmi_tlv(&m, 0x01u, &sz);
        if (v && sz >= 1u) {
            uint8_t cnt = v[0];
            logf("[mpss] WDS 3GPP profiles: count=%u\n", cnt);
            uint32_t p = 1u;
            for (uint8_t i = 0; i < cnt && i < 8u && p + 3u <= sz; ++i) {
                uint8_t ptype = v[p], pidx = v[p + 1], nlen = v[p + 2];
                p += 3u;
                char pname[32];
                bzero(pname, sizeof(pname));
                if (p + nlen <= sz) {
                    uint32_t cp = (nlen < sizeof(pname) - 1u) ? nlen : (sizeof(pname) - 1u);
                    memcpy(pname, v + p, cp);
                }
                p += nlen;
                logf("[mpss]   profile[%u]: type=%u idx=%u name='%s'\n", i, ptype, pidx, pname);
            }
        }
    } else if (m.message == kWdsGetProfileSet && res == 0) {
        uint32_t sz = 0;
        char apn[32]; bzero(apn, sizeof(apn));
        if (const uint8_t *v = qcom_qmi_tlv(&m, 0x14u, &sz); v && sz > 0) {
            uint32_t cp = (sz < sizeof(apn) - 1u) ? sz : (sizeof(apn) - 1u);
            memcpy(apn, v, cp);
        }
        uint8_t pdp = 0xffu;
        if (const uint8_t *v = qcom_qmi_tlv(&m, 0x11u, &sz); v && sz >= 1u) pdp = v[0];
        logf("[mpss] WDS PROFILE_SETTINGS: apn='%s' pdpType=%u(0=v4,2=v6,3=v4v6) tlvLen=%u\n",
             apn, pdp, m.length);
    } else if (m.message == kWdsBindSubscription) {
        if (m.type!=QCOM_QMI_RESPONSE || !s->bindTxn454 || m.transaction!=s->bindTxn454) return;
        s->bindTxn454=0; s->bindErr455=err ? err : (res ? 65535u : 0u);
        s->bindDeadline454=nowNs()+4000000000ull;
        logf("[mpss] F454 BIND resp target=%u result=%u/%u\n",s->requested454,(unsigned)res,(unsigned)err);
        sendQmiReq(s,kPortWds,s->wdsNode,s->wdsPort,kWdsGetBindSub,nullptr,0,&s->readTxn454);
    } else if (m.message == kWdsGetBindSub) {
        if (m.type!=QCOM_QMI_RESPONSE || !s->readTxn454 || m.transaction!=s->readTxn454) return;
        s->readTxn454=0; s->readErr455=err ? err : (res ? 65535u : 0u);
        uint32_t sz=0,curSub=0xffffffffu;
        if (const uint8_t *v=qcom_qmi_tlv(&m,0x10u,&sz); v && sz==4u) curSub=rd32le(v);
        s->raw455=curSub;
        s->verified454=(!s->readErr455 && (curSub==1 || curSub==2)) ? curSub : 0;
        logf("[mpss] WDS GET_BIND_SUB resp res=%u err=%u curSub=%u\n", res, err, curSub);
    } else if (m.message == kWdsBindMuxDataPort) {
        logf("[mpss] WDS BIND_MUX_DATA_PORT resp res=%u err=%u\n", res, err);
    } else if (m.message == kWdsSetIpFamilyPref) {
        logf("[mpss] WDS SET_IP_FAMILY resp res=%u err=%u\n", res, err);
    } else if (m.message == kWdsGetPktSrvcSt && m.type == QCOM_QMI_RESPONSE) {
        uint32_t sz = 0; uint8_t st = 0xffu;
        if (const uint8_t *v = qcom_qmi_tlv(&m, 0x01u, &sz); v && sz >= 1u) st = v[0];
        status458(s,m.transaction,!res && !err,st);
        logf("[mpss] WDS PKT_SRVC_STATUS(res=%u): state=%u(2=CONNECTED)\n", res, st);
    } else if (m.message == kWdsGetPktSrvcSt && m.type == QCOM_QMI_INDICATION) {
        uint32_t sz = 0; uint8_t st = 0xffu, reconf = 0xffu, ipf = 0xffu, bid = 0xffu;
        uint16_t extT = 0;
        if (const uint8_t *v = qcom_qmi_tlv(&m, 0x01u, &sz); v && sz >= 2u) { st = v[0]; reconf = v[1]; }
        if (const uint8_t *v = qcom_qmi_tlv(&m, 0x12u, &sz); v && sz >= 1u) ipf = v[0];
        if (const uint8_t *v = qcom_qmi_tlv(&m, 0x14u, &sz); v && sz >= 1u) bid = v[0];
        if (const uint8_t *v = qcom_qmi_tlv(&m, 0x34u, &sz); v && sz >= 2u) extT = rd16le(v);
        logf("[mpss] WDS PKT_SRVC_IND: st=%u reconf=%u ipFam=%u bearerId=%u extTech=0x%04x\n",
             st, reconf, ipf, bid, extT);
        if (st==1u) dropInd458(s,ipf);
    } else if (m.message == kWdsGetDataBearer) {
        uint32_t sz = 0;
        if (const uint8_t *v = qcom_qmi_tlv(&m, 0x01u, &sz); v && sz >= 9u) {
            logf("[mpss] WDS CUR_BEARER_TECH(0x44 res=%u): net=%u(1=3GPP) ratMask=0x%x soMask=0x%x\n",
                 res, (unsigned)v[0], rd32le(v + 1), rd32le(v + 5));
        } else {
            logf("[mpss] WDS CUR_BEARER_TECH(0x44 res=%u err=%u sz=%u)\n", res, err, sz);
        }
    } else if (m.message == kWdsGetPktStats) {
        uint32_t sz = 0, txOk = 0, rxOk = 0, txErr = 0, rxErr = 0, txDrp = 0, rxDrp = 0;
        uint64_t txB = 0, rxB = 0;
        if (const uint8_t *v = qcom_qmi_tlv(&m, 0x10u, &sz); v && sz >= 4u) txOk  = rd32le(v);
        if (const uint8_t *v = qcom_qmi_tlv(&m, 0x11u, &sz); v && sz >= 4u) rxOk  = rd32le(v);
        if (const uint8_t *v = qcom_qmi_tlv(&m, 0x12u, &sz); v && sz >= 4u) txErr = rd32le(v);
        if (const uint8_t *v = qcom_qmi_tlv(&m, 0x13u, &sz); v && sz >= 4u) rxErr = rd32le(v);
        if (const uint8_t *v = qcom_qmi_tlv(&m, 0x19u, &sz); v && sz >= 8u) txB   = ((uint64_t)rd32le(v + 4) << 32) | rd32le(v);
        if (const uint8_t *v = qcom_qmi_tlv(&m, 0x1Au, &sz); v && sz >= 8u) rxB   = ((uint64_t)rd32le(v + 4) << 32) | rd32le(v);
        if (const uint8_t *v = qcom_qmi_tlv(&m, 0x1Du, &sz); v && sz >= 4u) txDrp = rd32le(v);
        if (const uint8_t *v = qcom_qmi_tlv(&m, 0x1Eu, &sz); v && sz >= 4u) rxDrp = rd32le(v);
        logf("[mpss] WDS PKT_STATS(res=%u err=%u): txOk=%u rxOk=%u txErr=%u rxErr=%u txDrp=%u rxDrp=%u txB=%llu rxB=%llu\n",
             res, err, txOk, rxOk, txErr, rxErr, txDrp, rxDrp,
             (unsigned long long)txB, (unsigned long long)rxB);
    } else {
        logf("[mpss] WDS msg=0x%04x type=%u res=%u err=%u tlvLen=%u\n", m.message, m.type, res, err, m.length);
    }
}

static void onDataCliRx(void *ctx, QcomQrtr *q, uint32_t port, uint32_t node, uint32_t fromPort,
                        const uint8_t *data, uint32_t len) {
    MpssState *s = reinterpret_cast<MpssState *>(ctx);
    if (s->dPort455 && node==s->dNode455 && fromPort==s->dPort455) { sampleRx455(s,true,data,len); return; }
    if (s->nasFound && node==s->nasNode && fromPort==s->nasPort) { sampleRx455(s,false,data,len); return; }
    if (s->wdsFound && node == s->wdsNode && fromPort == s->wdsPort) {
        onWdsRx(ctx, q, port, node, fromPort, data, len);
    } else if (s->wdaFound && node == s->wdaNode && fromPort == s->wdaPort) {
        onWdaRx(ctx, q, port, node, fromPort, data, len);
    } else if (s->ipaModemFound && node == s->ipaModemNode && fromPort == s->ipaModemPort) {
        onIpaCliRx(s, data, len);
    } else if (s->dpmFound && node == s->dpmNode && fromPort == s->dpmPort) {
        onDpmRx(s, data, len);
    } else {
        QcomQmiMessage m = {};
        if (qcom_qmi_parse(data, len, &m) == 0) {
            logf("[mpss] DataCli unrouted from %u:%u msg=0x%04x type=%u len=%u\n",
                 node, fromPort, m.message, m.type, m.length);
        }
    }
}

// ---- F426: QMUX <-> SM8635 MPSS QRTR Gateway Callbacks ----

static int mpssQmuxHasSvc(uint8_t svc) {
    MpssState *s = gMpss;
    if (!s || svc == 0u) return 0;
    for (uint32_t i = 0u; i < s->qrtr.remote_count; ++i) {
        if (s->qrtr.remote[i].service == (uint32_t)svc) return 1;
    }
    return 0;
}

static uint32_t mpssQmuxListSvcs(uint8_t *outSvcs, uint16_t *outMaj, uint16_t *outMin, uint32_t maxCount) {
    MpssState *s = gMpss;
    if (!s || !outSvcs || !outMaj || !outMin || maxCount == 0u) return 0u;
    uint32_t cnt = 0u;
    for (uint32_t i = 0u; i < s->qrtr.remote_count && cnt < maxCount; ++i) {
        uint32_t svc = s->qrtr.remote[i].service;
        if (svc == 0u || svc > 254u) continue;
        bool dup = false;
        for (uint32_t j = 0u; j < cnt; ++j) {
            if (outSvcs[j] == (uint8_t)svc) { dup = true; break; }
        }
        if (dup) continue;
        uint32_t inst = s->qrtr.remote[i].instance;
        uint16_t maj = (uint16_t)(inst & 0xffu);
        if (maj == 0u) maj = 1u;
        outSvcs[cnt] = (uint8_t)svc;
        outMaj[cnt]  = maj;
        outMin[cnt]  = 60u;
        cnt++;
    }
    return cnt;
}

static int mpssQmuxTx(uint32_t localPort, uint8_t svc, const uint8_t *qmiSdu, uint32_t sduLen) {
    MpssState *s = gMpss;
    if (!s || !s->txQueue || !qmiSdu || sduLen == 0u) return -1;
    uint32_t padded = (sduLen + 3u) & ~3u;
    uint32_t totalLen = QCOM_QRTR_HEADER + padded;
    if (totalLen > kTxMsgMax) return -2;

    uint32_t dstNode = 0u, dstPort = 0u;
    bool found = false;
    for (uint32_t i = 0u; i < s->qrtr.remote_count; ++i) {
        if (s->qrtr.remote[i].service == (uint32_t)svc) {
            dstNode = s->qrtr.remote[i].node;
            dstPort = s->qrtr.remote[i].port;
            found = true;
            break;
        }
    }
    if (!found) return -3;

    IOLockLock(gMpssLock);
    if (s->txCount >= kTxQueueSlots) {
        s->txDrop++;
        IOLockUnlock(gMpssLock);
        return -4;
    }
    uint32_t idx = (s->txHead + s->txCount) % kTxQueueSlots;
    uint8_t *p = s->txQueue[idx].data;
    wr32le(p + 0u,  1u);
    wr32le(p + 4u,  QCOM_QRTR_DATA);
    wr32le(p + 8u,  s->qrtr.local_node);
    wr32le(p + 12u, localPort);
    wr32le(p + 16u, 0u);
    wr32le(p + 20u, sduLen);
    wr32le(p + 24u, dstNode);
    wr32le(p + 28u, dstPort);
    memcpy(p + QCOM_QRTR_HEADER, qmiSdu, sduLen);
    if (padded > sduLen) bzero(p + QCOM_QRTR_HEADER + sduLen, padded - sduLen);
    s->txQueue[idx].len = totalLen;
    s->txCount++;
    IOLockUnlock(gMpssLock);
    wakeMpss(kEvKick);
    return 0;
}

static void mpssQmuxSendCtrl(MpssState *s, uint32_t cmd, uint32_t w0, uint32_t w1) {
    if (!s || !s->txQueue || s->qrtr.remote_node == QCOM_QRTR_NODE_BROADCAST) return;
    uint8_t pkt[QCOM_QRTR_HEADER + 20u];
    bzero(pkt, sizeof(pkt));
    wr32le(pkt + 0u,  1u);
    wr32le(pkt + 4u,  cmd);
    wr32le(pkt + 8u,  s->qrtr.local_node);
    wr32le(pkt + 12u, QCOM_QRTR_PORT_CTRL);
    wr32le(pkt + 16u, 0u);
    wr32le(pkt + 20u, 20u);
    wr32le(pkt + 24u, s->qrtr.remote_node);
    wr32le(pkt + 28u, QCOM_QRTR_PORT_CTRL);
    wr32le(pkt + 32u, cmd);
    wr32le(pkt + 36u, w0);
    wr32le(pkt + 40u, w1);
    enqueueIpcrtrTx(s, pkt, sizeof(pkt));
}

static void mpssQmuxReleasePort(uint32_t localPort) {
    MpssState *s = gMpss;
    if (!s) return;
    mpssQmuxSendCtrl(s, QCOM_QRTR_DEL_CLIENT, s->qrtr.local_node, localPort);
}

// ---- QRTR Service Discovery Polling ----

static void checkRemoteServices(MpssState *s) {
    if (s->qrtr.remote_count > s->loggedRemoteCount) {
        for (uint32_t i = s->loggedRemoteCount; i < s->qrtr.remote_count; ++i) {
            uint32_t svc = s->qrtr.remote[i].service;
            uint32_t inst = s->qrtr.remote[i].instance;
            uint32_t nd = s->qrtr.remote[i].node;
            uint32_t pt = s->qrtr.remote[i].port;
            if (svc==42u && !s->dPort455) { s->dNode455=nd; s->dPort455=pt; }
            if (svc == kQmiSvcWds && !s->wdsFound) { s->wdsFound = true; s->wdsNode = nd; s->wdsPort = pt; }
            if (svc == kQmiSvcWda && !s->wdaFound) { s->wdaFound = true; s->wdaNode = nd; s->wdaPort = pt; }
            if (svc == kQmiSvcDpm && !s->dpmFound) { s->dpmFound = true; s->dpmNode = nd; s->dpmPort = pt; }
            if (svc == kQmiSvcIpa && !s->ipaModemFound && ((inst >> 8) == 2u || inst == 0x201u)) {
                s->ipaModemFound = true; s->ipaModemNode = nd; s->ipaModemPort = pt;
            }
            if (svc == kQmiSvcWms)   s->wmsFound = true;
            if (svc == kQmiSvcVoice) s->voiceFound = true;
            if (svc == kQmiSvcImsa || svc == kQmiSvcImsDcm || svc == kQmiSvcImsSet) s->imsaFound = true;
            if (svc == kQmiSvcDms && !s->dmsFound) { s->dmsFound = true; s->dmsNode = nd; s->dmsPort = pt; }
            if (svc == kQmiSvcUim && !s->uimFound) { s->uimFound = true; s->uimNode = nd; s->uimPort = pt; }
            if (svc == kQmiSvcNas && !s->nasFound) { s->nasFound = true; s->nasNode = nd; s->nasPort = pt; }
            if (svc == kQmiSvcPdc) s->pdcFound = true;
            if (i < 64u) {
                logf("[mpss] QRTR svc=%u(0x%x) inst=0x%x @ %u:%u\n", svc, svc, inst, nd, pt);
            }
        }
        s->loggedRemoteCount = s->qrtr.remote_count;
    }

    // F429: ApplePPM + AppleBasebandPCIControl + qmux1/qmux2 publication is deferred
    // to the main monitor loop until Home Screen renders (native_adreno_metal_diag.opens >= 5).

    if (s->dmsFound && !s->dmsQueried) {
        s->dmsQueried = true;
        if (s->stage < StQmiActive) s->stage = StQmiActive;
        sendQmiReq(s, kPortDms, s->dmsNode, s->dmsPort, kDmsGetRevId, nullptr, 0);
        sendQmiReq(s, kPortDms, s->dmsNode, s->dmsPort, kDmsGetSerial, nullptr, 0);
        sendQmiReq(s, kPortDms, s->dmsNode, s->dmsPort, kDmsGetOpMode, nullptr, 0);
        sendQmiReq(s, kPortDms, s->dmsNode, s->dmsPort, kDmsGetDevCap, nullptr, 0);
        sendQmiReq(s, kPortDms, s->dmsNode, s->dmsPort, kDmsGetSwVersion, nullptr, 0);
        {
            uint8_t etlv[8];
            uint8_t ev = 1u;
            uint32_t elen = qmiAddTlv(etlv, 0u, sizeof(etlv), 0x14u, &ev, 1u);
            sendQmiReq(s, kPortDms, s->dmsNode, s->dmsPort, kDmsSetEventReport, etlv, (uint16_t)elen);
        }
    }
    if (s->uimFound && !s->uimQueried) {
        s->uimQueried = true;
        {
            uint8_t utlv[8];
            uint8_t umask[4] = { 0x01u, 0x00u, 0x00u, 0x00u };
            uint32_t ulen = qmiAddTlv(utlv, 0u, sizeof(utlv), 0x01u, umask, 4u);
            sendQmiReq(s, kPortUim, s->uimNode, s->uimPort, kUimEventReg, utlv, (uint16_t)ulen);
        }
        sendQmiReq(s, kPortUim, s->uimNode, s->uimPort, kUimGetCardStatus, nullptr, 0);
    }
    if (s->nasFound && !s->nasQueried) {
        s->nasQueried = true;
        sendQmiReq(s, kPortNas, s->nasNode, s->nasPort, kNasGetServingSys, nullptr, 0);
        sendQmiReq(s, kPortNas, s->nasNode, s->nasPort, kNasGetSignalInfo, nullptr, 0);
        sendQmiReq(s, kPortNas, s->nasNode, s->nasPort, kNasGetSysSelPref, nullptr, 0);
        sendQmiReq(s, kPortNas, s->nasNode, s->nasPort, kNasGetRfBandInfo, nullptr, 0);
        s->nasRepollLeft = 4u;
        s->nextNasPollNs = nowNs() + 4000000000ull;
    }
    if (s->wdsFound && !s->wdsDialSent && s->nasRegState == 1 && s->nasPsAttach == 1) {
        s->wdsDialSent = true;
        // Query 3GPP profile list once on 5G registration; actual 5G dial runs after [3] IPA bringup + QMI_IPA!
        uint8_t ptlv[8];
        uint8_t ptype = 0u;
        uint32_t poff = qmiAddTlv(ptlv, 0u, sizeof(ptlv), 0x10u, &ptype, 1u);
        sendQmiReq(s, kPortWds, s->wdsNode, s->wdsPort, kWdsGetProfileList, ptlv, (uint16_t)poff);
        if (s->ipaQmiReady && s->dpmDone && s->wdaReady && !s->wdsPrepDone) {
            startWdsDial(s, "auto-5g-reg");
        } else if (s->ipaQmiReady && s->dpmFound && !s->dpmSent) {
            sendDpmOpenPort(s);
        } else {
            logf("[mpss] 5G/4G REGISTERED (ipaQmi=%u dpm=%u) -> awaiting auto IPA/DPM\n",
                 s->ipaQmiReady ? 1u : 0u, s->dpmDone ? 1u : 0u);
        }
    }

    if (s->tftpReprobeNs != 0 && s->tftpReprobeDone < 2u && nowNs() >= s->tftpReprobeNs) {
        s->tftpReprobeDone++;
        s->tftpReprobeNs = (s->tftpReprobeDone < 2u) ? (nowNs() + 5000000000ull) : 0ull;
        logf("[mpss] post-TFTP reprobe #%u (wrOk=%u rdOk=%u): refreshing DMS/UIM/NAS\n",
             s->tftpReprobeDone, s->tftpWrOkCnt, s->tftpOkCnt);
        if (s->dmsFound) {
            sendQmiReq(s, kPortDms, s->dmsNode, s->dmsPort, kDmsGetOpMode, nullptr, 0);
            sendQmiReq(s, kPortDms, s->dmsNode, s->dmsPort, kDmsGetDevCap, nullptr, 0);
        }
        if (s->uimFound) {
            sendQmiReq(s, kPortUim, s->uimNode, s->uimPort, kUimGetCardStatus, nullptr, 0);
        }
        if (s->nasFound) {
            sendQmiReq(s, kPortNas, s->nasNode, s->nasPort, kNasGetServingSys, nullptr, 0);
            sendQmiReq(s, kPortNas, s->nasNode, s->nasPort, kNasGetSignalInfo, nullptr, 0);
            sendQmiReq(s, kPortNas, s->nasNode, s->nasPort, kNasGetSysSelPref, nullptr, 0);
        }
    }

    if (s->dmsVerifyNs != 0 && nowNs() >= s->dmsVerifyNs) {
        s->dmsVerifyNs = 0;
        if (s->dmsFound) sendQmiReq(s, kPortDms, s->dmsNode, s->dmsPort, kDmsGetOpMode, nullptr, 0);
    }
    if (s->uimVerifyNs != 0 && nowNs() >= s->uimVerifyNs) {
        s->uimVerifyNs = 0;
        if (s->uimFound) sendQmiReq(s, kPortUim, s->uimNode, s->uimPort, kUimGetCardStatus, nullptr, 0);
        if (s->nasFound) sendQmiReq(s, kPortNas, s->nasNode, s->nasPort, kNasGetHomeNet, nullptr, 0);
    }

    if (s->nasFound && s->nasRepollLeft > 0 && nowNs() >= s->nextNasPollNs) {
        s->nasRepollLeft--;
        s->nextNasPollNs = nowNs() + 2500000000ull;
        sendQmiReq(s, kPortNas, s->nasNode, s->nasPort, kNasGetServingSys, nullptr, 0);
        sendQmiReq(s, kPortNas, s->nasNode, s->nasPort, kNasGetSignalInfo, nullptr, 0);
        if (s->nasRepollLeft == 6u || s->nasRepollLeft == 1u) {
            sendQmiReq(s, kPortNas, s->nasNode, s->nasPort, kNasGetHomeNet, nullptr, 0);
            sendQmiReq(s, kPortNas, s->nasNode, s->nasPort, kNasGetRfBandInfo, nullptr, 0);
        }
        if (s->uimFound && (s->uimGw1Idx == 0xffffu || (s->slots[0].cardState == 1u && s->slots[1].cardState == 1u && s->uimGw2Idx == 0xffffu) || (s->slots[0].cardState != 1u && s->slots[1].cardState != 1u))) {
            sendQmiReq(s, kPortUim, s->uimNode, s->uimPort, kUimGetCardStatus, nullptr, 0);
        }
    }
}

// ---- GLINK IPCRTR callbacks ----

static void onIpcrtrState(void *ctx, QcomGlinkChannel *, int up) {
    MpssState *s = reinterpret_cast<MpssState *>(ctx);
    s->ipcrtrUp = (up != 0);
    logf("[mpss] GLINK IPCRTR state=%d\n", up);
    if (up && !s->qrtrStarted) {
        s->qrtrStarted = true;
        if (s->stage < StQrtr) s->stage = StQrtr;
        qcom_qrtr_start(&s->qrtr);
        logf("[mpss] QRTR HELLO sent (local_node=1, RMTFS=14 + SERVLOC=64 + TFTP=4096 registered)\n");
    }
}

static void onIpcrtrRx(void *ctx, QcomGlinkChannel *, const uint8_t *data, uint32_t len) {
    MpssState *s = reinterpret_cast<MpssState *>(ctx);
    if (len >= QCOM_QRTR_HEADER && rd32le(data) == 1u) {
        uint32_t type = rd32le(data + 4u);
        uint32_t srcNode = rd32le(data + 8u);
        uint32_t srcPort = rd32le(data + 12u);
        uint32_t paySz = rd32le(data + 20u);
        if (type == QCOM_QRTR_NEW_LOOKUP && paySz >= 20u && len >= QCOM_QRTR_HEADER + 20u) {
            const uint8_t *pl = data + QCOM_QRTR_HEADER;
            uint32_t svc  = rd32le(pl + 4u);
            uint32_t inst = rd32le(pl + 8u);
            uint32_t nd   = rd32le(pl + 12u);
            uint32_t pt   = rd32le(pl + 16u);
            s->qrtrLookupCnt++;
            logf("[mpss] QRTR NEW_LOOKUP svc=%u(0x%x) inst=0x%x (src=%u:%u target=%u:%u)\n",
                 svc, svc, inst, srcNode, srcPort, nd, pt);
        } else if (type == QCOM_QRTR_DEL_SERVER && paySz >= 20u && len >= QCOM_QRTR_HEADER + 20u) {
            const uint8_t *pl = data + QCOM_QRTR_HEADER;
            logf("[mpss] QRTR DEL_SERVER svc=%u(0x%x) inst=0x%x\n", rd32le(pl + 4u), rd32le(pl + 4u), rd32le(pl + 8u));
        } else if (type == QCOM_QRTR_BYE || type == QCOM_QRTR_EXIT) {
            logf("[mpss] QRTR CTRL type=%u from %u:%u\n", type, srcNode, srcPort);
        }
    }
    if (len >= QCOM_QRTR_HEADER && rd32le(data) == 1u) {
        uint32_t rxType = rd32le(data + 4u);
        uint32_t rxConfirm = rd32le(data + 16u);
        uint32_t rxPaySz = rd32le(data + 20u);
        uint32_t rxDstPort = rd32le(data + 28u);
        if (rxType == QCOM_QRTR_DATA && rxDstPort >= 0x4000u && rxDstPort < 0x4100u) {
            if (rxConfirm != 0u) {
                mpssQmuxSendCtrl(s, QCOM_QRTR_RESUME_TX, s->qrtr.local_node, rxDstPort);
                s->qrtr.resumes_sent++;
            }
            if (rxPaySz > 0u && rxPaySz <= len - QCOM_QRTR_HEADER) {
                if (rxDstPort>=kWatch457 && rxDstPort<kWatch457+2u) {
                    receive457(s,rxDstPort-kWatch457,rd32le(data+8u),rd32le(data+12u),
                               data+QCOM_QRTR_HEADER,rxPaySz);
                } else {
                    peridot_baseband_qmux_rx(rxDstPort, data + QCOM_QRTR_HEADER, rxPaySz);
                }
            }
            return;
        }
    }
    qcom_qrtr_receive(&s->qrtr, data, len);
    checkRemoteServices(s);
}

// ---- SMP2P & GLINK servicing ----

static void readCrashReason(MpssState *s) {
    uint32_t sz = 0;
    volatile uint8_t *p = peridot_qcom_smem_find_global(kItemCrash, &sz);
    if (!p || sz == 0) return;
    uint32_t n = (sz < sizeof(s->crashMsg) - 1u) ? sz : (sizeof(s->crashMsg) - 1u);
    for (uint32_t i = 0; i < n; ++i) {
        uint8_t c = p[i];
        if (c == 0) { n = i; break; }
        s->crashMsg[i] = (c >= 0x20u && c <= 0x7eu) ? (char)c : ' ';
    }
    s->crashMsg[n] = '\0';
    logf("[mpss] CRASH_REASON(421): '%s'\n", s->crashMsg);
}

static void serviceSmp2p(MpssState *s) {
    if (!s->smp2p.in) {
        uint32_t sz = 0;
        volatile uint8_t *in = peridot_qcom_smem_find(kRemotePid, kItemSmp2pIn, &sz);
        if (in && qcom_smp2p_check_in(reinterpret_cast<const volatile uint32_t *>(in), 0u, kRemotePid) == 0) {
            s->smp2p.in = reinterpret_cast<volatile uint32_t *>(in);
        }
    }
    if (!s->smp2p.in) return;
    if (s->smp2pSlaveIdx < 0) {
        s->smp2pSlaveIdx = qcom_smp2p_find_in(&s->smp2p, "slave-kernel");
    }
    if (s->smp2pIpaInIdx < 0) {
        s->smp2pIpaInIdx = qcom_smp2p_find_in(&s->smp2p, "ipa");
    }
    if (s->smp2pIpaInIdx >= 0) {
        uint32_t iv = qcom_smp2p_in_value(&s->smp2p, s->smp2pIpaInIdx);
        if (iv != s->smp2pIpaIn) {
            logf("[mpss] SMP2P ipa-in: 0x%x -> 0x%x\n", s->smp2pIpaIn, iv);
            s->smp2pIpaIn = iv;
        }
    }
    if (s->smp2pSlaveIdx >= 0) {
        uint32_t v = qcom_smp2p_in_value(&s->smp2p, s->smp2pSlaveIdx);
        uint32_t prev = s->smp2pSlave;
        if (v != prev) {
            s->smp2pSlave = v;
            logf("[mpss] SMP2P slave-kernel: 0x%x -> 0x%x\n", prev, v);
            if ((v & kFatalBit) && !(prev & kFatalBit)) {
                readCrashReason(s);
            }
            if ((v & kHandoverBit) && s->railsHeld) {
                setProxyRails(s, false);
                logf("[mpss] SMP2P handover -> released proxy rails\n");
            }
            if ((v & kReadyBit) && s->stage < StReady) {
                s->stage = StReady;
            }
        }
    }
}

static void serviceGlink(MpssState *s) {
    if (!s->glinkStarted) return;
    if (!s->glink.rx.data) {
        uint32_t sz = 0;
        if (volatile uint8_t *rx = peridot_qcom_smem_find(kRemotePid, kItemGlinkRx, &sz)) {
            qcom_glink_set_rx(&s->glink, rx, sz);
            logf("[mpss] GLINK RX FIFO attached (%u B)\n", sz);
        }
    }
    qcom_glink_poll(&s->glink);
    pumpIpcrtrTx(s);
    if (s->glink.version_agreed && s->stage < StGlink) {
        s->stage = StGlink;
        logf("[mpss] GLINK version agreed\n");
    }
}

[[maybe_unused]] static void dumpCommCenterCrash(void);

static void setupGlinkAndQrtr(MpssState *s) {
    if (s->glinkStarted) return;
    peridot_qcom_smem_alloc(kRemotePid, kItemGlinkDesc, 32u);
    peridot_qcom_smem_alloc(kRemotePid, kItemGlinkTx, kGlinkFifoSz);
    uint32_t descSz = 0, txSz = 0;
    volatile uint8_t *desc = peridot_qcom_smem_find(kRemotePid, kItemGlinkDesc, &descSz);
    volatile uint8_t *txf  = peridot_qcom_smem_find(kRemotePid, kItemGlinkTx, &txSz);
    if (!desc || !txf || descSz < 32u || txSz < kGlinkFifoSz) {
        logf("[mpss] GLINK SMEM setup failed desc=%p(%u) tx=%p(%u)\n", desc, descSz, txf, txSz);
        return;
    }
    volatile uint32_t *d = reinterpret_cast<volatile uint32_t *>(desc);
    const QcomGlinkFifo tx = { &d[1], &d[0], txf, txSz };
    const QcomGlinkFifo rx = { &d[3], &d[2], nullptr, 0 };
    qcom_glink_init(&s->glink, tx, rx, kickGlink, s);
    s->ipcrtrStorage = static_cast<uint8_t *>(IOMallocData(kIpcrtrIntentSz * kIpcrtrIntentCnt));
    s->txQueue = static_cast<TxMsg *>(IOMallocData(sizeof(TxMsg) * kTxQueueSlots));
    if (!s->ipcrtrStorage || !s->txQueue) return;
    bzero(s->txQueue, sizeof(TxMsg) * kTxQueueSlots);

    qcom_qrtr_init(&s->qrtr, 1u, qrtrSendCb, s);
    qcom_qrtr_add_service(&s->qrtr, QCOM_SERVLOC_SERVICE, QCOM_SERVLOC_INSTANCE, kPortServloc, onServlocRx, s);
    qcom_qrtr_add_service(&s->qrtr, kQmiSvcRmtfs, 1u, kPortRmtfs, onRmtfsRx, s);
    qcom_qrtr_add_service(&s->qrtr, kQrtrSvcTftp, 1u, kPortTftp, onTftpRx, s);
    qcom_qrtr_add_service(&s->qrtr, kQmiSvcIpa, 0x0101u, kPortIpaSrv, onIpaSrvRx, s);
    qcom_qrtr_add_service(&s->qrtr, 0u, 0u, kPortDms, onDmsRx, s);
    qcom_qrtr_add_service(&s->qrtr, 0u, 0u, kPortUim, onUimRx, s);
    qcom_qrtr_add_service(&s->qrtr, 0u, 0u, kPortNas, onNasRx, s);
    qcom_qrtr_add_service(&s->qrtr, 0u, 0u, kPortDataCli, onDataCliRx, s);

    static const QcomGlinkClient kIpcrtrClient = { onIpcrtrState, onIpcrtrRx };
    s->ipcrtrCh = qcom_glink_channel(&s->glink, "IPCRTR", kIpcrtrIntentSz, kIpcrtrIntentCnt,
                                     s->ipcrtrStorage, &kIpcrtrClient, s, 0);
    s->glinkStarted = true;
    serviceGlink(s);
    logf("[mpss] GLINK started (SMEM tx=%uB, awaiting MPSS version/IPCRTR)\n", txSz);
}

static void handleOnlineTrigger(MpssState *s) {
    if (!s->dmsFound) {
        logf("[mpss] manual ONLINE skipped: DMS not yet discovered\n");
        return;
    }
    logf("[mpss] manual trigger (cur op_mode=%d ofr=0x%04x): probing DMS/UIM/NAS/PDC\n",
         s->dmsOpMode, (unsigned)s->dmsOfflineReason);
    sendQmiReq(s, kPortDms, s->dmsNode, s->dmsPort, kDmsGetOpMode, nullptr, 0);
    if (s->dmsOpMode == 3) {
        uint8_t lpmTlv[8];
        uint8_t lpmVal = 1u;
        uint32_t llen = qmiAddTlv(lpmTlv, 0u, sizeof(lpmTlv), 0x01u, &lpmVal, 1u);
        logf("[mpss] manual trigger: OFFLINE -> trying LPM(1) then ONLINE(0)\n");
        sendQmiReq(s, kPortDms, s->dmsNode, s->dmsPort, kDmsSetOpMode, lpmTlv, (uint16_t)llen);
        pumpIpcrtrTx(s);
        IOSleep(150);
    }
    uint8_t modeTlv[8];
    uint8_t modeVal = 0u;
    uint32_t mlen = qmiAddTlv(modeTlv, 0u, sizeof(modeTlv), 0x01u, &modeVal, 1u);
    sendQmiReq(s, kPortDms, s->dmsNode, s->dmsPort, kDmsSetOpMode, modeTlv, (uint16_t)mlen);
    if (s->uimFound) {
        s->iccidQueried[0] = false;
        s->iccidQueried[1] = false;
        if (s->uimGw1Idx == 0xffffu) { s->usimActSent = false; s->usimActSentSlot[0] = false; }
        if (s->uimGw2Idx == 0xffffu) s->usimActSentSlot[1] = false;
        sendQmiReq(s, kPortUim, s->uimNode, s->uimPort, kUimGetCardStatus, nullptr, 0);
    }
    if (s->nasFound) {
        s->nasRepollLeft = 6u;
        s->nextNasPollNs = nowNs() + 2000000000ull;
        sendQmiReq(s, kPortNas, s->nasNode, s->nasPort, kNasGetServingSys, nullptr, 0);
        sendQmiReq(s, kPortNas, s->nasNode, s->nasPort, kNasGetSignalInfo, nullptr, 0);
        sendQmiReq(s, kPortNas, s->nasNode, s->nasPort, kNasGetRfBandInfo, nullptr, 0);
    }
    if (s->wdsFound) {
        if (!s->wdsConnected) {
            s->wdsDialSent = true;
            if (s->ipaQmiReady && !s->dpmDone) sendDpmOpenPort(s);
            else if (s->ipaQmiReady && !s->wdaReady) {
                if (!s->wdaGetSent) sendWdaGetDataFormat(s);
            } else startWdsDial(s, "manual-5");
        } else {
            if (s->wdsIpv4 != 0u && s->ipaQmiReady) {
                s->pingRemain = 0u;
                s->pingNextNs = 0ull;
            }
            uint8_t stlv[8];
            uint8_t mask[4];
            wr32le(mask, 0x00003fffu);
            uint32_t soff = qmiAddTlv(stlv, 0u, sizeof(stlv), 0x10u, mask, 4u);
            sendQmiReq(s, kPortWds, s->wdsNode, s->wdsPort, kWdsGetCurSettings, stlv, (uint16_t)soff,&s->settingsTxn454);
        }
    }
}

static void doStep3HypAssign(MpssState *s);

// ---- Step 1: hyp_assign + QMP + RPMh + modem_dtb (PAS=38) ----

static void doStep1Dtb(MpssState *s) {
    if (s->step1Done) {
        logf("[mpss] STEP1(DTB) already done (stg=%u)\n", s->stage);
        return;
    }
    uint64_t t0 = nowNs();
    logf("[mpss] === STEP 1 START: hyp_assign + QMP + RPMh(cx+mx) + modem_dtb(PAS=38) ===\n");
    // IMEM probe removed in f400
    probeModemFwBOnce();
    if (!s->step3Done) doStep3HypAssign(s);

    ModemFwFs *fs = static_cast<ModemFwFs *>(IOMallocData(sizeof(ModemFwFs)));
    MpssImage *dtbImg = static_cast<MpssImage *>(IOMallocData(sizeof(MpssImage)));
    if (!fs || !dtbImg) {
        if (fs) IOFreeData(fs, sizeof(ModemFwFs));
        if (dtbImg) IOFreeData(dtbImg, sizeof(MpssImage));
        s->err = -12;
        return;
    }
    bzero(fs, sizeof(*fs));
    if (!mountModemFwFs(fs)) {
        logf("[mpss] STEP1 FAIL mount modemfirmware_a/b\n");
        s->err = -20;
        IOFreeData(dtbImg, sizeof(MpssImage)); IOFreeData(fs, sizeof(ModemFwFs));
        return;
    }
    int rcDtb = openMpssImage(fs, "modem_dtb", dtbImg);
    if (rcDtb != 0) {
        logf("[mpss] STEP1 FAIL open modem_dtb rc=%d\n", rcDtb);
        s->err = -21;
        IOFreeData(dtbImg, sizeof(MpssImage)); IOFreeData(fs, sizeof(ModemFwFs));
        return;
    }

    int qmpRc = peridot_qcom_qmp_send("{class: image, res: load_state, name: modem, val: on}");
    logf("[mpss] STEP1 QMP load_state(modem=on) rc=%d\n", qmpRc);
    s->stage = StLoadState;

    if (loadProxyRails(s)) {
        int railRc = setProxyRails(s, true);
        logf("[mpss] STEP1 RPMh proxy rails(cx+mx) on rc=%d\n", railRc);
    }
    s->stage = StRails;

    ScmRes sup38 = scmCallRaw(QCOM_SCM_SVC_PIL, QCOM_SCM_PAS_IS_SUPPORTED,
                              qcom_scm_args(1, 0, 0, 0), kPasMpssDtb, 0, 0, 0);
    ScmRes sup4  = scmCallRaw(QCOM_SCM_SVC_PIL, QCOM_SCM_PAS_IS_SUPPORTED,
                              qcom_scm_args(1, 0, 0, 0), kPasMpss, 0, 0, 0);
    logf("[mpss] STEP1 PAS_IS_SUPPORTED: pas38=(x0=%lld x1=%lld) pas4=(x0=%lld x1=%lld)\n",
         sup38.x0, sup38.x1, sup4.x0, sup4.x1);

    int rc = authenticateHeader(dtbImg, kPasMpssDtb, kDtbBase, "modem_dtb");
    logf("[mpss] STEP1 dtb authenticateHeader(38) rc=%d\n", rc);
    if (!rc) rc = loadSegments(dtbImg, kDtbBase, kDtbSize);
    if (!rc) {
        ScmRes ar = scmCallRaw(QCOM_SCM_SVC_PIL, QCOM_SCM_PAS_AUTH_AND_RESET,
                               qcom_scm_args(1, 0, 0, 0), kPasMpssDtb, 0, 0, 0);
        if (!scmOk(ar)) {
            logf("[mpss] STEP1 PAS_AUTH_AND_RESET(dtb=38) err x0=%lld x1=%lld\n", ar.x0, ar.x1);
            rc = -41;
        }
    }
    releaseImage(dtbImg);
    IOFreeData(dtbImg, sizeof(MpssImage));
    IOFreeData(fs, sizeof(ModemFwFs));
    if (rc != 0) {
        s->err = rc;
        logf("[mpss] === STEP 1 FAIL rc=%d ===\n", rc);
        return;
    }
    // Read-only scan cmd-db for IPA clock/BCM resource names (NO IPA PAS/MMIO before clock enable!)
    {
        Window cmdDb = {};
        if (mapWindow(cmdDb, kCmdDbBase, kCmdDbSize, kIOMapInhibitCache)) {
            uint8_t *copy = static_cast<uint8_t *>(IOMallocData(kCmdDbSize));
            if (copy) {
                for (uint32_t o = 0; o < kCmdDbSize; o += 4u) {
                    uint32_t v = *reinterpret_cast<const volatile uint32_t *>(cmdDb.va + o);
                    memcpy(copy + o, &v, 4u);
                }
                static const char *const kIpaCands[] = {
                    "ipa", "ipa0", "ipaclk", "ipa_clk", "IP0", "CN0", "SH0", "MC0", "ACV", "CE0", "alc", "xo", nullptr
                };
                char foundList[200];
                uint32_t flen = 0;
                foundList[0] = '\0';
                for (unsigned k = 0; kIpaCands[k]; ++k) {
                    QcomRpmhResource r = {};
                    if (qcom_cmd_db_find(copy, kCmdDbSize, kIpaCands[k], &r) == QcomRpmhOk) {
                        int an = mpss_snprintf(foundList + flen, sizeof(foundList) - flen, "%s%s=0x%x",
                                               flen ? " " : "", kIpaCands[k], r.address);
                        if (an > 0) flen += (uint32_t)an;
                    }
                }
                logf("[mpss] cmd-db IPA/BCM probe: %s\n", flen ? foundList : "(none)");
                IOFreeData(copy, kCmdDbSize);
            }
            unmapWindow(cmdDb);
        }
        s->ipaFwRc = 0; // deferred until IPA clock/BCM enabled in f407
    }

    s->stage = StDtb;
    s->step1Done = true;
    uint32_t ms = (uint32_t)((nowNs() - t0) / 1000000ull);
    logf("[mpss] === STEP 1 PASS (%u ms): QMP + RPMh + modem_dtb(38) OK! (ipaFwRc=%d) ===\n", ms, s->ipaFwRc);
}

// ---- Step 2: modem (PAS=4) INIT_IMAGE + MEM_SETUP + 4MB-window segment preload ----

static void doStep2ModemLoad(MpssState *s) {
    if (s->step2Done) {
        logf("[mpss] STEP2(ModemLoad) already done (stg=%u)\n", s->stage);
        return;
    }
    if (!s->railsHeld) {
        int qmpRc = peridot_qcom_qmp_send("{class: image, res: load_state, name: modem, val: on}");
        logf("[mpss] STEP2 ensure QMP load_state(modem=on) rc=%d\n", qmpRc);
        if (loadProxyRails(s)) {
            int railRc = setProxyRails(s, true);
            logf("[mpss] STEP2 ensure RPMh proxy rails(cx+mx) on rc=%d\n", railRc);
        }
    }
    uint64_t t0 = nowNs();
    logf("[mpss] === STEP 2 START (step1=%u): modem(PAS=4) INIT + MEM_SETUP + 205MB preload ===\n",
         s->step1Done ? 1u : 0u);

    ModemFwFs *fs = static_cast<ModemFwFs *>(IOMallocData(sizeof(ModemFwFs)));
    MpssImage *mpssImg = static_cast<MpssImage *>(IOMallocData(sizeof(MpssImage)));
    if (!fs || !mpssImg) {
        if (fs) IOFreeData(fs, sizeof(ModemFwFs));
        if (mpssImg) IOFreeData(mpssImg, sizeof(MpssImage));
        s->err = -12;
        return;
    }
    bzero(fs, sizeof(*fs));
    if (!mountModemFwFs(fs) || openMpssImage(fs, "modem", mpssImg) != 0) {
        logf("[mpss] STEP2 FAIL open modem\n");
        s->err = -21;
        IOFreeData(mpssImg, sizeof(MpssImage)); IOFreeData(fs, sizeof(ModemFwFs));
        return;
    }

    int rc = authenticateHeader(mpssImg, kPasMpss, kMpssBase, "modem");
    logf("[mpss] STEP2 modem authenticateHeader(4) rc=%d\n", rc);
    if (!rc) rc = loadSegments(mpssImg, kMpssBase, kMpssSize);
    if (rc != 0) {
        releaseImage(mpssImg);
        IOFreeData(mpssImg, sizeof(MpssImage)); IOFreeData(fs, sizeof(ModemFwFs));
        s->err = rc;
        logf("[mpss] === STEP 2 FAIL rc=%d ===\n", rc);
        return;
    }

    s->mpssMetaHold = mpssImg->meta;
    mpssImg->meta = nullptr;
    IOFreeData(mpssImg, sizeof(MpssImage));
    IOFreeData(fs, sizeof(ModemFwFs));

    s->stage = StLoaded;
    s->step2Done = true;
    uint32_t ms = (uint32_t)((nowNs() - t0) / 1000000ull);
    logf("[mpss] === STEP 2 PASS (%u ms): modem(4) 38 segs preloaded into 0x8bc00000! ===\n", ms);
}

// ---- Step 3: hyp_assign RMTFS(4MB shared) + DSM(55MB MSS_MSA) ----

static inline uint32_t bcmTcsCmd(uint32_t commit, uint32_t valid, uint32_t x, uint32_t y) {
    return ((commit & 1u) << 30) | ((valid & 1u) << 29) | ((x & 0x3fffu) << 14) | (y & 0x3fffu);
}

static void doIpaBringupTest(MpssState *s) {
    if (s->ipaBringupDone) {
        logf("[mpss] IPA bringup already done (rc=%d hwVer=0x%x)\n", s->ipaFwRc, s->ipaHwVer);
        return;
    }
    logf("[mpss] === IPA BRINGUP START: RPMh BCM(IP0/CN0/SH0/MC0) + ipa_fws(PAS=15) ===\n");

    // 1. Vote RPMh BCM clocks/interconnects: IP0 (IPA core clk + ipa_to_llcc), CN0, SH0, MC0
    {
        Window cmdDb = {};
        if (mapWindow(cmdDb, kCmdDbBase, kCmdDbSize, kIOMapInhibitCache)) {
            uint8_t *copy = static_cast<uint8_t *>(IOMallocData(kCmdDbSize));
            if (copy) {
                for (uint32_t o = 0; o < kCmdDbSize; o += 4u) {
                    uint32_t v = *reinterpret_cast<const volatile uint32_t *>(cmdDb.va + o);
                    memcpy(copy + o, &v, 4u);
                }
                static const char *const kBcNames[4] = { "MC0", "SH0", "CN0", "IP0" };
                uint32_t addrs[4] = {};
                uint32_t vals[4] = {};
                unsigned cnt = 0;
                for (unsigned i = 0; i < 4u; ++i) {
                    QcomRpmhResource r = {};
                    if (qcom_cmd_db_find(copy, kCmdDbSize, kBcNames[i], &r) == QcomRpmhOk) {
                        addrs[cnt] = r.address;
                        // commit=1 on last command of VCD or every cmd; valid=1, x=0x200, y=0x200
                        vals[cnt] = bcmTcsCmd(1u, 1u, 0x200u, 0x200u);
                        logf("[mpss] IPA BCM vote %s(0x%x) = 0x%08x\n", kBcNames[i], addrs[cnt], vals[cnt]);
                        cnt++;
                    }
                }
                IOFreeData(copy, kCmdDbSize);
                if (cnt > 0) {
                    int brc = peridot_qcom_rpmh_send(addrs, vals, cnt);
                    logf("[mpss] IPA RPMh BCM send(%u) rc=%d\n", cnt, brc);
                }
            }
            unmapWindow(cmdDb);
        }
        IOSleep(10);
    }

    // 2. Check PAS_IS_SUPPORTED(15) & load/authenticate ipa_fws from modem_a
    ScmRes sup15 = scmCallRaw(QCOM_SCM_SVC_PIL, QCOM_SCM_PAS_IS_SUPPORTED,
                              qcom_scm_args(1, 0, 0, 0), kPasIpaFws, 0, 0, 0);
    logf("[mpss] IPA PAS_IS_SUPPORTED(15): x0=%lld x1=%lld\n", sup15.x0, sup15.x1);

    ModemFwFs *mfs = static_cast<ModemFwFs *>(IOMallocData(sizeof(ModemFwFs)));
    MpssImage *ipaImg = static_cast<MpssImage *>(IOMallocData(sizeof(MpssImage)));
    int irc = -12;
    if (mfs && ipaImg) {
        bzero(mfs, sizeof(*mfs));
        if (mountModemFwPart(mfs, "modem_a") || mountModemFwPart(mfs, "modem_b")) {
            irc = openMpssImage(mfs, "ipa_fws", ipaImg);
            logf("[mpss] IPA openMpssImage(ipa_fws) rc=%d segs=%u span=0x%llx\n",
                 irc, (irc == 0) ? ipaImg->mdt.count : 0u, (irc == 0) ? qcom_mdt_span(&ipaImg->mdt) : 0ull);
            if (irc == 0) {
                uint64_t ipaBase = kIpaGsiBase, ipaSz = kIpaGsiSize;
                irc = authenticateHeader(ipaImg, kPasIpaFws, ipaBase, "ipa_fws");
                if (irc != 0) {
                    logf("[mpss] IPA auth @ 0x%llx rc=%d, retrying @ 0x%llx\n", ipaBase, irc, kIpaFwBase);
                    releaseImage(ipaImg);
                    ipaBase = kIpaFwBase; ipaSz = kIpaFwSize;
                    irc = authenticateHeader(ipaImg, kPasIpaFws, ipaBase, "ipa_fws");
                }
                if (irc == 0) irc = loadSegments(ipaImg, ipaBase, ipaSz);
                if (irc == 0) {
                    ScmRes ar = scmCallRaw(QCOM_SCM_SVC_PIL, QCOM_SCM_PAS_AUTH_AND_RESET,
                                           qcom_scm_args(1, 0, 0, 0), kPasIpaFws, 0, 0, 0);
                    if (!scmOk(ar)) {
                        logf("[mpss] IPA PAS_AUTH_AND_RESET(15) err x0=%lld x1=%lld\n", ar.x0, ar.x1);
                        irc = -45;
                    } else {
                        logf("[mpss] *** IPA PAS_AUTH_AND_RESET(15, base=0x%llx) PASS!! ***\n", ipaBase);
                    }
                }
                releaseImage(ipaImg);
            }
        } else {
            irc = -20;
            logf("[mpss] IPA mount modem_a/b failed\n");
        }
    }
    s->ipaFwRc = irc;
    if (ipaImg) IOFreeData(ipaImg, sizeof(MpssImage));
    if (mfs) IOFreeData(mfs, sizeof(ModemFwFs));

    // 3. Only if PAS(15) succeeded, run full IPA v5.5 + Apps SMMU + GSI + Tables + QMI_IPA handshake!
    if (irc == 0) {
        int iInitRc = peridot_ipa_init(logf, &s->ipaMemOffset, &s->ipaMemSize);
        logf("[mpss] peridot_ipa_init rc=%d memOff=0x%x memSz=0x%x\n",
             iInitRc, s->ipaMemOffset, s->ipaMemSize);
        if (iInitRc == 0) {
            peridot_ipa_set_irq_wake(onIpaIrqWake, nullptr);
            s->ipaHwReady = true;
            s->ipaHwVer = 0x55u;
            if (s->ipaModemFound) {
                sendIpaInitDriver(s);
            } else {
                logf("[mpss] WARN: QMI_IPA modem svc(0x31/0x201) not yet discovered; will send on arrival\n");
            }
        } else {
            s->ipaFwRc = iInitRc;
        }
    }
    s->ipaBringupDone = true;
    logf("[mpss] === IPA BRINGUP DONE (rc=%d hwReady=%u qmi=%u) ===\n",
         s->ipaFwRc, s->ipaHwReady ? 1u : 0u, s->ipaQmiReady ? 1u : 0u);
}

static void doStep3HypAssign(MpssState *s) {
    if (s->step3Done) {
        if (s->step1Done) {
            doIpaBringupTest(s);
            return;
        }
        logf("[mpss] STEP3(HypAssign) already done (assign=%d/%d)\n", s->dsmAssignRc, s->rmtfsAssignRc);
        return;
    }
    logf("[mpss] === STEP 3 START: hyp_assign RMTFS(4MB) + DSM(55MB) ===\n");
    const uint32_t srcHlos[1] = { QCOM_SCM_VMID_HLOS };

    if (s->rmtfsPhys != 0) {
        const ScmVmPerm dstShared[2] = {
            { QCOM_SCM_VMID_HLOS,    QCOM_SCM_PERM_RW },
            { QCOM_SCM_VMID_MSS_MSA, QCOM_SCM_PERM_RW },
        };
        s->rmtfsAssignRc = scmAssignMem(s->rmtfsPhys, kRmtfsBufSize, srcHlos, 1u, dstShared, 2u);
        logf("[mpss] STEP3 RMTFS hyp_assign(0x%llx, 4MB -> HLOS+MSS_MSA) rc=%d\n", s->rmtfsPhys, s->rmtfsAssignRc);
    } else {
        s->rmtfsAssignRc = -12;
        logf("[mpss] STEP3 WARN: rmtfsPhys == 0\n");
    }

    const ScmVmPerm dstMssOnly[1] = { { QCOM_SCM_VMID_MSS_MSA, QCOM_SCM_PERM_RW } };
    s->dsmAssignRc = scmAssignMem(kDsmBase, kDsmSize, srcHlos, 1u, dstMssOnly, 1u);
    logf("[mpss] STEP3 DSM hyp_assign(0x%llx, 55MB -> MSS_MSA) rc=%d\n", kDsmBase, s->dsmAssignRc);

    s->step3Done = true;
    logf("[mpss] === STEP 3 DONE: dsm=%d rmtfs=%d ===\n", s->dsmAssignRc, s->rmtfsAssignRc);
}

// ---- Step 4: Ignite MPSS PAS_AUTH_AND_RESET(4) ----

static void doStep4Ignite(MpssState *s) {
    if (s->step4Done) {
        logf("[mpss] STEP4(Ignite) already done (stg=%u)\n", s->stage);
        return;
    }
    if (!s->step1Done) {
        doStep1Dtb(s);
        if (!s->step1Done) return;
    }
    if (!s->step2Done) {
        doStep2ModemLoad(s);
        if (!s->step2Done) return;
    }
    logf("[mpss] === STEP 4 START: PAS_AUTH_AND_RESET(modem=4) ===\n");
    uint64_t t0 = nowNs();
    ScmRes arMpss = scmCallRaw(QCOM_SCM_SVC_PIL, QCOM_SCM_PAS_AUTH_AND_RESET,
                               qcom_scm_args(1, 0, 0, 0), kPasMpss, 0, 0, 0);
    if (s->mpssMetaHold) {
        s->mpssMetaHold->complete();
        s->mpssMetaHold->release();
        s->mpssMetaHold = nullptr;
    }
    if (!scmOk(arMpss)) {
        logf("[mpss] STEP4 FAIL PAS_AUTH_AND_RESET(4) x0=%lld x1=%lld\n", arMpss.x0, arMpss.x1);
        s->err = -42;
        return;
    }
    s->stage = StStarted;
    s->step4Done = true;
    s->bootMs = (uint32_t)((nowNs() - t0) / 1000000ull);
    logf("[mpss] === STEP 4 PASS: MPSS PAS_AUTH_AND_RESET(4) OK (%u ms)! Awaiting SMP2P/GLINK/RMTFS/QMI ===\n", s->bootMs);
}

// ---- Main MPSS Bring-up & Service Thread (Safe ARMED mode at boot!) ----

static void scrubIccidCache471(MpssState *s, bool forceAttempt);

static void mpssThread(void *, wait_result_t) {
    MpssState *s = gMpss;

    peridot_qcom_wait_wpss_done(20000u);
    IOSleep(1500);

    if (!peridot_qcom_bus_ensure()) {
        s->err = -10;
        logf("[mpss] FAIL peridot_qcom_bus_ensure\n");
        return;
    }
    s->stage = StBusReady;
    logf("[mpss] PERIDOT_F394_MPSS_BRINGUP (f397 ARMED safe boot (fixed SMC resume)) start\n");

    // 1. Read-only EFS partition survey + SMEM survey
    initRmtfsParts(s);
    {
        uint32_t smemSz = 0;
        volatile uint8_t *smemBase = peridot_qcom_smem_base(&smemSz);
        QcomSmem smem = { smemBase, smemSz };
        QcomSmemPartition part = {};
        if (qcom_smem_partition(&smem, QCOM_SMEM_HOST_APPS, kRemotePid, &part) == QcomSmemOk) {
            s->smemSurvey |= (1u << 8);
            const uint16_t ids[5] = { kItemSmp2pIn, kItemSmp2pOut, kItemGlinkDesc, kItemGlinkTx, kItemGlinkRx };
            for (unsigned i = 0; i < 5u; ++i) {
                if (peridot_qcom_smem_find(kRemotePid, ids[i], nullptr)) s->smemSurvey |= (1u << i);
            }
        }
        logf("[mpss] SMEM survey(pid=1)=0x%x\n", s->smemSurvey);
    }

    // 2. Read-only verify modemfirmware_a & ELF headers (does NOT write PIL memory or call SCM!)
    {
        ModemFwFs *fs = static_cast<ModemFwFs *>(IOMallocData(sizeof(ModemFwFs)));
        MpssImage *dtbImg = static_cast<MpssImage *>(IOMallocData(sizeof(MpssImage)));
        MpssImage *mpssImg = static_cast<MpssImage *>(IOMallocData(sizeof(MpssImage)));
        if (fs && dtbImg && mpssImg) {
            bzero(fs, sizeof(*fs));
            bool mounted = false;
            for (unsigned retry = 0; retry < 6u; ++retry) {
                if (mountModemFwFs(fs)) { mounted = true; break; }
                IOSleep(400);
            }
            if (mounted) {
                int rcDtb = openMpssImage(fs, "modem_dtb", dtbImg);
                int rcMod = openMpssImage(fs, "modem", mpssImg);
                if (rcDtb == 0 && rcMod == 0) {
                    s->stage = StFirmware;
                    logf("[mpss] FW verified RO: dtb=%lluB(span=0x%llx) modem=%lluB(segs=%u span=0x%llx)\n",
                         dtbImg->fileSize, qcom_mdt_span(&dtbImg->mdt),
                         mpssImg->fileSize, mpssImg->mdt.count, qcom_mdt_span(&mpssImg->mdt));
                } else {
                    logf("[mpss] FW RO parse err dtb=%d modem=%d\n", rcDtb, rcMod);
                }
            } else {
                logf("[mpss] WARN: mount modemfirmware_a/b failed during ARMED check\n");
            }
        }
        if (mpssImg) IOFreeData(mpssImg, sizeof(MpssImage));
        if (dtbImg) IOFreeData(dtbImg, sizeof(MpssImage));
        if (fs && fs->mounted) {
            s->modemFwFs = fs;
            logf("[mpss] modemfirmware RO volume retained for tqftpserv (svc=4096)\n");
        } else if (fs) {
            IOFreeData(fs, sizeof(ModemFwFs));
        }
    }

    // 3. Setup SMP2P + IPCC + 64-bit RMTFS 4MB physical buffer + GLINK/QRTR (all 100% safe, no SCM!)
    peridot_qcom_smem_alloc(kRemotePid, kItemSmp2pOut, QCOM_SMP2P_ITEM_BYTES);
    uint32_t outSz = 0;
    volatile uint8_t *smpOut = peridot_qcom_smem_find(kRemotePid, kItemSmp2pOut, &outSz);
    if (smpOut && outSz >= QCOM_SMP2P_ITEM_BYTES) {
        qcom_smp2p_init_out(&s->smp2p, reinterpret_cast<volatile uint32_t *>(smpOut), 0u, kRemotePid);
        s->smp2pStopIdx = qcom_smp2p_add_entry(&s->smp2p, "master-kernel");
        s->smp2pIpaOutIdx = qcom_smp2p_add_entry(&s->smp2p, "ipa");
        s->smp2pSlaveIdx = -1;
        s->smp2pIpaInIdx = -1;
        if (s->stage < StSmp2p) s->stage = StSmp2p;
    }

    peridot_qcom_ipcc_register_mpss(ipccCb, s);
    peridot_qcom_ipcc_enable_mpss();
    if (s->stage < StDoorbells) s->stage = StDoorbells;

    if (mapWindow(s->rmtfsWin, kRmtfsPhys32, kRmtfsBufSize, kIOMapWriteCombineCache)) {
        s->rmtfsPhys = kRmtfsPhys32;
        s->rmtfsVa   = s->rmtfsWin.va;
        volatile uint64_t *z64 = reinterpret_cast<volatile uint64_t *>(s->rmtfsVa);
        for (uint32_t i = 0; i < kRmtfsBufSize / 8u; ++i) z64[i] = 0ull;
        __asm__ volatile("dsb sy" ::: "memory");
        logf("[mpss] RMTFS 4MB phys32=0x%llx va=%p (32-bit low-DRAM WC, ready for hyp_assign)\n", s->rmtfsPhys, s->rmtfsVa);
    } else {
        logf("[mpss] WARN: RMTFS 4MB mapWindow(0x%llx) failed\n", kRmtfsPhys32);
    }

    setupGlinkAndQrtr(s);
    int autoBoot = 1;
    (void)PE_parse_boot_argn("peridot-mpss-auto", &autoBoot, sizeof(autoBoot));
    s->autoBootEnabled = (autoBoot != 0);
    s->autoBootAtNs = nowNs() + 22000000000ull;
    logf("[mpss] ARMED (stg=%u, autoBoot=%u@22s): safe boot complete! Send [1..4]/[q]/[Q]\n",
         s->stage, s->autoBootEnabled ? 1u : 0u);

    // 4. Event loop: service serial steps, auto-boot, SMP2P/GLINK/QRTR/QMI, IPA & BSD en1
    uint64_t igniteNs = 0;
    bool loggedReadyTimeout = false;
    for (;;) {
        uint32_t pollMs = 250u;
        if (s->wdsConnected && s->ipaQmiReady) {
            if (peridot_ipa_irq_active()) {
                pollMs = (!s->bbPciPublished || s->cellDhcpNudgeNs != 0u) ? 50u : 250u;
            } else {
                pollMs = 2u; // fallback polling if GIC SPI 432 attach failed
            }
        } else if (s->step4Done || s->ipaHwReady) {
            pollMs = 20u;
        }
        uint32_t bits = waitEvents(pollMs);
        // Register BSD en1 early (3s after probe) so configd InterfaceNamer sees Preconfigured en1 immediately
        if (!s->cellNetInitDone && nowNs() >= (s->autoBootAtNs - 19000000000ull)) {
            if (peridot_cellnet_init(logf) == 0) {
                peridot_cellnet_set_wake(onCellNetWake, nullptr);
                s->cellNetInitDone = true;
            }
        }
        // Unattended 5G/4G bringup 22s after boot (idempotent if manual [1..4] already ran)
        if (s->autoBootEnabled && !s->autoBootDone && nowNs() >= s->autoBootAtNs) {
            s->autoBootDone = true;
            if (!s->step4Done) {
                logf("[mpss] === AUTO-BRINGUP START (22s post-boot): Step 1 -> 2 -> 3 -> 4 ===\n");
                if (!s->step1Done) doStep1Dtb(s);
                if (s->step1Done && !s->step2Done) doStep2ModemLoad(s);
                if (s->step2Done && !s->step3Done) doStep3HypAssign(s);
                if (s->step3Done && !s->step4Done) {
                    doStep4Ignite(s);
                    if (s->step4Done) { igniteNs = nowNs(); loggedReadyTimeout = false; }
                }
            }
        }
        if (bits & kEvStep1) doStep1Dtb(s);
        if (bits & kEvStep2) doStep2ModemLoad(s);
        if (bits & kEvStep3) doStep3HypAssign(s);
        if (bits & kEvStep4) {
            doStep4Ignite(s);
            if (s->step4Done) { igniteNs = nowNs(); loggedReadyTimeout = false; }
        }
        if (bits & kEvOnlineReq) handleOnlineTrigger(s);

        serviceSmp2p(s);
        serviceGlink(s);
        checkRemoteServices(s);
        peridot_bsp_tick455(nowNs());
        probe455(s,nowNs());
        poll457(s,nowNs());

        // Auto-bringup IPA v5.5 immediately once QMI_IPA (svc=0x31) appears after Step 4
        // so Modem DS subsystem is ready BEFORE any NR<->LTE bearer switch!
        if (s->step4Done && s->ipaModemFound && !s->ipaBringupDone) {
            doIpaBringupTest(s);
        }

        if (s->ipaHwReady) {
            if (s->ipaModemFound && !s->ipaInitDriverSent) {
                sendIpaInitDriver(s);
            }
            if (s->ipaModemReady && !s->ipaQmiReady && s->ipaInitSentNs != 0 &&
                (nowNs() - s->ipaInitSentNs) > 3000000000ull) {
                maybeFinishIpaQmi(s, true);
            }
            if (s->ipaQmiReady && s->dpmFound && !s->dpmSent) {
                sendDpmOpenPort(s);
            }
            if (s->dpmSent && !s->dpmDone && s->dpmSentNs != 0 &&
                (nowNs() - s->dpmSentNs) > 1500000000ull) {
                logf("[mpss] QMI_DPM timeout\n");
                s->dpmDone = true;
                if (s->wdaFound && !s->wdaGetSent) sendWdaGetDataFormat(s);
            }
            if (s->dpmDone && !s->wdaReady && !s->wdaGetSent && s->wdaFound) {
                sendWdaGetDataFormat(s);
            }
            if (s->dpmDone && !s->wdaReady && s->wdaSentNs != 0 &&
                (nowNs() - s->wdaSentNs) > 2000000000ull) {
                logf("[mpss] QMI_WDA timeout -> proceeding\n");
                s->wdaReady = true;
            }
            if (s->ipaQmiReady && s->dpmDone && s->wdaReady && !s->wdsPrepDone &&
                s->wdsFound && ready455(s,current455(s,nowNs()),nowNs())) {
                startWdsDial(s, "auto-ready");
            }
            service454(s);
            if (!s->iccidCacheChecked471) {
                scrubIccidCache471(s, false);
            }
            if (s->pingRemain > 0u && s->wdsConnected && s->wdsIpv4 != 0u && nowNs() >= s->pingNextNs) {
                uint32_t idx = 6u - s->pingRemain;
                uint16_t seq = (uint16_t)(s->pingSent + 1u);
                uint32_t dns1 = (s->wdsDns1 != 0u) ? s->wdsDns1 : 0x72727272u;
                if (idx == 0u)      send5gUdpDns(s, dns1,        (uint16_t)(53100u + seq), seq);
                else if (idx == 1u) send5gUdpDns(s, 0xdf050505u, (uint16_t)(53100u + seq), seq);
                else if (idx == 2u) send5gTcpSyn(s, 0xdf050505u, (uint16_t)(53200u + seq), 443u, seq);
                else if (idx == 3u) send5gTcpSyn(s, 0x72727272u, (uint16_t)(53200u + seq), 53u,  seq);
                else if (idx == 4u) send5gIcmpPing(s, 0xdf050505u, seq);
                else                send5gIcmpPing(s, 0x72727272u, seq);
                s->pingRemain--;
                s->pingNextNs = nowNs() + 350000000ull;
                if (s->pingRemain == 0u) s->diagAfterPingNs = nowNs() + 1800000000ull;
            }
            if (s->diagAfterPingNs != 0u && nowNs() >= s->diagAfterPingNs) {
                s->diagAfterPingNs = 0u;
                peridot_ipa_dump_diag();
                if (s->wdsFound && s->wdsConnected) {
                    uint8_t ptlv[8]; uint8_t m32[4];
                    wr32le(m32, 0x000003ffu);
                    uint32_t poff = qmiAddTlv(ptlv, 0u, sizeof(ptlv), 0x01u, m32, 4u);
                    sendQmiReq(s, kPortWds, s->wdsNode, s->wdsPort, kWdsGetPktStats, ptlv, (uint16_t)poff);
                    sendQmiReq(s, kPortWds, s->wdsNode, s->wdsPort, kWdsGetPktSrvcSt, nullptr, 0);
                    sendQmiReq(s, kPortWds, s->wdsNode, s->wdsPort, kWdsGetDataBearer, nullptr, 0);
                }
                if (s->diagSecondNs == 0u) s->diagSecondNs = nowNs() + 4000000000ull;
            }
            if (s->diagSecondNs != 0u && nowNs() >= s->diagSecondNs) {
                s->diagSecondNs = 0u;
                peridot_ipa_dump_diag();
                if (s->wdsFound && s->wdsConnected) {
                    uint8_t ptlv[8]; uint8_t m32[4]; wr32le(m32, 0x000003ffu);
                    uint32_t poff = qmiAddTlv(ptlv, 0u, sizeof(ptlv), 0x01u, m32, 4u);
                    sendQmiReq(s, kPortWds, s->wdsNode, s->wdsPort, kWdsGetPktStats, ptlv, (uint16_t)poff);
                }
            }
            peridot_cellnet_poll_local();
            peridot_ipa_poll(onIpaRxIpv4, s);
            if (s->dmsFound && s->nasFound && s->uimFound && !s->bbPciPublished) {
                uint32_t agxOp = (&native_adreno_metal_diag)
                    ? __atomic_load_n(&native_adreno_metal_diag.opens, __ATOMIC_RELAXED) : 0u;
                uint32_t agxCl = (&native_adreno_metal_diag)
                    ? __atomic_load_n(&native_adreno_metal_diag.calls, __ATOMIC_RELAXED) : 0u;
                if (agxOp >= 2u) {
                    if (!s->iccidCacheChecked471) {
                        scrubIccidCache471(s, true);
                    }
                    s->bbPciPublished = true;
                    int prc = peridot_baseband_publish_pci();
                    logf("[mpss] F429 Home Screen detected (AGX op=%u cl=%u) -> late-published ApplePPM + AppleBasebandPCIControl + qmux1/qmux2 rc=%d\n",
                         agxOp, agxCl, prc);
                }
            }
            if (!s->ccCrashDumped && s->wdsConnected && s->cellNetUp) {
                s->ccCrashDumped = true;
            }
            if (s->cellNetUp && s->cellDhcpNudgeNs != 0u && nowNs() >= s->cellDhcpNudgeNs) {
                struct PeridotCellNetStats cs = {};
                peridot_cellnet_get_stats(&cs);
                if (cs.dhcpAcks == 0u && s->cellDhcpNudges < 3u) {
                    s->cellDhcpNudges++;
                    s->cellDhcpNudgeNs = nowNs() + 4000000000ull;
                    logf("[mpss] en1 DHCP nudge#%u (offers=%u acks=%u): pulsing KEV_DL_LINK_ON\n",
                         s->cellDhcpNudges, cs.dhcpOffers, cs.dhcpAcks);
                    peridot_cellnet_link_up(s->wdsIpv4, s->wdsDns1, s->wdsDns2, s->wdsMtu);
                } else {
                    s->cellDhcpNudgeNs = 0u;
                }
            }
        }

        if (s->step4Done && !loggedReadyTimeout && s->stage == StStarted &&
            igniteNs != 0 && (nowNs() - igniteNs) > 15000000000ull) {
            loggedReadyTimeout = true;
            logf("[mpss] WARN: 15s elapsed without SMP2P ready (slave=0x%x irq=%u glk=%u/%u)\n",
                 s->smp2pSlave, s->ipccIrqs, s->glink.rx_messages, s->glink.tx_messages);
            readCrashReason(s);
            if (s->railsHeld) setProxyRails(s, false);
        }
    }
}


[[maybe_unused]] static bool strContainsAscii(const char *hay, const char *ndl) {
    if (!hay || !ndl || !ndl[0]) return false;
    size_t nl = strlen(ndl);
    for (const char *p = hay; *p; ++p) {
        if (strncmp(p, ndl, nl) == 0) return true;
    }
    return false;
}

extern "C" int vnode_setsize(vnode_t vp, off_t size, int ioflag, vfs_context_t ctx);

static void scrubIccidCache471(MpssState *s, bool forceAttempt) {
    if (!s || s->iccidCacheChecked471) return;
    vfs_context_t ctx = vfs_context_current();
    static const char kCbDir[] = "/private/var/mobile/Library/Carrier Bundles";
    static const char kPath[]  = "/private/var/mobile/Library/Carrier Bundles/ICCIDCache/ICCIDCache.plist";
    static const char kEmptyPlist[] =
        "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
        "<!DOCTYPE plist PUBLIC \"-//Apple//DTD PLIST 1.0//EN\" \"http://www.apple.com/DTDs/PropertyList-1.0.dtd\">\n"
        "<plist version=\"1.0\"><dict/></plist>\n";

    vnode_t dirVp = NULLVP;
    int derr = vnode_lookup(kCbDir, 0, &dirVp, ctx);
    if (derr != 0 || !dirVp) {
        if (dirVp) vnode_put(dirVp);
        if (!forceAttempt) return;
        s->iccidCacheChecked471 = true;
        s->iccidCacheState471 = 4u;
        s->iccidCacheErr471 = derr;
        logf("[mpss] F471 ICCIDCache scrub state=4(dir_err) err=%d\n", derr);
        return;
    }
    vnode_put(dirVp);

    vnode_t vp = NULLVP;
    int oerr = vnode_open(kPath, FREAD, 0, 0, &vp, ctx);
    if (oerr == ENOENT) {
        s->iccidCacheChecked471 = true;
        s->iccidCacheState471 = 1u;
        s->iccidCacheErr471 = 0;
        logf("[mpss] F471 ICCIDCache scrub state=1(missing)\n");
        return;
    }
    if (oerr != 0 || !vp) {
        if (vp) vnode_close(vp, FREAD, ctx);
        if (!forceAttempt) return;
        s->iccidCacheChecked471 = true;
        s->iccidCacheState471 = 4u;
        s->iccidCacheErr471 = oerr;
        logf("[mpss] F471 ICCIDCache scrub state=4(open_err) err=%d\n", oerr);
        return;
    }

    constexpr uint32_t kCap = 4096u;
    uint8_t *buf = static_cast<uint8_t *>(IOMallocData(kCap));
    if (!buf) {
        vnode_close(vp, FREAD, ctx);
        if (!forceAttempt) return;
        s->iccidCacheChecked471 = true;
        s->iccidCacheState471 = 4u;
        s->iccidCacheErr471 = ENOMEM;
        logf("[mpss] F471 ICCIDCache scrub state=4(oom)\n");
        return;
    }
    int resid = 0;
    int rerr = vn_rdwr(UIO_READ, vp, reinterpret_cast<caddr_t>(buf), (int)kCap, 0,
                       UIO_SYSSPACE, IO_NODELOCKED, vfs_context_ucred(ctx),
                       &resid, vfs_context_proc(ctx));
    vnode_close(vp, FREAD, ctx);
    uint32_t got = (rerr == 0 && resid >= 0 && (uint32_t)resid <= kCap) ? (kCap - (uint32_t)resid) : 0u;
    s->iccidCachePrevLen471 = got;
    bool dirty = (rerr == 0) ? iccidCacheNeedsScrub471(buf, got) : false;
    IOFreeData(buf, kCap);

    if (rerr != 0) {
        if (!forceAttempt) return;
        s->iccidCacheChecked471 = true;
        s->iccidCacheState471 = 4u;
        s->iccidCacheErr471 = rerr;
        logf("[mpss] F471 ICCIDCache scrub state=4(read_err) err=%d\n", rerr);
        return;
    }
    if (!dirty) {
        s->iccidCacheChecked471 = true;
        s->iccidCacheState471 = 2u;
        s->iccidCacheErr471 = 0;
        logf("[mpss] F471 ICCIDCache scrub state=2(clean) prev=%u\n", got);
        return;
    }

    vnode_t wvp = NULLVP;
    int wopen = vnode_open(kPath, FWRITE | O_TRUNC, 0, 0, &wvp, ctx);
    if (wopen != 0 || !wvp) {
        if (wvp) vnode_close(wvp, FWRITE, ctx);
        s->iccidCacheChecked471 = true;
        s->iccidCacheState471 = 5u;
        s->iccidCacheErr471 = wopen;
        logf("[mpss] F471 ICCIDCache scrub state=5(wopen_err) prev=%u err=%d\n", got, wopen);
        return;
    }
    (void)vnode_setsize(wvp, (off_t)0, 0, ctx);
    int wresid = 0;
    int wlen = (int)(sizeof(kEmptyPlist) - 1u);
    int werr = vn_rdwr(UIO_WRITE, wvp, const_cast<char *>(kEmptyPlist), wlen, 0,
                       UIO_SYSSPACE, 0, vfs_context_ucred(ctx),
                       &wresid, vfs_context_proc(ctx));
    vnode_close(wvp, FWRITE, ctx);
    s->iccidCacheChecked471 = true;
    s->iccidCacheState471 = (werr == 0) ? 3u : 5u;
    s->iccidCacheErr471 = werr;
    logf("[mpss] F471 ICCIDCache scrub state=%u prev=%u err=%d\n",
         (unsigned)s->iccidCacheState471, got, werr);
}

static void dumpCommCenterCrash(void) {
    vfs_context_t ctx = vfs_context_current();
    static const char kDir[] = "/private/var/mobile/Library/Logs/CrashReporter";
    vnode_t dir = NULLVP;
    int err = vnode_lookup(kDir, 0, &dir, ctx);
    if (err || !dir) {
        logf("[mpss-cc] ls %s err=%d\n", kDir, err);
        return;
    }
    if (vnode_vtype(dir) != VDIR) { vnode_put(dir); return; }
    char *dbuf = static_cast<char *>(IOMallocData(4096));
    if (!dbuf) { vnode_put(dir); return; }
    char bestName[128];
    bzero(bestName, sizeof(bestName));
    unsigned ccCount = 0;
    off_t off = 0;
    for (int eof = 0; !eof;) {
        uio_t uio = uio_create(1, off, UIO_SYSSPACE, UIO_READ);
        if (!uio) break;
        uio_addiov(uio, CAST_USER_ADDR_T(dbuf), 4096);
        int cnt = 0;
        int rerr = VNOP_READDIR(dir, uio, 0, &eof, &cnt, ctx);
        size_t got = 4096 - (size_t)uio_resid(uio);
        off = uio_offset(uio);
        uio_free(uio);
        if (rerr || !got) break;
        for (size_t at = 0; at + offsetof(struct dirent, d_name) <= got;) {
            const struct dirent *d = reinterpret_cast<const struct dirent *>(dbuf + at);
            if (!d->d_reclen) { eof = 1; break; }
            at += d->d_reclen;
            if (!d->d_ino || d->d_namlen == 0) continue;
            char nm[128];
            size_t nl = d->d_namlen < 127 ? d->d_namlen : 127;
            memcpy(nm, d->d_name, nl);
            nm[nl] = 0;
            if (strContainsAscii(nm, "CommCenter") && strContainsAscii(nm, ".ips")) {
                ccCount++;
                if (bestName[0] == 0 || strcmp(nm, bestName) > 0) {
                    memcpy(bestName, nm, nl + 1);
                }
            }
        }
    }
    IOFreeData(dbuf, 4096);
    vnode_put(dir);
    logf("[mpss-cc] CrashReporter CommCenter*.ips count=%u newest=%s\n", ccCount, bestName[0] ? bestName : "-");
    if (!bestName[0]) return;

    char full[256];
    mpss_snprintf(full, sizeof(full), "%s/%s", kDir, bestName);
    vnode_t vp = NULLVP;
    err = vnode_open(full, FREAD, 0, 0, &vp, ctx);
    if (err || !vp) {
        logf("[mpss-cc] open %s err=%d\n", full, err);
        return;
    }
    const size_t kCap = 65536u;
    char *fbuf = static_cast<char *>(IOMallocData(kCap + 1u));
    if (fbuf) {
        int resid = 0;
        err = vn_rdwr(UIO_READ, vp, fbuf, (int)kCap, 0, UIO_SYSSPACE, IO_NODELOCKED, vfs_context_ucred(ctx), &resid, vfs_context_proc(ctx));
        size_t got = (err == 0 && resid >= 0 && (size_t)resid <= kCap) ? (kCap - (size_t)resid) : 0u;
        fbuf[got] = 0;
        logf("[mpss-cc] read %s got=%u err=%d\n", bestName, (unsigned)got, err);
        // Log key JSON sections in 200-char chunks (first 2400B + around "exception" / "termination" / "asi" / "triggered")
        auto dumpSlice = [&](const char *tag, size_t start, size_t len) {
            if (start >= got) return;
            if (start + len > got) len = got - start;
            logf("[mpss-cc] --- %s (off=%u len=%u) ---\n", tag, (unsigned)start, (unsigned)len);
            size_t p = 0;
            while (p < len) {
                char line[196];
                size_t chunk = len - p;
                if (chunk > 180u) chunk = 180u;
                for (size_t i = 0; i < chunk; ++i) {
                    char ch = fbuf[start + p + i];
                    line[i] = (ch >= 0x20 && ch <= 0x7e) ? ch : ' ';
                }
                line[chunk] = 0;
                logf("[mpss-cc] %s\n", line);
                p += chunk;
            }
        };
        dumpSlice("HEAD", 0, 540u);
        const char *keys[] = {"\"exception\"", "\"termination\"", "\"asi\"", "\"triggered\":true", "\"faultingThread\"", "\"usedImages\""};
        for (size_t k = 0; k < sizeof(keys)/sizeof(keys[0]); ++k) {
            const char *hit = nullptr;
            size_t kl = strlen(keys[k]);
            for (size_t i = 0; i + kl <= got; ++i) {
                if (memcmp(fbuf + i, keys[k], kl) == 0) { hit = fbuf + i; break; }
            }
            if (hit) {
                size_t hOff = (size_t)(hit - fbuf);
                size_t sOff = (hOff > 120u) ? (hOff - 120u) : 0u;
                dumpSlice(keys[k], sOff, (k == 3u) ? 1400u : 700u);
            }
        }
        IOFreeData(fbuf, kCap + 1u);
    }
    vnode_close(vp, FREAD, ctx);
}


} // namespace

extern "C" uint32_t peridot_report457(char *out,uint32_t cap) {
    MpssState *s=gMpss; if (!s || !gMpssLock || !out || cap<2) return 0;
    IOLockLock(gMpssLock); View457 v=s->published457; IOLockUnlock(gMpssLock);
    uint64_t now=nowNs(); unsigned pos=0;
    const Recovery458 &r=v.recovery;
    int hdr=mpss_snprintf(out,cap,"F458 REC drops=%u dup=%u ignored=%u gate=%u extra=%u epoch=%u pending=%u statusTimeouts=%u oosProbes=%u\r\n",
        r.drops,r.duplicates,r.ignored,r.gate,r.attempts,r.epoch,(unsigned)r.statusTxn,r.statusTimeouts,r.oosProbes);
    if (hdr<=0) return 0;
    if ((unsigned)hdr>=cap) return cap-1;
    pos=(unsigned)hdr;
    for (unsigned i=0;i<2;++i) {
        const Watch457 &w=v.sub[i];
        unsigned age[3],ok[3];
        for(unsigned k=0;k<3;++k) {
            age[k]=w.stamp[k] && now>=w.stamp[k] ? (unsigned)((now-w.stamp[k])/kSec457) : 9999u;
            ok[k]=w.bound && !w.err[k] && age[k]<(k==2?45u:15u) && v.epoch==peridot_dds_seq455();
        }
        int n=mpss_snprintf(out+pos,cap-pos,
            "F457 NAS sub=%u bound=%u be=%u valid=%u/%u/%u age=%u/%u/%u samples=%u/%u/%u err=%u/%u/%u timeout=%u late=%u reg/ps=%u/%u rat=%u plmn=%u-%02u lte/nr=%u/%u\r\n"
            "F457 PREF sub=%u valid=%u mode=%u priority=%u active=%u data=%u mask12=%u maxData=%u epoch=%u\r\n",
            i+1,(unsigned)w.bound,w.bindErr,ok[0],ok[1],ok[2],age[0],age[1],age[2],
            w.samples[0],w.samples[1],w.samples[2],w.err[0],w.err[1],w.err[2],w.timeout,w.rejected,
            ok[0]?w.reg:255u,ok[0]?w.ps:255u,ok[0]?w.rat:255u,ok[0]?w.mcc:0,ok[0]?w.mnc:0,
            ok[1]?w.lte:255u,ok[1]?w.nr:255u,i+1,ok[2],ok[2]?w.mode:255u,ok[2]?w.priority:255u,
            ok[2]?w.active:255u,ok[2]?w.data:255u,ok[2]?w.mask:255u,v.capKnown?v.maxData:255u,v.epoch);
        if (n<=0) break;
        if ((unsigned)n>=cap-pos) return cap-1;
        pos+=(unsigned)n;
    }
    {
        char t0[96],t1[96],t2[96];
        sysTxt467(t0,sizeof(t0),v.probeSys467);
        sysTxt467(t1,sizeof(t1),v.sub[0].sys467);
        sysTxt467(t2,sizeof(t2),v.sub[1].sys467);
        int n=mpss_snprintf(out+pos,cap-pos,"F467 SYSINFO sub=%u n=%u probe=%s s1=%s s2=%s nrTag=4a/4b\r\n",
            v.probeSub467,v.probeSamples467,t0,t1,t2);
        if (n>0) {
            if ((unsigned)n>=cap-pos) return cap-1;
            pos+=(unsigned)n;
        }
    }
    {
        const SelPref469 &a=v.sub[0].sel469, &b=v.sub[1].sel469;
        const SysInfo467 &x=v.sub[0].sys467, &y=v.sub[1].sys467;
        int n=mpss_snprintf(out+pos,cap-pos,
            "F469 SELPREF s1=%u(mp=%04x/%u dis=%04x/%u dom=%u usg=%u vd=%u net=%u emg=%u o=%u/%u/%u/%u) "
            "s2=%u(mp=%04x/%u dis=%04x/%u dom=%u usg=%u vd=%u net=%u emg=%u o=%u/%u/%u/%u)\r\n",
            a.samples,(unsigned)a.modePref,(unsigned)a.hasMode,(unsigned)a.disModes,(unsigned)a.hasDis,
            (unsigned)a.dom,(unsigned)a.usage,(unsigned)a.voiceDom,(unsigned)a.netMode,(unsigned)a.emg,
            (unsigned)x.cdmaSrv,(unsigned)x.hdrSrv,(unsigned)x.gsmSrv,(unsigned)x.wcdmaSrv,
            b.samples,(unsigned)b.modePref,(unsigned)b.hasMode,(unsigned)b.disModes,(unsigned)b.hasDis,
            (unsigned)b.dom,(unsigned)b.usage,(unsigned)b.voiceDom,(unsigned)b.netMode,(unsigned)b.emg,
            (unsigned)y.cdmaSrv,(unsigned)y.hdrSrv,(unsigned)y.gsmSrv,(unsigned)y.wcdmaSrv);
        if (n>0) {
            if ((unsigned)n>=cap-pos) return cap-1;
            pos+=(unsigned)n;
        }
    }
    {
        int n=mpss_snprintf(out+pos,cap-pos,
            "F471 ICCIDCache state=%u prev=%u err=%d\r\n"
            "F471 MPSS dmsInd=%u uimInd=%u hotswap=%u gwAct=%u/%u gw=%04x/%04x lpmSeen=%u\r\n",
            (unsigned)s->iccidCacheState471, s->iccidCachePrevLen471, s->iccidCacheErr471,
            s->dmsIndCnt471, s->uimIndCnt471, s->hotswapCnt471,
            s->gwActCnt471[0], s->gwActCnt471[1],
            (unsigned)s->uimGw1Idx, (unsigned)s->uimGw2Idx,
            s->dmsLpmSeen471 ? 1u : 0u);
        if (n>0) {
            if ((unsigned)n>=cap-pos) return cap-1;
            pos+=(unsigned)n;
        }
    }
    return pos;
}


extern "C" void peridot_mpss_probe(void) {
    if (__atomic_exchange_n(&gMpssStarted, 1u, __ATOMIC_ACQ_REL) != 0u) return;

    int disable = 0;
    if (PE_parse_boot_argn("peridot-mpss", &disable, sizeof(disable)) && disable == 0) {
        return;
    }

    gMpssLock = IOLockAlloc();
    MpssState *s = static_cast<MpssState *>(IOMallocData(sizeof(MpssState)));
    if (!gMpssLock || !s) return;
    bzero(s, sizeof(*s));
    s->dmsOpMode = -1;
    s->nasRegState = -1;
    s->smp2pSlaveIdx = -1;
    s->smp2pIpaInIdx = -1;
    s->smp2pIpaOutIdx = -1;
    s->ipaFwRc = -1;
    s->uimGw1Idx = 0xffffu;
    s->uimGw2Idx = 0xffffu;
    s->logBuf = static_cast<char *>(IOMallocData(kLogCap));
    if (s->logBuf) s->logBuf[0] = '\0';
    gMpss = s;
    peridot_baseband_init(logf);
    peridot_baseband_set_qmux_ops(mpssQmuxTx, mpssQmuxListSvcs, mpssQmuxHasSvc, mpssQmuxReleasePort);

    thread_t th = nullptr;
    if (kernel_thread_start(mpssThread, nullptr, &th) == KERN_SUCCESS && th) {
        thread_deallocate(th);
    }
}

extern "C" uint32_t peridot_mpss_status_text(char *buf, uint32_t cap) {
    if (!buf || cap == 0) return 0;
    MpssState *s = gMpss;
    if (!s) {
        int n = mpss_snprintf(buf, cap, "MPSS-f417: uninit");
        return (n > 0) ? (uint32_t)n : 0u;
    }
    int sigDbm = s->hasNrSig ? s->nrRsrp : (s->hasLteSig ? s->lteRsrp : 0);
    char ipS[20];
    if (s->wdsIpv4 != 0) fmtIpv4(s->wdsIpv4, ipS, sizeof(ipS));
    else strncpy(ipS, "-", sizeof(ipS));
    PeridotIpaStats is = {};
    peridot_ipa_get_stats(&is);
    struct PeridotCellNetStats cs = {};
    peridot_cellnet_get_stats(&cs);
    struct PeridotBasebandStats bs = {};
    peridot_baseband_get_stats(&bs);
    char bsdIpS[20];
    if (cs.bsdIpv4 != 0u) fmtIpv4(cs.bsdIpv4, bsdIpS, sizeof(bsdIpS));
    else strncpy(bsdIpS, "-", sizeof(bsdIpS));
    int n = mpss_snprintf(
        buf, cap,
        "MPSS-f459: stg=%u err=%d slv=0x%x ipa(fw=%d,hw=%u,qmi=%u,irq=%u/%u,tx=%u/%u,rx=%u,fsr=%x) "
        "op=%d sim=%u/%u(gw=%04x) reg=%d rat=%u plmn=%u-%02u sig=%d wds(c=%u ip=%s sub=%u/%u) "
        "dds=%u q=%u de=%u nasSub=%u reg/ps=%u/%u ne=%u raw=%u be=%u re=%u active=%u stops=%u "
        "en1(up=%u bsd=%s io=%u tx=%u rx=%u) bb(ab=%u/%u ppm=%u/%u pci=%u/%u/%u qmux=%u/%u/%u/%u pk=%u ex=%u dr=%u)",
        s->stage, s->err, s->smp2pSlave, s->ipaFwRc, is.ready, s->ipaQmiReady ? 1u : 0u,
        is.irqAttached, is.irqCount,
        is.txSubmitted, is.txCompleted, is.rxPackets, is.smmuFsr,
        s->dmsOpMode, (unsigned)s->slots[0].cardState, (unsigned)s->slots[1].cardState,
        (unsigned)s->uimGw1Idx, s->nasRegState, (unsigned)s->nasRadioIf,
        (unsigned)s->nasMcc, (unsigned)s->nasMnc, sigDbm,
        s->wdsConnected ? 1u : 0u, ipS, s->requested454, s->verified454,
        current455(s,nowNs()),s->dCount455,s->dErr455,s->nBound455,s->nReg455,s->nPs455,s->nErr455,
        s->raw455,s->bindErr455,s->readErr455,s->active455,s->stops455,
        cs.linkUp, bsdIpS, cs.ioctlCnt, cs.txPkts, cs.rxPkts,
        bs.abOpens, bs.abCalls, bs.ppmOpens, bs.ppmCalls,
        bs.pciPublished, bs.pciCtrlOpens, bs.pciIfOpens,
        bs.qmuxTx, bs.qmuxRx, bs.qmuxCtlReq, bs.qmuxQmiFwd,
        bs.qmuxPeak, bs.qmuxExhausted, bs.qmuxRxDrop);
    if (n < 0) return 0u;
    return ((uint32_t)n >= cap) ? (cap - 1u) : (uint32_t)n;
}

extern "C" const char *peridot_mpss_get_log(uint32_t *outLen) {
    MpssState *s = gMpss;
    if (!s || !s->logBuf) {
        if (outLen) *outLen = 0u;
        return "";
    }
    if (outLen) *outLen = s->logLen;
    return s->logBuf;
}

extern "C" int peridot_mpss_trigger_online(void) {
    if (!gMpss) return -1;
    wakeMpss(kEvOnlineReq);
    return 0;
}

extern "C" int peridot_mpss_step(int step) {
    if (!gMpss) return -1;
    if (step == 1) { wakeMpss(kEvStep1); return 0; }
    if (step == 2) { wakeMpss(kEvStep2); return 0; }
    if (step == 3) { wakeMpss(kEvStep3); return 0; }
    if (step == 4) { wakeMpss(kEvStep4); return 0; }
    return -2;
}
