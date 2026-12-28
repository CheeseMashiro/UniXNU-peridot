// SPDX-License-Identifier: BSD-2-Clause-Patent
// PERIDOT_F426_BASEBAND: Native IOKit services (AppleIPAppender + AppleBaseband + ApplePPM +
// AppleBasebandPCIControl + AppleBasebandPCIInterface[qmux1/qmux2]) <-> SM8635 MPSS QRTR gateway.
// Strictly zero initialized globals (__DATA,__data == 0 B).
#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef void (*PeridotBasebandLogFn)(const char *fmt, ...);
typedef int  (*PeridotQmuxTxFn)(uint32_t localPort, uint8_t svc, const uint8_t *qmiSdu, uint32_t sduLen);
typedef uint32_t (*PeridotQmuxListSvcsFn)(uint8_t *outSvcs, uint16_t *outMaj, uint16_t *outMin, uint32_t maxCount);
typedef int  (*PeridotQmuxHasSvcFn)(uint8_t svc);
typedef void (*PeridotQmuxReleasePortFn)(uint32_t localPort);

struct PeridotBasebandStats {
    uint32_t ipAppPublished;
    uint32_t ipAppOpens;
    uint32_t ipAppCalls;
    uint32_t abPublished;
    uint32_t abOpens;
    uint32_t abCalls;
    uint32_t ppmPublished;
    uint32_t ppmOpens;
    uint32_t ppmCalls;
    uint32_t pciPublished;
    uint32_t pciCtrlOpens;
    uint32_t pciIfOpens;
    uint32_t qmuxTx;
    uint32_t qmuxRx;
    uint32_t qmuxCtlReq;
    uint32_t qmuxQmiFwd;
    uint32_t qmuxBlocked;
    uint32_t qmuxPeak;
    uint32_t qmuxExhausted;
    uint32_t qmuxRxDrop;
};

int  peridot_baseband_init(PeridotBasebandLogFn logFn);
void peridot_baseband_set_qmux_ops(PeridotQmuxTxFn txFn,
                                   PeridotQmuxListSvcsFn listFn,
                                   PeridotQmuxHasSvcFn hasFn,
                                   PeridotQmuxReleasePortFn relFn);
int  peridot_baseband_publish_pci(void);
void peridot_baseband_qmux_rx(uint32_t localPort, const uint8_t *qmiSdu, uint32_t sduLen);
void peridot_baseband_set_imei(const char *imei15);
void peridot_baseband_get_stats(struct PeridotBasebandStats *out);
/* PERIDOT_F502_IMS_DAD: synthesize QMI WDS_DAD_COMPLETE_IND (0x5561) for active IPv6 IMS PDN */
void peridot_baseband_on_pdp_ipv6_dad(uint8_t ipaMux, const uint8_t ipv6[16], uint8_t prefixLen);

#ifdef __cplusplus
}
#endif
