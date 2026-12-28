/* SPDX-License-Identifier: BSD-2-Clause-Patent */
#ifndef PERIDOT_IPA_H
#define PERIDOT_IPA_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef void (*PeridotIpaLogFn)(const char *fmt, ...);
typedef void (*PeridotIpaRxCb)(void *ctx, uint8_t muxId, const uint8_t *ipPkt, uint32_t ipLen);
typedef void (*PeridotIpaWakeFn)(void *ctx);

typedef struct PeridotIpaStats {
    uint32_t ready;
    uint32_t modemPipesUp;
    uint32_t smmuBank;
    uint32_t smmuFsr;
    uint32_t memOffset;
    uint32_t memSize;
    uint32_t gsiStatus;
    uint32_t ucResp;
    uint32_t txSubmitted;
    uint32_t txCompleted;
    uint32_t rxPackets;
    uint32_t lanRxEvents;
    uint32_t irqAttached;
    uint32_t irqCount;
} PeridotIpaStats;

/* Call AFTER ipa_fws (PAS=15) PAS_AUTH_AND_RESET succeeds.
 * Programs Apps SMMU (SID 0x4a0/0x4a2), configures IPA v5.5 regs + shared mem + canaries,
 * initializes GSI v5.0 + AP_COMMAND_TX (ch12/ep14) + AP_LAN_RX (ch13/ep16),
 * runs ipa_mem_setup() & ipa_table_setup() immediate commands, and pre-allocates
 * AP_MODEM_TX (ch11/ep2) + AP_MODEM_RX (ch1/ep23) ready to start after QMI_IPA handshake. */
int peridot_ipa_init(PeridotIpaLogFn logFn, uint32_t *outMemOffset, uint32_t *outMemSize);

/* Call AFTER QMI_IPA handshake completes. Starts AP_MODEM_TX & AP_MODEM_RX GSI channels
 * and replenishes 32 x 8 KiB RX buffers. */
int peridot_ipa_start_modem_pipes(void);

/* Wraps raw IPv4 packet in 8-byte QMAP v5 header (muxId) and transmits on AP_MODEM_TX. */
int peridot_ipa_tx_ipv4(uint8_t muxId, const uint8_t *ipPkt, uint32_t ipLen);

/* Polls GSI event rings (AP_MODEM_RX, AP_MODEM_TX, AP_LAN_RX), IPA_IRQ_STTS, and SMMU FSR.
 * Invokes rxCb for each QMAP-unwrapped IP packet received on AP_MODEM_RX. */
/* Registers thread wake callback invoked from GIC SPI 432 (INTID 464) ISR.
 * Must be called before peridot_ipa_start_modem_pipes(). */
void peridot_ipa_set_irq_wake(PeridotIpaWakeFn wakeFn, void *wakeCtx);
/* Returns 1 when GIC SPI 432 level-high IEOB interrupt mode is active on modem pipes. */
int peridot_ipa_irq_active(void);

void peridot_ipa_poll(PeridotIpaRxCb rxCb, void *rxCtx);

void peridot_ipa_get_stats(PeridotIpaStats *out);
void peridot_ipa_dump_diag(void);

#ifdef __cplusplus
}
#endif

#endif /* PERIDOT_IPA_H */
