// SPDX-License-Identifier: BSD-2-Clause-Patent
// PERIDOT_F417_CELLNET: Native XNU BSD cellular interface (en1) bridged to SM8635 IPA v5.5.
// Built-in kernel ARP + DHCPv4 responder lets stock iOS configd/IPConfiguration/mDNSResponder
// automatically configure IPv4, default route, and carrier DNS without CommCenter.
#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef void (*PeridotCellNetLogFn)(const char *fmt, ...);
typedef void (*PeridotCellNetWakeFn)(void *ctx);

struct PeridotCellNetStats {
    uint32_t ready;
    uint32_t linkUp;
    uint32_t ipv4;
    uint32_t virtGw;
    uint32_t dns1;
    uint32_t dns2;
    uint32_t txPkts;
    uint32_t rxPkts;
    uint32_t txDrops;
    uint32_t rxDrops;
    uint32_t arpReplies;
    uint32_t dhcpOffers;
    uint32_t dhcpAcks;
    uint32_t ioctlCnt;
    uint32_t bsdIpv4;
};

int  peridot_cellnet_init(PeridotCellNetLogFn logFn);
void peridot_cellnet_link_up(uint32_t ipv4HostOrder, uint32_t dns1HostOrder,
                             uint32_t dns2HostOrder, uint32_t mtu);
void peridot_cellnet_link_down(void);
void peridot_cellnet_rx_ipv4(uint8_t muxId, const uint8_t *ip, uint32_t ipLen);
void peridot_cellnet_set_wake(PeridotCellNetWakeFn wakeFn, void *wakeCtx);
void peridot_cellnet_poll_local(void);
void peridot_cellnet_get_stats(struct PeridotCellNetStats *out);
/* PERIDOT_F500_PDP_STATS: read-only telemetry for pdp_ip0..3 Raw IPv4/IPv6 interfaces */
void peridot_cellnet_get_pdp_stats(uint32_t *outReadyMask, uint32_t *outTx,
                                   uint32_t *outRx, uint32_t *outDrop);

#ifdef __cplusplus
}
#endif
