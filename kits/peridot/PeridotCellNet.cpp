// SPDX-License-Identifier: BSD-2-Clause-Patent
// PERIDOT_F417_CELLNET: Native XNU BSD cellular interface (en1) bridged to SM8635 IPA v5.5.
// Strictly zero initialized globals (__DATA,__data == 0 B) and zero new IOKit subclasses.

#include "PeridotCellNet.h"
#include "PeridotIpa.h"

extern "C" void peridot_baseband_on_pdp_ipv6_dad(uint8_t ipaMux, const uint8_t ipv6[16], uint8_t prefixLen);

#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOService.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSMetaClass.h>
#include <libkern/c++/OSNumber.h>
#include <sys/kern_event.h>
#include <sys/socket.h>
#include <sys/sockio.h>
#include <sys/kpi_mbuf.h>
#include <net/ethernet.h>
#include <net/if.h>
#include <net/if_ether.h>
#include <net/if_media.h>
#include <net/if_types.h>
#include <net/kpi_interface.h>
#include <net/kpi_protocol.h>
#include <netinet6/in6_var.h>
#include <netinet/in.h>
#include <sys/proc.h>
extern "C" {
#include <net/bpf.h>
int peridot_cellnet_kev_post(struct kev_msg *) __asm__("_kev_post_msg");
}
#include <string.h>

namespace {

constexpr uint32_t kLocalQCap = 16u;
constexpr uint32_t kMaxEthFrame = 1600u;
constexpr uint32_t kPdpCount    = 4u;    // PERIDOT_F500_PDP_RAWIP: pdp_ip0..3 -> IPA mux_id 2..5
constexpr uint32_t kPdpBaseMux  = 2u;
constexpr uint32_t kPdpMaxIpLen = 2000u;

struct LocalFrame {
    uint32_t len;
    uint8_t  data[600];
};

struct CellNetState {
    PeridotCellNetLogFn logFn;
    IOLock   *lock;
    ifnet_t   ifp;
    bool      ready;
    bool      regPublished;
    bool      linkUp;

    uint8_t   myMac[6];
    uint8_t   gwMac[6];
    uint8_t   bcastMac[6];

    uint32_t  ipv4;
    uint32_t  mask;
    uint32_t  virtGw;
    uint32_t  dns1;
    uint32_t  dns2;
    uint32_t  mtu;

    uint32_t  txPkts;
    uint32_t  rxPkts;
    uint32_t  txDrops;
    uint32_t  rxDrops;
    uint32_t  arpReplies;
    uint32_t  dhcpOffers;
    uint32_t  dhcpAcks;
    uint32_t  txLogged;
    uint32_t  rxLogged;
    uint32_t  ioctlCnt;
    uint32_t  ioctlLogged;
    uint32_t  otherLogged;

    // Local synthesized ARP/DHCP reply ring (drained outside if_output to prevent lock re-entrancy)
    uint32_t  qHead;
    uint32_t  qTail;
    LocalFrame q[kLocalQCap];
    PeridotCellNetWakeFn wakeFn;
    void     *wakeCtx;

    // PERIDOT_F500_PDP_RAWIP: Raw IPv4/IPv6 cellular interfaces pdp_ip0..3 (mux_id 2..5)
    ifnet_t   pdpIfp[kPdpCount];
    uint32_t  pdpReadyMask;
    uint32_t  pdpTxPkts;
    uint32_t  pdpRxPkts;
    uint32_t  pdpDrops;
    uint32_t  pdpLogCnt;
    uint32_t  pdpDataLogCnt;
};

static CellNetState *gCell = nullptr;

static inline uint16_t rd16be(const uint8_t *p) {
    return (uint16_t)(((uint16_t)p[0] << 8) | p[1]);
}
static inline uint32_t rd32be(const uint8_t *p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
}
static inline void wr16be(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)(v >> 8); p[1] = (uint8_t)(v & 0xffu);
}
static inline void wr32be(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v >> 24); p[1] = (uint8_t)(v >> 16);
    p[2] = (uint8_t)(v >> 8);  p[3] = (uint8_t)(v & 0xffu);
}

static uint16_t ipChecksum(const uint8_t *buf, uint32_t len) {
    uint32_t sum = 0;
    for (uint32_t i = 0; i + 1u < len; i += 2u) {
        sum += ((uint32_t)buf[i] << 8) | buf[i + 1u];
    }
    if (len & 1u) sum += ((uint32_t)buf[len - 1u] << 8);
    while (sum >> 16) sum = (sum & 0xffffu) + (sum >> 16);
    return (uint16_t)(~sum & 0xffffu);
}

static uint16_t udpChecksum(uint32_t srcIp, uint32_t dstIp, const uint8_t *udp, uint32_t udpLen) {
    uint32_t sum = ((srcIp >> 16) & 0xffffu) + (srcIp & 0xffffu) +
                   ((dstIp >> 16) & 0xffffu) + (dstIp & 0xffffu) +
                   17u + udpLen;
    for (uint32_t i = 0; i + 1u < udpLen; i += 2u) {
        sum += ((uint32_t)udp[i] << 8) | udp[i + 1u];
    }
    if (udpLen & 1u) sum += ((uint32_t)udp[udpLen - 1u] << 8);
    while (sum >> 16) sum = (sum & 0xffffu) + (sum >> 16);
    uint16_t c = (uint16_t)(~sum & 0xffffu);
    return (c == 0u) ? 0xffffu : c;
}

static void enqueueLocalFrame(CellNetState *s, const uint8_t *frame, uint32_t len) {
    if (!s || !s->lock || len < 14u || len > sizeof(s->q[0].data)) return;
    bool queued = false;
    PeridotCellNetWakeFn fn = nullptr;
    void *ctx = nullptr;
    IOLockLock(s->lock);
    uint32_t next = (s->qHead + 1u) % kLocalQCap;
    if (next != s->qTail) {
        s->q[s->qHead].len = len;
        memcpy(s->q[s->qHead].data, frame, len);
        s->qHead = next;
        queued = true;
        fn = s->wakeFn;
        ctx = s->wakeCtx;
    }
    IOLockUnlock(s->lock);
    if (queued && fn) fn(ctx);
}

static void injectEthFrame(CellNetState *s, const uint8_t *eth, uint32_t ethLen) {
    if (!s || !s->ifp || ethLen < 14u || ethLen > kMaxEthFrame) return;
    constexpr size_t kAlign = 2u;
    mbuf_t m = nullptr;
    if (mbuf_allocpacket(MBUF_DONTWAIT, ethLen + kAlign, nullptr, &m) != 0 || !m) {
        s->rxDrops++;
        return;
    }
    size_t done = 0;
    bool first = true;
    for (mbuf_t n = m; n && done < ethLen; n = mbuf_next(n)) {
        size_t room = mbuf_maxlen(n) - mbuf_leadingspace(n);
        if (first) {
            if (room < kAlign + 14u) { done = 0; break; }
            mbuf_setdata(n, static_cast<uint8_t *>(mbuf_datastart(n)) + mbuf_leadingspace(n) + kAlign, 0);
            room -= kAlign;
        }
        size_t take = (ethLen - done < room) ? (ethLen - done) : room;
        memcpy(mbuf_data(n), eth + done, take);
        mbuf_setlen(n, take);
        done += take;
        first = false;
    }
    if (done != ethLen) {
        mbuf_freem(m);
        s->rxDrops++;
        return;
    }
    mbuf_pkthdr_setlen(m, ethLen);
    mbuf_pkthdr_setrcvif(m, s->ifp);
    bpf_tap_in(s->ifp, DLT_EN10MB, m, nullptr, 0);
    mbuf_pkthdr_setheader(m, mbuf_data(m));
    mbuf_adj(m, 14);
    struct ifnet_stat_increment_param inc;
    bzero(&inc, sizeof(inc));
    inc.packets_in = 1;
    inc.bytes_in = ethLen;
    if (ifnet_input(s->ifp, m, &inc) != 0) {
        s->rxDrops++;
    }
}

static void handleArpOut(CellNetState *s, const uint8_t *eth, uint32_t ethLen) {
    if (ethLen < 42u || !s->linkUp || s->ipv4 == 0u) return;
    const uint8_t *arp = eth + 14u;
    uint16_t htype = rd16be(arp + 0);
    uint16_t ptype = rd16be(arp + 2);
    uint16_t oper  = rd16be(arp + 6);
    if (htype != 1u || ptype != 0x0800u || oper != 1u) return;
    uint32_t spa = rd32be(arp + 14);
    uint32_t tpa = rd32be(arp + 24);
    // Never answer ACD probes for our own IP (spa == 0, tpa == s->ipv4)
    if (tpa == s->ipv4) return;
    // Answer ARP for our synthetic gateway (or any non-self address in our subnet)
    if (tpa != s->virtGw && ((tpa & s->mask) != (s->ipv4 & s->mask))) return;

    uint8_t rep[60];
    bzero(rep, sizeof(rep));
    memcpy(rep + 0, eth + 6, 6);        // dst = requester MAC
    memcpy(rep + 6, s->gwMac, 6);       // src = virtGw MAC
    rep[12] = 0x08u; rep[13] = 0x06u;   // ARP
    uint8_t *ra = rep + 14u;
    wr16be(ra + 0, 1u);                 // Ethernet
    wr16be(ra + 2, 0x0800u);            // IPv4
    ra[4] = 6u; ra[5] = 4u;
    wr16be(ra + 6, 2u);                 // ARP Reply
    memcpy(ra + 8, s->gwMac, 6);        // sender HW
    wr32be(ra + 14, tpa);               // sender IP
    memcpy(ra + 18, arp + 8, 6);        // target HW
    wr32be(ra + 24, spa);               // target IP
    enqueueLocalFrame(s, rep, sizeof(rep));
    s->arpReplies++;
    if (s->arpReplies <= 6u && s->logFn) {
        s->logFn("[cellnet] ARP reply#%u: who-has %u.%u.%u.%u -> gwMac\n",
                 s->arpReplies, (tpa >> 24) & 255u, (tpa >> 16) & 255u, (tpa >> 8) & 255u, tpa & 255u);
    }
}

static void handleDhcpOut(CellNetState *s, const uint8_t *eth, uint32_t ethLen,
                          uint32_t ipOff, uint32_t udpOff, uint32_t udpLen) {
    if (!s->linkUp || s->ipv4 == 0u) return;
    (void)ipOff;
    if (udpLen < 8u + 240u || udpOff + udpLen > ethLen) return;
    const uint8_t *bootp = eth + udpOff + 8u;
    uint32_t bootpLen = udpLen - 8u;
    if (bootp[0] != 1u) return; // BOOTREQUEST only
    if (bootp[236] != 99u || bootp[237] != 130u || bootp[238] != 83u || bootp[239] != 99u) return;

    // Parse Option 53 (DHCP Message Type)
    uint8_t msgType = 0;
    uint32_t p = 240u;
    while (p < bootpLen) {
        uint8_t opt = bootp[p++];
        if (opt == 0u) continue;
        if (opt == 255u) break;
        if (p >= bootpLen) break;
        uint8_t olen = bootp[p++];
        if (p + olen > bootpLen) break;
        if (opt == 53u && olen >= 1u) msgType = bootp[p];
        p += olen;
    }
    uint8_t replyType = 0;
    if (msgType == 1u)      replyType = 2u; // DISCOVER -> OFFER
    else if (msgType == 3u) replyType = 5u; // REQUEST  -> ACK
    else if (msgType == 8u) replyType = 5u; // INFORM   -> ACK
    else return;

    uint16_t flags = rd16be(bootp + 10);
    bool bcast = (flags & 0x8000u) != 0u;

    uint8_t frm[400];
    bzero(frm, sizeof(frm));
    // Ethernet header (14B)
    memcpy(frm + 0, bcast ? s->bcastMac : s->myMac, 6);
    memcpy(frm + 6, s->gwMac, 6);
    frm[12] = 0x08u; frm[13] = 0x00u;

    // BOOTP payload starts at frm + 14 + 20 + 8 = frm + 42
    uint8_t *rb = frm + 42u;
    rb[0] = 2u;                         // BOOTREPLY
    rb[1] = 1u;                         // Ethernet
    rb[2] = 6u;                         // HLEN
    rb[3] = 0u;                         // HOPS
    memcpy(rb + 4, bootp + 4, 4);       // XID
    wr16be(rb + 10, flags);             // FLAGS
    wr32be(rb + 16, s->ipv4);           // YIADDR (real carrier 5G IP!)
    wr32be(rb + 20, s->virtGw);         // SIADDR
    memcpy(rb + 28, bootp + 28, 16);    // CHADDR
    // Magic cookie
    rb[236] = 99u; rb[237] = 130u; rb[238] = 83u; rb[239] = 99u;

    uint32_t o = 240u;
    auto addOpt = [&](uint8_t code, const void *val, uint8_t len) {
        rb[o++] = code;
        rb[o++] = len;
        memcpy(rb + o, val, len);
        o += len;
    };
    uint8_t u4[8];
    addOpt(53u, &replyType, 1u);
    wr32be(u4, s->virtGw); addOpt(54u, u4, 4u);          // Server ID
    wr32be(u4, 86400u);    addOpt(51u, u4, 4u);          // Lease Time (24h)
    wr32be(u4, 43200u);    addOpt(58u, u4, 4u);          // Renewal T1
    wr32be(u4, 75600u);    addOpt(59u, u4, 4u);          // Rebind T2
    wr32be(u4, s->mask);   addOpt(1u,  u4, 4u);          // Subnet Mask
    wr32be(u4, s->virtGw); addOpt(3u,  u4, 4u);          // Default Router
    if (s->dns1 != 0u && s->dns2 != 0u) {
        wr32be(u4 + 0, s->dns1);
        wr32be(u4 + 4, s->dns2);
        addOpt(6u, u4, 8u);
    } else if (s->dns1 != 0u) {
        wr32be(u4, s->dns1);
        addOpt(6u, u4, 4u);
    }
    uint8_t u2[2];
    wr16be(u2, (uint16_t)s->mtu); addOpt(26u, u2, 2u);   // Interface MTU
    rb[o++] = 255u;                                      // END
    if (o < 300u) o = 300u;                              // RFC 1542 minimum BOOTP size

    uint32_t outUdpLen = 8u + o;
    uint32_t outIpLen  = 20u + outUdpLen;
    uint32_t outEthLen = 14u + outIpLen;
    uint32_t dstIp = bcast ? 0xffffffffu : s->ipv4;

    // IPv4 header
    uint8_t *ip = frm + 14u;
    ip[0] = 0x45u;
    wr16be(ip + 2, (uint16_t)outIpLen);
    wr16be(ip + 4, (uint16_t)(0x4170u + s->dhcpOffers + s->dhcpAcks));
    ip[8] = 64u;
    ip[9] = 17u; // UDP
    wr32be(ip + 12, s->virtGw);
    wr32be(ip + 16, dstIp);
    wr16be(ip + 10, ipChecksum(ip, 20u));

    // UDP header
    uint8_t *udp = frm + 34u;
    wr16be(udp + 0, 67u);
    wr16be(udp + 2, 68u);
    wr16be(udp + 4, (uint16_t)outUdpLen);
    wr16be(udp + 6, udpChecksum(s->virtGw, dstIp, udp, outUdpLen));

    enqueueLocalFrame(s, frm, outEthLen);
    if (replyType == 2u) s->dhcpOffers++;
    else s->dhcpAcks++;
    if (s->logFn) {
        s->logFn("[cellnet] *** DHCP %s sent! ip=%u.%u.%u.%u gw=%u.%u.%u.%u dns=%u.%u.%u.%u (offers=%u acks=%u) ***\n",
                 (replyType == 2u) ? "OFFER" : "ACK",
                 (s->ipv4 >> 24) & 255u, (s->ipv4 >> 16) & 255u, (s->ipv4 >> 8) & 255u, s->ipv4 & 255u,
                 (s->virtGw >> 24) & 255u, (s->virtGw >> 16) & 255u, (s->virtGw >> 8) & 255u, s->virtGw & 255u,
                 (s->dns1 >> 24) & 255u, (s->dns1 >> 16) & 255u, (s->dns1 >> 8) & 255u, s->dns1 & 255u,
                 s->dhcpOffers, s->dhcpAcks);
    }
}

static errno_t cell_if_output(ifnet_t ifp, mbuf_t m) {
    CellNetState *s = gCell;
    if (!s || !m) {
        if (m) mbuf_freem(m);
        return 0;
    }
    size_t len = mbuf_pkthdr_len(m);
    if (len < 14u || len > kMaxEthFrame) {
        mbuf_freem(m);
        s->txDrops++;
        return 0;
    }
    bpf_tap_out(ifp, DLT_EN10MB, m, nullptr, 0);

    uint8_t frame[kMaxEthFrame];
    if (mbuf_copydata(m, 0, len, frame) != 0) {
        mbuf_freem(m);
        s->txDrops++;
        return 0;
    }
    mbuf_freem(m);

    uint16_t ethType = rd16be(frame + 12);
    if (ethType == 0x0806u) {
        handleArpOut(s, frame, (uint32_t)len);
        ifnet_stat_increment_out(ifp, 1, (uint32_t)len, 0);
        return 0;
    }
    if (ethType == 0x0800u && len >= 34u) {
        const uint8_t *ip = frame + 14u;
        uint32_t ipLen = (uint32_t)len - 14u;
        uint8_t ver = ip[0] >> 4;
        uint32_t ihl = (uint32_t)(ip[0] & 0x0fu) * 4u;
        if (ver != 4u || ihl < 20u || ihl > ipLen) {
            s->txDrops++;
            return 0;
        }
        uint16_t totLen = rd16be(ip + 2);
        if (totLen >= ihl && totLen <= ipLen) ipLen = totLen;

        // Intercept DHCPv4 client requests (UDP 68 -> 67)
        if (ip[9] == 17u && ihl + 8u <= ipLen) {
            uint16_t sp = rd16be(ip + ihl + 0);
            uint16_t dp = rd16be(ip + ihl + 2);
            if (sp == 68u && dp == 67u) {
                handleDhcpOut(s, frame, (uint32_t)len, 14u, 14u + ihl, ipLen - ihl);
                ifnet_stat_increment_out(ifp, 1, (uint32_t)len, 0);
                return 0;
            }
        }

        if (!s->linkUp || s->ipv4 == 0u) {
            s->txDrops++;
            return 0;
        }
        uint32_t dstIp = rd32be(ip + 16);
        // Drop local multicast/broadcast/synthetic-gw chatter before sending over cellular airlink
        if ((dstIp >> 28) >= 0xeu || dstIp == 0xffffffffu || dstIp == s->virtGw) {
            return 0;
        }
        int rc = peridot_ipa_tx_ipv4(1u /*mux_id=1*/, ip, ipLen);
        if (rc == 0) {
            s->txPkts++;
            ifnet_stat_increment_out(ifp, 1, (uint32_t)len, 0);
            if (s->txLogged < 2u && s->logFn) {
                s->txLogged++;
                s->logFn("[cellnet] en1 TX#%u -> IPA: %u.%u.%u.%u -> %u.%u.%u.%u proto=%u len=%u\n",
                         s->txLogged,
                         ip[12], ip[13], ip[14], ip[15],
                         ip[16], ip[17], ip[18], ip[19],
                         (unsigned)ip[9], ipLen);
            }
        } else {
            s->txDrops++;
        }
        return 0;
    }
    if (s->otherLogged < 1u && s->logFn) {
        s->otherLogged++;
        s->logFn("[cellnet] en1 TX other#%u: ethType=0x%04x len=%u\n",
                 s->otherLogged, (unsigned)ethType, (unsigned)len);
    }
    return 0;
}

static errno_t cell_if_ioctl(ifnet_t ifp, unsigned long cmd, void *data) {
    (void)ifp;
    CellNetState *s = gCell;
    if (s) {
        s->ioctlCnt++;
        if (s->ioctlLogged < 2u && s->logFn) {
            s->ioctlLogged++;
            char pn[32];
            bzero(pn, sizeof(pn));
            int pid = proc_selfpid();
            proc_name(pid, pn, (int)sizeof(pn));
            s->logFn("[cellnet] ioctl#%u [%s:%d] cmd=0x%lx link=%u\n",
                     s->ioctlLogged, pn[0] ? pn : "?", pid, cmd, s->linkUp ? 1u : 0u);
        }
    }
    switch (cmd) {
    case SIOCGIFMEDIA:
#ifdef SIOCGIFXMEDIA
    case SIOCGIFXMEDIA:
#endif
    {
        struct ifmediareq *mr = static_cast<struct ifmediareq *>(data);
        if (mr) {
            mr->ifm_current = IFM_ETHER | IFM_1000_T | IFM_FDX;
            mr->ifm_active  = IFM_ETHER | IFM_1000_T | IFM_FDX;
            mr->ifm_mask    = 0;
            mr->ifm_status  = IFM_AVALID | ((s && s->linkUp) ? IFM_ACTIVE : 0);
            mr->ifm_count   = 1;
        }
        return 0;
    }
    case SIOCSIFFLAGS:
    case SIOCSIFMTU:
    case SIOCADDMULTI:
    case SIOCDELMULTI:
    case SIOCSIFADDR:
    case SIOCSIFMEDIA:
        return 0;
    default:
        return EOPNOTSUPP;
    }
}

static void cell_if_event(ifnet_t, const struct kev_msg *) {}

static void postLinkEvent(CellNetState *s, bool up) {
    if (!s || !s->ifp) return;
    ifnet_set_flags(s->ifp, up ? (IFF_UP | IFF_RUNNING) : 0, up ? (IFF_UP | IFF_RUNNING) : IFF_RUNNING);
    struct {
        struct net_event_data data;
    } payload;
    bzero(&payload, sizeof(payload));
    payload.data.if_family = IFNET_FAMILY_ETHERNET;
    payload.data.if_unit = 1u;
    payload.data.if_name[0] = 'e';
    payload.data.if_name[1] = 'n';
    payload.data.if_name[2] = '\0';
    struct kev_msg msg;
    bzero(&msg, sizeof(msg));
    msg.vendor_code  = KEV_VENDOR_APPLE;
    msg.kev_class    = KEV_NETWORK_CLASS;
    msg.kev_subclass = KEV_DL_SUBCLASS;
    msg.event_code   = up ? KEV_DL_LINK_ON : KEV_DL_LINK_OFF;
    msg.dv[0].data_length = sizeof(payload);
    msg.dv[0].data_ptr    = &payload;
    peridot_cellnet_kev_post(&msg);
}

static void tryPublishRegistry(CellNetState *s) {
    if (!s || s->regPublished) return;
    IOService *platform = IOService::getPlatform();
    if (!platform) return;
    // Reuse stock IOService + WifiNet's already-registered IONetworkInterface (zero new C++ classes!)
    OSObject *ifaceObj = OSMetaClass::allocClassWithName("IONetworkInterface");
    IOService *iface = OSDynamicCast(IOService, ifaceObj);
    if (!iface) {
        if (ifaceObj) ifaceObj->release();
        return;
    }
    IOService *ctrl = new IOService;
    if (!ctrl || !ctrl->init() || !iface->init()) {
        if (ctrl) ctrl->release();
        iface->release();
        return;
    }
    if (OSData *mac = OSData::withBytes(s->myMac, 6)) {
        ctrl->setProperty("IOMACAddress", mac);
        iface->setProperty("IOMACAddress", mac);
        mac->release();
    }
    ctrl->setProperty("IOBuiltin", true);
    ctrl->setProperty("HiddenConfiguration", true);
    ctrl->setProperty("Product Name", "Peridot 5G Cellular");
    if (!ctrl->attach(platform)) { ctrl->release(); iface->release(); return; }
    ctrl->setName("PeridotCellController");
    if (!ctrl->start(platform)) { ctrl->detach(platform); ctrl->release(); iface->release(); return; }
    ctrl->registerService();

    iface->setProperty("IOInterfaceName", "en1");
    iface->setProperty("BSD Name", "en1");
    iface->setProperty("IOInterfaceNamePrefix", "en");
    if (OSNumber *n = OSNumber::withNumber((unsigned long long)IFT_ETHER, 32)) {
        iface->setProperty("IOInterfaceType", n); n->release();
    }
    if (OSNumber *n = OSNumber::withNumber(1ULL, 32)) {
        iface->setProperty("IOInterfaceUnit", n); n->release();
    }
    iface->setProperty("IOBuiltin", true);
    iface->setProperty("HiddenConfiguration", true);
    iface->setProperty("IOPrimaryInterface", false);
    if (!iface->attach(ctrl)) { iface->release(); ctrl->release(); return; }
    iface->setName("PeridotCellEthernet");
    if (!iface->start(ctrl)) { iface->detach(ctrl); iface->release(); ctrl->release(); return; }
    iface->registerService();
    iface->release();
    ctrl->release();
    s->regPublished = true;
    if (s->logFn) s->logFn("[cellnet] IORegistry published IONetworkInterface(en1, Preconfigured) ok\n");
}

} // namespace


// ---- PERIDOT_F500_PDP_RAWIP: Raw IPv4/IPv6 IFNET_FAMILY_CELLULAR callbacks (pdp_ip0..3) ----
static errno_t pdp_demux(ifnet_t /*ifp*/, mbuf_t m, char * /*frame_header*/,
                         protocol_family_t *proto) {
    if (!proto) return EINVAL;
    while (m != nullptr && mbuf_len(m) < 1u) {
        m = mbuf_next(m);
    }
    if (!m) return ENOENT;
    const uint8_t *b = static_cast<const uint8_t *>(mbuf_data(m));
    const uint8_t ver = (uint8_t)(b[0] >> 4);
    if (ver == 4u) { *proto = PF_INET;  return 0; }
    if (ver == 6u) { *proto = PF_INET6; return 0; }
    *proto = 0;
    return ENOENT;
}

static errno_t pdp_framer(ifnet_t /*ifp*/, mbuf_t * /*m*/,
                          const struct sockaddr * /*dest*/,
                          IFNET_LLADDR_T /*dest_ll*/,
                          IFNET_FRAME_TYPE_T /*frame_type*/,
                          u_int32_t *pre, u_int32_t *post) {
    if (pre)  *pre  = 0u;
    if (post) *post = 0u;
    return 0;
}

static errno_t pdp_proto_input(ifnet_t /*ifp*/, protocol_family_t proto,
                               mbuf_t m, char * /*frame_header*/) {
    errno_t e = proto_input(proto, m);
    if (e != 0) mbuf_freem(m);
    return e;
}

static errno_t pdp_proto_pre_output(ifnet_t /*ifp*/, protocol_family_t /*proto*/,
                                    mbuf_t * /*m*/, const struct sockaddr * /*dest*/,
                                    void * /*route*/, char * /*frame_type*/,
                                    char * /*link_layer_dest*/) {
    return 0;
}

static errno_t pdp_add_proto(ifnet_t /*ifp*/, protocol_family_t proto,
                             const struct ifnet_demux_desc * /*demux_array*/,
                             u_int32_t /*demux_count*/) {
    return (proto == PF_INET || proto == PF_INET6) ? 0 : ENOPROTOOPT;
}

static errno_t pdp_del_proto(ifnet_t /*ifp*/, protocol_family_t /*proto*/) {
    return 0;
}

static void pdp_event(ifnet_t /*ifp*/, const struct kev_msg * /*ev*/) {}

static errno_t pdp_attach_proto(ifnet_t ifp, protocol_family_t proto) {
    struct ifnet_attach_proto_param param;
    bzero(&param, sizeof(param));
    param.input      = pdp_proto_input;
    param.pre_output = pdp_proto_pre_output;
    errno_t e = ifnet_attach_protocol(ifp, proto, &param);
    return (e == EEXIST) ? 0 : e;
}

// PERIDOT_F502_IMS_DAD: extract target IPv6 address from RFC 4862 DAD NS (src=::, nh=58, type=135, code=0).
static bool pdpExtractIpv6DadNsTarget502(const uint8_t *pkt, uint32_t len, uint8_t outTarget[16]) {
    if (!pkt || !outTarget || len < 64u) return false;
    if ((pkt[0] >> 4) != 6u || pkt[6] != 58u) return false;
    for (uint32_t i = 8u; i < 24u; ++i) {
        if (pkt[i] != 0u) return false;
    }
    if (pkt[40] != 135u || pkt[41] != 0u) return false;
    const uint8_t *t = pkt + 48u;
    bool allZero = true;
    bool isLoopback = true;
    for (uint32_t i = 0u; i < 16u; ++i) {
        if (t[i] != 0u) allZero = false;
        if (i < 15u && t[i] != 0u) isLoopback = false;
    }
    if (allZero || (isLoopback && t[15] == 1u)) return false;
    if (t[0] == 0xffu) return false;
    if (t[0] == 0xfeu && (t[1] & 0xc0u) == 0x80u) return false;
    memcpy(outTarget, t, 16u);
    return true;
}

static errno_t pdp_output(ifnet_t ifp, mbuf_t m) {
    if (!m) return 0;
    CellNetState *s = gCell;
    const uint32_t unit = (uint32_t)(uintptr_t)ifnet_softc(ifp);
    if (!s || unit >= kPdpCount) {
        mbuf_freem(m);
        return ENXIO;
    }
    const uint32_t totalLen = (uint32_t)mbuf_pkthdr_len(m);
    if (totalLen < 20u || totalLen > kPdpMaxIpLen) {
        __atomic_add_fetch(&s->pdpDrops, 1u, __ATOMIC_RELAXED);
        ifnet_stat_increment_out(ifp, 0u, 0u, 1u);
        mbuf_freem(m);
        return EINVAL;
    }
    uint8_t pkt[kPdpMaxIpLen];
    errno_t ce = mbuf_copydata(m, 0, totalLen, pkt);
    if (ce != 0) {
        __atomic_add_fetch(&s->pdpDrops, 1u, __ATOMIC_RELAXED);
        ifnet_stat_increment_out(ifp, 0u, 0u, 1u);
        mbuf_freem(m);
        return ce;
    }
    const uint8_t ver = (uint8_t)(pkt[0] >> 4);
    if (ver != 4u && ver != 6u) {
        __atomic_add_fetch(&s->pdpDrops, 1u, __ATOMIC_RELAXED);
        ifnet_stat_increment_out(ifp, 0u, 0u, 1u);
        mbuf_freem(m);
        return EAFNOSUPPORT;
    }
    const uint8_t muxId = (uint8_t)(kPdpBaseMux + unit);
    const uint8_t protoNh = (ver == 4u) ? pkt[9] : pkt[6];
    int rc = peridot_ipa_tx_ipv4(muxId, pkt, totalLen);
    if (rc == 0) {
        __atomic_add_fetch(&s->pdpTxPkts, 1u, __ATOMIC_RELAXED);
        ifnet_stat_increment_out(ifp, 1u, totalLen, 0u);
    } else {
        __atomic_add_fetch(&s->pdpDrops, 1u, __ATOMIC_RELAXED);
        ifnet_stat_increment_out(ifp, 0u, 0u, 1u);
    }
    if (ver == 6u) {
        uint8_t dadTarget[16];
        if (pdpExtractIpv6DadNsTarget502(pkt, totalLen, dadTarget)) {
            peridot_baseband_on_pdp_ipv6_dad(muxId, dadTarget, 64u);
        }
    }
    const uint32_t lg = __atomic_add_fetch(&s->pdpLogCnt, 1u, __ATOMIC_RELAXED);
    if (lg <= 24u && s->logFn) {
        s->logFn("[cellnet] F500 pdp_ip%u TX#%u mux=%u v=%u nh=%u len=%u rc=%d\n",
                 unit, lg, (unsigned)muxId, (unsigned)ver, (unsigned)protoNh, totalLen, rc);
    }
    if (((ver == 6u && protoNh != 58u) || (ver == 4u && protoNh != 1u)) && s->logFn) {
        const uint32_t dlg = __atomic_add_fetch(&s->pdpDataLogCnt, 1u, __ATOMIC_RELAXED);
        if (dlg <= 48u) {
            s->logFn("[cellnet] F502 pdp_ip%u TX-DATA mux=%u v=%u nh=%u len=%u rc=%d\n",
                     unit, (unsigned)muxId, (unsigned)ver, (unsigned)protoNh, totalLen, rc);
        }
    }
    mbuf_freem(m);
    return (rc == 0) ? 0 : EIO;
}

static errno_t pdp_ioctl(ifnet_t ifp, unsigned long cmd, void *data) {
    switch (cmd) {
    case SIOCSIFFLAGS:
        ifnet_set_flags(ifp, IFF_UP | IFF_RUNNING, IFF_UP | IFF_RUNNING);
        return 0;
    case SIOCSIFMTU:
        if (data) {
            const struct ifreq *ifr = static_cast<const struct ifreq *>(data);
            if (ifr->ifr_mtu >= 1280 && ifr->ifr_mtu <= (int)kPdpMaxIpLen) {
                ifnet_set_mtu(ifp, (u_int32_t)ifr->ifr_mtu);
                return 0;
            }
            return EINVAL;
        }
        return EINVAL;
    case SIOCAIFADDR:
    case SIOCAIFADDR_IN6:
    case SIOCDIFADDR:
    case SIOCDIFADDR_IN6:
    case SIOCADDMULTI:
    case SIOCDELMULTI:
        return 0;
    default: {
        CellNetState *s = gCell;
        if (s && s->logFn) {
            const uint32_t lg = __atomic_add_fetch(&s->pdpLogCnt, 1u, __ATOMIC_RELAXED);
            if (lg <= 32u) {
                const uint32_t unit = (uint32_t)(uintptr_t)ifnet_softc(ifp);
                s->logFn("[cellnet] F501 pdp_ip%u ioctl cmd=0x%lx -> EOPNOTSUPP\n", unit, cmd);
            }
        }
        return EOPNOTSUPP;
    }
    }
}

static void handlePdpRx(CellNetState *s, uint32_t unit, const uint8_t *ip, uint32_t ipLen) {
    if (!s || unit >= kPdpCount || !ip || ipLen < 20u || ipLen > kPdpMaxIpLen) return;
    ifnet_t ifp = s->pdpIfp[unit];
    if (!ifp) {
        __atomic_add_fetch(&s->pdpDrops, 1u, __ATOMIC_RELAXED);
        return;
    }
    const uint8_t ver = (uint8_t)(ip[0] >> 4);
    if (ver != 4u && ver != 6u) {
        __atomic_add_fetch(&s->pdpDrops, 1u, __ATOMIC_RELAXED);
        return;
    }
    mbuf_t m = nullptr;
    unsigned int maxChunks = 1u;
    if (mbuf_allocpacket(MBUF_DONTWAIT, ipLen, &maxChunks, &m) != 0 || !m) {
        __atomic_add_fetch(&s->pdpDrops, 1u, __ATOMIC_RELAXED);
        return;
    }
    if (mbuf_copyback(m, 0, ipLen, ip, MBUF_DONTWAIT) != 0) {
        mbuf_freem(m);
        __atomic_add_fetch(&s->pdpDrops, 1u, __ATOMIC_RELAXED);
        return;
    }
    mbuf_pkthdr_setrcvif(m, ifp);
    mbuf_pkthdr_setlen(m, (int)ipLen);
    errno_t ie = ifnet_input(ifp, m, nullptr);
    if (ie == 0) {
        __atomic_add_fetch(&s->pdpRxPkts, 1u, __ATOMIC_RELAXED);
        ifnet_stat_increment_in(ifp, 1u, ipLen, 0u);
    } else {
        mbuf_freem(m);
        __atomic_add_fetch(&s->pdpDrops, 1u, __ATOMIC_RELAXED);
        ifnet_stat_increment_in(ifp, 0u, 0u, 1u);
    }
    const uint8_t protoNh = (ver == 4u) ? ip[9] : ip[6];
    const uint32_t lg = __atomic_add_fetch(&s->pdpLogCnt, 1u, __ATOMIC_RELAXED);
    if (lg <= 24u && s->logFn) {
        s->logFn("[cellnet] F500 pdp_ip%u RX#%u mux=%u v=%u nh=%u len=%u err=%d\n",
                 unit, lg, (unsigned)(kPdpBaseMux + unit), (unsigned)ver, (unsigned)protoNh, ipLen, ie);
    }
    if (((ver == 6u && protoNh != 58u) || (ver == 4u && protoNh != 1u)) && s->logFn) {
        const uint32_t dlg = __atomic_add_fetch(&s->pdpDataLogCnt, 1u, __ATOMIC_RELAXED);
        if (dlg <= 48u) {
            s->logFn("[cellnet] F502 pdp_ip%u RX-DATA mux=%u v=%u nh=%u len=%u err=%d\n",
                     unit, (unsigned)(kPdpBaseMux + unit), (unsigned)ver, (unsigned)protoNh, ipLen, ie);
        }
    }
}

static void initPdpInterfaces500(CellNetState *s) {
    errno_t e4 = proto_register_plumber(PF_INET, IFNET_FAMILY_CELLULAR, pdp_attach_proto, nullptr);
    errno_t e6 = proto_register_plumber(PF_INET6, IFNET_FAMILY_CELLULAR, pdp_attach_proto, nullptr);
    if (s->logFn && ((e4 != 0 && e4 != EEXIST) || (e6 != 0 && e6 != EEXIST))) {
        s->logFn("[cellnet] F500 pdp plumber WARN: v4=%d v6=%d\n", e4, e6);
    }
    for (uint32_t u = 0u; u < kPdpCount; ++u) {
        struct ifnet_init_eparams p;
        bzero(&p, sizeof(p));
        p.ver             = IFNET_INIT_CURRENT_VERSION;
        p.len             = sizeof(p);
        p.flags           = IFNET_INIT_LEGACY | IFNET_INIT_NX_NOAUTO;
        p.name            = "pdp_ip";
        p.unit            = u;
        p.type            = IFT_CELLULAR;
        p.family          = IFNET_FAMILY_CELLULAR;
        p.subfamily       = IFNET_SUBFAMILY_ANY;
        p.output          = pdp_output;
        p.demux           = pdp_demux;
        p.add_proto       = pdp_add_proto;
        p.del_proto       = pdp_del_proto;
        p.framer_extended = pdp_framer;
        p.ioctl           = pdp_ioctl;
        p.event           = pdp_event;
        p.softc           = reinterpret_cast<void *>(static_cast<uintptr_t>(u));
        ifnet_t ifp = nullptr;
        errno_t ae = ifnet_allocate_extended(&p, &ifp);
        if (ae != 0 || !ifp) {
            if (s->logFn) s->logFn("[cellnet] F500 pdp_ip%u alloc FAIL err=%d\n", u, ae);
            continue;
        }
        ifnet_set_mtu(ifp, 1440u);
        ifnet_set_hdrlen(ifp, 0u);
        ifnet_set_addrlen(ifp, 0u);
        ifnet_set_flags(ifp, IFF_POINTOPOINT | IFF_MULTICAST | IFF_NOARP | IFF_UP | IFF_RUNNING, 0xffff);
        errno_t te = ifnet_attach(ifp, nullptr);
        if (te != 0) {
            if (s->logFn) s->logFn("[cellnet] F500 pdp_ip%u attach FAIL err=%d\n", u, te);
            ifnet_release(ifp);
            continue;
        }
        errno_t p4 = pdp_attach_proto(ifp, PF_INET);
        errno_t p6 = pdp_attach_proto(ifp, PF_INET6);
        (void)bpf_attach(ifp, DLT_RAW, 0u, nullptr, nullptr);
        s->pdpIfp[u] = ifp;
        s->pdpReadyMask |= (1u << u);
        if (s->logFn && (p4 != 0 || p6 != 0)) {
            s->logFn("[cellnet] F500 pdp_ip%u proto WARN: v4=%d v6=%d\n", u, p4, p6);
        }
    }
    if (s->logFn) {
        s->logFn("[cellnet] F501 pdp_ip0..3 ATTACHED mask=0x%x\n", s->pdpReadyMask);
    }
}

extern "C" int peridot_cellnet_init(PeridotCellNetLogFn logFn) {
    if (gCell && gCell->ready) return 0;
    CellNetState *s = gCell;
    if (!s) {
        s = static_cast<CellNetState *>(IOMallocData(sizeof(CellNetState)));
        if (!s) return -12;
        bzero(s, sizeof(*s));
        s->lock = IOLockAlloc();
        if (!s->lock) { IOFreeData(s, sizeof(CellNetState)); return -12; }
        // Locally-administered unicast MACs for en1 and synthetic cellular gateway
        s->myMac[0] = 0x02u; s->myMac[1] = 0x50u; s->myMac[2] = 0x45u;
        s->myMac[3] = 0x52u; s->myMac[4] = 0x01u; s->myMac[5] = 0x01u;
        s->gwMac[0] = 0x02u; s->gwMac[1] = 0x50u; s->gwMac[2] = 0x45u;
        s->gwMac[3] = 0x52u; s->gwMac[4] = 0x01u; s->gwMac[5] = 0xfeu;
        memset(s->bcastMac, 0xff, 6);
        s->mtu = 1500u;
        gCell = s;
    }
    s->logFn = logFn;

    struct ifnet_init_eparams p;
    bzero(&p, sizeof(p));
    p.ver            = IFNET_INIT_CURRENT_VERSION;
    p.len            = sizeof(p);
    p.flags          = IFNET_INIT_LEGACY | IFNET_INIT_NX_NOAUTO;
    p.name           = "en";
    p.unit           = 1u;
    p.family         = IFNET_FAMILY_ETHERNET;
    p.subfamily      = IFNET_SUBFAMILY_ANY;
    p.type           = IFT_ETHER;
    p.output         = cell_if_output;
    p.demux          = ether_demux;
    p.add_proto      = ether_add_proto;
    p.del_proto      = ether_del_proto;
    p.check_multi    = ether_check_multi;
    p.framer         = ether_frameout;
    p.ioctl          = cell_if_ioctl;
    p.event          = cell_if_event;
    p.broadcast_addr = s->bcastMac;
    p.broadcast_len  = 6u;

    ifnet_t ifp = nullptr;
    errno_t e = ifnet_allocate_extended(&p, &ifp);
    if (e != 0 || !ifp) {
        if (s->logFn) s->logFn("[cellnet] FAIL: ifnet_allocate_extended(en1) err=%d\n", e);
        return -1;
    }
    ifnet_set_mtu(ifp, 1500u);
    ifnet_set_flags(ifp, IFF_BROADCAST | IFF_SIMPLEX | IFF_MULTICAST, 0xffff);
    ifnet_set_baudrate(ifp, 1000000000ULL);
    ifnet_set_hdrlen(ifp, 14u);
    ifnet_set_addrlen(ifp, 6u);
    ifnet_set_eflags(ifp, IFEF_ENQUEUE_MULTI, IFEF_ENQUEUE_MULTI);
    e = ifnet_attach(ifp, nullptr);
    if (e != 0) {
        if (s->logFn) s->logFn("[cellnet] FAIL: ifnet_attach(en1) err=%d\n", e);
        ifnet_release(ifp);
        return -2;
    }
    ifnet_set_lladdr(ifp, s->myMac, 6u);
    (void)bpf_attach(ifp, DLT_EN10MB, 14u, nullptr, nullptr);
    ifnet_set_flags(ifp, IFF_UP, IFF_UP);
    s->ifp = ifp;
    s->ready = true;

    tryPublishRegistry(s);
    if (s->logFn) s->logFn("[cellnet] *** BSD en1 ATTACHED (02:50:45:52:01:01, BPF+DHCP ready) ***\n");
    initPdpInterfaces500(s);
    return 0;
}

extern "C" void peridot_cellnet_link_up(uint32_t ipv4HostOrder, uint32_t dns1HostOrder,
                                        uint32_t dns2HostOrder, uint32_t mtu) {
    CellNetState *s = gCell;
    if (!s || !s->ready || ipv4HostOrder == 0u) return;
    if (!s->regPublished) tryPublishRegistry(s);

    // Choose a clean subnet mask and non-colliding synthetic gateway IP in the same subnet
    uint32_t hostByte = ipv4HostOrder & 0xffu;
    uint32_t mask = (hostByte == 0u || hostByte == 255u) ? 0xffff0000u : 0xffffff00u;
    uint32_t net  = ipv4HostOrder & mask;
    uint32_t gw   = net | ((ipv4HostOrder == (net | 1u)) ? 2u : 1u);

    s->ipv4   = ipv4HostOrder;
    s->mask   = mask;
    s->virtGw = gw;
    s->dns1   = (dns1HostOrder != 0u) ? dns1HostOrder : 0xdf050505u; // fallback 223.5.5.5
    s->dns2   = (dns2HostOrder != 0u) ? dns2HostOrder : 0x72727272u; // fallback 114.114.114.114
    s->mtu    = (mtu >= 1280u && mtu <= 1500u) ? mtu : 1500u;

    ifnet_set_mtu(s->ifp, s->mtu);
    // Toggle link down->up if already up with a new IP so IPConfiguration renews DHCP immediately
    if (s->linkUp) {
        s->linkUp = false;
        postLinkEvent(s, false);
        IOSleep(50);
    }
    s->linkUp = true;
    postLinkEvent(s, true);
    if (s->logFn) {
        s->logFn("[cellnet] *** en1 LINK UP!! ip=%u.%u.%u.%u gw=%u.%u.%u.%u dns=%u.%u.%u.%u/%u.%u.%u.%u mtu=%u ***\n",
                 (s->ipv4 >> 24) & 255u, (s->ipv4 >> 16) & 255u, (s->ipv4 >> 8) & 255u, s->ipv4 & 255u,
                 (s->virtGw >> 24) & 255u, (s->virtGw >> 16) & 255u, (s->virtGw >> 8) & 255u, s->virtGw & 255u,
                 (s->dns1 >> 24) & 255u, (s->dns1 >> 16) & 255u, (s->dns1 >> 8) & 255u, s->dns1 & 255u,
                 (s->dns2 >> 24) & 255u, (s->dns2 >> 16) & 255u, (s->dns2 >> 8) & 255u, s->dns2 & 255u,
                 s->mtu);
    }
}

extern "C" void peridot_cellnet_link_down(void) {
    CellNetState *s = gCell;
    if (!s || !s->ready || !s->linkUp) return;
    s->linkUp = false;
    postLinkEvent(s, false);
    if (s->logFn) s->logFn("[cellnet] en1 LINK DOWN\n");
}

extern "C" void peridot_cellnet_rx_ipv4(uint8_t muxId, const uint8_t *ip, uint32_t ipLen) {
    CellNetState *s = gCell;
    if (muxId >= kPdpBaseMux && muxId < (kPdpBaseMux + kPdpCount)) {
        handlePdpRx(s, (uint32_t)(muxId - kPdpBaseMux), ip, ipLen);
        return;
    }
    if (!s || !s->ready || !s->linkUp || !ip || ipLen < 20u || ipLen > 1520u) return;
    if ((ip[0] >> 4) != 4u) return;

    uint8_t eth[kMaxEthFrame];
    memcpy(eth + 0, s->myMac, 6);
    memcpy(eth + 6, s->gwMac, 6);
    eth[12] = 0x08u; eth[13] = 0x00u;
    memcpy(eth + 14, ip, ipLen);
    injectEthFrame(s, eth, 14u + ipLen);
    s->rxPkts++;
    if (s->rxLogged < 2u && s->logFn) {
        s->rxLogged++;
        s->logFn("[cellnet] IPA -> en1 RX#%u: %u.%u.%u.%u -> %u.%u.%u.%u proto=%u len=%u\n",
                 s->rxLogged,
                 ip[12], ip[13], ip[14], ip[15],
                 ip[16], ip[17], ip[18], ip[19],
                 (unsigned)ip[9], ipLen);
    }
}

extern "C" void peridot_cellnet_set_wake(PeridotCellNetWakeFn wakeFn, void *wakeCtx) {
    CellNetState *s = gCell;
    if (!s || !s->lock) return;
    IOLockLock(s->lock);
    s->wakeFn  = wakeFn;
    s->wakeCtx = wakeCtx;
    IOLockUnlock(s->lock);
}

extern "C" void peridot_cellnet_poll_local(void) {
    CellNetState *s = gCell;
    if (!s || !s->ready || !s->lock) return;
    for (;;) {
        LocalFrame f;
        bool has = false;
        IOLockLock(s->lock);
        if (s->qTail != s->qHead) {
            f = s->q[s->qTail];
            s->qTail = (s->qTail + 1u) % kLocalQCap;
            has = true;
        }
        IOLockUnlock(s->lock);
        if (!has) break;
        injectEthFrame(s, f.data, f.len);
    }
}

extern "C" void peridot_cellnet_get_stats(struct PeridotCellNetStats *out) {
    if (!out) return;
    bzero(out, sizeof(*out));
    CellNetState *s = gCell;
    if (!s) return;
    out->ready      = s->ready ? 1u : 0u;
    out->linkUp     = s->linkUp ? 1u : 0u;
    out->ipv4       = s->ipv4;
    out->virtGw     = s->virtGw;
    out->dns1       = s->dns1;
    out->dns2       = s->dns2;
    out->txPkts     = s->txPkts;
    out->rxPkts     = s->rxPkts;
    out->txDrops    = s->txDrops;
    out->rxDrops    = s->rxDrops;
    out->arpReplies = s->arpReplies;
    out->dhcpOffers = s->dhcpOffers;
    out->dhcpAcks   = s->dhcpAcks;
    out->ioctlCnt   = s->ioctlCnt;
    out->bsdIpv4    = 0u;
    if (s->ifp) {
        ifaddr_t *list = nullptr;
        if (ifnet_get_address_list_family(s->ifp, &list, AF_INET) == 0 && list) {
            if (list[0]) {
                struct sockaddr_in sin;
                bzero(&sin, sizeof(sin));
                if (ifaddr_address(list[0], reinterpret_cast<struct sockaddr *>(&sin), sizeof(sin)) == 0) {
                    const uint8_t *b = reinterpret_cast<const uint8_t *>(&sin.sin_addr);
                    out->bsdIpv4 = ((uint32_t)b[0] << 24) | ((uint32_t)b[1] << 16) |
                                   ((uint32_t)b[2] << 8) | (uint32_t)b[3];
                }
            }
            ifnet_free_address_list(list);
        }
    }
}

extern "C" void peridot_cellnet_get_pdp_stats(uint32_t *outReadyMask, uint32_t *outTx,
                                              uint32_t *outRx, uint32_t *outDrop) {
    CellNetState *s = gCell;
    if (outReadyMask) *outReadyMask = s ? s->pdpReadyMask : 0u;
    if (outTx)        *outTx        = s ? __atomic_load_n(&s->pdpTxPkts, __ATOMIC_RELAXED) : 0u;
    if (outRx)        *outRx        = s ? __atomic_load_n(&s->pdpRxPkts, __ATOMIC_RELAXED) : 0u;
    if (outDrop)      *outDrop      = s ? __atomic_load_n(&s->pdpDrops, __ATOMIC_RELAXED) : 0u;
}
