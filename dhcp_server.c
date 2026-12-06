#include <string.h>
#include "dhcp_server.h"
#include "lwip/udp.h"
#include "lwip/ip_addr.h"

// --------------------------------------------------------------------+
// Wire-format helpers.
//
// Deliberately NOT using packed structs laid directly over the receive
// buffer / reply pbuf: RP2040's Cortex-M0+ core does not support
// unaligned word accesses the way e.g. Cortex-M4 does, so reading a
// uint32_t straight out of an arbitrarily-offset byte buffer (which a
// struct overlay would do) risks a hard fault. Every multi-byte field
// below is instead read/written one byte at a time, network-order-
// explicit — safe regardless of alignment or host endianness (RP2040 is
// little-endian; these helpers don't care either way since they never
// rely on the host's native integer representation).
// --------------------------------------------------------------------+

#define DHCP_SERVER_PORT 67
#define DHCP_CLIENT_PORT 68

// Fixed BOOTP/DHCP header size (op..file) + the 4-byte magic cookie,
// before any options begin.
#define DHCP_FIXED_LEN   240

#define DHCP_OPT_SUBNET_MASK 1
#define DHCP_OPT_ROUTER      3
#define DHCP_OPT_DNS_SERVER  6
#define DHCP_OPT_LEASE_TIME  51
#define DHCP_OPT_MSG_TYPE    53
#define DHCP_OPT_SERVER_ID   54
#define DHCP_OPT_END         255

#define DHCP_DISCOVER 1
#define DHCP_OFFER    2
#define DHCP_REQUEST  3
#define DHCP_ACK      5

#define DHCP_LEASE_SECONDS 86400u // 24h — irrelevant in practice, we always re-offer the same address anyway

static struct udp_pcb *dhcps_pcb;
static ip4_addr_t dhcps_server_ip;
static ip4_addr_t dhcps_client_ip;
static ip4_addr_t dhcps_netmask;

static uint32_t get_u32(const uint8_t *p) {
    return ((uint32_t) p[0] << 24) | ((uint32_t) p[1] << 16) | ((uint32_t) p[2] << 8) | (uint32_t) p[3];
}

static void put_u8(uint8_t **p, uint8_t v) {
    *(*p)++ = v;
}

static void put_u32(uint8_t **p, uint32_t v) {
    *(*p)++ = (uint8_t) (v >> 24);
    *(*p)++ = (uint8_t) (v >> 16);
    *(*p)++ = (uint8_t) (v >> 8);
    *(*p)++ = (uint8_t) v;
}

static void put_bytes(uint8_t **p, const void *src, size_t n) {
    memcpy(*p, src, n);
    *p += n;
}

// Scans the options area (starting right after the magic cookie) for the
// DHCP Message Type option (53). Returns false if not found/malformed —
// callers treat that as "not a message we handle."
static bool find_msg_type(const uint8_t *buf, uint16_t len, uint8_t *out_type) {
    uint16_t i = DHCP_FIXED_LEN;
    while (i < len) {
        uint8_t code = buf[i++];
        if (code == 0) continue;   // pad
        if (code == DHCP_OPT_END) break;
        if (i >= len) break;       // truncated — no length byte follows
        uint8_t opt_len = buf[i++];
        if (i + opt_len > len) break; // truncated option data
        if (code == DHCP_OPT_MSG_TYPE && opt_len >= 1) {
            *out_type = buf[i];
            return true;
        }
        i += opt_len;
    }
    return false;
}

static void send_reply(uint8_t msg_type, uint32_t xid, const uint8_t *chaddr) {
    uint8_t optbuf[40];
    uint8_t *o = optbuf;
    put_u8(&o, DHCP_OPT_MSG_TYPE);   put_u8(&o, 1); put_u8(&o, msg_type);
    put_u8(&o, DHCP_OPT_SERVER_ID);  put_u8(&o, 4); put_bytes(&o, &dhcps_server_ip.addr, 4);
    put_u8(&o, DHCP_OPT_LEASE_TIME); put_u8(&o, 4); put_u32(&o, DHCP_LEASE_SECONDS);
    put_u8(&o, DHCP_OPT_SUBNET_MASK); put_u8(&o, 4); put_bytes(&o, &dhcps_netmask.addr, 4);
    put_u8(&o, DHCP_OPT_ROUTER);     put_u8(&o, 4); put_bytes(&o, &dhcps_server_ip.addr, 4);
    // Points the client at us for DNS too — without this, Android's DHCP
    // client accepts the lease but configures the network with zero DNS
    // servers, and its resolver then refuses to send queries out at all
    // (confirmed via adb logcat: "Setting DNS servers for network ... to
    // []", followed by every PROBE_DNS failing with ESRCH before a packet
    // ever reaches dns_server.c) — captive-portal detection can't work
    // without this, since it depends on those DNS probes actually running.
    put_u8(&o, DHCP_OPT_DNS_SERVER); put_u8(&o, 4); put_bytes(&o, &dhcps_server_ip.addr, 4);
    put_u8(&o, DHCP_OPT_END);
    uint16_t opt_len = (uint16_t) (o - optbuf);

    // Padded to at least 300 bytes total — historically required by BOOTP
    // relay agents/some old clients; costs nothing to keep here.
    uint16_t needed = DHCP_FIXED_LEN + opt_len;
    uint16_t pkt_len = needed < 300 ? 300 : needed;

    struct pbuf *p = pbuf_alloc(PBUF_TRANSPORT, pkt_len, PBUF_RAM);
    if (!p) return;

    uint8_t *w = (uint8_t *) p->payload;
    memset(w, 0, pkt_len); // zeroes secs/flags/ciaddr/siaddr/giaddr/sname/file/padding in one go

    put_u8(&w, 2);   // op = BOOTREPLY
    put_u8(&w, 1);   // htype = Ethernet
    put_u8(&w, 6);   // hlen = 6
    put_u8(&w, 0);   // hops
    put_u32(&w, xid);
    w += 2 + 2;       // secs, flags — already zeroed above
    w += 4;           // ciaddr — already zeroed
    put_bytes(&w, &dhcps_client_ip.addr, 4); // yiaddr
    w += 4 + 4;       // siaddr, giaddr — already zeroed (no relay/next-server in use)
    put_bytes(&w, chaddr, 16); // chaddr — echoed from the request
    w += 64 + 128;    // sname, file — already zeroed
    put_u8(&w, 0x63); put_u8(&w, 0x82); put_u8(&w, 0x53); put_u8(&w, 0x63); // magic cookie
    put_bytes(&w, optbuf, opt_len);

    udp_sendto(dhcps_pcb, p, IP_ADDR_BROADCAST, DHCP_CLIENT_PORT);
    pbuf_free(p);
}

static void dhcps_recv_cb(void *arg, struct udp_pcb *pcb, struct pbuf *p, const ip_addr_t *addr, u16_t port) {
    (void) arg;
    (void) pcb;
    (void) addr;
    (void) port;

    // Parsed out of a fixed-size stack buffer, not read from the pbuf
    // directly, for the same alignment reason as the helpers above —
    // also conveniently bounds whatever a malformed/oversized packet
    // claims its length is.
    uint8_t buf[576]; // 576 = RFC 951/1541's classic "safe minimum" DHCP packet size
    uint16_t copy_len = p->tot_len < sizeof(buf) ? p->tot_len : sizeof(buf);
    pbuf_copy_partial(p, buf, copy_len, 0);
    pbuf_free(p);

    if (copy_len < DHCP_FIXED_LEN) return;
    if (buf[0] != 1) return; // not a BOOTREQUEST
    if (!(buf[236] == 0x63 && buf[237] == 0x82 && buf[238] == 0x53 && buf[239] == 0x63)) return; // bad magic cookie

    uint8_t msg_type;
    if (!find_msg_type(buf, copy_len, &msg_type)) return;

    uint8_t reply_type;
    if (msg_type == DHCP_DISCOVER) reply_type = DHCP_OFFER;
    else if (msg_type == DHCP_REQUEST) reply_type = DHCP_ACK;
    else return; // DECLINE/RELEASE/INFORM/etc. — nothing to do for a fixed single-lease server

    send_reply(reply_type, get_u32(&buf[4]), &buf[28]);
}

void dhcp_server_init(const ip4_addr_t *server_ip, const ip4_addr_t *client_ip, const ip4_addr_t *netmask) {
    ip4_addr_copy(dhcps_server_ip, *server_ip);
    ip4_addr_copy(dhcps_client_ip, *client_ip);
    ip4_addr_copy(dhcps_netmask, *netmask);

    dhcps_pcb = udp_new();
    if (!dhcps_pcb) return;
    udp_bind(dhcps_pcb, IP_ADDR_ANY, DHCP_SERVER_PORT);
    udp_recv(dhcps_pcb, dhcps_recv_cb, NULL);
}
