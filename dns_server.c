#include <string.h>
#include "dns_server.h"
#include "lwip/udp.h"
#include "lwip/ip_addr.h"

// --------------------------------------------------------------------+
// Wire-format helpers — same reasoning as dhcp_server.c's own: every
// multi-byte field is read/written one byte at a time, network-order-
// explicit, rather than overlaying a packed struct on an arbitrary-
// offset buffer (unsafe on this core's unaligned-access-averse Cortex-
// M0+).
// --------------------------------------------------------------------+

#define DNS_SERVER_PORT 53

// Fixed 12-byte header (ID, flags, QDCOUNT, ANCOUNT, NSCOUNT, ARCOUNT).
#define DNS_HEADER_LEN 12

// Answer record appended after the (copied-verbatim) question section:
// a 2-byte compression pointer back to the question's own name (always
// valid, since our reply's question section starts at the same fixed
// offset 12 the request's did) + TYPE(2) + CLASS(2) + TTL(4) +
// RDLENGTH(2) + RDATA(4, our IPv4 address).
#define DNS_ANSWER_LEN 16

static ip4_addr_t dns_answer_ip;

static void put_u16(uint8_t **p, uint16_t v) {
    *(*p)++ = (uint8_t) (v >> 8);
    *(*p)++ = (uint8_t) v;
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

// Finds the end of the question section (name labels + QTYPE + QCLASS)
// starting at DNS_HEADER_LEN, so we know how many bytes to echo back
// unchanged. Returns 0 if the packet is malformed or uses a compressed
// name in the question (not valid in a real query, so not worth
// supporting here).
static uint16_t find_question_end(const uint8_t *buf, uint16_t len) {
    uint16_t pos = DNS_HEADER_LEN;
    while (pos < len) {
        uint8_t label_len = buf[pos];
        if (label_len == 0) {
            pos += 1;
            break;
        }
        if (label_len & 0xC0) return 0; // compression pointer — unsupported in a question
        pos += (uint16_t) (1 + label_len);
    }
    pos += 4; // QTYPE + QCLASS
    return (pos <= len) ? pos : 0;
}

static void dns_recv_cb(void *arg, struct udp_pcb *pcb, struct pbuf *p, const ip_addr_t *addr, u16_t port) {
    (void) arg;

    uint8_t buf[300]; // real-world queries are far short of this; plenty of margin
    uint16_t copy_len = p->tot_len < sizeof(buf) ? p->tot_len : sizeof(buf);
    pbuf_copy_partial(p, buf, copy_len, 0);
    pbuf_free(p);

    if (copy_len < DNS_HEADER_LEN) return;

    // QR bit (top bit of byte 2) must be 0 — this is a query, not something echoing our own replies back
    if (buf[2] & 0x80) return;

    uint16_t qdcount = (uint16_t) ((buf[4] << 8) | buf[5]);
    if (qdcount != 1) return; // only the common single-question case is worth handling here

    uint16_t question_end = find_question_end(buf, copy_len);
    if (question_end == 0) return;
    uint16_t question_len = (uint16_t) (question_end - DNS_HEADER_LEN);

    uint16_t reply_len = DNS_HEADER_LEN + question_len + DNS_ANSWER_LEN;
    struct pbuf *reply = pbuf_alloc(PBUF_TRANSPORT, reply_len, PBUF_RAM);
    if (!reply) return;

    uint8_t *w = (uint8_t *) reply->payload;

    put_bytes(&w, &buf[0], 2);              // ID — echoed
    put_u16(&w, 0x8180);                    // flags: QR=1, RD=1, RA=1, RCODE=0 (success)
    put_u16(&w, 1);                         // QDCOUNT = 1
    put_u16(&w, 1);                         // ANCOUNT = 1
    put_u16(&w, 0);                         // NSCOUNT = 0
    put_u16(&w, 0);                         // ARCOUNT = 0
    put_bytes(&w, &buf[DNS_HEADER_LEN], question_len); // question section, echoed verbatim

    put_u16(&w, 0xC00C);                    // answer NAME = compression pointer to offset 12
    put_u16(&w, 1);                         // TYPE = A
    put_u16(&w, 1);                         // CLASS = IN
    put_u32(&w, 60);                        // TTL = 60s — short-lived, doesn't matter here
    put_u16(&w, 4);                         // RDLENGTH = 4
    put_bytes(&w, &dns_answer_ip.addr, 4);  // RDATA = our own IPv4 address

    udp_sendto(pcb, reply, addr, port);
    pbuf_free(reply);
}

void dns_server_init(const ip4_addr_t *answer_ip) {
    ip4_addr_copy(dns_answer_ip, *answer_ip);

    struct udp_pcb *pcb = udp_new();
    if (!pcb) return;
    udp_bind(pcb, IP_ADDR_ANY, DNS_SERVER_PORT);
    udp_recv(pcb, dns_recv_cb, NULL);
}
