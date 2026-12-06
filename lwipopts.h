#ifndef _LWIPOPTS_H
#define _LWIPOPTS_H

// No Operating System (Bare metal)
#define NO_SYS                      1

// Disable Socket and Sequential APIs (Fixes #error "If you want to use Sequential API..." & API_MSG_M_DEF)
#define LWIP_SOCKET                 0
#define LWIP_NETCONN                0

// Prevent lwIP from defining struct timeval (Fixes "redefinition of struct timeval")
#define LWIP_TIMEVAL_PRIVATE        0

// Memory and Alignment Setup
#define MEM_LIBC_MALLOC             0
#define MEM_ALIGNMENT               4
#define MEM_SIZE                    (8 * 1024)
#define MEMP_NUM_TCP_SEG            32
#define MEMP_NUM_ARP_QUEUE          10

// Enabled Protocols
#define LWIP_ARP                    1
#define LWIP_ETHERNET               1
#define LWIP_IPV4                   1
#define LWIP_ICMP                   1
#define LWIP_RAW                    1
#define LWIP_UDP                    1
#define LWIP_TCP                    1
#define TCP_MSS                     1460
#define TCP_WND                     (4 * TCP_MSS)
#define TCP_SND_BUF                 (4 * TCP_MSS)

// HTTP Server Settings
#define LWIP_HTTPD_CGI              1
#define LWIP_HTTPD_SSI              1
// Response body is just the inserted value, not the literal "<!--#tag-->"
// text too — simpler for JS polling to parse.
#define LWIP_HTTPD_SSI_INCLUDE_TAG  0

// Firmware upload (see flash_upload.c) streams the POST body straight into
// flash rather than buffering it — httpd_post_begin/receive_data/finished
// are implemented there.
#define LWIP_HTTPD_SUPPORT_POST     1

// Serve content generated from html_files/ by pico_set_lwip_httpd_content()
// (see CMakeLists.txt) instead of lwIP's built-in demo page.
#define HTTPD_FSDATA_FILE           "pico_fsdata.inc"

// Root-caused via extensive runtime tracing (checkpoint prints through
// ip4_input()): the "packet source is broadcast/multicast?" sanity check
// in ip4_input() (RFC 1122 3.2.1.3) was compiling as an UNCONDITIONAL
// bare `{ }` block — the `#if LWIP_IGMP || IP_ACCEPT_LINK_LAYER_ADDRESSING`
// guard only wraps the `if(check_ip_src)` *test* that would otherwise let
// it be skipped, not the block itself. ip4_addr_isbroadcast() treats a
// source of 0.0.0.0 as broadcast too (the historical "old-school
// broadcast" convention) — which every DHCP client's DISCOVER/REQUEST
// legitimately uses before it has a lease — so every single DHCP client
// packet was being silently dropped right here, regardless of any of
// dhcp_server.c's own logic.
//
// IP_ACCEPT_LINK_LAYER_ADDRESSING itself can't be set directly here —
// ip4.c computes it internally from LWIP_DHCP (lwIP's own built-in DHCP
// *client*, which this project doesn't use — dhcp_server.c is a
// hand-rolled *server*) or from LWIP_IP_ACCEPT_UDP_PORT being defined at
// all, and unconditionally overrides whatever value lwipopts.h sets.
// Defining LWIP_IP_ACCEPT_UDP_PORT is lwIP's own sanctioned lever for
// exactly this case (its own comment: "To use this in your own
// application/protocol, define LWIP_IP_ACCEPT_UDP_PORT(port)...") — this
// flips IP_ACCEPT_LINK_LAYER_ADDRESSING on for us, and its own value
// (checked against port 67, our DHCP server's own port in dhcp_server.c)
// governs a separate, narrower carve-out for when the destination
// address doesn't match our netif at all (not actually our packet's
// path here, since its broadcast destination already matches — but the
// correct, complete answer per lwIP's own design either way).
//
// 67 = 0x0043; network(big-endian)-order bytes [0x00,0x43] reinterpreted
// as a native little-endian u16_t (RP2040 is always little-endian) is
// 0x4300 — matching the same "compare raw wire bytes against a
// pre-swapped constant" pattern PP_HTONS() uses everywhere else in lwIP,
// used here directly since PP_HTONS isn't available yet this early in
// opt.h's own include chain (lwipopts.h is included before it).
#define LWIP_IP_ACCEPT_UDP_PORT(port) ((port) == 0x4300u)

#endif