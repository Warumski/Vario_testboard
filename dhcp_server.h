#ifndef DHCP_SERVER_H
#define DHCP_SERVER_H

#include "lwip/ip4_addr.h"

// --------------------------------------------------------------------+
// Minimal single-lease DHCP server.
//
// Motivation: this device's USB link only ever has one client attached
// at a time (RNDIS/ECM/NCM point-to-point, not a real shared network),
// and the static link-local address (init_lwip_network() in X_VARIO.c,
// 169.254.7.1/16) only gets a client onto the same subnet automatically
// on Windows, which self-assigns an APIPA address the moment DHCP goes
// unanswered (RFC 3927). Android (confirmed via adb logcat on a real
// Pixel 7, connected over the NCM path added for cross-platform USB
// networking) does NOT do that for IPv4 — it broadcasts DHCPDISCOVER
// repeatedly, gets no reply, and gives up with only a self-assigned
// IPv6 link-local address, so the page at 169.254.7.1 was never
// reachable at all. This server exists purely to answer that DISCOVER.
//
// Because there's only ever one real client, there's no lease table:
// dhcp_server_init() always offers the exact same fixed client address
// to whoever asks, regardless of their MAC, and always ACKs whatever
// they REQUEST — the "negotiation" is theater for client compatibility,
// not real address management. Replies are always broadcast to
// 255.255.255.255:68 (ignoring the request's broadcast flag) — simpler,
// and works with effectively every DHCP client in practice, matching
// the approach used by other minimal single-purpose DHCP servers (e.g.
// pico-examples' access-point dhcpserver.c does the same).
// --------------------------------------------------------------------+

// Call once, after the netif is up (see init_lwip_network() in X_VARIO.c).
// server_ip is also handed out as both the DHCP server identifier and
// the router/gateway option — there's no real routing beyond this
// device, but giving clients a gateway matches normal DHCP behavior and
// helps some OSes' network-validation heuristics treat the link as
// more than a dead-end.
void dhcp_server_init(const ip4_addr_t *server_ip, const ip4_addr_t *client_ip, const ip4_addr_t *netmask);

#endif
