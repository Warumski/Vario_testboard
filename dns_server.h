#ifndef DNS_SERVER_H
#define DNS_SERVER_H

#include "lwip/ip4_addr.h"

// --------------------------------------------------------------------+
// Minimal "black hole" DNS responder.
//
// Answers every A-record query with this device's own address,
// regardless of what name was actually queried — same idea as the
// captive-portal DNS used by hotel/airport Wi-Fi and IoT setup APs.
// This project has nothing to actually resolve (no real internet
// behind it), so there's no meaningful distinction to make between
// queried names; the goal is just to make Android/iOS's own DNS
// connectivity probes succeed (they resolve fixed hostnames like
// connectivitycheck.gstatic.com before probing them over HTTP — see
// dns_server.c's own top-of-file comment on the counterpart CGI routes
// this pairs with) rather than fail outright with no DNS server at
// all, which was the case before this file existed.
// --------------------------------------------------------------------+

// Call once, after the netif is up (see init_lwip_network() in X_VARIO.c).
void dns_server_init(const ip4_addr_t *answer_ip);

#endif
