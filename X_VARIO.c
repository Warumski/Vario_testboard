#include <string.h>
#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/watchdog.h"
#include "boot_redirect.h"
#include "flash_upload.h"
#include "dhcp_server.h"
#include "dns_server.h"
#include "i2c_bus.h"
#include "sensors.h"
#include "vario.h"
#include "imu_vert.h"
#include "acc_cal.h"
#include "fusion.h"
#include "led.h"
#include "buzzer.h"
#include "dataflash.h"
#include "pmic.h"
#include <stdlib.h>
#include "tusb.h"
#include "lwip/init.h"
#include "lwip/netif.h"
#include "lwip/ip_addr.h"
#include "lwip/ip4.h"
#include "lwip/apps/httpd.h"
#include "lwip/timeouts.h"
#include "lwip/etharp.h"
#include "netif/ethernet.h"
#include "version.h" // generated fresh on every build — see GenerateVersion.cmake

// --------------------------------------------------------------------+
// X_VARIO firmware for the VarioV1 board (DEV_PCB\VarioV1): USB network
// (CDC-NCM) + web server + A/B firmware update over the web page. The I2C
// bus is checked for the board's barometer, IMU and RTC (i2c_bus.c), whose
// readings the page
// shows live (sensors.c); the barometer's samples give the climb rate
// (vario.c, barometer only so far) and the IMU the vertical acceleration
// (imu_vert.c); a Kalman filter combines both into the climb rate
// (fusion.c). Test controls for the rest of the board: RGB
// LED (led.c), piezo (buzzer.c), SPI data flash (dataflash.c), PMIC
// monitor and interrupt lines (pmic.c). Pin map in vario_pins.h.
//
// Single-core: core1 is never started. It stays parked in the boot ROM,
// which never reads flash — that's why CMakeLists.txt sets
// PICO_FLASH_ASSUME_CORE1_SAFE=1, so flash_safe_execute() (web upload,
// A/B flag writes) only has to mask core0's interrupts. If core1 is ever
// started, remove that define and call flash_safe_execute_core_init()
// on core1, or every flash write will be unsafe.
// --------------------------------------------------------------------+

// --------------------------------------------------------------------+
// Firmware version metadata.
//
// A plain global, deliberately NOT pinned to a fixed linker-section
// offset — the client-side JS UF2 parser (index.html) and flash_upload.c
// scan for its magic number instead of assuming a fixed byte offset.
// Layout magic(4) + version_epoch(4) + version_str(24) is what both
// scanners expect — keep the three in sync.
//
// version_str is git-describe-based when possible, falling back to the
// build timestamp otherwise (see GenerateVersion.cmake).
// --------------------------------------------------------------------+

#define FIRMWARE_INFO_MAGIC 0x46574931u // ASCII "FWI1" — must match flash_upload.c and index.html

typedef struct {
    uint32_t magic;
    uint32_t version_epoch;  // seconds since epoch — directly comparable
    char version_str[24];    // human-readable, for display
} firmware_info_t;

// "used" keeps it in the image even though only ssi_handler() reads it
// — the upload check refuses any image without this marker.
static const firmware_info_t __attribute__((used)) firmware_info = {
    .magic = FIRMWARE_INFO_MAGIC,
    .version_epoch = FIRMWARE_VERSION_EPOCH,
    .version_str = FIRMWARE_VERSION_STRING,
};

#ifndef BOOT_SLOT_ID
#error "BOOT_SLOT_ID must be defined by the build (0 = Slot A, 1 = Slot B)"
#endif
#define BOOT_SLOT_LABEL (BOOT_SLOT_ID == 0 ? "A" : "B")

// --------------------------------------------------------------------+
// TinyUSB Network <-> lwIP Glue
//
// USB descriptors (device/config/string/BOS) live in usb_descriptors.c
// and are set up for CDC-NCM, matching CFG_TUD_NCM in tusb_config.h.
// --------------------------------------------------------------------+

// Required by TinyUSB's net class driver (class/net/net_device.h)
uint8_t tud_network_mac_address[6] = {0x02, 0x00, 0x00, 0x00, 0x00, 0x01};

static struct netif net_netif;
static struct pbuf *received_frame = NULL;   // shared between tud_network_recv_cb() and service_traffic()

static err_t linkoutput_fn(struct netif *netif, struct pbuf *p) {
    (void) netif;

    // Give USB up to 3s to take the frame, then drop it (TCP resends on
    // its own). Covers both the narrow window right after boot before the
    // first tud_mount_cb() has fired, and a host that stops reading while
    // the link stays up (e.g. it went to sleep, or its driver hung) — a
    // wait without a deadline froze the main loop for good there.
    //
    // No host on the bus at all (powered from a plain USB power supply —
    // tud_connected() turns true only after a host's first setup packet):
    // drop at once. Otherwise the ARP announcement lwIP sends when the
    // interface comes up stalls the boot for the full 3s.
    if (!tud_connected()) return ERR_IF;
    absolute_time_t deadline = make_timeout_time_ms(3000);
    while (!time_reached(deadline)) {
        if (tud_ready() && tud_network_can_xmit(p->tot_len)) {
            tud_network_xmit(p, 0);
            return ERR_OK;
        }
        tud_task();
    }
    return ERR_IF;
}

static err_t netif_init_cb(struct netif *netif) {
    netif->mtu = CFG_TUD_NET_MTU;
    netif->flags = NETIF_FLAG_BROADCAST | NETIF_FLAG_ETHARP | NETIF_FLAG_LINK_UP;
    netif->name[0] = 'u';
    netif->name[1] = 's';
    netif->output = etharp_output;
    netif->linkoutput = linkoutput_fn;
    return ERR_OK;
}

void tud_network_init_cb(void) {
    // USB (re)init: drop any frame that was pending but never got processed
    if (received_frame) {
        pbuf_free(received_frame);
        received_frame = NULL;
    }
}

bool tud_network_recv_cb(const uint8_t *src, uint16_t size) {
    // Refuse a new frame until service_traffic() has drained the pending one
    if (received_frame) return false;

    struct pbuf *p = (size > 0) ? pbuf_alloc(PBUF_RAW, size, PBUF_POOL) : NULL;
    if (!p) {
        // Dropping this frame (empty, or lwIP's pbuf pool is exhausted).
        // The NCM driver only delivers the next frame — and only restarts
        // USB reception once its single receive buffer is empty — when
        // tud_network_recv_renew() is called, and service_traffic() only
        // does that after a frame it actually got. Without this, a drop
        // mid-buffer stalled all network reception until a USB replug.
        // Safe from inside this callback: the driver defers a nested
        // renew until this call returns (see its own re-entrancy guard).
        tud_network_recv_renew();
        return true;
    }

    pbuf_take(p, src, size);
    // Handed off to service_traffic(); deliberately NOT calling
    // net_netif.input() here — that would run ethernet_input() (and any
    // reply it triggers) reentrantly inside tud_task()'s own call stack,
    // which breaks outbound transmission.
    received_frame = p;
    return true;
}

uint16_t tud_network_xmit_cb(uint8_t *dst, void *ref, uint16_t arg) {
    (void) arg;
    struct pbuf *p = (struct pbuf *) ref;
    return pbuf_copy_partial(p, dst, p->tot_len, 0);
}

// Called once per main-loop iteration, after tud_task() has fully returned —
// so any reply ethernet_input() triggers (ARP reply, HTTP response) flows
// back through linkoutput_fn()'s tud_task() wait as a fresh top-level call
// rather than a reentrant one.
static void service_traffic(void) {
    if (received_frame) {
        // lwIP takes ownership of the pbuf on ERR_OK; only free it ourselves
        // if ethernet_input() did not accept it.
        if (net_netif.input(received_frame, &net_netif) != ERR_OK) {
            pbuf_free(received_frame);
        }
        received_frame = NULL;
        tud_network_recv_renew();
    }
}

#define INIT_IP4(a, b, c, d) { PP_HTONL(LWIP_MAKEU32(a, b, c, d)) }

// Fixed address in the IPv4 link-local (APIPA, RFC 3927) range. Windows
// self-assigns an address in this same 169.254.0.0/16 subnet automatically
// whenever DHCP doesn't answer, so the PC lands on the same subnet even
// without the DHCP server below.
static const ip4_addr_t ipaddr  = INIT_IP4(169, 254, 7, 1);
static const ip4_addr_t netmask = INIT_IP4(255, 255, 0, 0);
static const ip4_addr_t gateway = INIT_IP4(0, 0, 0, 0);

// Handed out via dhcp_server.c to whatever client is attached — a fixed
// single lease, since only one host is ever on the other end of this USB
// link.
static const ip4_addr_t dhcp_client_ip = INIT_IP4(169, 254, 7, 2);

static void init_lwip_network(void) {
    lwip_init();

    // tud_network_mac_address is the MAC the *host* adapter takes (it's
    // what the NCM descriptor advertises), so lwIP's own must differ —
    // flipping the last bit, same as TinyUSB's net_lwip_webserver example.
    net_netif.hwaddr_len = sizeof(tud_network_mac_address);
    memcpy(net_netif.hwaddr, tud_network_mac_address, sizeof(tud_network_mac_address));
    net_netif.hwaddr[5] ^= 0x01;

    // ethernet_input demuxes ARP vs IP frames carried over the USB link
    netif_add(&net_netif, &ipaddr, &netmask, &gateway, NULL, netif_init_cb, ethernet_input);
    netif_set_default(&net_netif);
    netif_set_up(&net_netif);

    // Windows self-assigns into our subnet without this (RFC 3927 APIPA
    // fallback); Android does not — it broadcasts DHCPDISCOVER repeatedly
    // and gives up with only an IPv6 link-local address. This answers
    // that DISCOVER/REQUEST.
    dhcp_server_init(&ipaddr, &dhcp_client_ip, &netmask);

    // Answers every DNS query with our own address — Android/iOS resolve
    // fixed hostnames (e.g. connectivitycheck.gstatic.com) before probing
    // them over HTTP to decide whether this network is "real". Paired
    // with the captive-portal CGI routes below, which answer those probes
    // with our page, so the OS offers to open it ("sign in to network").
    dns_server_init(&ipaddr);
}

// --------------------------------------------------------------------+
// Reboot / slot switch
//
// Both are deferred rather than triggered from the handler: rebooting
// right there would cut execution before the HTTP response has made it
// out over USB, leaving the browser's request hanging. The main loop
// acts once a short delay has given the response time to transmit.
// --------------------------------------------------------------------+
static bool reset_requested = false;
static absolute_time_t reset_at;

const char *reset_cgi_handler(int iIndex, int iNumParams, char *pcParam[], char *pcValue[]) {
    (void) iIndex; (void) iNumParams; (void) pcParam; (void) pcValue;
    reset_requested = true;
    reset_at = make_timeout_time_ms(500);
    return "/index.html";
}

// Manually switches to the other A/B slot and reboots, without uploading
// anything — e.g. to go back to the previously flashed build. The flash
// write itself also happens only after the delay, not in the handler.
static bool flip_requested = false;
static absolute_time_t flip_at;

const char *flip_slot_cgi_handler(int iIndex, int iNumParams, char *pcParam[], char *pcValue[]) {
    (void) iIndex; (void) iNumParams; (void) pcParam; (void) pcValue;
    flip_requested = true;
    flip_at = make_timeout_time_ms(500);
    return "/index.html";
}

// --------------------------------------------------------------------+
// Captive-portal probe routes. Android and Apple devices probe fixed URLs
// (resolved to us by dns_server.c) and expect an exact response (Android:
// a bare 204; Apple: a page whose body is exactly "Success") to confirm
// "this network has real internet". This device has none, so we serve
// our own index.html instead — that reads as "captive portal present",
// which makes the OS offer to open this page by itself.
// --------------------------------------------------------------------+
const char *captive_portal_cgi_handler(int iIndex, int iNumParams, char *pcParam[], char *pcValue[]) {
    (void) iIndex; (void) iNumParams; (void) pcParam; (void) pcValue;
    return "/index.html";
}

// --------------------------------------------------------------------+
// RV-3028 time from the browser: /rtcset?y=&mo=&d=&wd=&h=&mi=&s= (local
// time of the PC, weekday 0-6 as JS getDay()). Replies with the status,
// so the page sees the new RTC time at once.
// --------------------------------------------------------------------+
const char *rtcset_cgi_handler(int iIndex, int iNumParams, char *pcParam[], char *pcValue[]) {
    (void) iIndex;
    int v[7] = { -1, -1, -1, -1, -1, -1, -1 };
    static const char *const names[7] = { "y", "mo", "d", "wd", "h", "mi", "s" };
    for (int i = 0; i < iNumParams; i++) {
        for (int k = 0; k < 7; k++) {
            if (strcmp(pcParam[i], names[k]) == 0) v[k] = atoi(pcValue[i]);
        }
    }
    sensors_rtc_set(v[0], v[1], v[2], v[3], v[4], v[5], v[6]); // range-checked there
    return "/status.shtml";
}

// BMI270 ranges from the page: /imurange?acc=0-3&gyr=0-4 (register codes,
// see sensors.h). Replies with the status.
const char *imurange_cgi_handler(int iIndex, int iNumParams, char *pcParam[], char *pcValue[]) {
    (void) iIndex;
    int acc = -1, gyr = -1;
    for (int i = 0; i < iNumParams; i++) {
        if (strcmp(pcParam[i], "acc") == 0) acc = atoi(pcValue[i]);
        if (strcmp(pcParam[i], "gyr") == 0) gyr = atoi(pcValue[i]);
    }
    sensors_imu_set_range(acc, gyr); // range-checked there
    return "/status.shtml";
}

// Accelerometer calibration (acc_cal.h), replies with the status:
//   /acccal?cap=1                                start a 2 s capture
//   /acccal?ox=&oy=&oz=&sx=&sy=&sz=               set + save (all six needed)
//   /acccal?clear=1                              back to identity, record erased
const char *acccal_cgi_handler(int iIndex, int iNumParams, char *pcParam[], char *pcValue[]) {
    (void) iIndex;
    static const char *const names[6] = { "ox", "oy", "oz", "sx", "sy", "sz" };
    float v[6];
    int have = 0;
    for (int i = 0; i < iNumParams; i++) {
        if (strcmp(pcParam[i], "cap") == 0) acc_cal_capture_start();
        else if (strcmp(pcParam[i], "clear") == 0) acc_cal_clear();
        for (int k = 0; k < 6; k++) {
            if (strcmp(pcParam[i], names[k]) == 0) { v[k] = strtof(pcValue[i], NULL); have |= 1 << k; }
        }
    }
    if (have == 0x3F) acc_cal_set(&v[0], &v[3]); // range-checked there
    return "/status.shtml";
}

// BMP581 filtering from the page: /baroset?osrp=&osrt=&iirp=&iirt= (codes
// 0-7, all four needed, see sensors.h). Replies with the status.
const char *baroset_cgi_handler(int iIndex, int iNumParams, char *pcParam[], char *pcValue[]) {
    (void) iIndex;
    static const char *const names[4] = { "osrp", "osrt", "iirp", "iirt" };
    int v[4] = { -1, -1, -1, -1 };
    for (int i = 0; i < iNumParams; i++) {
        for (int k = 0; k < 4; k++) {
            if (strcmp(pcParam[i], names[k]) == 0) v[k] = atoi(pcValue[i]);
        }
    }
    sensors_baro_set(v[0], v[1], v[2], v[3]); // range-checked there
    return "/status.shtml";
}

// Kalman filter tuning (fusion.h), replies with the status:
//   /fusion?sh=&sa=&sb=   set all three (RAM only)
//   /fusion?reset=1       restart the filter
const char *fusion_cgi_handler(int iIndex, int iNumParams, char *pcParam[], char *pcValue[]) {
    (void) iIndex;
    float sh = -1.0f, sa = -1.0f, sb = -1.0f;
    for (int i = 0; i < iNumParams; i++) {
        if (strcmp(pcParam[i], "sh") == 0) sh = strtof(pcValue[i], NULL);
        else if (strcmp(pcParam[i], "sa") == 0) sa = strtof(pcValue[i], NULL);
        else if (strcmp(pcParam[i], "sb") == 0) sb = strtof(pcValue[i], NULL);
        else if (strcmp(pcParam[i], "reset") == 0) fusion_reset();
    }
    if (sh >= 0.0f && sa >= 0.0f && sb >= 0.0f) fusion_set_params(sh, sa, sb); // range-checked there
    return "/status.shtml";
}

// --------------------------------------------------------------------+
// Board test controls. Each replies with the status, so the page shows
// the new state at once. Unknown/out-of-range values are ignored.
//   /led?rgb=RRGGBB&br=0-255&mode=0|1&order=0|1  (any subset)
//   /buzz?mode=0-3&f=Hz&tone=0|1&beep=ms&sweep=1 (any subset)
//   /dflash?test=1
// --------------------------------------------------------------------+
const char *led_cgi_handler(int iIndex, int iNumParams, char *pcParam[], char *pcValue[]) {
    (void) iIndex;
    for (int i = 0; i < iNumParams; i++) {
        if (strcmp(pcParam[i], "rgb") == 0) led_set_color((uint32_t) strtoul(pcValue[i], NULL, 16));
        else if (strcmp(pcParam[i], "br") == 0) { int v = atoi(pcValue[i]); if (v >= 0 && v <= 255) led_set_brightness((uint8_t) v); }
        else if (strcmp(pcParam[i], "mode") == 0) led_set_mode((led_mode_t) atoi(pcValue[i]));
        else if (strcmp(pcParam[i], "order") == 0) led_set_order((led_order_t) atoi(pcValue[i]));
    }
    return "/status.shtml";
}

const char *buzz_cgi_handler(int iIndex, int iNumParams, char *pcParam[], char *pcValue[]) {
    (void) iIndex;
    // mode and frequency first, so "?mode=2&f=3000&beep=200" beeps with them
    for (int i = 0; i < iNumParams; i++) {
        if (strcmp(pcParam[i], "mode") == 0) buzzer_set_mode((buzz_mode_t) atoi(pcValue[i]));
        else if (strcmp(pcParam[i], "f") == 0) buzzer_set_freq((uint32_t) atoi(pcValue[i]));
    }
    for (int i = 0; i < iNumParams; i++) {
        if (strcmp(pcParam[i], "tone") == 0) buzzer_tone(atoi(pcValue[i]) != 0);
        else if (strcmp(pcParam[i], "beep") == 0) buzzer_beep((uint32_t) atoi(pcValue[i]));
        else if (strcmp(pcParam[i], "sweep") == 0) buzzer_sweep();
    }
    return "/status.shtml";
}

const char *dflash_cgi_handler(int iIndex, int iNumParams, char *pcParam[], char *pcValue[]) {
    (void) iIndex;
    for (int i = 0; i < iNumParams; i++) {
        if (strcmp(pcParam[i], "test") == 0 && atoi(pcValue[i]) == 1) dataflash_start_test();
    }
    return "/status.shtml";
}

static const tCGI cgi_handlers[] = {
    {"/led", led_cgi_handler},
    {"/buzz", buzz_cgi_handler},
    {"/dflash", dflash_cgi_handler},
    {"/rtcset", rtcset_cgi_handler},
    {"/imurange", imurange_cgi_handler},
    {"/acccal", acccal_cgi_handler},
    {"/fusion", fusion_cgi_handler},
    {"/baroset", baroset_cgi_handler},
    {"/reset", reset_cgi_handler},
    {"/flipslot", flip_slot_cgi_handler},
    {"/generate_204", captive_portal_cgi_handler},       // Android (primary + play.googleapis.com fallback)
    {"/gen_204", captive_portal_cgi_handler},             // Android (www.google.com fallback)
    {"/hotspot-detect.html", captive_portal_cgi_handler}  // Apple (iOS/macOS)
};

// --------------------------------------------------------------------+
// SSI status fields. html_files/status.shtml is positional: its line N
// is ssi_tags[N] here and lines[N] in index.html's handleStatus() — add
// new tags only at the end, in all three places. Tag names are limited
// to 8 characters (LWIP_HTTPD_MAX_TAG_NAME_LEN); a longer one silently
// never matches.
// --------------------------------------------------------------------+
static const char *ssi_tags[] = { "fwver", "slot", "peek", "flag", "upload", "i2c", "i2cscan", "imu", "baro", "rtc", "led", "buzz", "dflash", "pmic", "intpins", "vario", "imuvert", "acccal", "fusion", "baroraw", "baroset" };

static u16_t ssi_handler(int iIndex, char *pcInsert, int iInsertLen) {
    switch (iIndex) {
        case 0: // fwver
            return (u16_t) snprintf(pcInsert, iInsertLen, "%s", firmware_info.version_str);
        case 1: // slot — compile-time A/B slot this build runs from
            return (u16_t) snprintf(pcInsert, iInsertLen, "%s", BOOT_SLOT_LABEL);
        case 2: { // peek — raw look at the other slot's flash (its boot2
            // word and vector table), so a stale/blank/corrupted write
            // over there is visible directly rather than only inferred
            // from behavior.
            uint32_t boot2_word0, sp, pc;
            boot_redirect_peek_other_slot(&boot2_word0, &sp, &pc);
            return (u16_t) snprintf(pcInsert, iInsertLen, "boot2=%08lx sp=%08lx pc=%08lx",
                                     (unsigned long) boot2_word0, (unsigned long) sp, (unsigned long) pc);
        }
        case 3: { // flag — the A/B flag's live state (which slot is
            // sticky-selected, how many unconfirmed boot attempts).
            uint32_t current_slot, boot_attempts;
            if (!boot_redirect_peek_flag(&current_slot, &boot_attempts)) {
                return (u16_t) snprintf(pcInsert, iInsertLen, "no flag set");
            }
            return (u16_t) snprintf(pcInsert, iInsertLen, "current_slot=%s attempts=%lu",
                                     current_slot == 0 ? "A" : "B", (unsigned long) boot_attempts);
        }
        case 4: // upload — result of the most recent /upload attempt this boot
            return (u16_t) snprintf(pcInsert, iInsertLen, "%s", flash_upload_last_result());
        case 5: // i2c — known devices: "state,id;..." (barometer, IMU, RTC — see i2c_bus.h)
            return (u16_t) i2c_bus_format_devices(pcInsert, (size_t) iInsertLen);
        case 6: // i2cscan — every address that acknowledged in the last scan
            return (u16_t) i2c_bus_format_scan(pcInsert, (size_t) iInsertLen);
        case 7: // imu — BMI270 acc/gyr/temp (sensors.c)
            return (u16_t) sensors_format_imu(pcInsert, (size_t) iInsertLen);
        case 8: // baro — BMP581 pressure/temp
            return (u16_t) sensors_format_baro(pcInsert, (size_t) iInsertLen);
        case 9: // rtc — RV-3028 time + PORF
            return (u16_t) sensors_format_rtc(pcInsert, (size_t) iInsertLen);
        case 10: // led — "mode,brightness,order,RRGGBB" (led.c)
            return (u16_t) led_format_status(pcInsert, iInsertLen);
        case 11: // buzz — "mode,freq,playing" (buzzer.c)
            return (u16_t) buzzer_format_status(pcInsert, iInsertLen);
        case 12: // dflash — "JEDEC,runs,result" (dataflash.c)
            return (u16_t) dataflash_format_status(pcInsert, iInsertLen);
        case 13: // pmic — nPM1300 monitor (pmic.c)
            return (u16_t) pmic_format_status(pcInsert, iInsertLen);
        case 14: // intpins — GP22-25 levels "rtc,imu1,imu2,baro"
            return (u16_t) intpins_format_status(pcInsert, iInsertLen);
        case 15: // vario — barometric climb rate (vario.c)
            return (u16_t) vario_format_status(pcInsert, iInsertLen);
        case 16: // imuvert — orientation-free vertical acceleration (imu_vert.c)
            return (u16_t) imu_vert_format_status(pcInsert, iInsertLen);
        case 17: // acccal — accelerometer calibration + capture state (acc_cal.c)
            return (u16_t) acc_cal_format_status(pcInsert, iInsertLen);
        case 18: // fusion — Kalman filter: altitude, climb rate, accel offset (fusion.c)
            return (u16_t) fusion_format_status(pcInsert, iInsertLen);
        case 19: // baroraw — the last 8 BMP581 samples, raw, with sequence number
            return (u16_t) sensors_format_baroraw(pcInsert, iInsertLen);
        case 20: // baroset — BMP581 oversampling / IIR codes + OSR_EFF
            return (u16_t) sensors_format_baroset(pcInsert, iInsertLen);
        default:
            return 0;
    }
}

int main() {
    // Literal first thing: before anything touches any hardware, so
    // there's nothing to unwind if this jumps into the other slot and
    // never returns.
    boot_redirect_maybe_jump();

    stdio_init_all(); // no-op for output: UART and USB stdio are both disabled (see CMakeLists.txt)

    // Outputs to a safe state first: data flash /CS high (no pull-up on
    // the board), piezo EN1/EN2 + DIN low, LED off.
    dataflash_init();
    acc_cal_init();   // stored accelerometer calibration, from the data flash
    buzzer_init();
    led_init();
    intpins_init();
    i2c_bus_init();
    sensors_init(); // BMI270 config upload blocks ~0.8s here (before USB starts)

    // USB stack, lwIP network interface & HTTP server
    tusb_init();
    init_lwip_network();

    http_set_cgi_handlers(cgi_handlers, TU_ARRAY_SIZE(cgi_handlers));
    http_set_ssi_handler(ssi_handler, ssi_tags, TU_ARRAY_SIZE(ssi_tags));
    httpd_init();

    // Deliberately delayed, not confirmed immediately at boot: this is
    // the A/B auto-rollback safety net (see boot_redirect.h) — a slot
    // that crashes or hangs shortly after boot should NOT get to mark
    // itself healthy first. A few seconds of stable operation is a much
    // more meaningful signal than merely having reached this line.
    bool health_confirmed = false;
    absolute_time_t confirm_health_at = make_timeout_time_ms(3000);

    // I2C presence check + bus scan once a second (~15-20ms blocking each,
    // see i2c_bus_scan()). The first one 1s after boot, so every device
    // is well past its power-on start-up.
    absolute_time_t next_i2c_scan_at = make_timeout_time_ms(1000);
    // Sensor readings at 10Hz — the page's poll rate.
    absolute_time_t next_sensor_poll_at = make_timeout_time_ms(100);
    // IMU data at ~100Hz (the accelerometer's data rate; dt is measured per sample)
    absolute_time_t next_imu_at = make_timeout_time_ms(10);
    // nPM1300 monitor at 4Hz (each poll reads the ADC started by the previous one)
    absolute_time_t next_pmic_poll_at = make_timeout_time_ms(250);

    while (true) {
        tud_task();             // TinyUSB device stack
        service_traffic();      // deferred processing of the last received frame
        sys_check_timeouts();   // lwIP timers

        if (!health_confirmed && time_reached(confirm_health_at)) {
            boot_redirect_confirm_healthy();
            health_confirmed = true;
        }
        if (reset_requested && time_reached(reset_at)) {
            watchdog_reboot(0, 0, 0);
        }
        if (flip_requested && time_reached(flip_at)) {
            boot_redirect_request_switch();
            watchdog_reboot(0, 0, 0); // a real reset — boot_redirect_maybe_jump() picks up the flag from there
        }
        flash_upload_poll(); // reboots a short delay after a successful /upload flips the flag

        if (time_reached(next_i2c_scan_at)) {
            i2c_bus_scan();
            sensors_retry(); // re-inits a sensor that answers now but isn't running
            next_i2c_scan_at = make_timeout_time_ms(1000);
        }
        sensors_baro_task(); // new barometer sample (50Hz) -> vario
        if (time_reached(next_imu_at)) {
            sensors_imu_task(); // acc + gyro -> vertical acceleration
            // Fixed 10ms grid (not "10ms after this read", which gave
            // 84Hz); after a stall (I2C scan, flash write) start a new grid
            // instead of catching up with a burst of reads.
            next_imu_at = delayed_by_ms(next_imu_at, 10);
            if (time_reached(next_imu_at)) next_imu_at = make_timeout_time_ms(10);
        }
        if (time_reached(next_sensor_poll_at)) {
            sensors_poll();
            next_sensor_poll_at = make_timeout_time_ms(100);
        }
        if (time_reached(next_pmic_poll_at)) {
            pmic_poll();
            next_pmic_poll_at = make_timeout_time_ms(250);
        }
        led_task();       // LED frames (rainbow) / changes
        buzzer_task();    // ends beeps, steps the sweep
        dataflash_task(); // advances a running erase/program/verify test
    }

    return 0;
}
