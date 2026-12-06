#include <string.h>
#include <stdio.h>
#include "flash_upload.h"
#include "boot_redirect.h"
#include "hardware/flash.h"
#include "hardware/watchdog.h"
#include "pico/flash.h"
#include "pico/time.h"
#include "pico/error.h"
#include "lwip/apps/httpd.h"
#include "lwip/pbuf.h"

#ifndef OTHER_SLOT_FLASH_ORIGIN
#error "OTHER_SLOT_FLASH_ORIGIN must be defined by the build"
#endif
#ifndef OTHER_SLOT_FLASH_LENGTH
#error "OTHER_SLOT_FLASH_LENGTH must be defined by the build"
#endif

#define FLASH_BASE 0x10000000u

#define UF2_BLOCK_SIZE             512u
#define UF2_PAYLOAD_OFFSET         32u
#define UF2_MAX_PAYLOAD            256u // firmware bytes carried per 512-byte block (RP2040 UF2s always use 256)
#define UF2_MAGIC_START0           0x0A324655u
#define UF2_MAGIC_START1           0x9E5D5157u
#define UF2_MAGIC_END              0x0AB16F30u
#define UF2_FLAG_FAMILY_ID_PRESENT 0x00002000u
#define RP2040_FAMILY_ID           0xe48bff56u
#define FIRMWARE_INFO_MAGIC        0x46574931u // must match X_VARIO.c's FIRMWARE_INFO_MAGIC
// A bare 4-byte magic match isn't a strong enough signal on its own —
// verified empirically against a real build that a coincidental match
// elsewhere in ~100KB of compiled code/data does happen. Also requiring
// the following 4 bytes to look like a plausible recent Unix timestamp
// (matching X_VARIO.c's index.html JS check) cuts the false-positive rate
// enormously for a cheap check.
#define FW_EPOCH_MIN 1700000000u // ~Nov 2023 — generous, shouldn't need updating often
#define FW_EPOCH_MAX 2000000000u // ~May 2033
#define MAGIC_SCAN_TAIL_LEN 8u    // magic(4) + epoch(4) — enough to always fully capture both even if they straddle a chunk boundary

// --------------------------------------------------------------------+
// Streaming upload state — one static instance, reset fresh at the start
// of every POST (httpd_post_begin), so an abandoned previous upload
// (browser closed mid-transfer, etc.) never lingers into the next one.
// --------------------------------------------------------------------+
typedef struct {
    bool active;
    bool error;
    char error_msg[80];

    uint32_t declared_num_blocks; // from the first block; 0 until known
    uint32_t next_block_no;       // strict sequential order required
    uint32_t write_cursor;        // bytes written so far, relative to OTHER_SLOT_FLASH_ORIGIN

    uint8_t block_buf[UF2_BLOCK_SIZE]; // reassembles one UF2 block at a time from arbitrary pbuf chunk sizes
    uint32_t block_buf_len;

    uint8_t sector_buf[FLASH_SECTOR_SIZE]; // stages up to one sector before a single batched flash write
    uint32_t sector_base;                  // relative offset (from OTHER_SLOT_FLASH_ORIGIN) this sector_buf covers
    bool sector_buf_valid;

    uint8_t magic_scan_tail[MAGIC_SCAN_TAIL_LEN]; // last bytes of the previous payload, so the magic scan catches a magic+epoch pair straddling a block boundary
    bool found_firmware_magic;
} upload_state_t;

static upload_state_t g_upload;

static char g_last_result[96] = "no upload yet";

static bool g_reboot_pending = false;
static absolute_time_t g_reboot_at;

const char *flash_upload_last_result(void) {
    return g_last_result;
}

void flash_upload_poll(void) {
    if (g_reboot_pending && time_reached(g_reboot_at)) {
        watchdog_reboot(0, 0, 0);
    }
}

static void set_error(const char *msg) {
    if (g_upload.error) return; // keep the first error
    g_upload.error = true;
    strncpy(g_upload.error_msg, msg, sizeof(g_upload.error_msg) - 1);
    g_upload.error_msg[sizeof(g_upload.error_msg) - 1] = '\0';
}

static uint32_t read_u32(const uint8_t *p) {
    return (uint32_t) p[0] | ((uint32_t) p[1] << 8) | ((uint32_t) p[2] << 16) | ((uint32_t) p[3] << 24);
}

// --------------------------------------------------------------------+
// Flash write — batched per sector, one flash_safe_execute() call per
// 4KB rather than per 256-byte page: interrupts (USB, timers) are live by
// the time an upload can happen, unlike boot_redirect_maybe_jump()'s
// early-boot direct writes, and each call masks them for its duration.
// --------------------------------------------------------------------+
typedef struct {
    uint32_t offset; // absolute flash offset, relative to FLASH_BASE
    const uint8_t *data;
} flush_ctx_t;

static void flush_sector_unsafe(void *param) {
    flush_ctx_t *ctx = (flush_ctx_t *) param;
    flash_range_erase(ctx->offset, FLASH_SECTOR_SIZE);
    flash_range_program(ctx->offset, ctx->data, FLASH_SECTOR_SIZE);
}

// Erases+programs the currently-staged sector, if any. Safe/cheap no-op
// if nothing is staged.
static bool flush_staged_sector(void) {
    if (!g_upload.sector_buf_valid) return true;

    uint32_t abs_offset = (OTHER_SLOT_FLASH_ORIGIN - FLASH_BASE) + g_upload.sector_base;
    flush_ctx_t ctx = { .offset = abs_offset, .data = g_upload.sector_buf };
    bool ok = flash_safe_execute(flush_sector_unsafe, &ctx, 2000) == PICO_OK;
    g_upload.sector_buf_valid = false;
    return ok;
}

// Scans this payload (plus a few carried-over bytes from the previous
// one) for firmware_info_t's own magic number FOLLOWED BY a plausible
// version_epoch — confirms the image is genuinely built by this project,
// not just something that happens to contain a coincidental 4-byte
// match. A bare magic-only check isn't strong enough on its own: verified
// against a real build that a coincidental match does happen somewhere in
// ~100KB of compiled code/data well before the real struct.
static void scan_for_firmware_magic(const uint8_t *payload, uint32_t len) {
    if (g_upload.found_firmware_magic) return;

    uint8_t window[MAGIC_SCAN_TAIL_LEN + 256];
    memcpy(window, g_upload.magic_scan_tail, MAGIC_SCAN_TAIL_LEN);
    uint32_t copy_len = len > sizeof(window) - MAGIC_SCAN_TAIL_LEN
        ? (uint32_t) (sizeof(window) - MAGIC_SCAN_TAIL_LEN) : len;
    memcpy(window + MAGIC_SCAN_TAIL_LEN, payload, copy_len);
    uint32_t window_len = MAGIC_SCAN_TAIL_LEN + copy_len;

    for (uint32_t i = 0; i + 8 <= window_len; i++) { // need magic(4) + epoch(4) both available
        if (read_u32(&window[i]) == FIRMWARE_INFO_MAGIC) {
            uint32_t epoch = read_u32(&window[i + 4]);
            if (epoch >= FW_EPOCH_MIN && epoch <= FW_EPOCH_MAX) {
                g_upload.found_firmware_magic = true;
                break;
            }
            // else: false positive — keep scanning
        }
    }

    if (len >= MAGIC_SCAN_TAIL_LEN) {
        memcpy(g_upload.magic_scan_tail, payload + len - MAGIC_SCAN_TAIL_LEN, MAGIC_SCAN_TAIL_LEN);
    } else if (len > 0) {
        // Defensive: our own blocks are always 256-byte payloads, so this
        // shouldn't happen in practice, but handle a tiny payload anyway.
        memmove(g_upload.magic_scan_tail, g_upload.magic_scan_tail + len, MAGIC_SCAN_TAIL_LEN - len);
        memcpy(g_upload.magic_scan_tail + (MAGIC_SCAN_TAIL_LEN - len), payload, len);
    }
}

// Validates and processes exactly one 512-byte UF2 block, staging its
// payload into the current sector buffer (flushing the previous sector
// first if this block crosses into a new one).
static void process_one_block(const uint8_t *block) {
    if (g_upload.error) return;

    uint32_t magic0 = read_u32(&block[0]);
    uint32_t magic1 = read_u32(&block[4]);
    uint32_t flags = read_u32(&block[8]);
    uint32_t target_addr = read_u32(&block[12]);
    uint32_t payload_size = read_u32(&block[16]);
    uint32_t block_no = read_u32(&block[20]);
    uint32_t num_blocks = read_u32(&block[24]);
    uint32_t family_id = read_u32(&block[28]);
    uint32_t magic_end = read_u32(&block[UF2_BLOCK_SIZE - 4]);

    if (magic0 != UF2_MAGIC_START0 || magic1 != UF2_MAGIC_START1 || magic_end != UF2_MAGIC_END) {
        set_error("invalid UF2 block markers");
        return;
    }
    if ((flags & UF2_FLAG_FAMILY_ID_PRESENT) && family_id != RP2040_FAMILY_ID) {
        set_error("wrong chip family");
        return;
    }
    if (payload_size == 0 || payload_size > UF2_MAX_PAYLOAD) {
        set_error("unexpected UF2 payload size");
        return;
    }
    if (g_upload.declared_num_blocks == 0) {
        if (num_blocks == 0) {
            set_error("num_blocks is zero");
            return;
        }
        g_upload.declared_num_blocks = num_blocks;
    } else if (num_blocks != g_upload.declared_num_blocks) {
        set_error("inconsistent block count partway through the upload");
        return;
    }
    if (block_no != g_upload.next_block_no) {
        set_error("blocks arrived out of order");
        return;
    }
    if (target_addr < OTHER_SLOT_FLASH_ORIGIN ||
        target_addr + payload_size > OTHER_SLOT_FLASH_ORIGIN + OTHER_SLOT_FLASH_LENGTH) {
        set_error("a block targets an address outside the inactive slot");
        return;
    }
    uint32_t rel_offset = target_addr - OTHER_SLOT_FLASH_ORIGIN;
    if (rel_offset != g_upload.write_cursor) {
        set_error("non-contiguous block layout");
        return;
    }

    scan_for_firmware_magic(&block[UF2_PAYLOAD_OFFSET], payload_size);

    uint32_t this_sector_base = (rel_offset / FLASH_SECTOR_SIZE) * FLASH_SECTOR_SIZE;
    if (!g_upload.sector_buf_valid) {
        memset(g_upload.sector_buf, 0xFF, sizeof(g_upload.sector_buf));
        g_upload.sector_base = this_sector_base;
        g_upload.sector_buf_valid = true;
    } else if (this_sector_base != g_upload.sector_base) {
        if (!flush_staged_sector()) {
            set_error("flash write failed");
            return;
        }
        memset(g_upload.sector_buf, 0xFF, sizeof(g_upload.sector_buf));
        g_upload.sector_base = this_sector_base;
        g_upload.sector_buf_valid = true;
    }

    uint32_t sector_rel = rel_offset - g_upload.sector_base;
    // A block must fit inside the one sector it starts in. Real RP2040 UF2s
    // always do (256-byte payloads, 256-aligned), but a hand-made file with
    // a shorter block earlier would shift every later one off alignment,
    // and the memcpy below would then run past the end of sector_buf.
    if (sector_rel + payload_size > FLASH_SECTOR_SIZE) {
        set_error("a block straddles a flash sector boundary");
        return;
    }
    memcpy(g_upload.sector_buf + sector_rel, &block[UF2_PAYLOAD_OFFSET], payload_size);

    g_upload.write_cursor += payload_size;
    g_upload.next_block_no += 1;
}

// --------------------------------------------------------------------+
// lwIP httpd POST callbacks — called directly by name (see
// lwip/apps/httpd.h), not registered through a function pointer table.
// --------------------------------------------------------------------+

err_t httpd_post_begin(void *connection, const char *uri, const char *http_request,
                        u16_t http_request_len, int content_len, char *response_uri,
                        u16_t response_uri_len, u8_t *post_auto_wnd) {
    (void) connection; (void) http_request; (void) http_request_len;
    (void) response_uri; (void) response_uri_len;

    if (strcmp(uri, FLASH_UPLOAD_URI) != 0) {
        return ERR_ARG; // not our endpoint
    }

    memset(&g_upload, 0, sizeof(g_upload));
    g_upload.active = true;
    *post_auto_wnd = 1; // let httpd manage the TCP receive window

    if (content_len >= 0) {
        if ((uint32_t) content_len % UF2_BLOCK_SIZE != 0) {
            set_error("upload size is not a multiple of 512 bytes - not a UF2 block stream");
        } else if ((uint32_t) content_len / UF2_BLOCK_SIZE * UF2_MAX_PAYLOAD > OTHER_SLOT_FLASH_LENGTH) {
            // Compares the firmware bytes the blocks carry, not the UF2
            // stream size — that's twice as big, which used to cap web
            // uploads at half the slot (256KB).
            set_error("upload is larger than the inactive slot's flash budget");
        }
    }

    return ERR_OK; // accept regardless — a clean failure is reported at post_finished, not a dropped connection
}

err_t httpd_post_receive_data(void *connection, struct pbuf *p) {
    (void) connection;
    if (!g_upload.active) {
        pbuf_free(p);
        return ERR_OK;
    }

    for (struct pbuf *q = p; q != NULL; q = q->next) {
        const uint8_t *src = (const uint8_t *) q->payload;
        uint16_t remaining = q->len;

        while (remaining > 0 && !g_upload.error) {
            uint32_t need = UF2_BLOCK_SIZE - g_upload.block_buf_len;
            uint32_t take = remaining < need ? remaining : need;
            memcpy(g_upload.block_buf + g_upload.block_buf_len, src, take);
            g_upload.block_buf_len += take;
            src += take;
            remaining = (uint16_t) (remaining - take);

            if (g_upload.block_buf_len == UF2_BLOCK_SIZE) {
                process_one_block(g_upload.block_buf);
                g_upload.block_buf_len = 0;
            }
        }
    }

    pbuf_free(p);
    return ERR_OK;
}

void httpd_post_finished(void *connection, char *response_uri, u16_t response_uri_len) {
    (void) connection;

    // Always serve the same page back — the actual result is picked up
    // via SSI polling (flash_upload_last_result()), same pattern as
    // every other live value on this page. Simpler than trying to thread
    // a dynamic response body through this callback (it can only name a
    // static file to serve).
    snprintf(response_uri, response_uri_len, "/index.html");

    if (!g_upload.active) {
        strcpy(g_last_result, "FAILED: no upload was in progress");
        return;
    }
    g_upload.active = false;

    if (g_upload.block_buf_len != 0 && !g_upload.error) {
        set_error("upload ended mid-block");
    }
    if (!g_upload.error && !flush_staged_sector()) {
        set_error("flash write failed");
    }
    if (!g_upload.error && g_upload.next_block_no != g_upload.declared_num_blocks) {
        set_error("upload ended before all blocks arrived");
    }
    if (!g_upload.error && !g_upload.found_firmware_magic) {
        set_error("no firmware marker found in the upload - refusing to trust it");
    }
    if (!g_upload.error && !boot_redirect_other_slot_looks_valid()) {
        set_error("written image failed the post-write sanity check");
    }

    if (g_upload.error) {
        snprintf(g_last_result, sizeof(g_last_result), "FAILED: %s", g_upload.error_msg);
        return;
    }

    if (!boot_redirect_request_switch()) {
        strcpy(g_last_result, "FAILED: write succeeded but could not update the boot flag");
        return;
    }

    strcpy(g_last_result, "OK - rebooting into the new slot...");
    g_reboot_pending = true;
    g_reboot_at = make_timeout_time_ms(800); // give this HTTP response time to actually reach the browser first
}
