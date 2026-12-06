#ifndef FLASH_UPLOAD_H
#define FLASH_UPLOAD_H

// --------------------------------------------------------------------+
// Real firmware upload — writes into the currently-inactive slot.
//
// The distributed release artifact is one combined .uf2 containing both
// slots' builds concatenated together (see CMakeLists.txt's ConcatUf2.py
// step) — BOOTSEL always uses the whole thing (harmlessly refreshes both
// slots at once). For a web upload, the browser parses that same file,
// filters it down to just the UF2 blocks whose target address falls
// inside whichever slot is currently inactive, and POSTs only that
// (still as raw, self-describing UF2 blocks — untouched from the
// original file) to FLASH_UPLOAD_URI.
//
// The device treats the upload as untrusted regardless of what the
// browser already checked: httpd_post_receive_data() (in flash_upload.c)
// re-validates every UF2 block's own markers/family/target-address as it
// streams in, writes it straight into flash (batched per 4KB sector
// through flash_safe_execute(), never buffering the whole image in RAM),
// and only flips the sticky A/B flag (boot_redirect_request_switch()) if
// the *entire* upload completed cleanly: every declared block arrived in
// order, a genuine firmware marker (firmware_info_t's magic) was found
// somewhere in the stream, and the freshly-written image passes the same
// boot_redirect_other_slot_looks_valid() sanity check the boot-time
// redirect itself relies on. Any failure at any point leaves the flag
// untouched — the device keeps running whatever it was already running.
// --------------------------------------------------------------------+

#define FLASH_UPLOAD_URI "/upload"

// Call every iteration of the main loop, alongside the existing deferred
// reset/redirect checks in X_VARIO.c — triggers the actual reboot a short
// delay after a successful upload flips the sticky slot flag, giving the
// HTTP response time to actually reach the browser first.
void flash_upload_poll(void);

// Human-readable result of the most recent upload attempt this boot, for
// display via SSI (e.g. "no upload yet", "OK — rebooting...", or
// "FAILED: <reason>"). Never NULL.
const char *flash_upload_last_result(void);

#endif
