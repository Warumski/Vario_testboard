#ifndef BOOT_REDIRECT_H
#define BOOT_REDIRECT_H

#include <stdint.h>
#include <stdbool.h>

// --------------------------------------------------------------------+
// A/B boot redirect — foundation for web-based firmware updates.
//
// No separate always-resident "chooser" binary. The same firmware is
// built twice, at two different flash origins (Slot A = 0x10000000,
// exactly where BOOTSEL/UF2 drag-and-drop always writes; Slot B = a
// fixed higher offset, only ever reachable via the redirect below).
// Every build checks a small persistent flag first thing in main(); if
// it names this slot as "departing" for a switch, it jumps into the
// other slot via a software jump — set VTOR, load SP/PC from the target's
// vector table, branch; no actual hardware reset — then never returns.
// jump_to_reset_handler() in boot_redirect.c deliberately mirrors, near
// instruction for instruction, boot2's own real hand-off routine
// (exit_from_boot2.S's vector_into_flash, which runs on every single
// normal cold boot): set VTOR to the target vector table, THEN load SP/PC
// from that same address, THEN branch. That ordering matters — an earlier
// version of this skipped the VTOR write, on the mistaken theory that a
// normal boot leaves VTOR at its hardware default all through crt0/
// runtime_init and only points it at the app's real vector table via
// runtime_init_install_ram_vector_table() much later. That's wrong: boot2
// sets VTOR to the flash-resident vector table immediately, before ever
// jumping into crt0; the later runtime_init step just re-points VTOR from
// that flash copy to a faster RAM copy. So skipping the VTOR write was
// itself the deviation from how a real boot behaves, not a fix for one.
//
// A different approach — watchdog_reboot() with a non-zero pc/sp, a REAL
// hardware reset that chain-loads via the bootrom's own scratch-register
// mechanism (the same one a UF2/BOOTSEL reboot uses internally) — was
// also tried and reverted. RP2040's bootrom always starts execution at
// 0x10000000 on every real reset, unconditionally, so the other slot's
// own boot2 (which configures QSPI/XIP for flash reads) never runs no
// matter which mechanism triggers the jump — and a real reset resets
// essentially everything except the oscillators, almost certainly
// including QSPI/XIP, with nothing left to reconfigure it for the target
// slot. The plain software jump avoids this because it never resets
// anything, so whichever slot's boot2 genuinely ran at the last real cold
// boot stays configured correctly across the jump.
//
// Selection is STICKY: current_slot names which slot should run, and
// persists across ordinary power cycles until deliberately changed — a
// real reset always lands on Slot A first (boot2 is hard-wired to
// 0x10000000, unconditionally, on every cold boot), so it's Slot A's
// boot_redirect_maybe_jump() that reads current_slot each time and
// decides whether to redirect into Slot B.
//
// Sticky selection alone would be a real lockout risk: BOOTSEL/UF2
// flashing can only ever write within a slot's own address range, never
// touching the flag sector — so a broken Slot B with a persistently-
// sticky flag would keep getting redirected into forever, no matter how
// many times Slot A gets BOOTSEL-reflashed (even with a different file).
// boot_attempts is the safety net: incremented each time Slot A is about
// to redirect into a non-default slot, and reset to 0 only once that
// slot proves itself healthy (boot_redirect_confirm_healthy(), called
// from the main loop after running stably for a few seconds — NOT
// immediately at boot, so a slot that crashes or hangs early never gets
// to confirm). After BOOT_MAX_ATTEMPTS consecutive unconfirmed attempts,
// Slot A stops redirecting and reclaims itself as current_slot — no
// BOOTSEL, no button, no physical intervention needed. Verified on real
// hardware: a deliberately-broken build that never confirms healthy gets
// auto-reclaimed away from after exactly BOOT_MAX_ATTEMPTS power cycles.
// The other slot's vector table is also sanity-checked before ever
// attempting the jump (see boot_redirect_other_slot_looks_valid()); if it
// looks blank/corrupted, that's an immediate reclaim, not a wasted retry.
//
// Even so, this logic must not be the ONLY way out if it ever turns out
// to have some other bug BOOTSEL itself doesn't share. See the standalone
// "erase flag" .uf2 (built alongside the two slot targets) for an
// absolute last resort: it writes nothing but blank data to the flag
// sector, independent of any of this logic — also verified working.
// --------------------------------------------------------------------+

#define BOOT_FLAG_MAGIC        0x424F4F32u // ASCII-ish "BOO2" (bumped: flag format changed)
#define BOOT_FLAG_FLASH_OFFSET 0x00080000u // offset from flash start (0x10000000)
#define BOOT_MAX_ATTEMPTS      3u          // consecutive unconfirmed attempts before auto-reclaim

typedef struct {
    uint32_t magic;
    uint32_t current_slot;   // which slot should be running — sticky, persists until changed
    uint32_t boot_attempts;  // consecutive un-confirmed attempts to boot current_slot
    uint32_t reserved;
} boot_flag_t;

// Cheap plausibility check on the other slot's vector table (SP looks
// like a RAM address, PC falls within that slot's flash range with the
// Thumb bit set) — catches blank/corrupted/partially-written flash before
// ever jumping into it, or (see flash_upload.c) before trusting a
// just-completed upload enough to flip the sticky flag toward it. Not a
// real integrity check (no checksum) — just "this isn't obviously garbage."
bool boot_redirect_other_slot_looks_valid(void);

// Diagnostic-only: raw peek at the other slot's boot2 word and vector
// table (SP, PC), read straight out of XIP flash — surfaced via the
// "peek" field on the web page, to see the other slot's raw state
// directly rather than only inferring it from behavior. Safe to call any
// time; never touches flash write state, just dereferences memory-mapped
// XIP.
void boot_redirect_peek_other_slot(uint32_t *boot2_word0, uint32_t *sp, uint32_t *pc);

// Diagnostic-only: raw look at the flag itself. Returns false (leaving
// *current_slot/*boot_attempts untouched) if no valid flag is set.
bool boot_redirect_peek_flag(uint32_t *current_slot, uint32_t *boot_attempts);

// Call as the literal first thing in main(), before any other init.
// Jumps into the other slot and never returns if the flag says it should
// be running (and it looks bootable, and attempts aren't exhausted);
// otherwise returns normally — including the auto-reclaim case, which
// updates the flag (current_slot = me, attempts = 0) before returning.
void boot_redirect_maybe_jump(void);

// Call once, a few seconds into a stable main loop (not immediately at
// boot) — resets boot_attempts to 0, confirming this slot is healthy so
// it won't be auto-rolled-back away from. Safe/cheap to call repeatedly;
// no-ops once already confirmed (or if this slot isn't current_slot,
// which shouldn't normally happen). Uses flash_safe_execute(), same as
// boot_redirect_request_switch() — needed this late, since interrupts
// are up by then.
void boot_redirect_confirm_healthy(void);

// Writes the flag to select the OTHER slot next boot (current_slot =
// whichever slot this isn't, attempts reset to 0 for the fresh attempt).
// Caller is responsible for rebooting afterward (watchdog_reboot with
// pc=0 — a real reset, not a chain-load) once it's safe to do so.
// Returns true on success.
bool boot_redirect_request_switch(void);

#endif
