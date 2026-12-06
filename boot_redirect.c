#include <string.h>
#include "boot_redirect.h"
#include "hardware/flash.h"
#include "pico/flash.h"
#include "pico/multicore.h"
#include "pico/error.h"

#ifndef BOOT_SLOT_ID
#error "BOOT_SLOT_ID must be defined by the build (0 = Slot A, 1 = Slot B)"
#endif
#ifndef OTHER_SLOT_FLASH_ORIGIN
#error "OTHER_SLOT_FLASH_ORIGIN must be defined by the build"
#endif
#ifndef OTHER_SLOT_FLASH_LENGTH
#error "OTHER_SLOT_FLASH_LENGTH must be defined by the build"
#endif

#define FLASH_BASE 0x10000000u
#define RAM_BASE   0x20000000u
#define RAM_END    0x20042000u // 264KB SRAM (banks 0-5) — true for every RP2040

static const boot_flag_t *boot_flag_ptr(void) {
    return (const boot_flag_t *) (FLASH_BASE + BOOT_FLAG_FLASH_OFFSET);
}

// Guards against jumping into blank/corrupted/partially-written flash — if
// the other slot's UF2 flash didn't actually land correctly, its vector
// table can read back as erased flash (0xFFFFFFFF) or garbage. Blindly
// loading that into SP/PC and branching is a full CPU lockup (VTOR now
// also points at garbage, so even the fault handler is garbage) — which
// looks exactly like a dead, unrecognized USB device. This is a cheap
// plausibility check, not a real integrity check (that's what
// flash_upload.c's firmware-marker scan and the auto-rollback attempt
// counter are for); it only protects against the "flash wasn't actually
// written" failure mode.
bool boot_redirect_other_slot_looks_valid(void) {
    const uint32_t *vt = (const uint32_t *) (OTHER_SLOT_FLASH_ORIGIN + 0x100u);
    uint32_t sp = vt[0];
    uint32_t pc = vt[1];
    // sp == RAM_END is the normal, expected initial stack pointer (points
    // one-past-the-end of RAM — standard ARM convention, since the first
    // push pre-decrements before writing). Only reject sp strictly beyond it.
    if (sp < RAM_BASE || sp > RAM_END) return false;
    if (pc < (OTHER_SLOT_FLASH_ORIGIN) || pc >= (OTHER_SLOT_FLASH_ORIGIN + OTHER_SLOT_FLASH_LENGTH)) return false;
    if ((pc & 1u) == 0) return false; // Thumb bit must be set on every Cortex-M code address
    return true;
}

void boot_redirect_peek_other_slot(uint32_t *boot2_word0, uint32_t *sp, uint32_t *pc) {
    const uint32_t *boot2 = (const uint32_t *) (OTHER_SLOT_FLASH_ORIGIN);
    const uint32_t *vt = (const uint32_t *) (OTHER_SLOT_FLASH_ORIGIN + 0x100u);
    *boot2_word0 = boot2[0];
    *sp = vt[0];
    *pc = vt[1];
}

bool boot_redirect_peek_flag(uint32_t *current_slot, uint32_t *boot_attempts) {
    const boot_flag_t *flag = boot_flag_ptr();
    if (flag->magic != BOOT_FLAG_MAGIC) return false;
    *current_slot = flag->current_slot;
    *boot_attempts = flag->boot_attempts;
    return true;
}

// Software jump into the other slot's reset handler — deliberately NOT a
// hardware reset. RP2040's bootrom always starts execution at 0x10000000
// on every real reset, unconditionally — meaning Slot B's own boot2 (the
// code that configures QSPI/XIP for flash reads) can NEVER run, under any
// circumstance, no matter how we get there. A software jump that skips
// straight to the vector table therefore relies on QSPI/XIP already
// being correctly configured by whatever ran before — which holds here,
// because we never reset anything, so Slot A's own (already-executed)
// boot2 setup is still intact. (watchdog_reboot()'s hardware chain-load
// was tried instead of this and reverted — it resets essentially
// everything, which almost certainly wipes that same QSPI/XIP
// configuration with nothing left to re-establish it for Slot B, since
// its boot2 still never runs either way.)
//
// This mirrors, instruction for instruction, boot2's own real hand-off
// routine (exit_from_boot2.S's vector_into_flash — what runs on literally
// every normal cold boot): set VTOR to the target vector table FIRST,
// then load SP/PC from that exact address, then branch. Also deliberately
// does NOT disable interrupts around the jump, matching boot2 — an
// earlier version did, and since this jump never resets anything, that
// left interrupts masked for the target's *entire* runtime_init() (a real
// reset always starts with them already enabled, so nothing downstream
// ever re-enables them) — a 100%-reproducible hang wherever the target's
// startup depended on an interrupt actually being serviced.
static void __attribute__((noreturn)) jump_to_reset_handler(uint32_t vtor_addr) {
    // This firmware never starts core1 (it stays parked in the boot ROM),
    // but reset it anyway so the jump is correct whatever ran before:
    // multicore_reset_core1() forces core1 into a hardware reset and
    // waits for it to report back over the inter-core FIFO, parking it in
    // the boot ROM before the other slot's own startup takes over.
    multicore_reset_core1();

    // Forces vtor_addr into r0 specifically, so the asm below can reuse it
    // as both the VTOR-address holder and the destination of the load —
    // exactly matching boot2's own "ldmia r0, {r0, r1}" (base register
    // included in its own destination list).
    register uint32_t r0_val asm("r0") = vtor_addr;
    __asm volatile (
        "ldr r1, =0xE000ED08 \n" // VTOR register address — fixed on every Cortex-M
        "str r0, [r1] \n"        // VTOR = vtor_addr, exactly like boot2's own exit routine
        "ldmia r0, {r0, r1} \n"  // r0 = SP (word 0), r1 = PC (word 1) — same address VTOR now points at
        "msr msp, r0 \n"
        "bx r1 \n"
        :: "r" (r0_val)
        : "r1", "memory"
    );

    while (1) { } // unreachable
}

// Shared low-level write — caller is responsible for making sure it's
// actually safe to erase/program flash at the point of calling (either
// "provably no concurrent XIP execution elsewhere," true this early in
// main() before any interrupts are set up, or coordinated via
// flash_safe_execute() once the system is fully up). Not safe-guarded itself.
static void write_flag_raw(uint32_t current_slot, uint32_t boot_attempts) {
    uint8_t page[FLASH_PAGE_SIZE];
    memset(page, 0xFF, sizeof(page));

    boot_flag_t flag = {
        .magic = BOOT_FLAG_MAGIC,
        .current_slot = current_slot,
        .boot_attempts = boot_attempts,
        .reserved = 0,
    };
    memcpy(page, &flag, sizeof(flag));

    flash_range_erase(BOOT_FLAG_FLASH_OFFSET, FLASH_SECTOR_SIZE);
    flash_range_program(BOOT_FLAG_FLASH_OFFSET, page, sizeof(page));
}

void boot_redirect_maybe_jump(void) {
    const boot_flag_t *flag = boot_flag_ptr();

    if (flag->magic != BOOT_FLAG_MAGIC) {
        return; // no flag set — normal boot
    }

    // Capture everything needed BEFORE any flash write below — flag
    // points directly at memory-mapped XIP flash, and write_flag_raw()
    // erases that exact region; reading through a stale flag pointer
    // after an erase would read back blank (0xFF) data instead.
    uint32_t current_slot = flag->current_slot;
    uint32_t boot_attempts = flag->boot_attempts;

    if (current_slot != 0u && current_slot != 1u) {
        return; // defensive: corrupted/unexpected data, don't act on it
    }
    if (current_slot == (uint32_t) BOOT_SLOT_ID) {
        return; // I'm already the selected slot; confirm-healthy happens later, from the main loop
    }

    // current_slot names the other slot. A real reset always lands here
    // (Slot A) first regardless, so this is the only place that ever
    // decides whether to redirect away from the hardware's own default.
    if (!boot_redirect_other_slot_looks_valid()) {
        write_flag_raw((uint32_t) BOOT_SLOT_ID, 0);
        return; // refuse to jump into blank/corrupted flash; reclaim as current_slot instead
    }
    if (boot_attempts >= BOOT_MAX_ATTEMPTS) {
        write_flag_raw((uint32_t) BOOT_SLOT_ID, 0);
        return; // the other slot never confirmed healthy after enough tries — give up on it
    }

    // One more attempt: record it before jumping, so a slot that never
    // gets far enough to confirm healthy (crashes, hangs) eventually
    // trips the exhausted-attempts case above instead of looping forever.
    write_flag_raw(current_slot, boot_attempts + 1);

    jump_to_reset_handler(OTHER_SLOT_FLASH_ORIGIN + 0x100u);
}

static void confirm_healthy_unsafe(void *param) {
    (void) param;
    write_flag_raw((uint32_t) BOOT_SLOT_ID, 0);
}

void boot_redirect_confirm_healthy(void) {
    const boot_flag_t *flag = boot_flag_ptr();
    if (flag->magic != BOOT_FLAG_MAGIC) return;              // no flag — nothing to confirm
    if (flag->current_slot != (uint32_t) BOOT_SLOT_ID) return; // defensive; shouldn't happen
    if (flag->boot_attempts == 0) return;                      // already confirmed — avoid needless flash wear
    flash_safe_execute(confirm_healthy_unsafe, NULL, 1000);
}

static void request_switch_unsafe(void *param) {
    (void) param;
    write_flag_raw((uint32_t) BOOT_SLOT_ID ^ 1u, 0); // select the other slot, fresh attempt count
}

bool boot_redirect_request_switch(void) {
    return flash_safe_execute(request_switch_unsafe, NULL, 1000) == PICO_OK;
}
