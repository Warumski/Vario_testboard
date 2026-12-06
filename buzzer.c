// --------------------------------------------------------------------+
// PAM8904 piezo test driver — see buzzer.h.
//
// PAM8904 (DS37246 Rev.6): VIN = 3V3 on VarioV1, so VOUT is 2.8-3V in 1x,
// 5.2-6V in 2x, 7.2-9V in 3x (p.4); 3x is allowed up to VIN 4.5V (p.5).
// The chip wakes on a valid DIN signal (outputs active after tON
// 270-350us) and drops to standby ~42ms after DIN stops (p.5) — so "off"
// here is DIN held low; EN1/EN2 only pick the mode / force shutdown.
// The piezo's rated frequency is likely ~4kHz ("400" in CT12P-25S400-4,
// and the datasheet's test condition is fDIN = 4kHz) — interpretation.
// --------------------------------------------------------------------+
#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/pwm.h"
#include "hardware/clocks.h"
#include "vario_pins.h"
#include "buzzer.h"

#define SWEEP_F0      400u
#define SWEEP_F1      2000u
#define SWEEP_MS      1500u
#define SWEEP_STEP_MS 10u

static uint pwm_slice;
static buzz_mode_t buzz_mode = BUZZ_MODE_1X;  // quietest audible mode
static uint32_t buzz_freq = 4000;             // set from the page
static bool playing = false;
static bool beep_active = false;
static absolute_time_t beep_end;
static bool sweep_active = false;
static uint32_t sweep_start_ms;
static absolute_time_t sweep_next;

static void apply_en(buzz_mode_t m) {
    gpio_put(PIN_BUZZ_EN1, m == BUZZ_MODE_2X || m == BUZZ_MODE_3X);
    gpio_put(PIN_BUZZ_EN2, m == BUZZ_MODE_1X || m == BUZZ_MODE_3X);
}

// 50% square wave at hz on DIN; hz = 0 holds DIN low (PWM level 0).
static void pwm_out(uint32_t hz) {
    if (hz == 0) {
        pwm_set_gpio_level(PIN_BUZZ_DIN, 0);
        return;
    }
    // Smallest integer divider that keeps wrap within 16 bits: at 125MHz,
    // 100Hz needs div 20 (wrap 62499), 10kHz div 1 (wrap 12499).
    uint32_t sys = clock_get_hz(clk_sys);
    uint32_t div = sys / (hz * 65536u) + 1u;
    uint32_t wrap = sys / (div * hz) - 1u;
    pwm_set_clkdiv_int_frac(pwm_slice, (uint8_t) div, 0);
    pwm_set_wrap(pwm_slice, (uint16_t) wrap);
    pwm_set_gpio_level(PIN_BUZZ_DIN, (uint16_t) ((wrap + 1u) / 2u));
}

static void start(uint32_t hz) {
    apply_en(buzz_mode);
    pwm_out(hz);
    playing = (buzz_mode != BUZZ_MODE_OFF);
}

static void stop(void) {
    pwm_out(0);
    playing = false;
    beep_active = false;
    sweep_active = false;
}

void buzzer_init(void) {
    gpio_init(PIN_BUZZ_EN1);
    gpio_init(PIN_BUZZ_EN2);
    gpio_set_dir(PIN_BUZZ_EN1, GPIO_OUT);
    gpio_set_dir(PIN_BUZZ_EN2, GPIO_OUT);
    apply_en(BUZZ_MODE_OFF);
    gpio_set_function(PIN_BUZZ_DIN, GPIO_FUNC_PWM);
    pwm_slice = pwm_gpio_to_slice_num(PIN_BUZZ_DIN);
    pwm_set_gpio_level(PIN_BUZZ_DIN, 0);
    pwm_set_enabled(pwm_slice, true);
}

void buzzer_task(void) {
    if (beep_active && time_reached(beep_end)) stop();
    if (sweep_active && time_reached(sweep_next)) {
        uint32_t t = to_ms_since_boot(get_absolute_time()) - sweep_start_ms;
        if (t >= SWEEP_MS) {
            stop();
        } else {
            pwm_out(SWEEP_F0 + (SWEEP_F1 - SWEEP_F0) * t / SWEEP_MS);
            sweep_next = make_timeout_time_ms(SWEEP_STEP_MS);
        }
    }
}

void buzzer_set_mode(buzz_mode_t mode) {
    if (mode > BUZZ_MODE_3X) return;
    buzz_mode = mode;
    if (mode == BUZZ_MODE_OFF) stop();
    apply_en(mode); // takes effect at once, also mid-tone
    if (playing || beep_active || sweep_active) playing = (mode != BUZZ_MODE_OFF);
}

void buzzer_set_freq(uint32_t hz) {
    if (hz < BUZZ_FREQ_MIN) hz = BUZZ_FREQ_MIN;
    if (hz > BUZZ_FREQ_MAX) hz = BUZZ_FREQ_MAX;
    buzz_freq = hz;
    if (playing && !sweep_active) pwm_out(hz);
}

void buzzer_tone(bool on) {
    stop();
    if (on) start(buzz_freq);
}

void buzzer_beep(uint32_t ms) {
    if (ms == 0 || ms > 5000) ms = 200;
    stop();
    start(buzz_freq);
    beep_active = true;
    beep_end = make_timeout_time_ms(ms);
}

void buzzer_sweep(void) {
    stop();
    start(SWEEP_F0);
    sweep_active = true;
    sweep_start_ms = to_ms_since_boot(get_absolute_time());
    sweep_next = make_timeout_time_ms(SWEEP_STEP_MS);
}

int buzzer_format_status(char *buf, int len) {
    return snprintf(buf, (size_t) len, "%d,%lu,%d", (int) buzz_mode, (unsigned long) buzz_freq, playing ? 1 : 0);
}
