#pragma once

// --------------------------------------------------------------------+
// U5 PAM8904 piezo driver -> IC1 piezo (CT12P-25S400-4). Tone = 50% PWM
// square wave on DIN (GP6); EN1/EN2 (GP8/GP7) pick the charge-pump mode.
// --------------------------------------------------------------------+
#include <stdbool.h>
#include <stdint.h>

// Charge-pump mode, PAM8904 DS37246 Rev.6 p.5 (with DIN active):
// EN1/EN2 = 0/0 shutdown, 0/1 1x, 1/0 2x, 1/1 3x
typedef enum { BUZZ_MODE_OFF = 0, BUZZ_MODE_1X = 1, BUZZ_MODE_2X = 2, BUZZ_MODE_3X = 3 } buzz_mode_t;

#define BUZZ_FREQ_MIN 100
#define BUZZ_FREQ_MAX 10000

void buzzer_init(void);                 // EN low, DIN low: silent
void buzzer_task(void);                 // main loop: ends beeps, steps sweeps
void buzzer_set_mode(buzz_mode_t mode);
void buzzer_set_freq(uint32_t hz);      // clamped to BUZZ_FREQ_MIN..MAX
void buzzer_tone(bool on);              // continuous tone on/off
void buzzer_beep(uint32_t ms);          // tone for ms, then off
void buzzer_sweep(void);                // vario-style rising sweep, 400 -> 2000 Hz in 1.5s
int buzzer_format_status(char *buf, int len); // "mode,freq_set,playing(0/1)"
