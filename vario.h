#ifndef VARIO_H
#define VARIO_H

#include <stdbool.h>
#include <stdint.h>

// --------------------------------------------------------------------+
// Vertical speed from the barometer alone (step 1 of the vario; the IMU
// is not used yet). Every BMP581 sample goes in here; the climb rate is
// the slope of a least-squares line through the pressure samples of the
// last 0.5 s, 1 s and 2 s, converted to m/s with the standard atmosphere.
// See vario.c for the numbers.
// --------------------------------------------------------------------+

// One pressure sample: t_us = time_us_32() when it was read, p_raw =
// the BMP581's pressure register (1/64 Pa). via_pin: found by the
// data-ready pin (true) or by the register-poll fallback (false) — only
// counted, for the page.
void vario_add_baro_sample(uint32_t t_us, uint32_t p_raw, bool via_pin);

// SSI field "vario" (see ARCHITECTURE.md for the format).
int vario_format_status(char *buf, int len);

#endif
