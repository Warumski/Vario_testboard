#ifndef FUSION_H
#define FUSION_H

#include <stdbool.h>
#include <stdint.h>

// --------------------------------------------------------------------+
// Step 3 of the vario: Kalman filter combining the IMU's vertical
// acceleration (fast, drifts when integrated) with the barometric
// altitude (slow and noisy, but no drift). States: altitude, climb rate,
// accelerometer offset. See fusion.c for the model and the numbers.
// --------------------------------------------------------------------+

// Every IMU sample: vertical acceleration (m/s^2, up +). reliable = false
// when an axis was at its range limit (the step then runs on the model).
void fusion_imu(uint32_t t_us, float a_vert, bool reliable);

// Every barometer sample: standard-atmosphere altitude (m).
void fusion_baro(uint32_t t_us, float alt_m);

// Tuning from the page (range-checked; RAM only, defaults after a reboot):
// sigma_h barometer noise (m), sigma_a accelerometer error (m/s^2, per
// 100Hz sample), sigma_b offset drift (m/s^2 per sqrt(s)).
bool fusion_set_params(float sigma_h, float sigma_a, float sigma_b);

// Restarts the filter from the next barometer sample.
void fusion_reset(void);

// SSI field "fusion" (format in fusion.c / ARCHITECTURE.md).
int fusion_format_status(char *buf, int len);

#endif
