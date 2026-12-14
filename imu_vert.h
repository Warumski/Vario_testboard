#ifndef IMU_VERT_H
#define IMU_VERT_H

#include <stdbool.h>
#include <stdint.h>

// --------------------------------------------------------------------+
// Vertical acceleration from the BMI270, independent of how the board is
// mounted (step 2 of the vario). Tracks the "up" direction in the chip's
// own axes: gyro integration, slowly pulled toward the measured gravity.
// See imu_vert.c for the method and the numbers.
// --------------------------------------------------------------------+

// One IMU sample: t_us = time_us_32() when read, acc in g, gyr in deg/s
// (chip axes), saturated = some axis at its range limit. Returns true
// and this sample's vertical acceleration (m/s^2, up +) in *a_vert once
// the filter runs (false for the very first sample).
bool imu_vert_add_sample(uint32_t t_us, const float acc_g[3], const float gyr_dps[3], bool saturated,
                         float *a_vert);

// Restarts the "1 g at rest" level from 1.000 g — after the accelerometer
// calibration changed (acc_cal.c).
void imu_vert_reset_gref(void);

// SSI field "imuvert" (see ARCHITECTURE.md for the format). Averages
// cover the samples since the previous call.
int imu_vert_format_status(char *buf, int len);

#endif
