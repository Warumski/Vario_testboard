#ifndef ACC_CAL_H
#define ACC_CAL_H

#include <stdbool.h>

// --------------------------------------------------------------------+
// Accelerometer calibration: per-axis offset and scale,
//   calibrated = (raw - offset) / scale        (all in g, chip axes)
// stored in the data flash (DATAFLASH_ACC_CAL_ADDR). The page captures
// the averaged raw vector on each of the board's 6 sides, fits offset +
// scale (axis-aligned ellipsoid, least squares) and sends them back.
// --------------------------------------------------------------------+

// Loads the stored calibration (identity if none / invalid). Call once
// at boot, after dataflash_init().
void acc_cal_init(void);

// raw_g -> calibrated, in place.
void acc_cal_apply(float acc_g[3]);

// Every IMU sample, raw (uncalibrated) acc + gyro: feeds a running capture.
void acc_cal_feed(const float raw_acc_g[3], const float gyr_dps[3]);

// Starts a 2 s capture of the averaged raw vector (aborted if the board
// moves). Ignored while one runs.
void acc_cal_capture_start(void);

// New calibration from the page: range-checked, applied, saved to flash.
bool acc_cal_set(const float offset[3], const float scale[3]);

// Back to identity, and the stored record erased.
bool acc_cal_clear(void);

// SSI field "acccal" (format in acc_cal.c / ARCHITECTURE.md).
int acc_cal_format_status(char *buf, int len);

#endif
