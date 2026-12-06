#ifndef SENSORS_H
#define SENSORS_H

#include <stddef.h>
#include <stdbool.h>
#include <stdint.h>

// --------------------------------------------------------------------+
// VarioV1 sensor readings: BMI270 IMU, BMP581 barometer, RV-3028 RTC.
// All on the I2C bus set up by i2c_bus_init(). See sensors.c for the
// datasheet facts behind every register value.
// --------------------------------------------------------------------+

// Initializes whatever answers. Call once at boot, after i2c_bus_init().
// Blocking: the BMI270 config upload takes ~0.8s (skipped if the chip
// was already initialized by an earlier run without a power cycle).
void sensors_init(void);

// Reads all three sensors. Call every 100ms from the main loop.
void sensors_poll(void);

// Retries the init of any sensor that isn't running (e.g. one that was
// reworked or answered late). Call once a second.
void sensors_retry(void);

// Sets the RV-3028 time (24h, year 2000-2099, weekday 0-6 = Sunday-
// Saturday as JS getDay()) and clears its power-on-reset flag PORF.
bool sensors_rtc_set(int year, int month, int day, int weekday, int hour, int min, int sec);

// BMI270 ranges, register codes: acc 0-3 = +-2/4/8/16 g, gyr 0-4 =
// +-2000/1000/500/250/125 dps. Kept across a re-init.
bool sensors_imu_set_range(int acc_code, int gyr_code);

// SSI field formatting (see ARCHITECTURE.md for the formats).
int sensors_format_imu(char *buf, size_t len);
int sensors_format_baro(char *buf, size_t len);
int sensors_format_rtc(char *buf, size_t len);

#endif
