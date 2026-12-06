#pragma once

// --------------------------------------------------------------------+
// B1 nPM1300 PMIC (I2C 0x6B): read-only monitor — VBUS state and input
// current limit, USB-C CC detection, charger status/error, VBAT and die
// temperature from its ADC, SW2 (SHPHLD) presses. Changes NO settings
// (charging, current limits) — those depend on the battery fitted.
// --------------------------------------------------------------------+

void pmic_poll(void);                       // every 250ms from the main loop
int pmic_format_status(char *buf, int len);

// Interrupt lines GP22-25: inputs with internal pull-ups (no external
// ones on the board), "rtc,imu1,imu2,baro" levels 0/1.
void intpins_init(void);
int intpins_format_status(char *buf, int len);
