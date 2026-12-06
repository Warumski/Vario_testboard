#pragma once

// --------------------------------------------------------------------+
// VarioV1 RP2040 (U7) pin map — from the netlist (DEV_PCB\VarioV1,
// 2026-11-21; summarised in VarioV1_HW_review_for_SW.md). Not connected:
// GP0, GP1, GP12-17, GP20, GP21, GP26-29, SWD.
// --------------------------------------------------------------------+

// SPI0 -> U6 W25Q16JV 2MB data flash. /WP and /HOLD tied to 3V3; no
// pull-up on /CS, so the firmware drives it high right at boot.
#define PIN_DFLASH_SCK   2
#define PIN_DFLASH_MOSI  3
#define PIN_DFLASH_MISO  4
#define PIN_DFLASH_CS    5

// U5 PAM8904 piezo driver -> IC1 piezo. EN1/EN2 have 100k pull-downs
// (R1/R2): silent at reset.
#define PIN_BUZZ_DIN     6   // tone input, PWM slice 3 A
#define PIN_BUZZ_EN2     7
#define PIN_BUZZ_EN1     8

// LED1 FZ2812-0807 RGB LED (WS2812-type), powered from 3V3
#define PIN_LED_DATA     9

// nPM1300 GPIO0/GPIO1 (B1) — PMIC-configurable, unused so far
#define PIN_PMIC_GPIO0   10
#define PIN_PMIC_GPIO1   11

// I2C1 (see i2c_bus.c)
#define PIN_I2C_SDA      18
#define PIN_I2C_SCL      19

// Interrupt lines, no external pull-ups (internal pull-ups used)
#define PIN_INT_RTC      22  // RV-3028 INT (open drain)
#define PIN_INT_IMU1     23  // BMI270 INT1
#define PIN_INT_IMU2     24  // BMI270 INT2
#define PIN_INT_BARO     25  // BMP581 INT
