#include <stdio.h>
#include "pico/stdlib.h"
#include "i2c_bus.h"
#include "sensors.h"
#include "vario.h"
#include "imu_vert.h"
#include "acc_cal.h"
#include "fusion.h"
#include "vario_pins.h"
#include "bmi270_config.h"

// ====================================================================+
// BMI270 IMU (U4, 0x68). Datasheet BST-BMI270-DS000-08 rev 1.6.
// Start-up = datasheet §3 "Quick Start Guide":
//   1b (p.18) config load: PWR_CONF=0x00, wait >=450us, INIT_CTRL=0x00,
//      burst-write the 8KB config file to INIT_DATA, INIT_CTRL=0x01
//   1c (p.19) wait >=20ms, INTERNAL_STATUS bit 0 = 1 (message 0x01 =
//      init_ok, register 0x21, p.85)
//   3  (p.21) normal mode: PWR_CTRL=0x0E (acc+gyr+temp), ACC_CONF=0xA8
//      (100Hz, normal filter), GYR_CONF=0xA9 (200Hz), PWR_CONF=0x02
//      (adv_power_save off), data = 12 bytes from DATA_8 (0x0C):
//      acc x/y/z then gyr x/y/z, each LSB first (p.78)
// The config is loaded in 64-byte chunks: INIT_ADDR_0/1 (0x5B/0x5C) take
// the chunk's offset in bytes/2 before each burst (pp.112-113).
// Ranges (selectable from the page; at boot +-8g / +-1000dps — wide
// enough that turning the board by hand doesn't clip, which would
// corrupt the vario's "up" estimate, imu_vert.c):
//   ACC_RANGE 0x41 (p.102): 0 = +-2g, 1 = +-4g, 2 = +-8g (reset), 3 = +-16g
//     -> 32768 / full scale = 16384 / 8192 / 4096 / 2048 LSB/g
//   GYR_RANGE 0x43 (p.103): 0 = +-2000 (reset), 1 = +-1000, 2 = +-500,
//     3 = +-250, 4 = +-125 dps -> 16.4 / 32.8 / 65.6 / 131.2 / 262.4 LSB/dps
//     (bit 3 ois_range left 0)
// Temperature (0x22/0x23, p.86): 23 degC + raw/512, 0x8000 = invalid;
// valid while the gyro is in normal mode.
// ====================================================================+
#define BMI_REG_CHIP_ID      0x00
#define BMI_REG_DATA_8       0x0C
#define BMI_REG_INT_STATUS   0x21   // "INTERNAL_STATUS"
#define BMI_REG_TEMPERATURE  0x22
#define BMI_REG_ACC_CONF     0x40
#define BMI_REG_ACC_RANGE    0x41
#define BMI_REG_GYR_CONF     0x42
#define BMI_REG_GYR_RANGE    0x43
#define BMI_REG_INIT_CTRL    0x59
#define BMI_REG_INIT_ADDR_0  0x5B
#define BMI_REG_INIT_DATA    0x5E
#define BMI_REG_PWR_CONF     0x7C
#define BMI_REG_PWR_CTRL     0x7D
#define BMI_CHIP_ID          0x24
#define BMI_INIT_CHUNK       64     // = I2C_BUS_MAX_WRITE
#define BMI_ACC_RANGE_BOOT   2      // +-8g: 0.24mg/LSB, well below the ~1mg noise per sample
#define BMI_GYR_RANGE_BOOT   1      // +-1000dps: 0.03dps/LSB
#define BMI_SAT_RAW          32700  // |raw| at or above: axis at its range limit
#define BMI_MAX_LOADS        3      // config uploads per boot (each blocks ~0.8s)

typedef enum { SNS_ABSENT, SNS_FAILED, SNS_OK } sns_state_t;

static sns_state_t imu_state = SNS_ABSENT;
static uint8_t imu_status = 0;      // last INTERNAL_STATUS read (for the error text)
static int imu_loads = 0;
static bool imu_valid = false;
static float imu_acc[3], imu_gyr[3], imu_temp;
static bool imu_temp_valid = false;
static uint8_t imu_acc_range = BMI_ACC_RANGE_BOOT;   // register code, see above
static uint8_t imu_gyr_range = BMI_GYR_RANGE_BOOT;

static const uint8_t acc_range_g[4] = { 2, 4, 8, 16 };
static const uint16_t gyr_range_dps[5] = { 2000, 1000, 500, 250, 125 };
static const float gyr_lsb_per_dps[5] = { 16.4f, 32.8f, 65.6f, 131.2f, 262.4f };

static void wait_after_write(void) {
    // While adv_power_save is on (the reset state, PWR_CONF=0x03) the
    // BMI270 needs >=450us between write accesses (p.27); 1ms covers it.
    sleep_ms(1);
}

static bool bmi270_load_config(void) {
    if (imu_loads >= BMI_MAX_LOADS) return false;
    imu_loads++;
    if (!i2c_bus_write_reg(I2C_ADDR_BMI270, BMI_REG_PWR_CONF, 0x00)) return false;
    wait_after_write();
    if (!i2c_bus_write_reg(I2C_ADDR_BMI270, BMI_REG_INIT_CTRL, 0x00)) return false;
    for (size_t off = 0; off < sizeof(bmi270_config_file); off += BMI_INIT_CHUNK) {
        uint8_t addr[2] = { (uint8_t) ((off / 2) & 0x0F), (uint8_t) ((off / 2) >> 4) };
        if (!i2c_bus_write(I2C_ADDR_BMI270, BMI_REG_INIT_ADDR_0, addr, 2)) return false;
        if (!i2c_bus_write(I2C_ADDR_BMI270, BMI_REG_INIT_DATA, &bmi270_config_file[off], BMI_INIT_CHUNK)) return false;
    }
    if (!i2c_bus_write_reg(I2C_ADDR_BMI270, BMI_REG_INIT_CTRL, 0x01)) return false;
    sleep_ms(25); // >=20ms before checking (p.19)
    return true;
}

static void bmi270_init(void) {
    uint8_t id;
    if (!i2c_bus_read(I2C_ADDR_BMI270, BMI_REG_CHIP_ID, &id, 1) || id != BMI_CHIP_ID) {
        imu_state = SNS_ABSENT;
        return;
    }
    // A reboot of the RP2040 doesn't power-cycle the sensor: if an earlier
    // run already loaded the config, it still reports init_ok.
    uint8_t st;
    if (!i2c_bus_read(I2C_ADDR_BMI270, BMI_REG_INT_STATUS, &st, 1)) { imu_state = SNS_ABSENT; return; }
    if ((st & 0x0F) != 0x01) {
        if (!bmi270_load_config() || !i2c_bus_read(I2C_ADDR_BMI270, BMI_REG_INT_STATUS, &st, 1)) {
            imu_status = st;
            imu_state = SNS_FAILED;
            return;
        }
    }
    imu_status = st;
    if ((st & 0x0F) != 0x01) { imu_state = SNS_FAILED; return; }

    // Normal mode, datasheet p.21 (in the order shown there)
    bool ok = i2c_bus_write_reg(I2C_ADDR_BMI270, BMI_REG_PWR_CTRL, 0x0E);
    wait_after_write();
    ok = ok && i2c_bus_write_reg(I2C_ADDR_BMI270, BMI_REG_ACC_CONF, 0xA8);
    wait_after_write();
    ok = ok && i2c_bus_write_reg(I2C_ADDR_BMI270, BMI_REG_GYR_CONF, 0xA9);
    wait_after_write();
    ok = ok && i2c_bus_write_reg(I2C_ADDR_BMI270, BMI_REG_PWR_CONF, 0x02);
    wait_after_write();
    ok = ok && i2c_bus_write_reg(I2C_ADDR_BMI270, BMI_REG_ACC_RANGE, imu_acc_range);
    ok = ok && i2c_bus_write_reg(I2C_ADDR_BMI270, BMI_REG_GYR_RANGE, imu_gyr_range);
    imu_state = ok ? SNS_OK : SNS_FAILED;
}

static int16_t le16(const uint8_t *p) { return (int16_t) ((uint16_t) p[0] | ((uint16_t) p[1] << 8)); }

void sensors_imu_task(void) {
    if (imu_state != SNS_OK) return;
    uint8_t d[12];
    if (!i2c_bus_read(I2C_ADDR_BMI270, BMI_REG_DATA_8, d, sizeof(d))) {
        imu_valid = false;
        return;
    }
    uint32_t now = time_us_32();
    float acc_lsb_per_g = 32768.0f / acc_range_g[imu_acc_range];
    bool sat = false;
    for (int i = 0; i < 3; i++) {
        int16_t ra = le16(&d[2 * i]), rg = le16(&d[6 + 2 * i]);
        if (ra >= BMI_SAT_RAW || ra <= -BMI_SAT_RAW || rg >= BMI_SAT_RAW || rg <= -BMI_SAT_RAW) sat = true;
        imu_acc[i] = ra / acc_lsb_per_g;
        imu_gyr[i] = rg / gyr_lsb_per_dps[imu_gyr_range];
    }
    acc_cal_feed(imu_acc, imu_gyr); // calibration captures use the raw values
    acc_cal_apply(imu_acc);         // everything else sees calibrated ones
    imu_valid = true;
    float a_vert;
    if (imu_vert_add_sample(now, imu_acc, imu_gyr, sat, &a_vert)) fusion_imu(now, a_vert, !sat);
}

static void bmi270_read_temp(void) {
    if (imu_state != SNS_OK) return;
    uint8_t t[2];
    imu_temp_valid = false;
    if (i2c_bus_read(I2C_ADDR_BMI270, BMI_REG_TEMPERATURE, t, sizeof(t))) {
        int16_t raw = le16(t);
        if ((uint16_t) raw != 0x8000u) {
            imu_temp = 23.0f + raw / 512.0f;
            imu_temp_valid = true;
        }
    }
}

bool sensors_imu_set_range(int acc_code, int gyr_code) {
    if (acc_code < 0 || acc_code > 3 || gyr_code < 0 || gyr_code > 4) return false;
    imu_acc_range = (uint8_t) acc_code;
    imu_gyr_range = (uint8_t) gyr_code;
    if (imu_state != SNS_OK) return true; // applied by the next init
    // adv_power_save is off in normal mode, so no write spacing needed;
    // the next sample after the change uses the new range.
    bool ok = i2c_bus_write_reg(I2C_ADDR_BMI270, BMI_REG_ACC_RANGE, imu_acc_range) &&
              i2c_bus_write_reg(I2C_ADDR_BMI270, BMI_REG_GYR_RANGE, imu_gyr_range);
    imu_valid = false; // drop the sample scaled with the old range
    return ok;
}

// ====================================================================+
// BMP581 barometer (U3, 0x47). Datasheet BST-BMP581-DS004-13.
//   CHIP_ID 0x01 = 0x50 (p.51); STATUS 0x28 bit2 nvm_err must be 0 (p.58).
//   After power-up / soft reset the chip is in DEEP STANDBY (§4.3, p.16),
//   where STATUS reads 0x01 (core_rdy only): nvm_rdy (bit1) turns 1 only
//   in STANDBY with deep standby disabled (NVM read procedure, p.29) — so
//   it is NOT required here (it was at first: "failed,01" on the board).
//   Mode changes must pass through STANDBY (p.16): ODR_CONFIG = 0xDC
//   (standby, deep_dis, odr 10Hz), wait t_standby = 2.5ms max (p.11,
//   §4.3.7 p.18), then configure and switch to NORMAL.
//   OSR_CONFIG 0x36 = 0x60: press_en, osr_p x16, osr_t x1 (p.64) —
//   0.21Pa typ. RMS noise (table 9, p.19); max ODR for x16/x1 is 80Hz
//   (table 7, p.17).
//   ODR_CONFIG 0x37 = 0xBD: deep_dis, odr 0x0F = 50Hz, pwr_mode 01 =
//   normal (pp.64-65). Configuration written while still in standby
//   (§4.3.8). ODR_CONFIG read back must show pwr_mode 01: "a read returns
//   the actual mode the device is in" (p.64).
//   [Odr code 0x0F = 50Hz and the interrupt registers below were
//   written from memory, then confirmed on the board 2026-12-13: 49.7Hz
//   measured, every sample via the data-ready pin, none via the poll
//   fallback.]
//   Data-ready interrupt: INT_CONFIG 0x14 bit0 int_mode (1 = latched),
//   bit1 int_pol (1 = active high), bit2 int_od (0 = push-pull), bit3
//   int_en, bits 7:4 pad drive (kept); INT_SOURCE 0x15 bit0 drdy_data_reg_en;
//   INT_STATUS 0x27 bit0 drdy_data_reg, cleared by reading it. The INT pin
//   goes only to GP25 (no pull-up, push-pull recommended — VarioV1 HW
//   review). Latched: the pin stays high until INT_STATUS is read, so the
//   main loop can poll the pin instead of the bus.
//   Data, 6-byte burst from 0x1D (auto-increment, §5.4): temperature
//   signed 24-bit /2^16 degC, pressure 24-bit /2^6 Pa (p.56).
// ====================================================================+
#define BMP_REG_CHIP_ID    0x01
#define BMP_REG_INT_CONFIG 0x14
#define BMP_REG_INT_SOURCE 0x15
#define BMP_REG_TEMP_XLSB  0x1D
#define BMP_REG_INT_STATUS 0x27
#define BMP_REG_STATUS     0x28
#define BMP_REG_DSP_CONFIG 0x30
#define BMP_REG_DSP_IIR    0x31
#define BMP_REG_OSR        0x36
#define BMP_REG_ODR        0x37
#define BMP_REG_OSR_EFF    0x38
#define BMP_CHIP_ID        0x50
#define BMP_ODR_STANDBY    0xBC   // deep_dis | odr 0x0F (50Hz) << 2 | pwr_mode 00 standby
#define BMP_ODR_NORMAL     0xBD   // same, pwr_mode 01 normal
#define BMP_PRESS_EN       0x40   // OSR_CONFIG: press_en | osr_p << 3 | osr_t
#define BMP_INT_LATCHED_HI 0x03   // int_mode latched | int_pol active high | push-pull, int_en 0
// Filtering settings, changeable from the page (/baroset). Register
// facts from Bosch's BMP5_SensorAPI v1.5.0 (bmp5_defs.h / bmp5.c, read
// 2026-12-14 — the PDF can't be opened on this PC):
//   OSR_CONFIG 0x36: osr_t bits 2:0, osr_p bits 5:3, press_en bit 6;
//     codes 0-7 = x1, x2, x4, ... x128.
//   DSP_CONFIG 0x30: bit 3 shdw_sel_iir_t, bit 5 shdw_sel_iir_p = the data
//     registers show the IIR-filtered value (else unfiltered).
//   DSP_IIR 0x31: set_iir_t bits 2:0, set_iir_p bits 5:3; codes 0-7 =
//     bypass, coefficient 1, 3, 7, 15, 31, 63, 127. "IIR configuration is
//     writable only during STANDBY mode" (bmp5.c) — bmp581_init() writes
//     it there; a non-bypass IIR also needs deep standby disabled (it is).
//   OSR_EFF 0x38: osr_t_eff bits 2:0, osr_p_eff bits 5:3, odr_is_valid
//     bit 7 (0 = the oversampling doesn't fit the 50Hz output rate; the
//     chip then uses a lower effective oversampling).
// Boot values = what steps 1-3 ran with: osr_p x16, osr_t x1, IIR off.
static uint8_t baro_osr_p = 4, baro_osr_t = 0, baro_iir_p = 0, baro_iir_t = 0;
static uint8_t baro_osr_eff = 0;   // last OSR_EFF read (sensors_poll)
#define BMP_INT_EN         0x08
#define BMP_INT_DRDY       0x01   // INT_SOURCE enable bit = INT_STATUS flag bit
// The pin fallback: if the pin hasn't shown a sample for this long, ask
// INT_STATUS over I2C instead (at most every BMP_POLL_US) — keeps the
// vario running if the pin doesn't work; the page shows which path is used.
#define BMP_FALLBACK_US    60000u  // 3 sample periods at 50Hz
#define BMP_POLL_US        5000u

static sns_state_t baro_state = SNS_ABSENT;
static uint8_t baro_status = 0;
static bool baro_valid = false;
static float baro_pa, baro_temp;
static uint32_t baro_last_sample_us, baro_last_poll_us;

// The last BARO_RAW_N samples as read (raw counts), for the page's raw
// view: it polls at 10Hz and picks out the ones it hasn't seen by seq.
#define BARO_RAW_N 8
static uint32_t raw_seq = 0;                 // samples since boot (newest = raw_seq)
static uint32_t raw_p[BARO_RAW_N];           // pressure, 1/64 Pa
static int32_t raw_t[BARO_RAW_N];            // temperature, 1/65536 degC

static void bmp581_init(void) {
    uint8_t id, st;
    if (!i2c_bus_read(I2C_ADDR_BMP581, BMP_REG_CHIP_ID, &id, 1) || id != BMP_CHIP_ID) {
        baro_state = SNS_ABSENT;
        return;
    }
    if (!i2c_bus_read(I2C_ADDR_BMP581, BMP_REG_STATUS, &st, 1)) { baro_state = SNS_ABSENT; return; }
    baro_status = st;
    if (st & 0x04) { baro_state = SNS_FAILED; return; } // nvm_err
    // Deep standby (or any mode) -> STANDBY first, then configure, then NORMAL
    bool ok = i2c_bus_write_reg(I2C_ADDR_BMP581, BMP_REG_ODR, BMP_ODR_STANDBY);
    sleep_ms(3); // t_standby 2.5ms max
    // Data-ready interrupt, configured with int_en off first, then on
    uint8_t icfg = 0, ist;
    ok = ok && i2c_bus_read(I2C_ADDR_BMP581, BMP_REG_INT_CONFIG, &icfg, 1);
    icfg = (uint8_t) ((icfg & 0xF0) | BMP_INT_LATCHED_HI);
    ok = ok && i2c_bus_write_reg(I2C_ADDR_BMP581, BMP_REG_INT_CONFIG, icfg) &&
               i2c_bus_write_reg(I2C_ADDR_BMP581, BMP_REG_INT_SOURCE, BMP_INT_DRDY) &&
               i2c_bus_write_reg(I2C_ADDR_BMP581, BMP_REG_INT_CONFIG, (uint8_t) (icfg | BMP_INT_EN)) &&
               i2c_bus_read(I2C_ADDR_BMP581, BMP_REG_INT_STATUS, &ist, 1); // clears old flags (POR)
    // Oversampling and IIR filter (still in standby, where DSP_IIR is writable)
    uint8_t dsp = 0;
    ok = ok && i2c_bus_read(I2C_ADDR_BMP581, BMP_REG_DSP_CONFIG, &dsp, 1);
    dsp = (uint8_t) ((dsp & ~0x28u) | (baro_iir_t ? 0x08u : 0u) | (baro_iir_p ? 0x20u : 0u));
    ok = ok && i2c_bus_write_reg(I2C_ADDR_BMP581, BMP_REG_DSP_CONFIG, dsp) &&
               i2c_bus_write_reg(I2C_ADDR_BMP581, BMP_REG_DSP_IIR, (uint8_t) ((baro_iir_p << 3) | baro_iir_t)) &&
               i2c_bus_write_reg(I2C_ADDR_BMP581, BMP_REG_OSR, (uint8_t) (BMP_PRESS_EN | (baro_osr_p << 3) | baro_osr_t)) &&
               i2c_bus_write_reg(I2C_ADDR_BMP581, BMP_REG_ODR, BMP_ODR_NORMAL);
    uint8_t odr = 0;
    ok = ok && i2c_bus_read(I2C_ADDR_BMP581, BMP_REG_ODR, &odr, 1) && (odr & 0x03) == 0x01;
    if (!ok) baro_status = odr; // the page shows the read-back mode register then
    baro_state = ok ? SNS_OK : SNS_FAILED;
    baro_last_sample_us = baro_last_poll_us = time_us_32();
}

// Reads the 6 data bytes into baro_temp/baro_pa; returns the raw pressure
// (1/64 Pa) and temperature (1/65536 degC) through *p_raw / *t_raw.
static bool bmp581_read_data(uint32_t *p_raw, int32_t *t_raw) {
    uint8_t d[6];
    if (!i2c_bus_read(I2C_ADDR_BMP581, BMP_REG_TEMP_XLSB, d, sizeof(d))) {
        baro_valid = false;
        return false;
    }
    int32_t t = (int32_t) ((uint32_t) d[0] | ((uint32_t) d[1] << 8) | ((uint32_t) d[2] << 16));
    if (t & 0x800000) t -= 0x1000000; // sign-extend 24 bit
    uint32_t p = (uint32_t) d[3] | ((uint32_t) d[4] << 8) | ((uint32_t) d[5] << 16);
    baro_temp = t / 65536.0f;
    baro_pa = p / 64.0f;
    baro_valid = true;
    *p_raw = p;
    *t_raw = t;
    return true;
}

static void baro_accept(uint32_t now, uint32_t p_raw, int32_t t_raw, bool via_pin) {
    baro_last_sample_us = now;
    raw_seq++;
    raw_p[raw_seq % BARO_RAW_N] = p_raw;
    raw_t[raw_seq % BARO_RAW_N] = t_raw;
    vario_add_baro_sample(now, p_raw, via_pin);
}

void sensors_baro_task(void) {
    if (baro_state != SNS_OK) return;
    uint32_t now = time_us_32();
    uint32_t p_raw;
    int32_t t_raw;
    uint8_t ist = 0;
    if (gpio_get(PIN_INT_BARO)) {
        // Data first, then INT_STATUS (clears the latch). A sample that
        // lands between the two reads is lost, never read twice. Pin high
        // without drdy in INT_STATUS: nothing new — drop the read.
        if (!bmp581_read_data(&p_raw, &t_raw)) return;
        if (!i2c_bus_read(I2C_ADDR_BMP581, BMP_REG_INT_STATUS, &ist, 1) || !(ist & BMP_INT_DRDY)) return;
        baro_accept(now, p_raw, t_raw, true);
        return;
    }
    if (now - baro_last_sample_us < BMP_FALLBACK_US || now - baro_last_poll_us < BMP_POLL_US) return;
    baro_last_poll_us = now;
    if (!i2c_bus_read(I2C_ADDR_BMP581, BMP_REG_INT_STATUS, &ist, 1) || !(ist & BMP_INT_DRDY)) return;
    if (!bmp581_read_data(&p_raw, &t_raw)) return;
    baro_accept(now, p_raw, t_raw, false);
}

bool sensors_baro_set(int osr_p, int osr_t, int iir_p, int iir_t) {
    if (osr_p < 0 || osr_p > 7 || osr_t < 0 || osr_t > 7 || iir_p < 0 || iir_p > 7 || iir_t < 0 || iir_t > 7) return false;
    baro_osr_p = (uint8_t) osr_p;
    baro_osr_t = (uint8_t) osr_t;
    baro_iir_p = (uint8_t) iir_p;
    baro_iir_t = (uint8_t) iir_t;
    if (baro_state == SNS_ABSENT) return true; // applied by the next init
    bmp581_init(); // standby -> write all -> normal (blocks ~4ms)
    return baro_state == SNS_OK;
}

// "seq,p1..p8,t1..t8": seq = number of the newest sample since boot, then
// the last 8 samples oldest first: pressure raw (1/64 Pa), temperature
// raw (1/65536 degC). "-" before the first sample.
int sensors_format_baroraw(char *buf, int len) {
    if (raw_seq == 0) return snprintf(buf, (size_t) len, "-");
    int n = snprintf(buf, (size_t) len, "%lu", (unsigned long) raw_seq);
    for (int k = BARO_RAW_N - 1; k >= 0 && n < len; k--) {
        n += snprintf(buf + n, (size_t) (len - n), ",%lu", (unsigned long) raw_p[(raw_seq - (uint32_t) k) % BARO_RAW_N]);
    }
    for (int k = BARO_RAW_N - 1; k >= 0 && n < len; k--) {
        n += snprintf(buf + n, (size_t) (len - n), ",%ld", (long) raw_t[(raw_seq - (uint32_t) k) % BARO_RAW_N]);
    }
    return n < len ? n : len - 1;
}

// "osr_p,osr_t,iir_p,iir_t,osr_eff": the codes set (see above) and the
// OSR_EFF register (hex) as last read.
int sensors_format_baroset(char *buf, int len) {
    return snprintf(buf, (size_t) len, "%u,%u,%u,%u,%02x", baro_osr_p, baro_osr_t, baro_iir_p, baro_iir_t, baro_osr_eff);
}

// ====================================================================+
// RV-3028-C7 RTC (U1, 0x52). Application Manual rev 1.4.
//   00h-06h seconds, minutes, hours, weekday, date, month, year (BCD;
//   24h mode after reset, Control 2 bit 12_24 = 0 — pp.12, 24)
//   0Eh Status bit 0 PORF: set at power-up, stays 1 until 0 is written
//   (p.22) — "time not set since power-up". With no backup supply on
//   VBACKUP (VarioV1 feeds it from the main battery through U2) the time
//   is lost whenever 3V3 goes.
// ====================================================================+
#define RTC_REG_SECONDS 0x00
#define RTC_REG_STATUS  0x0E

static bool rtc_valid = false;
static uint8_t rtc_regs[7];
static bool rtc_porf = true;

static uint8_t bcd2bin(uint8_t v) { return (uint8_t) ((v >> 4) * 10 + (v & 0x0F)); }
static uint8_t bin2bcd(int v) { return (uint8_t) (((v / 10) << 4) | (v % 10)); }

static void rv3028_poll(void) {
    uint8_t st;
    rtc_valid = i2c_bus_read(I2C_ADDR_RV3028, RTC_REG_SECONDS, rtc_regs, sizeof(rtc_regs)) &&
                i2c_bus_read(I2C_ADDR_RV3028, RTC_REG_STATUS, &st, 1);
    if (rtc_valid) rtc_porf = st & 0x01;
}

bool sensors_rtc_set(int year, int month, int day, int weekday, int hour, int min, int sec) {
    if (year < 2000 || year > 2099 || month < 1 || month > 12 || day < 1 || day > 31 ||
        weekday < 0 || weekday > 6 || hour < 0 || hour > 23 || min < 0 || min > 59 || sec < 0 || sec > 59) {
        return false;
    }
    uint8_t r[7] = { bin2bcd(sec), bin2bcd(min), bin2bcd(hour), (uint8_t) weekday,
                     bin2bcd(day), bin2bcd(month), bin2bcd(year - 2000) };
    // Status: writing 0 clears PORF (and the other event flags, unused here)
    bool ok = i2c_bus_write(I2C_ADDR_RV3028, RTC_REG_SECONDS, r, sizeof(r)) &&
              i2c_bus_write_reg(I2C_ADDR_RV3028, RTC_REG_STATUS, 0x00);
    rv3028_poll();
    return ok;
}

// ====================================================================+
void sensors_init(void) {
    bmi270_init();
    bmp581_init();
    rv3028_poll();
}

void sensors_retry(void) {
    if (imu_state != SNS_OK) bmi270_init();
    if (baro_state != SNS_OK) bmp581_init();
}

void sensors_poll(void) {
    bmi270_read_temp(); // the IMU data comes from sensors_imu_task() at 100Hz
    if (baro_state == SNS_OK) i2c_bus_read(I2C_ADDR_BMP581, BMP_REG_OSR_EFF, &baro_osr_eff, 1);
    rv3028_poll();      // the barometer is read by sensors_baro_task(), at its own 50Hz
}

// "ok,ax,ay,az,gx,gy,gz,temp,acc_code,gyr_code" (g, dps, degC; temp "--"
// while invalid; range register codes as above), "absent",
// "failed,<INTERNAL_STATUS hex>", or "noread"
int sensors_format_imu(char *buf, size_t len) {
    if (imu_state == SNS_ABSENT) return snprintf(buf, len, "absent");
    if (imu_state == SNS_FAILED) return snprintf(buf, len, "failed,%02x", imu_status);
    if (!imu_valid) return snprintf(buf, len, "noread");
    char t[12];
    if (imu_temp_valid) snprintf(t, sizeof(t), "%.2f", (double) imu_temp);
    else snprintf(t, sizeof(t), "--");
    return snprintf(buf, len, "ok,%.4f,%.4f,%.4f,%.2f,%.2f,%.2f,%s,%u,%u",
                    (double) imu_acc[0], (double) imu_acc[1], (double) imu_acc[2],
                    (double) imu_gyr[0], (double) imu_gyr[1], (double) imu_gyr[2], t,
                    imu_acc_range, imu_gyr_range);
}

// "ok,pressure_Pa,temp_degC", "absent", "failed,<hex>" (STATUS with nvm_err
// set, or the ODR_CONFIG read-back if NORMAL mode didn't take), or "noread"
int sensors_format_baro(char *buf, size_t len) {
    if (baro_state == SNS_ABSENT) return snprintf(buf, len, "absent");
    if (baro_state == SNS_FAILED) return snprintf(buf, len, "failed,%02x", baro_status);
    if (!baro_valid) return snprintf(buf, len, "noread");
    return snprintf(buf, len, "ok,%.2f,%.2f", (double) baro_pa, (double) baro_temp);
}

// "ok,YYYY-MM-DD HH:MM:SS,weekday,porf" or "absent"
int sensors_format_rtc(char *buf, size_t len) {
    if (!rtc_valid) return snprintf(buf, len, "absent");
    return snprintf(buf, len, "ok,20%02u-%02u-%02u %02u:%02u:%02u,%u,%u",
                    bcd2bin(rtc_regs[6]), bcd2bin(rtc_regs[5] & 0x1F), bcd2bin(rtc_regs[4] & 0x3F),
                    bcd2bin(rtc_regs[2] & 0x3F), bcd2bin(rtc_regs[1] & 0x7F), bcd2bin(rtc_regs[0] & 0x7F),
                    rtc_regs[3] & 0x07, rtc_porf ? 1 : 0);
}
