// --------------------------------------------------------------------+
// nPM1300 monitor — see pmic.h.
//
// The nPM1300 product specification is NOT on file (Nordic's download
// refused automated access). Register addresses and conversions below
// come from Nordic's own open-source Zephyr drivers (zephyr main,
// 2026-12: drivers/mfd/mfd_npm13xx.c, drivers/sensor/nordic/
// npm13xx_charger/npm13xx_charger.c, Apache-2.0), which cite the PS
// v1.2 for the formulas. Verify against the PS before writing settings.
//   Access: 7-bit address 0x6B [review, from memory — and 0x6B answers in
//   the bus scan]; registers have a 2-byte address (base, offset):
//   read = write {base, offset}, repeated start, read; write = {base,
//   offset, data}.
//   VBUSIN base 0x02: 0x01 ILIM (code n = n x 100mA, n 1-15), 0x05
//     DETECT (CC: mask 0x0A set = 1.5A capable, else 500mA), 0x07 STATUS
//     (bit0 present, bit1 current limit active, bit2 overvoltage
//     protection, bit3 undervoltage, bit4 suspended, bit5 VBUSOUT on)
//   CHARGER base 0x03: 0x34 charge status, 0x36 error reason (raw)
//   ADC base 0x05: tasks 0x00 VBAT, 0x02 die temperature (write 1);
//     results from 0x10: [0] ibat status, [1] VBAT msb, [2] NTC msb,
//     [3] die msb, [4] VSYS msb, [5] lsbs (VBAT bits 1:0, NTC 3:2, die
//     5:4); code = msb << 2 | lsb (10 bit); conversion 250us each.
//     VBAT mV = code x 5000 / 1024; die degC = 394.67 - code x 0.7926.
//   MAIN base 0x00: 0x13 = SHPHLD events (read; bit0 press, bit1
//     release), cleared by writing the bits back to 0x13.
// --------------------------------------------------------------------+
#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/i2c.h"
#include "vario_pins.h"
#include "pmic.h"

#define PMIC_ADDR    0x6B
#define PMIC_I2C     i2c1
#define PMIC_TIMEOUT_US 3000

static bool present = false;
static bool have_adc = false;          // a conversion was triggered last poll
static uint8_t vbus_stat, vbus_ilim, vbus_detect, chg_stat, chg_err;
static uint16_t vbat_code, die_code;
static bool adc_valid = false;
static uint32_t shphld_presses = 0;
static bool shphld_down = false;       // last event seen was a press

static bool rd(uint8_t base, uint8_t off, uint8_t *dst, size_t len) {
    uint8_t a[2] = { base, off };
    if (i2c_write_timeout_us(PMIC_I2C, PMIC_ADDR, a, 2, true, PMIC_TIMEOUT_US) != 2) return false;
    return i2c_read_timeout_us(PMIC_I2C, PMIC_ADDR, dst, len, false, PMIC_TIMEOUT_US + (uint32_t) len * 100u) == (int) len;
}

static bool wr(uint8_t base, uint8_t off, uint8_t v) {
    uint8_t a[3] = { base, off, v };
    return i2c_write_timeout_us(PMIC_I2C, PMIC_ADDR, a, 3, false, PMIC_TIMEOUT_US) == 3;
}

void pmic_poll(void) {
    present = rd(0x02, 0x07, &vbus_stat, 1) && rd(0x02, 0x01, &vbus_ilim, 1) &&
              rd(0x02, 0x05, &vbus_detect, 1) && rd(0x03, 0x34, &chg_stat, 1) &&
              rd(0x03, 0x36, &chg_err, 1);
    if (!present) {
        adc_valid = have_adc = false;
        return;
    }
    // Results of the conversions started one poll (250ms) ago — far more
    // than the 2 x 250us conversion time.
    if (have_adc) {
        uint8_t r[6];
        adc_valid = rd(0x05, 0x10, r, sizeof(r));
        if (adc_valid) {
            vbat_code = (uint16_t) ((r[1] << 2) | (r[5] & 0x03));
            die_code = (uint16_t) ((r[3] << 2) | ((r[5] >> 4) & 0x03));
        }
    }
    have_adc = wr(0x05, 0x00, 1) && wr(0x05, 0x02, 1); // start VBAT + die temperature

    uint8_t ev;
    if (rd(0x00, 0x13, &ev, 1) && (ev & 0x03)) {
        if (ev & 0x01) { shphld_presses++; shphld_down = true; }
        if (ev & 0x02) shphld_down = false; // also covers press + release within one poll
        wr(0x00, 0x13, ev & 0x03);
    }
}

// "absent" or
// "ok,vbus_stat,ilim,detect,chg_stat,chg_err (hex),vbat_mV|--,die_C|--,presses,down"
int pmic_format_status(char *buf, int len) {
    if (!present) return snprintf(buf, (size_t) len, "absent");
    char vb[12], dt[12];
    if (adc_valid) {
        snprintf(vb, sizeof(vb), "%lu", (unsigned long) (vbat_code * 5000u / 1024u));
        snprintf(dt, sizeof(dt), "%.1f", 394.67 - die_code * 0.7926);
    } else {
        snprintf(vb, sizeof(vb), "--");
        snprintf(dt, sizeof(dt), "--");
    }
    return snprintf(buf, (size_t) len, "ok,%02x,%02x,%02x,%02x,%02x,%s,%s,%lu,%d",
                    vbus_stat, vbus_ilim, vbus_detect, chg_stat, chg_err, vb, dt,
                    (unsigned long) shphld_presses, shphld_down ? 1 : 0);
}

// ---- interrupt lines ------------------------------------------------
static const uint int_pins[4] = { PIN_INT_RTC, PIN_INT_IMU1, PIN_INT_IMU2, PIN_INT_BARO };

void intpins_init(void) {
    for (int i = 0; i < 4; i++) {
        gpio_init(int_pins[i]);
        gpio_set_dir(int_pins[i], GPIO_IN);
        gpio_pull_up(int_pins[i]); // no external pull-ups on these nets
    }
}

int intpins_format_status(char *buf, int len) {
    return snprintf(buf, (size_t) len, "%d,%d,%d,%d", gpio_get(int_pins[0]), gpio_get(int_pins[1]),
                    gpio_get(int_pins[2]), gpio_get(int_pins[3]));
}
