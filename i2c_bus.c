#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/i2c.h"
#include "hardware/gpio.h"
#include "i2c_bus.h"

// --------------------------------------------------------------------+
// VarioV1 I2C bus (DEV_PCB\VarioV1, netlist 2026-11-21):
//   SDA = net SDA = RP2040 GPIO18 (U7-29), SCL = net SCL = GPIO19 (U7-30)
//   -> I2C1 (RP2040 datasheet table 2, function F3). Pull-ups R10/R9 4k7
//   to 3V3 on the board, so the RP2040's internal pulls stay off.
// Devices on the bus:
//   U3 BMP581 barometer  SDO -> 3V3 => 0x47 (0x46 with SDO low)
//                        CHIP_ID reg 0x01 = 0x50       (BMP581 DS p.38, p.51)
//   U4 BMI270 IMU        SDO -> GND => 0x68 (0x69 with SDO high)
//                        CHIP_ID reg 0x00 = 0x24       (BMI270 DS p.128, p.75)
//   U1 RV-3028-C7 RTC    fixed 0x52                     (App. manual p.93)
//                        ID reg 0x28 = HID/VID, factory value not given
//                        in the manual (p.35) — read, but not matched
//   B1 nPM1300 PMIC      also on SDA/SCL; not checked by address here,
//                        it shows up in the full bus scan.
// Both Bosch sensors have CSB tied to 3V3, which selects I2C (BMP581 DS
// p.48, BMI270 DS p.123).
// --------------------------------------------------------------------+

#define I2C_BUS_INST     i2c1
#define I2C_BUS_SDA_PIN  18
#define I2C_BUS_SCL_PIN  19
#define I2C_BUS_BAUDRATE 100000   // conservative for bring-up; all three parts allow 400kHz
#define I2C_TIMEOUT_US   2000     // per transfer: ~20 bit times needed at 100kHz, so this only trips on a stuck bus

typedef enum { DEV_UNSCANNED, DEV_OK, DEV_NAK, DEV_BADID, DEV_ALT } dev_state_t;

typedef struct {
    uint8_t addr;
    uint8_t alt_addr;   // the part's other strap address (0 = none): tried only when
                        // addr doesn't answer — finding it there points at the strap
                        // pin (SDO) reading the other level, e.g. a bad solder joint
    uint8_t id_reg;
    bool id_check;      // false: any value read back counts (RV-3028)
    uint8_t id_expect;
    dev_state_t state;
    int id_read;        // -1 = not read
    uint8_t found_at;   // DEV_ALT: the address that answered
} known_dev_t;

// Order is the order of the "i2c" SSI field and of the page's rows.
static known_dev_t known_devs[] = {
    { .addr = I2C_ADDR_BMP581, .alt_addr = 0x46, .id_reg = 0x01, .id_check = true,  .id_expect = 0x50 }, // BMP581
    { .addr = I2C_ADDR_BMI270, .alt_addr = 0x69, .id_reg = 0x00, .id_check = true,  .id_expect = 0x24 }, // BMI270
    { .addr = I2C_ADDR_RV3028, .alt_addr = 0,    .id_reg = 0x28, .id_check = false, .id_expect = 0x00 }, // RV-3028-C7
};
#define NUM_KNOWN_DEVS (sizeof(known_devs) / sizeof(known_devs[0]))

static bool scanned = false;
static bool bus_low = false;        // SDA or SCL read low while the bus should be idle
static bool bus_sda = true, bus_scl = true;
static uint8_t ack_mask[128 / 8];   // bit per 7-bit address that acknowledged in the last scan

void i2c_bus_init(void) {
    i2c_init(I2C_BUS_INST, I2C_BUS_BAUDRATE);
    gpio_set_function(I2C_BUS_SDA_PIN, GPIO_FUNC_I2C);
    gpio_set_function(I2C_BUS_SCL_PIN, GPIO_FUNC_I2C);
    // No internal pulls: the board has 4k7 to 3V3 (R9/R10).
    gpio_disable_pulls(I2C_BUS_SDA_PIN);
    gpio_disable_pulls(I2C_BUS_SCL_PIN);
    for (size_t i = 0; i < NUM_KNOWN_DEVS; i++) {
        known_devs[i].state = DEV_UNSCANNED;
        known_devs[i].id_read = -1;
    }
}

// Register read: write the register address (no stop), repeated start,
// read one byte. Returns the byte, or -1 on NAK/timeout.
static int read_reg(uint8_t addr, uint8_t reg) {
    uint8_t val;
    return i2c_bus_read(addr, reg, &val, 1) ? val : -1;
}

bool i2c_bus_read(uint8_t addr, uint8_t reg, uint8_t *dst, size_t len) {
    if (i2c_write_timeout_us(I2C_BUS_INST, addr, &reg, 1, true, I2C_TIMEOUT_US) != 1) return false;
    // Timeout scaled with the length: ~90us per byte at 100kHz.
    uint32_t timeout = I2C_TIMEOUT_US + (uint32_t) len * 100u;
    return i2c_read_timeout_us(I2C_BUS_INST, addr, dst, len, false, timeout) == (int) len;
}

bool i2c_bus_write(uint8_t addr, uint8_t reg, const uint8_t *src, size_t len) {
    uint8_t buf[1 + I2C_BUS_MAX_WRITE];
    if (len > I2C_BUS_MAX_WRITE) return false;
    buf[0] = reg;
    for (size_t i = 0; i < len; i++) buf[1 + i] = src[i];
    uint32_t timeout = I2C_TIMEOUT_US + (uint32_t) len * 100u;
    return i2c_write_timeout_us(I2C_BUS_INST, addr, buf, len + 1, false, timeout) == (int) (len + 1);
}

bool i2c_bus_write_reg(uint8_t addr, uint8_t reg, uint8_t val) {
    return i2c_bus_write(addr, reg, &val, 1);
}

// Reserved 7-bit addresses (0000xxx, 1111xxx) are skipped by the scan.
static bool reserved_addr(uint8_t addr) {
    return (addr & 0x78) == 0 || (addr & 0x78) == 0x78;
}

void i2c_bus_scan(void) {
    scanned = true;

    // The pads' input values are readable whatever function the pin has.
    // With nothing transferring, both lines must sit high on the pull-ups;
    // a low one means a missing pull-up supply or a device holding the bus.
    bus_sda = gpio_get(I2C_BUS_SDA_PIN);
    bus_scl = gpio_get(I2C_BUS_SCL_PIN);
    bus_low = !bus_sda || !bus_scl;

    for (size_t i = 0; i < sizeof(ack_mask); i++) ack_mask[i] = 0;

    if (bus_low) {
        for (size_t i = 0; i < NUM_KNOWN_DEVS; i++) {
            known_devs[i].state = DEV_NAK;
            known_devs[i].id_read = -1;
        }
        return;
    }

    for (size_t i = 0; i < NUM_KNOWN_DEVS; i++) {
        known_dev_t *d = &known_devs[i];
        d->id_read = read_reg(d->addr, d->id_reg);
        if (d->id_read < 0) {
            d->state = DEV_NAK;
            if (d->alt_addr) {
                d->id_read = read_reg(d->alt_addr, d->id_reg);
                if (d->id_read >= 0) {
                    d->state = DEV_ALT;
                    d->found_at = d->alt_addr;
                }
            }
        } else if (d->id_check && d->id_read != d->id_expect) {
            d->state = DEV_BADID;
        } else {
            d->state = DEV_OK;
        }
    }

    for (uint8_t addr = 0; addr < 128; addr++) {
        if (reserved_addr(addr)) continue;
        uint8_t dummy;
        if (i2c_read_timeout_us(I2C_BUS_INST, addr, &dummy, 1, false, I2C_TIMEOUT_US) == 1) {
            ack_mask[addr / 8] |= (uint8_t) (1u << (addr % 8));
        }
    }
}

int i2c_bus_format_devices(char *buf, size_t len) {
    static const char *const names[] = { "-", "ok", "nak", "badid", "alt" };
    size_t pos = 0;
    for (size_t i = 0; i < NUM_KNOWN_DEVS && pos < len; i++) {
        const known_dev_t *d = &known_devs[i];
        int n;
        if (d->state == DEV_ALT) {
            n = snprintf(buf + pos, len - pos, "%salt,%02x@%02x", i ? ";" : "", d->id_read, d->found_at);
        } else if (d->id_read >= 0) {
            n = snprintf(buf + pos, len - pos, "%s%s,%02x", i ? ";" : "", names[d->state], d->id_read);
        } else {
            n = snprintf(buf + pos, len - pos, "%s%s,--", i ? ";" : "", names[d->state]);
        }
        if (n < 0) break;
        pos += (size_t) n;
    }
    return (int) (pos < len ? pos : len - 1);
}

int i2c_bus_format_scan(char *buf, size_t len) {
    if (!scanned) return snprintf(buf, len, "-");
    if (bus_low) return snprintf(buf, len, "bus low (SDA=%d SCL=%d)", bus_sda, bus_scl);
    size_t pos = 0;
    for (uint8_t addr = 0; addr < 128 && pos < len; addr++) {
        if (!(ack_mask[addr / 8] & (1u << (addr % 8)))) continue;
        int n = snprintf(buf + pos, len - pos, "%s%02x", pos ? " " : "", addr);
        if (n < 0) break;
        pos += (size_t) n;
    }
    if (pos == 0) return snprintf(buf, len, "none");
    return (int) (pos < len ? pos : len - 1);
}
