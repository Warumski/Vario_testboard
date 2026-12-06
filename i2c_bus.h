#ifndef I2C_BUS_H
#define I2C_BUS_H

#include <stddef.h>
#include <stdbool.h>
#include <stdint.h>

// 7-bit addresses on the VarioV1 bus (netlist straps, see i2c_bus.c)
#define I2C_ADDR_BMP581  0x47
#define I2C_ADDR_BMI270  0x68
#define I2C_ADDR_RV3028  0x52

// Largest payload i2c_bus_write() takes in one call (it copies register
// address + data into a stack buffer).
#define I2C_BUS_MAX_WRITE 64

// Register access on I2C1, with timeouts (no hang on a stuck bus):
// read = register address write + repeated start + len-byte read;
// write = register address followed by len data bytes in one transfer.
bool i2c_bus_read(uint8_t addr, uint8_t reg, uint8_t *dst, size_t len);
bool i2c_bus_write(uint8_t addr, uint8_t reg, const uint8_t *src, size_t len);
bool i2c_bus_write_reg(uint8_t addr, uint8_t reg, uint8_t val);

// --------------------------------------------------------------------+
// VarioV1 I2C bus: presence check of the known devices + full bus scan.
// See i2c_bus.c for pins, addresses and where each fact comes from.
// --------------------------------------------------------------------+

// Configures I2C1 on GPIO18 (SDA) / GPIO19 (SCL). Call once at boot.
void i2c_bus_init(void);

// One check of the known devices plus a scan of every address. Blocking,
// roughly 15-20ms at 100kHz — called once a second from the main loop.
void i2c_bus_scan(void);

// For the "i2c" SSI tag: one "state,id" field per known device, ';'
// separated, in a fixed order (barometer, IMU, RTC). state is "-" (not
// scanned yet), "ok", "nak" (no answer), "badid" (answered, wrong chip
// ID) or "alt" (no answer at the expected address, but at the part's other
// strap address); id is the ID register value read, hex, or "--" — for
// "alt" it is "<id>@<address>", e.g. "50@46".
int i2c_bus_format_devices(char *buf, size_t len);

// For the "i2cscan" SSI tag: every 7-bit address that acknowledged, hex,
// space separated; "none", "-" before the first scan, or
// "bus low (SDA=x SCL=y)" when a line is held low.
int i2c_bus_format_scan(char *buf, size_t len);

#endif
