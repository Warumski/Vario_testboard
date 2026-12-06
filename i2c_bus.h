#ifndef I2C_BUS_H
#define I2C_BUS_H

#include <stddef.h>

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
