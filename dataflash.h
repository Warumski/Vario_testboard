#pragma once

// --------------------------------------------------------------------+
// U6 W25Q16JV 2MB SPI data flash on SPI0 (GP2-5). Reads the JEDEC ID at
// boot; a test erases the LAST 4KB sector, programs one 256-byte page
// with a pattern and reads it back. Small records (settings) are saved
// the same way into their own sector. Non-blocking (erase takes up to
// 400ms): dataflash_task() advances it from the main loop.
// --------------------------------------------------------------------+
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// Sector map (4KB sectors): one record per sector at its start.
#define DATAFLASH_ACC_CAL_ADDR  0x000000u   // accelerometer calibration (acc_cal.c)
// 0x1FF000 (the last sector) belongs to the self-test.
#define DATAFLASH_RECORD_MAX    256          // one page

void dataflash_init(void);
void dataflash_task(void);
bool dataflash_start_test(void);           // false while a test or save is running
int dataflash_format_status(char *buf, int len);

// Saves len bytes (<= 256; 0 = only erase) at the start of a 4KB sector:
// erase, program, verify — in the background. False while busy.
// dataflash_record_result(): "none", "saving", "saved", "erased", "fail,<step>".
bool dataflash_write_record(uint32_t sector_addr, const void *data, size_t len);
const char *dataflash_record_result(void);

// Plain read (blocking, ~len * 2us at 4MHz). False while an erase or
// program is running.
bool dataflash_read(uint32_t addr, void *dst, size_t len);
