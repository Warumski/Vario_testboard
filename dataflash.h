#pragma once

// --------------------------------------------------------------------+
// U6 W25Q16JV 2MB SPI data flash on SPI0 (GP2-5). Reads the JEDEC ID at
// boot; a test erases the LAST 4KB sector, programs one 256-byte page
// with a pattern and reads it back. Non-blocking (erase takes up to
// 400ms): dataflash_task() advances it from the main loop.
// --------------------------------------------------------------------+
#include <stdbool.h>

void dataflash_init(void);
void dataflash_task(void);
bool dataflash_start_test(void);           // false while a test is running
int dataflash_format_status(char *buf, int len);
