// --------------------------------------------------------------------+
// W25Q16JV test driver — see dataflash.h. Winbond W25Q16JV datasheet
// rev H (2019-04-08):
//   9Fh Read JEDEC ID -> EFh (Winbond), then 4015h (W25Q16JV-IQ/JQ) or
//       7015h (-IM/JM) (p.20, p.47)
//   05h Read Status Register-1: bit0 BUSY, bit1 WEL (p.12)
//   06h Write Enable (must precede erase/program); 20h Sector Erase 4KB
//       + 24-bit address, tSE 45ms typ / 400ms max; 02h Page Program,
//       up to 256 bytes within a page, tPP 0.4ms typ / 3ms max (p.63);
//   03h Read Data + 24-bit address
//   SPI mode 0 (or 3), MSB first. /WP and /HOLD are tied to 3V3 on the
//   board, so plain single-bit SPI.
// SPI0 at 4MHz (well below the part's limit; short traces).
// --------------------------------------------------------------------+
#include <stdio.h>
#include <string.h>
#include "pico/stdlib.h"
#include "hardware/spi.h"
#include "vario_pins.h"
#include "dataflash.h"

#define DF_SPI          spi0
#define DF_BAUD         4000000
#define DF_TEST_ADDR    0x1FF000u   // last 4KB sector of 2MB
#define DF_ERASE_TIMEOUT_MS 1000u   // > tSE max 400ms
#define DF_PROG_TIMEOUT_MS  20u     // > tPP max 3ms

typedef enum { T_IDLE, T_ERASING, T_PROGRAMMING } test_state_t;
// One erase -> program -> verify sequence runs at a time: the self-test
// (pattern into DF_TEST_ADDR) or a record save (dataflash_write_record).
typedef enum { JOB_TEST, JOB_RECORD } job_t;

static uint8_t jedec[3];
static test_state_t tstate = T_IDLE;
static job_t job = JOB_TEST;
static uint32_t job_addr;
static absolute_time_t t_start, t_deadline;
static uint32_t erase_us, prog_us;
static uint32_t test_runs = 0;
static uint8_t pattern_seed = 0;
static char result[64] = "not run";
static uint8_t rec_buf[DATAFLASH_RECORD_MAX];
static size_t rec_len;
static char rec_result[48] = "none";

static void cs(bool active) {
    gpio_put(PIN_DFLASH_CS, !active);
}

static void cmd_only(uint8_t cmd) {
    cs(true);
    spi_write_blocking(DF_SPI, &cmd, 1);
    cs(false);
}

static uint8_t read_sr1(void) {
    uint8_t c = 0x05, v = 0;
    cs(true);
    spi_write_blocking(DF_SPI, &c, 1);
    spi_read_blocking(DF_SPI, 0, &v, 1);
    cs(false);
    return v;
}

static void cmd_addr(uint8_t cmd, uint32_t addr) {
    uint8_t b[4] = { cmd, (uint8_t) (addr >> 16), (uint8_t) (addr >> 8), (uint8_t) addr };
    spi_write_blocking(DF_SPI, b, 4);
}

static void read_data(uint32_t addr, uint8_t *dst, size_t len) {
    cs(true);
    cmd_addr(0x03, addr);
    spi_read_blocking(DF_SPI, 0, dst, len);
    cs(false);
}

static void read_jedec(void) {
    uint8_t c = 0x9F;
    cs(true);
    spi_write_blocking(DF_SPI, &c, 1);
    spi_read_blocking(DF_SPI, 0, jedec, 3);
    cs(false);
}

static uint8_t pattern(int i) { return (uint8_t) (i * 7 + pattern_seed); }

void dataflash_init(void) {
    // /CS has no pull-up: drive it high (deselected) before anything else
    gpio_init(PIN_DFLASH_CS);
    gpio_put(PIN_DFLASH_CS, 1);
    gpio_set_dir(PIN_DFLASH_CS, GPIO_OUT);
    spi_init(DF_SPI, DF_BAUD);
    spi_set_format(DF_SPI, 8, SPI_CPOL_0, SPI_CPHA_0, SPI_MSB_FIRST);
    gpio_set_function(PIN_DFLASH_SCK, GPIO_FUNC_SPI);
    gpio_set_function(PIN_DFLASH_MOSI, GPIO_FUNC_SPI);
    gpio_set_function(PIN_DFLASH_MISO, GPIO_FUNC_SPI);
    read_jedec();
}

static void fail(const char *step) {
    if (job == JOB_TEST) snprintf(result, sizeof(result), "fail,%s", step);
    else snprintf(rec_result, sizeof(rec_result), "fail,%s", step);
    tstate = T_IDLE;
}

// Write enable + sector erase at job_addr; the rest runs in dataflash_task()
static void start_erase(void) {
    if (read_sr1() & 0x01) { fail("busy before start"); return; }
    cmd_only(0x06); // write enable
    if (!(read_sr1() & 0x02)) { fail("WEL not set (write enable ignored)"); return; }
    cs(true);
    cmd_addr(0x20, job_addr); // sector erase
    cs(false);
    t_start = get_absolute_time();
    t_deadline = make_timeout_time_ms(DF_ERASE_TIMEOUT_MS);
    tstate = T_ERASING;
}

bool dataflash_start_test(void) {
    if (tstate != T_IDLE) return false;
    test_runs++;
    read_jedec(); // fresh ID with every test
    pattern_seed = (uint8_t) (test_runs * 37u);
    job = JOB_TEST;
    job_addr = DF_TEST_ADDR;
    snprintf(result, sizeof(result), "running");
    start_erase();
    return true;
}

bool dataflash_write_record(uint32_t sector_addr, const void *data, size_t len) {
    if (tstate != T_IDLE || len > sizeof(rec_buf) || (sector_addr & 0xFFFu) || sector_addr == DF_TEST_ADDR) return false;
    memcpy(rec_buf, data, len);
    rec_len = len;
    job = JOB_RECORD;
    job_addr = sector_addr;
    snprintf(rec_result, sizeof(rec_result), "saving");
    start_erase();
    return true;
}

bool dataflash_read(uint32_t addr, void *dst, size_t len) {
    if (tstate != T_IDLE || (read_sr1() & 0x01)) return false; // no reads during erase/program
    read_data(addr, (uint8_t *) dst, len);
    return true;
}

const char *dataflash_record_result(void) { return rec_result; }

void dataflash_task(void) {
    if (tstate == T_IDLE) return;
    bool busy = read_sr1() & 0x01;
    if (tstate == T_ERASING) {
        if (busy) {
            if (time_reached(t_deadline)) fail("erase timeout");
            return;
        }
        erase_us = (uint32_t) absolute_time_diff_us(t_start, get_absolute_time());
        // Erased sector must read all FFh (check its first page)
        uint8_t buf[256];
        read_data(job_addr, buf, sizeof(buf));
        for (int i = 0; i < 256; i++) {
            if (buf[i] != 0xFF) { fail("not blank after erase"); return; }
        }
        size_t n = sizeof(buf);
        if (job == JOB_TEST) {
            for (int i = 0; i < 256; i++) buf[i] = pattern(i);
        } else {
            if (rec_len == 0) { snprintf(rec_result, sizeof(rec_result), "erased"); tstate = T_IDLE; return; }
            memcpy(buf, rec_buf, rec_len);
            n = rec_len;
        }
        cmd_only(0x06);
        if (!(read_sr1() & 0x02)) { fail("WEL not set before program"); return; }
        cs(true);
        cmd_addr(0x02, job_addr); // page program
        spi_write_blocking(DF_SPI, buf, n);
        cs(false);
        t_start = get_absolute_time();
        t_deadline = make_timeout_time_ms(DF_PROG_TIMEOUT_MS);
        tstate = T_PROGRAMMING;
        return;
    }
    // T_PROGRAMMING
    if (busy) {
        if (time_reached(t_deadline)) fail("program timeout");
        return;
    }
    prog_us = (uint32_t) absolute_time_diff_us(t_start, get_absolute_time());
    uint8_t buf[256];
    read_data(job_addr, buf, sizeof(buf));
    if (job == JOB_RECORD) {
        if (memcmp(buf, rec_buf, rec_len) != 0) { fail("verify"); return; }
        snprintf(rec_result, sizeof(rec_result), "saved");
        tstate = T_IDLE;
        return;
    }
    for (int i = 0; i < 256; i++) {
        if (buf[i] != pattern(i)) {
            snprintf(result, sizeof(result), "fail,verify byte %d: %02x not %02x", i, buf[i], pattern(i));
            tstate = T_IDLE;
            return;
        }
    }
    snprintf(result, sizeof(result), "ok,%lu,%lu", (unsigned long) erase_us, (unsigned long) prog_us);
    tstate = T_IDLE;
}

// "JJJJJJ,runs,<result>" — JEDEC ID hex; result "not run", "running",
// "ok,<erase us>,<program us>" or "fail,<step>"
int dataflash_format_status(char *buf, int len) {
    return snprintf(buf, (size_t) len, "%02X%02X%02X,%lu,%s", jedec[0], jedec[1], jedec[2],
                    (unsigned long) test_runs, result);
}
