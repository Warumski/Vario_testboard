#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>
#include "pico/stdlib.h"
#include "dataflash.h"
#include "imu_vert.h"
#include "acc_cal.h"

// ====================================================================+
// Why: on the first board "1 g at rest" read 0.983-1.019 g depending on
// which side faced up (z: ~+10 mg offset, ~-0.8 % scale), so every turn
// of the board left 0.1-0.24 m/s^2 of fake vertical acceleration.
//
// Model: raw_i = offset_i + scale_i * true_i per axis (cross-axis terms
// ignored). With the board resting on each of its 6 sides the true
// vectors all have |true| = 1 g, so the raw captures lie on an
// axis-aligned ellipsoid; the page fits it by linear least squares, so
// the sides need not be exactly level.
//
// Capture: 200 samples (2 s at 100Hz) of the raw vector, averaged (the
// per-sample noise of ~1 mg drops to ~0.1 mg). Aborted if any gyro axis
// exceeds CAP_GYR_DPS (the board was touched).
//
// Flash record (one page at DATAFLASH_ACC_CAL_ADDR): magic, version,
// offset[3], scale[3], FNV-1a hash of everything before it. Checked on
// load together with the same range limits as acc_cal_set().
// ====================================================================+

#define CAL_MAGIC        0x4C414341u   // "ACAL"
#define CAL_VERSION      1u
#define CAP_SAMPLES      200u
#define CAP_GYR_DPS      5.0f          // a few times the ~0.25 dps gyro offset
#define MAX_OFFSET_G     0.25f
#define MIN_SCALE        0.85f
#define MAX_SCALE        1.15f

typedef struct {
    uint32_t magic;
    uint32_t version;
    float offset[3];
    float scale[3];
    uint32_t hash;
} cal_record_t;

typedef enum { SRC_NONE, SRC_FLASH, SRC_NEW } cal_src_t;
typedef enum { CAP_IDLE, CAP_RUNNING, CAP_DONE, CAP_MOVED } cap_state_t;

static float cal_off[3] = { 0.0f, 0.0f, 0.0f };
static float cal_scale[3] = { 1.0f, 1.0f, 1.0f };
static cal_src_t cal_src = SRC_NONE;

static cap_state_t cap_state = CAP_IDLE;
static uint32_t cap_n = 0, cap_count = 0;
static float cap_sum[3], cap_vec[3];

static uint32_t fnv1a(const void *data, size_t len) {
    const uint8_t *p = (const uint8_t *) data;
    uint32_t h = 2166136261u;
    for (size_t i = 0; i < len; i++) { h ^= p[i]; h *= 16777619u; }
    return h;
}

static bool cal_sane(const float off[3], const float scale[3]) {
    for (int i = 0; i < 3; i++) {
        if (!(fabsf(off[i]) <= MAX_OFFSET_G) || !(scale[i] >= MIN_SCALE && scale[i] <= MAX_SCALE)) return false;
    }
    return true; // NaN fails every comparison above
}

void acc_cal_init(void) {
    cal_record_t r;
    if (!dataflash_read(DATAFLASH_ACC_CAL_ADDR, &r, sizeof(r))) return;
    if (r.magic != CAL_MAGIC || r.version != CAL_VERSION ||
        r.hash != fnv1a(&r, offsetof(cal_record_t, hash)) || !cal_sane(r.offset, r.scale)) return;
    memcpy(cal_off, r.offset, sizeof(cal_off));
    memcpy(cal_scale, r.scale, sizeof(cal_scale));
    cal_src = SRC_FLASH;
}

void acc_cal_apply(float acc_g[3]) {
    for (int i = 0; i < 3; i++) acc_g[i] = (acc_g[i] - cal_off[i]) / cal_scale[i];
}

void acc_cal_feed(const float raw_acc_g[3], const float gyr_dps[3]) {
    if (cap_state != CAP_RUNNING) return;
    for (int i = 0; i < 3; i++) {
        if (fabsf(gyr_dps[i]) > CAP_GYR_DPS) { cap_state = CAP_MOVED; return; }
    }
    for (int i = 0; i < 3; i++) cap_sum[i] += raw_acc_g[i];
    if (++cap_n >= CAP_SAMPLES) {
        for (int i = 0; i < 3; i++) cap_vec[i] = cap_sum[i] / (float) cap_n;
        cap_count++;
        cap_state = CAP_DONE;
    }
}

void acc_cal_capture_start(void) {
    if (cap_state == CAP_RUNNING) return;
    cap_n = 0;
    cap_sum[0] = cap_sum[1] = cap_sum[2] = 0.0f;
    cap_state = CAP_RUNNING;
}

bool acc_cal_set(const float offset[3], const float scale[3]) {
    if (!cal_sane(offset, scale)) return false;
    cal_record_t r = { .magic = CAL_MAGIC, .version = CAL_VERSION };
    memcpy(r.offset, offset, sizeof(r.offset));
    memcpy(r.scale, scale, sizeof(r.scale));
    r.hash = fnv1a(&r, offsetof(cal_record_t, hash));
    if (!dataflash_write_record(DATAFLASH_ACC_CAL_ADDR, &r, sizeof(r))) return false;
    memcpy(cal_off, offset, sizeof(cal_off));
    memcpy(cal_scale, scale, sizeof(cal_scale));
    cal_src = SRC_NEW;
    imu_vert_reset_gref(); // the old 1 g level belongs to the old calibration
    return true;
}

bool acc_cal_clear(void) {
    if (!dataflash_write_record(DATAFLASH_ACC_CAL_ADDR, NULL, 0)) return false;
    for (int i = 0; i < 3; i++) { cal_off[i] = 0.0f; cal_scale[i] = 1.0f; }
    cal_src = SRC_NONE;
    imu_vert_reset_gref();
    return true;
}

// "src,ox,oy,oz,sx,sy,sz,cap_state,cap_count,cx,cy,cz,save"
// src none|flash|new; offsets in g, scales unitless; cap_state
// idle|running|done|moved; cap_count = completed captures since boot;
// c = the last capture's averaged raw vector (g); save = the data flash
// record result (none|saving|saved|erased|fail,...).
int acc_cal_format_status(char *buf, int len) {
    static const char *const src_names[] = { "none", "flash", "new" };
    static const char *const cap_names[] = { "idle", "running", "done", "moved" };
    return snprintf(buf, (size_t) len, "%s,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%s,%lu,%.5f,%.5f,%.5f,%s",
                    src_names[cal_src],
                    (double) cal_off[0], (double) cal_off[1], (double) cal_off[2],
                    (double) cal_scale[0], (double) cal_scale[1], (double) cal_scale[2],
                    cap_names[cap_state], (unsigned long) cap_count,
                    (double) cap_vec[0], (double) cap_vec[1], (double) cap_vec[2],
                    dataflash_record_result());
}
