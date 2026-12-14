#include <math.h>
#include <stdio.h>
#include "pico/stdlib.h"
#include "imu_vert.h"

// ====================================================================+
// Vertical acceleration, orientation-free.
//
// The accelerometer measures specific force f = a - g (chip axes, in g):
// at rest it points straight UP with |f| = 1 g, whatever the mounting.
// "up" is kept as a unit vector u in chip axes:
//   1. Gyro: a direction fixed in the world, seen from the rotating chip,
//      turns the other way: du/dt = -w x u = u x w (w in rad/s, gyro
//      minus its learned offset).
//   2. Gravity: u is pulled toward f/|f| with time constant TAU_UP_S
//      (only while |f| is within 0.5 g of the rest value and no axis is
//      at its range limit), then renormalized. The gyro carries the fast
//      turns, gravity removes the gyro's drift.
//   3. a_vert = (f . u - g_ref) * 9.80665 m/s^2, up positive.
// Why a tilt error barely matters: f . u = |f| cos(e), and an error of
// e = 1 deg costs only 1 - cos(1 deg) = 0.00015 g = 1.5 mm/s^2 at rest
// (second order). A sideways acceleration a_h leaks in as a_h * sin(e).
// For comparison the page also gets |f| - g_ref ("magnitude" method, no
// gyro): exact for vertical motion, but sideways accelerations add
// a_h^2 / 2g (0.3 g sideways -> +0.045 g).
//
// Gyro offset and g_ref are learned while the board is still (gyro within
// STILL_GYR_DPS of the offset and |f| within STILL_ACC_G of g_ref for
// STILL_HOLD_US): first-order filters, TAU_BIAS_S / TAU_GREF_S. g_ref
// absorbs the accelerometer's scale/offset error for the current
// orientation; turned onto another side, the per-axis offsets (tens of
// mg, recalled typical figure) show up until it re-learns — step 3
// (fusion with the barometer) estimates that bias continuously.
//
// Limits of the method: in a long steady turn the apparent gravity tilts
// with the bank angle and the gravity pull follows it (TAU_UP_S), which
// looks like a constant vertical-acceleration offset (~0.15 g at 30 deg
// bank). Step 3's bias estimate takes that out over a few seconds.
// ====================================================================+

#define G0               9.80665f
#define DEG2RAD          0.017453293f
#define TAU_UP_S         5.0f
#define TAU_BIAS_S       5.0f
#define TAU_GREF_S       10.0f
#define STILL_GYR_DPS    3.0f
#define STILL_ACC_G      0.05f    // wider than the per-axis offsets, so turning the board onto another side doesn't block re-learning
#define STILL_HOLD_US    1000000u
#define CORR_MAX_DEV_G   0.5f
#define MAX_DT_S         0.1f     // after a long main-loop stall: integrate at most this

static bool started = false;
static uint32_t last_t;
static float up[3];                  // unit vector, chip axes
static float bias[3];                // gyro offset, deg/s
static float g_ref = 1.0f;           // |f| at rest, g
static uint32_t calm_since;
static bool still = false;
static uint32_t count_all = 0, count_sat = 0;
static float last_av = 0.0f, last_am = 0.0f;
static float sum_av = 0.0f, sum_am = 0.0f;
static uint32_t n_sum = 0;
static uint32_t rate_t0, rate_n = 0;
static float rate_hz = 0.0f;

bool imu_vert_add_sample(uint32_t t_us, const float acc_g[3], const float gyr_dps[3], bool saturated,
                         float *a_vert) {
    count_all++;
    if (saturated) count_sat++;
    float fn = sqrtf(acc_g[0] * acc_g[0] + acc_g[1] * acc_g[1] + acc_g[2] * acc_g[2]);
    if (!started) {
        if (fn < 0.1f) return false;
        for (int i = 0; i < 3; i++) up[i] = acc_g[i] / fn;
        last_t = calm_since = rate_t0 = t_us;
        started = true;
        return false;
    }
    float dt = (t_us - last_t) * 1e-6f;
    last_t = t_us;
    if (dt <= 0.0f) return false;
    if (dt > MAX_DT_S) dt = MAX_DT_S;

    rate_n++;
    if (t_us - rate_t0 >= 1000000u) {
        rate_hz = rate_n * 1e6f / (float) (t_us - rate_t0);
        rate_t0 = t_us;
        rate_n = 0;
    }

    // Still detection, offset and g_ref learning
    float w[3];
    bool calm = !saturated && fabsf(fn - g_ref) < STILL_ACC_G;
    for (int i = 0; i < 3; i++) {
        w[i] = gyr_dps[i] - bias[i];
        if (fabsf(w[i]) > STILL_GYR_DPS) calm = false;
    }
    if (!calm) calm_since = t_us;
    still = calm && (t_us - calm_since) >= STILL_HOLD_US;
    if (still) {
        for (int i = 0; i < 3; i++) bias[i] += (gyr_dps[i] - bias[i]) * (dt / TAU_BIAS_S);
        g_ref += (fn - g_ref) * (dt / TAU_GREF_S);
    }

    // 1. gyro: u += (u x w) dt
    float wr[3] = { w[0] * DEG2RAD, w[1] * DEG2RAD, w[2] * DEG2RAD };
    float c[3] = { up[1] * wr[2] - up[2] * wr[1],
                   up[2] * wr[0] - up[0] * wr[2],
                   up[0] * wr[1] - up[1] * wr[0] };
    for (int i = 0; i < 3; i++) up[i] += c[i] * dt;
    // 2. gravity pull
    if (!saturated && fn > 0.1f && fabsf(fn - g_ref) < CORR_MAX_DEV_G) {
        float k = dt / TAU_UP_S;
        for (int i = 0; i < 3; i++) up[i] += (acc_g[i] / fn - up[i]) * k;
    }
    float un = sqrtf(up[0] * up[0] + up[1] * up[1] + up[2] * up[2]);
    if (un > 0.0f) for (int i = 0; i < 3; i++) up[i] /= un;

    // 3. vertical acceleration
    last_av = ((acc_g[0] * up[0] + acc_g[1] * up[1] + acc_g[2] * up[2]) - g_ref) * G0;
    last_am = (fn - g_ref) * G0;
    sum_av += last_av;
    sum_am += last_am;
    n_sum++;
    *a_vert = last_av;
    return true;
}

void imu_vert_reset_gref(void) { g_ref = 1.0f; }

// "-" before the first sample, else
// "ok,rate_Hz,a_vert,a_mag,n,g_ref,ux,uy,uz,bx,by,bz,still,sat,count"
// a_vert / a_mag: m/s^2, mean over the n samples since the previous call
// (the last sample's value if n = 0); g_ref in g; u = "up" in chip axes;
// b = gyro offset (deg/s); still 0/1; sat = samples with an axis at its
// range limit since boot; count = samples since boot.
int imu_vert_format_status(char *buf, int len) {
    if (!started) return snprintf(buf, (size_t) len, "-");
    float av = n_sum ? sum_av / n_sum : last_av;
    float am = n_sum ? sum_am / n_sum : last_am;
    uint32_t n = n_sum;
    sum_av = sum_am = 0.0f;
    n_sum = 0;
    return snprintf(buf, (size_t) len, "ok,%.1f,%.4f,%.4f,%lu,%.4f,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,%d,%lu,%lu",
                    (double) rate_hz, (double) av, (double) am, (unsigned long) n, (double) g_ref,
                    (double) up[0], (double) up[1], (double) up[2],
                    (double) bias[0], (double) bias[1], (double) bias[2], still ? 1 : 0,
                    (unsigned long) count_sat, (unsigned long) count_all);
}
