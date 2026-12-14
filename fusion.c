#include <math.h>
#include <stdio.h>
#include <string.h>
#include "pico/stdlib.h"
#include "fusion.h"

// ====================================================================+
// Kalman filter, state x = [h, v, b]: altitude (m), climb rate (m/s, up
// +), offset of the measured vertical acceleration (m/s^2).
//
// Predict, every IMU sample (~100Hz, dt measured), input a_m = a_vert:
//   a = a_m - b
//   h += v dt + a dt^2/2,  v += a dt,  b unchanged
//   F = [[1, dt, -dt^2/2], [0, 1, -dt], [0, 0, 1]]
//   P = F P F' + G G' qa + diag(0, 0, sigma_b^2 dt),  G = [dt^2/2, dt, 0]
// qa = sigma_a^2 * (0.01 s / dt): sigma_a is the accelerometer error of
// one 100Hz sample, scaled so the filter behaves the same at another
// rate (v variance grows by sigma_a^2 * 0.01 s * dt per step).
//
// Update, every barometer sample (50Hz), z = altitude, H = [1, 0, 0]:
//   y = z - h,  S = P00 + sigma_h^2,  K = P[:,0] / S
//   x += K y,   P -= K P[0,:]
//
// What the three settings do: the filter takes changes faster than
// about 1/w_c from the accelerometer and slower ones from the barometer,
// w_c ~ (Qc/Rc)^(1/4) with Qc = sigma_a^2 * 0.01 s, Rc = sigma_h^2 *
// 0.02 s. Defaults 0.3 m/s^2 / 0.2 m: Qc = 9e-4, Rc = 8e-4, w_c ~ 1 rad/s,
// i.e. about 1 s. Larger sigma_h (or smaller sigma_a): smoother, trusts
// the accelerometer longer, so offset errors show more. sigma_b: how fast
// the offset may change — the gravity error in a steady turn (~0.15 g at
// 30 deg bank, imu_vert.c) has to be absorbed by b.
//
// Defaults checked offline (Python port of these equations, synthetic
// data: accel noise 0.013 m/s^2/sample, baro 0.03 m white + optional
// 0.1 m wobble with 7 s period, climb 0 -> 1 m/s ramped in 0.5 s, turn
// offset building up to 1.5 m/s^2 with tau 5 s):
//   sh 0.2, sa 0.3, sb 0.1: climb reads +0.42 m/s 0.25 s after the ramp
//   starts (truth +0.5; a 1 s barometer fit still reads ~0 then); rest
//   noise 0.009 m/s (white baro) / 0.09 m/s (with the wobble — no setting
//   removes a slow pressure wobble, it looks like real slow motion);
//   worst error while the turn offset builds up 0.24 m/s (sb 0.05: 0.29,
//   sb 0.2: 0.20 but noisier). To be tuned on the board.
// First board test (2026-12-14, board under two cups): the barometer
// still reacts to hand movement, breath and air pumped through the gap
// when the cups move — jolts of 0.3-1 s. Since the accelerometer is
// calibrated to ~1 mg, the IMU can carry 3-4 s alone, so the defaults
// moved to sh 1.0, sa 0.1, sb 0.2 (crossover ~3-4 s). Same simulation:
// 0.1 m pressure wobble with 1 s period -> 0.034 m/s (was 0.059),
// +0.45 m/s 0.25 s into the climb (was +0.42), worst turn error 0.31 m/s
// (was 0.24). sh 2.0 / sa 0.1 / sb 0.2: 0.022, +0.51, 0.43.
//
// No IMU (failed, or no sample for 100ms): the barometer update predicts
// to its own time with a = 0 and a large sigma_a, i.e. barometer only.
// ====================================================================+

#define DEF_SIGMA_H     1.0f
#define DEF_SIGMA_A     0.1f
#define DEF_SIGMA_B     0.2f
#define SIGMA_A_BLIND   2.0f       // accel unusable: let the barometer lead
#define REF_DT          0.01f
#define MAX_DT_S        0.1f
#define NO_IMU_US       100000u
#define INNOV_ALPHA     0.02f      // innovation RMS over ~1 s at 50Hz

static float sig_h = DEF_SIGMA_H, sig_a = DEF_SIGMA_A, sig_b = DEF_SIGMA_B;
static bool running = false;
static float x[3];          // h, v, b
static float P[3][3];
static uint32_t t_last;     // time the state refers to
static uint32_t t_last_imu;
static bool have_imu = false;
static float innov_ms = 0.0f;
static uint32_t n_imu = 0, n_baro = 0;

static void predict(float dt, float a_m, float sigma_a) {
    float h2 = 0.5f * dt * dt;
    float a = a_m - x[2];
    x[0] += x[1] * dt + a * h2;
    x[1] += a * dt;

    float F[3][3] = { { 1.0f, dt, -h2 }, { 0.0f, 1.0f, -dt }, { 0.0f, 0.0f, 1.0f } };
    float FP[3][3], N[3][3];
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            FP[i][j] = F[i][0] * P[0][j] + F[i][1] * P[1][j] + F[i][2] * P[2][j];
    float qa = sigma_a * sigma_a * (REF_DT / dt);
    float G[3] = { h2, dt, 0.0f };
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            N[i][j] = FP[i][0] * F[j][0] + FP[i][1] * F[j][1] + FP[i][2] * F[j][2] + G[i] * G[j] * qa;
    N[2][2] += sig_b * sig_b * dt;
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            P[i][j] = 0.5f * (N[i][j] + N[j][i]); // keep it symmetric
}

void fusion_imu(uint32_t t_us, float a_vert, bool reliable) {
    have_imu = true;
    t_last_imu = t_us;
    if (!running) return;
    float dt = (t_us - t_last) * 1e-6f;
    t_last = t_us;
    if (dt <= 0.0f) return;
    if (dt > MAX_DT_S) dt = MAX_DT_S;
    if (reliable) predict(dt, a_vert, sig_a);
    else predict(dt, x[2], SIGMA_A_BLIND); // a = 0 for this step
    n_imu++;
}

void fusion_baro(uint32_t t_us, float alt_m) {
    if (!running) {
        x[0] = alt_m; x[1] = 0.0f; x[2] = 0.0f;
        memset(P, 0, sizeof(P));
        P[0][0] = sig_h * sig_h;
        P[1][1] = 1.0f;          // climb rate unknown: +-1 m/s
        P[2][2] = 0.25f;         // offset unknown: +-0.5 m/s^2
        t_last = t_us;
        innov_ms = 0.0f;
        running = true;
        return;
    }
    if (!have_imu || t_us - t_last_imu > NO_IMU_US) {
        float dt = (t_us - t_last) * 1e-6f;
        if (dt > 0.0f) {
            predict(dt > MAX_DT_S ? MAX_DT_S : dt, x[2], SIGMA_A_BLIND);
            t_last = t_us;
        }
    }
    float y = alt_m - x[0];
    float S = P[0][0] + sig_h * sig_h;
    float K[3] = { P[0][0] / S, P[1][0] / S, P[2][0] / S };
    float row0[3] = { P[0][0], P[0][1], P[0][2] };
    for (int i = 0; i < 3; i++) {
        x[i] += K[i] * y;
        for (int j = 0; j < 3; j++) P[i][j] -= K[i] * row0[j];
    }
    for (int i = 0; i < 3; i++)
        for (int j = i + 1; j < 3; j++)
            P[i][j] = P[j][i] = 0.5f * (P[i][j] + P[j][i]);
    innov_ms += (y * y - innov_ms) * INNOV_ALPHA;
    n_baro++;
}

bool fusion_set_params(float sigma_h, float sigma_a, float sigma_b) {
    if (!(sigma_h >= 0.005f && sigma_h <= 5.0f) || !(sigma_a >= 0.005f && sigma_a <= 10.0f) ||
        !(sigma_b >= 0.0f && sigma_b <= 5.0f)) return false;
    sig_h = sigma_h;
    sig_a = sigma_a;
    sig_b = sigma_b;
    return true;
}

void fusion_reset(void) { running = false; }

// "-" before the first barometer sample, else
// "ok,h,v,b,sd_v,sd_b,innov_rms,sigma_h,sigma_a,sigma_b,imu_steps,baro_updates,imu"
// h m, v m/s (up +), b m/s^2; sd_* = the filter's own 1-sigma estimate;
// innov_rms = RMS of (barometer - predicted altitude) over ~1 s (m);
// imu 1 = IMU samples are coming in (0: barometer only).
int fusion_format_status(char *buf, int len) {
    if (!running) return snprintf(buf, (size_t) len, "-");
    bool imu_live = have_imu && (time_us_32() - t_last_imu) <= NO_IMU_US;
    return snprintf(buf, (size_t) len, "ok,%.3f,%.3f,%.4f,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,%lu,%lu,%d",
                    (double) x[0], (double) x[1], (double) x[2],
                    (double) sqrtf(P[1][1]), (double) sqrtf(P[2][2]), (double) sqrtf(innov_ms),
                    (double) sig_h, (double) sig_a, (double) sig_b,
                    (unsigned long) n_imu, (unsigned long) n_baro, imu_live ? 1 : 0);
}
