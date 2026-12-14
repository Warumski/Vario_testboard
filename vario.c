#include <math.h>
#include <stdio.h>
#include "pico/stdlib.h"
#include "vario.h"
#include "fusion.h"

// ====================================================================+
// Barometric vertical speed.
//
// Height from pressure, standard atmosphere (the same formula as the
// page's altitude): h = 44330.8 * (1 - (p / 101325)^0.190263) m, so
//   dh/dp = -44330.8 * 0.190263 / 101325 * (p / 101325)^(0.190263 - 1)
//         = -0.0832 m/Pa at 1013 hPa, about -0.10 m/Pa at 2000 m.
// The formula assumes 15 degC at sea level; in warmer air the real
// dh/dp is a few % larger (1/T, about 0.35 % per degC).
//
// Climb rate = -(slope of p over t) * |dh/dp|. The slope is a
// least-squares fit over every sample younger than the window (0.5 /
// 1 / 2 s). For a steady climb the fit lags the truth by half the window.
// With white sensor noise sigma_p, the slope's noise is
//   sigma_v = |dh/dp| * sigma_p * sqrt(12 / n) / T
// e.g. 0.21 Pa (BMP581 datasheet, osr_p x16), 50 Hz, T = 1 s, n = 51:
// 0.0832 * 0.21 * 0.485 / 1 = 0.0085 m/s. The real noise on the board is
// what the page shows (std of the climb rate over 10 s at rest); the
// fit's residual RMS (also shown) is the sensor's actual pressure noise.
//
// Samples are kept as raw counts (1/64 Pa) and fitted relative to the
// newest one, so the float sums only see small numbers (time within
// -2..0 s, pressure differences of a few Pa) and keep their precision.
// ====================================================================+

#define VARIO_BUF      128   // > 2 s at 50 Hz
#define VARIO_WINDOWS  3
#define MIN_FIT_SAMPLES 5

static const uint32_t win_us[VARIO_WINDOWS] = { 500000u, 1000000u, 2000000u };

static uint32_t buf_t[VARIO_BUF];   // time_us_32() of each sample
static uint32_t buf_p[VARIO_BUF];   // pressure, raw 1/64 Pa
static uint32_t total = 0;          // samples since boot (newest at (total - 1) % VARIO_BUF)
static uint32_t count_pin = 0, count_poll = 0;

static bool fit_valid[VARIO_WINDOWS];
static float fit_v[VARIO_WINDOWS];     // m/s, up = positive
static float fit_rms[VARIO_WINDOWS];   // Pa, residual RMS of the fit
static float rate_hz;                  // measured sample rate over the buffer
static float alt_m;

typedef struct { float n, x, y, xx, xy, yy; } sums_t;

static void finish_fit(int w, const sums_t *s, uint32_t span_us, float dhdp) {
    // A window counts only once its samples cover most of it (not at
    // boot, nor right after a long stall of the main loop).
    fit_valid[w] = s->n >= MIN_FIT_SAMPLES && span_us >= win_us[w] * 8u / 10u;
    if (!fit_valid[w]) return;
    float mx = s->x / s->n, my = s->y / s->n;
    float cxx = s->xx - s->n * mx * mx;
    float cxy = s->xy - s->n * mx * my;
    float cyy = s->yy - s->n * my * my;
    if (cxx <= 0.0f) { fit_valid[w] = false; return; }
    float slope = cxy / cxx;                 // Pa/s
    float resid = cyy - slope * cxy;         // sum of squared residuals
    fit_v[w] = slope * dhdp;                 // dhdp < 0: falling pressure = climbing
    fit_rms[w] = sqrtf((resid > 0.0f ? resid : 0.0f) / (s->n - 2.0f));
}

void vario_add_baro_sample(uint32_t t_us, uint32_t p_raw, bool via_pin) {
    if (via_pin) count_pin++; else count_poll++;
    uint32_t newest = total % VARIO_BUF;
    buf_t[newest] = t_us;
    buf_p[newest] = p_raw;
    total++;

    float p = p_raw / 64.0f;
    float ratio = p / 101325.0f;
    alt_m = 44330.8f * (1.0f - powf(ratio, 0.190263f));
    fusion_baro(t_us, alt_m); // step 3: the Kalman filter's altitude measurement
    float dhdp = -44330.8f * 0.190263f / 101325.0f * powf(ratio, 0.190263f - 1.0f);

    // Walk back from the newest sample; a window's sums are complete
    // when the next sample is older than the window.
    uint32_t avail = total < VARIO_BUF ? total : VARIO_BUF;
    sums_t s = { 0 };
    int w = 0;
    uint32_t span = 0;
    for (uint32_t k = 0; k < avail && w < VARIO_WINDOWS; k++) {
        uint32_t i = (newest + VARIO_BUF - k) % VARIO_BUF;
        uint32_t age = t_us - buf_t[i];      // wraps correctly (uint32)
        while (w < VARIO_WINDOWS && age > win_us[w]) {
            finish_fit(w, &s, span, dhdp);
            w++;
        }
        if (w >= VARIO_WINDOWS) break;
        float x = -(float) age * 1e-6f;                       // s, <= 0
        float y = (float) (int32_t) (buf_p[i] - p_raw) / 64.0f; // Pa relative to the newest
        s.n += 1.0f; s.x += x; s.y += y;
        s.xx += x * x; s.xy += x * y; s.yy += y * y;
        span = age;
    }
    for (; w < VARIO_WINDOWS; w++) finish_fit(w, &s, span, dhdp); // buffer ran out first

    uint32_t oldest = (newest + VARIO_BUF - (avail - 1)) % VARIO_BUF;
    uint32_t buf_span = t_us - buf_t[oldest];
    rate_hz = (avail > 1 && buf_span > 0) ? (avail - 1) * 1e6f / buf_span : 0.0f;
}

// "-" before the first sample, else
// "ok,rate_Hz,alt_m,age_ms,v0.5,v1,v2,rms0.5,rms1,rms2,via_pin,via_poll"
// v in m/s (up positive), rms in Pa, "--" for a window without enough
// samples; age_ms = time since the newest sample.
int vario_format_status(char *buf, int len) {
    if (total == 0) return snprintf(buf, (size_t) len, "-");
    char v[VARIO_WINDOWS][12], r[VARIO_WINDOWS][12];
    for (int w = 0; w < VARIO_WINDOWS; w++) {
        if (fit_valid[w]) {
            snprintf(v[w], sizeof(v[w]), "%.3f", (double) fit_v[w]);
            snprintf(r[w], sizeof(r[w]), "%.3f", (double) fit_rms[w]);
        } else {
            snprintf(v[w], sizeof(v[w]), "--");
            snprintf(r[w], sizeof(r[w]), "--");
        }
    }
    uint32_t age_ms = (time_us_32() - buf_t[(total - 1) % VARIO_BUF]) / 1000u;
    return snprintf(buf, (size_t) len, "ok,%.1f,%.2f,%lu,%s,%s,%s,%s,%s,%s,%lu,%lu",
                    (double) rate_hz, (double) alt_m, (unsigned long) age_ms,
                    v[0], v[1], v[2], r[0], r[1], r[2],
                    (unsigned long) count_pin, (unsigned long) count_poll);
}
