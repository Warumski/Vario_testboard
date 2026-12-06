// --------------------------------------------------------------------+
// FZ2812-0807 LED test driver — see led.h. Adapted from X_IV11 leds.c
// (8 LEDs there, 1 here).
//
// Timing: the SDK's ws2812.pio at 800kHz gives a 1.25us bit, high for
// 250ns (0) or 875ns (1) — confirmed with this LED type on X_IV11. Data
// order per the FZ2812-0807 datasheet: GRB, MSB first (RGB selectable in
// case a batch differs). Reset: low >= 50us; frames are >= 20ms apart.
// --------------------------------------------------------------------+
#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/pio.h"
#include "hardware/clocks.h"
#include "vario_pins.h"
#include "ws2812.pio.h"
#include "led.h"

#define LED_FRAME_MS           20
#define LED_DEFAULT_BRIGHTNESS 32 // of 255

static PIO led_pio = pio0;
static uint led_sm;
static bool led_ready = false;

static uint32_t led_rgb = 0;      // 0xRRGGBB as set from the web page
static uint8_t led_brightness = LED_DEFAULT_BRIGHTNESS;
static led_mode_t led_mode = LED_MODE_STATIC;
static led_order_t led_order = LED_ORDER_GRB;
static bool led_dirty = true;
static absolute_time_t led_next_frame;

static uint8_t scale(uint8_t v) {
    return (uint8_t) (((uint32_t) v * led_brightness + 127u) / 255u);
}

// 24 bits, left-aligned for the PIO (shifts out MSB first, autopull at 24)
static void led_send(uint32_t rgb) {
    uint8_t r = scale((uint8_t) (rgb >> 16)), g = scale((uint8_t) (rgb >> 8)), b = scale((uint8_t) rgb);
    uint32_t w = (led_order == LED_ORDER_GRB)
        ? ((uint32_t) g << 16) | ((uint32_t) r << 8) | b
        : ((uint32_t) r << 16) | ((uint32_t) g << 8) | b;
    pio_sm_put_blocking(led_pio, led_sm, w << 8); // FIFO is empty: never waits
}

// Hue 0-255 around the colour wheel, full saturation and value
static uint32_t wheel(uint8_t hue) {
    uint8_t sector = hue / 86, pos = (uint8_t) ((hue % 86) * 3);
    switch (sector) {
        case 0:  return ((uint32_t) (255 - pos) << 16) | ((uint32_t) pos << 8);
        case 1:  return ((uint32_t) (255 - pos) << 8) | pos;
        default: return ((uint32_t) pos << 16) | (255u - pos);
    }
}

void led_init(void) {
    uint offset = pio_add_program(led_pio, &ws2812_program);
    led_sm = (uint) pio_claim_unused_sm(led_pio, true);
    ws2812_program_init(led_pio, led_sm, offset, PIN_LED_DATA, 800000, false);
    led_ready = true;
    led_send(0); // the LED keeps its last colour across an RP2040 reset
    led_dirty = false;
    led_next_frame = make_timeout_time_ms(LED_FRAME_MS);
}

void led_task(void) {
    if (!led_ready || !time_reached(led_next_frame)) return;
    led_next_frame = make_timeout_time_ms(LED_FRAME_MS);
    if (led_mode == LED_MODE_RAINBOW) {
        led_send(wheel((uint8_t) (to_ms_since_boot(get_absolute_time()) / 20u))); // one turn in ~5s
    } else if (led_dirty) {
        led_send(led_rgb);
    }
    led_dirty = false;
}

void led_set_color(uint32_t rgb) {
    led_rgb = rgb & 0xFFFFFFu;
    led_mode = LED_MODE_STATIC;
    led_dirty = true;
}

void led_set_brightness(uint8_t b) {
    led_brightness = b;
    led_dirty = true;
}

void led_set_mode(led_mode_t mode) {
    if (mode >= LED_MODE_COUNT) return;
    led_mode = mode;
    led_dirty = true;
}

void led_set_order(led_order_t order) {
    if (order >= LED_ORDER_COUNT) return;
    led_order = order;
    led_dirty = true;
}

int led_format_status(char *buf, int len) {
    return snprintf(buf, (size_t) len, "%d,%u,%d,%06lX", (int) led_mode, (unsigned) led_brightness,
                    (int) led_order, (unsigned long) led_rgb);
}
