#pragma once

// --------------------------------------------------------------------+
// LED1 FZ2812-0807 RGB LED on GP9, driven by PIO0 with the SDK's ws2812
// program at 800kHz (driver taken from X_IV11, where the same LED type
// was confirmed working). Test controls: colour, brightness, rainbow,
// colour order.
// --------------------------------------------------------------------+
#include <stdbool.h>
#include <stdint.h>

typedef enum { LED_MODE_STATIC = 0, LED_MODE_RAINBOW = 1, LED_MODE_COUNT } led_mode_t;
typedef enum { LED_ORDER_GRB = 0, LED_ORDER_RGB = 1, LED_ORDER_COUNT } led_order_t;

void led_init(void);                  // claims a PIO0 state machine, sends "off"
void led_task(void);                  // main loop: a frame every 20ms while animating, else after a change
void led_set_color(uint32_t rgb);     // 0xRRGGBB, switches to static
void led_set_brightness(uint8_t b);   // 0-255, scales each channel
void led_set_mode(led_mode_t mode);
void led_set_order(led_order_t order);
int led_format_status(char *buf, int len); // "mode,brightness,order,RRGGBB"
