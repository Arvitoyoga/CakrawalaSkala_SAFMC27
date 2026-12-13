#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define PEDAL_DEFAULT_DEBOUNCE_MS       20
#define PEDAL_DEFAULT_TAP_WINDOW_MS     300
#define PEDAL_DEFAULT_HOLD_MS           500
#define PEDAL_DEFAULT_BOTH_WINDOW_MS    80

typedef enum {
    PEDAL_LEFT = 0,
    PEDAL_RIGHT,
    PEDAL_BOTH,
} pedal_side_t;

typedef struct {
    pedal_side_t side;
    uint8_t taps;
    bool hold_active;
    pedal_side_t hold_side;
} pedal_event_t;

typedef struct {
    int gpio_left;
    int gpio_right;
    bool active_low;
    uint32_t debounce_ms;
    uint32_t tap_window_ms;
    uint32_t hold_ms;
    uint32_t both_window_ms;
} pedal_config_t;

typedef struct {
    bool ready;
    bool left_down;
    bool right_down;
    bool hold_active;
    pedal_side_t hold_side;
    uint8_t batch_count;
    bool blocked;
} pedal_status_t;

esp_err_t pedal_begin(int gpio_left, int gpio_right);
esp_err_t pedal_begin_cfg(const pedal_config_t *cfg);
bool pedal_poll(pedal_event_t *out);
pedal_status_t pedal_get_status(void);

#ifdef __cplusplus
}
#endif
