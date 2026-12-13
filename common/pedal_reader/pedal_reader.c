#include <stddef.h>

#include "pedal_reader.h"
#include "driver/gpio.h"
#include "esp_timer.h"

#define PEDAL_MAX_TAPS 6U

typedef struct {
    int gpio;
    bool raw;
    bool down;
    int64_t changed;
} button_t;

typedef enum {
    G_IDLE,
    G_SINGLE,
    G_CHORD,
    G_HOLD,
    G_BLOCKED
} gesture_t;

static button_t b[2];
static pedal_config_t cfg;
static bool ready;
static gesture_t state;
static pedal_side_t anchor;
static pedal_side_t series_side;
static int64_t started;
static int64_t last_release;
static uint8_t taps;
static uint8_t batch;
static bool chord_releasing;
static bool other_pressed;

static int64_t now_ms(void)
{
    return esp_timer_get_time() / 1000;
}

static bool pressed(int pin)
{
    return (gpio_get_level((gpio_num_t)pin) == 0) == cfg.active_low;
}

static void update(button_t *p, int64_t t, bool *rise, bool *fall)
{
    *rise = false;
    *fall = false;

    bool raw = pressed(p->gpio);
    if (raw != p->raw) {
        p->raw = raw;
        p->changed = t;
    }

    if (raw != p->down && t - p->changed >= cfg.debounce_ms) {
        p->down = raw;
        *rise = raw;
        *fall = !raw;
    }
}

static void block(void)
{
    state = G_BLOCKED;
    taps = 0;
    batch = 0;
}

static void add_tap(pedal_side_t side, int64_t t)
{
    if ((taps && series_side != side) || taps >= PEDAL_MAX_TAPS) {
        block();
        return;
    }

    series_side = side;
    ++taps;
    last_release = t;
    state = G_IDLE;
}

esp_err_t pedal_begin(int gpio_left, int gpio_right)
{
    const pedal_config_t config = {
        .gpio_left = gpio_left,
        .gpio_right = gpio_right,
        .active_low = true
    };
    return pedal_begin_cfg(&config);
}

esp_err_t pedal_begin_cfg(const pedal_config_t *config)
{
    ready = false;
    if (!config || !GPIO_IS_VALID_GPIO(config->gpio_left) ||
        !GPIO_IS_VALID_GPIO(config->gpio_right) ||
        config->gpio_left == config->gpio_right) {
        return ESP_ERR_INVALID_ARG;
    }

    cfg = *config;
    if (!cfg.debounce_ms) {
        cfg.debounce_ms = PEDAL_DEFAULT_DEBOUNCE_MS;
    }
    if (!cfg.tap_window_ms) {
        cfg.tap_window_ms = PEDAL_DEFAULT_TAP_WINDOW_MS;
    }
    if (!cfg.hold_ms) {
        cfg.hold_ms = PEDAL_DEFAULT_HOLD_MS;
    }
    if (!cfg.both_window_ms) {
        cfg.both_window_ms = PEDAL_DEFAULT_BOTH_WINDOW_MS;
    }
    if (cfg.hold_ms <= cfg.both_window_ms) {
        return ESP_ERR_INVALID_ARG;
    }

    gpio_config_t io = {
        .pin_bit_mask = (1ULL << cfg.gpio_left) | (1ULL << cfg.gpio_right),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = cfg.active_low ? GPIO_PULLUP_ENABLE : GPIO_PULLUP_DISABLE,
        .pull_down_en = cfg.active_low ? GPIO_PULLDOWN_DISABLE : GPIO_PULLDOWN_ENABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    esp_err_t err = gpio_config(&io);
    if (err != ESP_OK) {
        return err;
    }

    int64_t t = now_ms();
    b[0] = (button_t){.gpio = cfg.gpio_left, .changed = t};
    b[1] = (button_t){.gpio = cfg.gpio_right, .changed = t};
    for (int i = 0; i < 2; ++i) {
        b[i].down = b[i].raw = pressed(b[i].gpio);
    }

    state = (b[0].down || b[1].down) ? G_BLOCKED : G_IDLE;
    taps = 0;
    batch = 0;
    other_pressed = false;
    chord_releasing = false;
    ready = true;
    return ESP_OK;
}

bool pedal_poll(pedal_event_t *out)
{
    if (!ready || !out) {
        return false;
    }

    int64_t t = now_ms();
    bool rise[2];
    bool fall[2];
    for (int i = 0; i < 2; ++i) {
        update(&b[i], t, &rise[i], &fall[i]);
    }

    bool any = b[0].down || b[1].down;
    bool emitted = false;

    if (state == G_IDLE && taps && t - last_release >= cfg.tap_window_ms) {
        *out = (pedal_event_t){
            .side = series_side,
            .taps = taps,
            .hold_active = false,
            .hold_side = PEDAL_LEFT
        };
        taps = 0;
        emitted = true;
    }

    switch (state) {
    case G_BLOCKED:
        if (!any) {
            state = G_IDLE;
        }
        break;

    case G_IDLE:
        if (rise[0] && rise[1]) {
            state = G_CHORD;
            chord_releasing = false;
            started = t;
        } else if (rise[0] || rise[1]) {
            anchor = rise[0] ? PEDAL_LEFT : PEDAL_RIGHT;
            state = G_SINGLE;
            started = t;
        }
        break;

    case G_SINGLE: {
        unsigned a = (unsigned)anchor;
        unsigned o = 1U - a;
        if (rise[o]) {
            if (!b[a].down) {
                block();
            } else if (t - started <= cfg.both_window_ms) {
                state = G_CHORD;
                chord_releasing = false;
            } else if (t - started >= cfg.hold_ms && !taps) {
                state = G_HOLD;
                batch = 0;
                other_pressed = true;
            } else {
                block();
            }
        } else if (fall[a]) {
            if (t - started >= cfg.hold_ms) {
                block();
            } else {
                add_tap(anchor, t);
            }
        } else if (t - started >= cfg.hold_ms) {
            if (taps) {
                block();
            } else {
                state = G_HOLD;
                batch = 0;
                other_pressed = false;
            }
        }
        break;
    }

    case G_CHORD:
        if ((rise[0] || rise[1]) && chord_releasing) {
            block();
            break;
        }
        if (fall[0] || fall[1]) {
            chord_releasing = true;
        }
        if (t - started >= cfg.hold_ms) {
            block();
        } else if (!any) {
            add_tap(PEDAL_BOTH, t);
        }
        break;

    case G_HOLD: {
        unsigned a = (unsigned)anchor;
        unsigned o = 1U - a;

        if (fall[a]) {
            if (b[o].down || other_pressed) {
                
                block();
                break;
            }
            if (batch > 0) {
                *out = (pedal_event_t){
                    .side = (pedal_side_t)o,
                    .taps = batch,
                    .hold_active = true,
                    .hold_side = anchor
                };
                emitted = true;
            }
            batch = 0;
            state = G_IDLE;
            break;
        }

        if (rise[o]) {
            other_pressed = true;
        }
        if (fall[o] && other_pressed) {
            other_pressed = false;
            if (batch >= PEDAL_MAX_TAPS) {
                block();
                break;
            }
            ++batch;
        }
        break;
    }
    }

    return emitted;
}

pedal_status_t pedal_get_status(void)
{
    if (!ready) {
        return (pedal_status_t){0};
    }

    return (pedal_status_t){
        .ready = true,
        .left_down = b[PEDAL_LEFT].down,
        .right_down = b[PEDAL_RIGHT].down,
        .hold_active = state == G_HOLD,
        .hold_side = state == G_HOLD ? anchor : PEDAL_LEFT,
        .batch_count = state == G_HOLD ? batch : 0,
        .blocked = state == G_BLOCKED
    };
}
