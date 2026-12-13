#include "pedal_reader.h"

#include "driver/gpio.h"
#include "esp_timer.h"

typedef struct {
    int     gpio;
    bool    raw_state;
    bool    stable_state;
    int64_t last_change_ms;
    int64_t press_time_ms;
} pedal_btn_t;

static pedal_btn_t s_left;
static pedal_btn_t s_right;
static bool        s_active_low     = true;
static uint32_t    s_debounce_ms    = PEDAL_DEFAULT_DEBOUNCE_MS;
static uint32_t    s_tap_window_ms  = PEDAL_DEFAULT_TAP_WINDOW_MS;
static uint32_t    s_hold_ms        = PEDAL_DEFAULT_HOLD_MS;
static uint32_t    s_both_window_ms = PEDAL_DEFAULT_BOTH_WINDOW_MS;
static bool        s_initialized    = false;

/* State pengelompokan ketukan & hold */
static bool         s_hold_active     = false;
static pedal_side_t s_hold_side       = PEDAL_LEFT;

static bool         s_combo_active    = false;  /* sedang mengumpulkan tap biasa */
static pedal_side_t s_combo_side      = PEDAL_LEFT;
static bool         s_click_both      = false;
static uint8_t      s_tap_count       = 0;
static int64_t      s_last_release_ms = 0;

static int64_t now_ms(void)
{
    return esp_timer_get_time() / 1000LL;
}

static bool read_pressed(const pedal_btn_t *b)
{
    int level = gpio_get_level((gpio_num_t)b->gpio);
    return s_active_low ? (level == 0) : (level != 0);
}

static void update_btn(pedal_btn_t *b, int64_t t, bool *pressed, bool *released)
{
    *pressed = false;
    *released = false;

    bool raw = read_pressed(b);
    if (raw != b->raw_state) {
        b->raw_state = raw;
        b->last_change_ms = t;
    }

    if ((t - b->last_change_ms) >= (int64_t)s_debounce_ms && raw != b->stable_state) {
        b->stable_state = raw;
        if (raw) {
            b->press_time_ms = t;
            *pressed = true;
        } else {
            *released = true;
        }
    }
}

esp_err_t pedal_begin(int gpio_left, int gpio_right)
{
    pedal_config_t cfg = {
        .gpio_left      = gpio_left,
        .gpio_right     = gpio_right,
        .active_low     = true,
        .debounce_ms    = PEDAL_DEFAULT_DEBOUNCE_MS,
        .tap_window_ms  = PEDAL_DEFAULT_TAP_WINDOW_MS,
        .hold_ms        = PEDAL_DEFAULT_HOLD_MS,
        .both_window_ms = PEDAL_DEFAULT_BOTH_WINDOW_MS,
    };
    return pedal_begin_cfg(&cfg);
}

esp_err_t pedal_begin_cfg(const pedal_config_t *cfg)
{
    if (cfg == NULL || cfg->gpio_left < 0 || cfg->gpio_right < 0) {
        return ESP_ERR_INVALID_ARG;
    }

    uint64_t mask = (1ULL << cfg->gpio_left) | (1ULL << cfg->gpio_right);
    gpio_config_t io_cfg = {
        .pin_bit_mask = mask,
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = cfg->active_low ? GPIO_PULLUP_ENABLE : GPIO_PULLUP_DISABLE,
        .pull_down_en = cfg->active_low ? GPIO_PULLDOWN_DISABLE : GPIO_PULLDOWN_ENABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };

    esp_err_t err = gpio_config(&io_cfg);
    if (err != ESP_OK) {
        return err;
    }

    s_active_low     = cfg->active_low;
    s_debounce_ms    = (cfg->debounce_ms > 0) ? cfg->debounce_ms : PEDAL_DEFAULT_DEBOUNCE_MS;
    s_tap_window_ms  = (cfg->tap_window_ms > 0) ? cfg->tap_window_ms : PEDAL_DEFAULT_TAP_WINDOW_MS;
    s_hold_ms        = (cfg->hold_ms > 0) ? cfg->hold_ms : PEDAL_DEFAULT_HOLD_MS;
    s_both_window_ms = (cfg->both_window_ms > 0) ? cfg->both_window_ms : PEDAL_DEFAULT_BOTH_WINDOW_MS;

    int64_t t = now_ms();
    s_left  = (pedal_btn_t){ .gpio = cfg->gpio_left,  .last_change_ms = t, .press_time_ms = t };
    s_right = (pedal_btn_t){ .gpio = cfg->gpio_right, .last_change_ms = t, .press_time_ms = t };

    s_left.raw_state     = read_pressed(&s_left);
    s_left.stable_state  = s_left.raw_state;
    s_right.raw_state    = read_pressed(&s_right);
    s_right.stable_state = s_right.raw_state;

    s_hold_active     = false;
    s_combo_active    = false;
    s_click_both      = false;
    s_tap_count       = 0;
    s_last_release_ms = t;
    s_initialized     = true;
    return ESP_OK;
}

bool pedal_poll(pedal_event_t *out)
{
    if (!s_initialized || out == NULL) {
        return false;
    }

    int64_t t = now_ms();
    bool l_press = false, l_rel = false;
    bool r_press = false, r_rel = false;

    update_btn(&s_left, t, &l_press, &l_rel);
    update_btn(&s_right, t, &r_press, &r_rel);

    bool l_down = s_left.stable_state;
    bool r_down = s_right.stable_state;

    /* 1. Mode hold + tap aktif */
    if (s_hold_active) {
        bool hold_rel  = (s_hold_side == PEDAL_LEFT) ? l_rel : r_rel;
        bool other_rel = (s_hold_side == PEDAL_LEFT) ? r_rel : l_rel;
        bool other_dn  = (s_hold_side == PEDAL_LEFT) ? r_down : l_down;
        pedal_side_t other_side = (s_hold_side == PEDAL_LEFT) ? PEDAL_RIGHT : PEDAL_LEFT;

        if (other_rel) {
            s_tap_count++;
            s_last_release_ms = t;
        }

        if (hold_rel) {
            s_hold_active = false;
            if (s_tap_count > 0) {
                out->side        = other_side;
                out->taps        = s_tap_count;
                out->hold_active = true;
                out->hold_side   = s_hold_side;
                s_tap_count      = 0;
                return true;
            }
            return false;
        }

        if (s_tap_count > 0 && !other_dn &&
            (t - s_last_release_ms) >= (int64_t)s_tap_window_ms) {
            out->side        = other_side;
            out->taps        = s_tap_count;
            out->hold_active = true;
            out->hold_side   = s_hold_side;
            s_tap_count      = 0;
            return true;
        }
        return false;
    }

    /* 2. Cek apakah salah satu pedal masuk mode hold (hanya satu pedal ditekan lama) */
    if (l_down && !r_down && !s_combo_active &&
        (t - s_left.press_time_ms) >= (int64_t)s_hold_ms) {
        s_hold_active = true;
        s_hold_side   = PEDAL_LEFT;
        s_tap_count   = 0;
        return false;
    }
    if (r_down && !l_down && !s_combo_active &&
        (t - s_right.press_time_ms) >= (int64_t)s_hold_ms) {
        s_hold_active = true;
        s_hold_side   = PEDAL_RIGHT;
        s_tap_count   = 0;
        return false;
    }

    /* 3. Mode tap biasa (LEFT, RIGHT, atau BOTH) */
    if (l_press && r_down) {
        int64_t diff = t - s_right.press_time_ms;
        if (diff <= (int64_t)s_both_window_ms) {
            s_click_both = true;
        }
    } else if (r_press && l_down) {
        int64_t diff = t - s_left.press_time_ms;
        if (diff <= (int64_t)s_both_window_ms) {
            s_click_both = true;
        }
    }

    if (l_rel || r_rel) {
        /* Hitung satu klik ketika kedua pedal sudah dilepas */
        if (!l_down && !r_down) {
            pedal_side_t this_side = s_click_both ? PEDAL_BOTH : (l_rel ? PEDAL_LEFT : PEDAL_RIGHT);
            s_click_both = false;

            if (!s_combo_active) {
                s_combo_active = true;
                s_combo_side   = this_side;
                s_tap_count    = 1;
            } else if (s_combo_side == this_side) {
                s_tap_count++;
            } else {
                /* Sisi berubah: keluarkan event sebelumnya dulu */
                out->side        = s_combo_side;
                out->taps        = s_tap_count;
                out->hold_active = false;
                out->hold_side   = PEDAL_LEFT;

                s_combo_side      = this_side;
                s_tap_count       = 1;
                s_last_release_ms = t;
                return true;
            }
            s_last_release_ms = t;
        }
    }

    if (s_combo_active && !l_down && !r_down &&
        (t - s_last_release_ms) >= (int64_t)s_tap_window_ms) {
        out->side        = s_combo_side;
        out->taps        = s_tap_count;
        out->hold_active = false;
        out->hold_side   = PEDAL_LEFT;

        s_combo_active = false;
        s_tap_count    = 0;
        return true;
    }

    return false;
}
