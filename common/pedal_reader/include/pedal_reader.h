#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Parameter timing default (sesuai usulan AGENTS.md §8.4).
 *  TODO(confirm): tuning di perangkat pedal nyata. */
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
    pedal_side_t side;         /**< Pedal yang di-tap (atau PEDAL_BOTH). */
    uint8_t      taps;         /**< Jumlah ketukan yang terdeteksi. */
    bool         hold_active;  /**< true jika ada pedal lain yang ditahan. */
    pedal_side_t hold_side;    /**< Pedal yang ditahan (valid jika hold_active). */
} pedal_event_t;

typedef struct {
    int      gpio_left;       /**< GPIO pedal kiri. */
    int      gpio_right;      /**< GPIO pedal kanan. */
    bool     active_low;      /**< true = active-low (pull-up internal).
                               *   TODO(confirm): sesuaikan polaritas saklar pedal. */
    uint32_t debounce_ms;     /**< 0 = PEDAL_DEFAULT_DEBOUNCE_MS */
    uint32_t tap_window_ms;   /**< 0 = PEDAL_DEFAULT_TAP_WINDOW_MS */
    uint32_t hold_ms;         /**< 0 = PEDAL_DEFAULT_HOLD_MS */
    uint32_t both_window_ms;  /**< 0 = PEDAL_DEFAULT_BOTH_WINDOW_MS */
} pedal_config_t;

/**
 * @brief Inisialisasi cepat dengan timing default dan polaritas active-low.
 */
esp_err_t pedal_begin(int gpio_left, int gpio_right);

/**
 * @brief Inisialisasi dengan konfigurasi timing dan polaritas kustom.
 */
esp_err_t pedal_begin_cfg(const pedal_config_t *cfg);

/**
 * @brief Poll state machine pedal (non-blocking).
 *
 * Mengembalikan true hanya ketika ada event baru yang sudah final
 * (jendela antar ketukan sudah habis).
 */
bool pedal_poll(pedal_event_t *out);

#ifdef __cplusplus
}
#endif
