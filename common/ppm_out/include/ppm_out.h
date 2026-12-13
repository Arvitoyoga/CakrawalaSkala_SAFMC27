#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Jumlah maksimum channel dalam satu frame PPM. */
#define PPM_MAX_CHANNELS        16

/** Rentang nilai channel dalam mikrodetik. */
#define PPM_CH_MIN_US           1000
#define PPM_CH_MID_US           1500
#define PPM_CH_MAX_US           2000

/** Nilai default frame PPM.
 *  TODO(confirm): sesuaikan jumlah channel, frame_us, pulse_us, dan polaritas
 *  dengan pengaturan trainer RadioMaster TX15 Max. */
#define PPM_DEFAULT_CHANNELS    6
#define PPM_DEFAULT_FRAME_US    22500
#define PPM_DEFAULT_PULSE_US    300

typedef struct {
    int             gpio;          /**< GPIO output sinyal PPM ke port trainer TX. */
    uint8_t         num_channels;  /**< Jumlah channel logis (0 = PPM_DEFAULT_CHANNELS). */
    uint32_t        frame_us;      /**< Panjang total satu frame PPM us (0 = PPM_DEFAULT_FRAME_US). */
    uint16_t        pulse_us;      /**< Lebar pulsa pemisah channel us (0 = PPM_DEFAULT_PULSE_US). */
    bool            invert;        /**< false = pulsa HIGH / idle LOW, true = terbalik. */
    const uint16_t *init_us;       /**< Nilai awal per channel (NULL = semua PPM_CH_MID_US). */
} ppm_config_t;

/**
 * @brief Inisialisasi RMT TX dan mulai mengirim frame PPM terus-menerus.
 */
esp_err_t ppm_init(const ppm_config_t *cfg);

/**
 * @brief Set nilai satu channel (1..num_channels), di-clamp ke 1000..2000 us.
 */
void ppm_set_channel(uint8_t ch, uint16_t us);

/**
 * @brief Set beberapa channel sekaligus mulai dari channel 1, di-clamp ke 1000..2000 us.
 */
void ppm_set_all(const uint16_t *us, uint8_t n);

#ifdef __cplusplus
}
#endif
