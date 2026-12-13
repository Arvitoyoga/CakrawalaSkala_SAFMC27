#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "driver/uart.h"
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Baud rate default CRSF pada RX ELRS.
 *  TODO(confirm): verifikasi protokol output & baud rate pada RX ELRS yang dipakai. */
#define ELRS_DEFAULT_BAUD       420000

/** Jumlah channel standar dalam satu frame CRSF RC_CHANNELS_PACKED. */
#define ELRS_MAX_CHANNELS       16

/** Rentang output channel dalam mikrodetik. */
#define ELRS_CH_MIN_US          1000
#define ELRS_CH_MID_US          1500
#define ELRS_CH_MAX_US          2000

typedef struct {
    uart_port_t uart_num;   /**< Port UART ESP32 (mis. UART_NUM_1 atau UART_NUM_2). */
    int         rx_pin;     /**< GPIO RX yang terhubung ke pin TX RX ELRS. */
    uint32_t    baud;       /**< Baud rate (0 = pakai ELRS_DEFAULT_BAUD). */
} elrs_config_t;

/**
 * @brief Inisialisasi UART dan jalankan task pembaca CRSF di background.
 *
 * Setelah dipanggil, cukup gunakan elrs_get_channel() dan elrs_link_ok()
 * tanpa perlu polling manual.
 */
esp_err_t elrs_init(const elrs_config_t *cfg);

/**
 * @brief Ambil nilai channel (1..16) dalam rentang 1000..2000 us.
 *
 * Mengembalikan 0 jika nomor channel tidak valid atau belum diinisialisasi.
 * Sebelum frame valid pertama masuk, nilai default adalah ELRS_CH_MID_US (1500).
 */
uint16_t elrs_get_channel(uint8_t ch);

/**
 * @brief Cek apakah masih ada frame CRSF RC yang valid dalam batas timeout_ms.
 */
bool elrs_link_ok(uint32_t timeout_ms);

#ifdef __cplusplus
}
#endif
