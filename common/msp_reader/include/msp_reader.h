#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "driver/uart.h"
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Baud rate default MSP di INAV/Betaflight.
 *  TODO(confirm): sesuaikan dengan konfigurasi UART MSP pada FC. */
#define MSP_DEFAULT_BAUD            115200

/** Jumlah maksimum channel RC yang disimpan (1-based: ch 1..16). */
#define MSP_MAX_CHANNELS            16

/** Channel & ambang default untuk status arming (sesuai AGENTS.md: ch5).
 *  TODO(confirm): sesuaikan ambang dengan rentang mode ARM yang diset di FC. */
#define MSP_DEFAULT_ARM_CHANNEL     5
#define MSP_DEFAULT_ARM_THRESH_US   1700

typedef struct {
    uart_port_t uart_num;          /**< Port UART ESP32 (mis. UART_NUM_1 atau UART_NUM_2). */
    int         tx_pin;            /**< GPIO TX ESP32 yang terhubung ke pin RX FC. */
    int         rx_pin;            /**< GPIO RX ESP32 yang terhubung ke pin TX FC. */
    uint32_t    baud;              /**< Baud rate (0 = MSP_DEFAULT_BAUD). */
    uint8_t     arm_channel;       /**< Channel saklar arm (0 = MSP_DEFAULT_ARM_CHANNEL). */
    uint16_t    arm_threshold_us;  /**< Ambang >= nilai ini dianggap armed (0 = MSP_DEFAULT_ARM_THRESH_US). */
} msp_config_t;

/**
 * @brief Inisialisasi UART dan jalankan task pembaca MSPv1 di background.
 *
 * Hanya meminta MSP_RC (105) dan MSP_ALTITUDE (109) agar netral antara
 * INAV dan Betaflight. Setelah init, cukup panggil getter di bawah tanpa
 * perlu polling manual.
 */
esp_err_t msp_init(const msp_config_t *cfg);

/**
 * @brief Ambil nilai channel RC (1..16) dalam mikrodetik.
 *
 * Mengembalikan 0 jika nomor channel tidak valid atau belum diinisialisasi.
 */
uint16_t msp_get_channel(uint8_t ch);

/**
 * @brief Ambil estimasi altitude terakhir dari FC dalam sentimeter.
 */
int32_t msp_get_altitude_cm(void);

/**
 * @brief Cek status arming berdasarkan channel arm >= arm_threshold_us.
 *
 * Mengembalikan false jika belum pernah menerima data MSP_RC yang valid.
 */
bool msp_is_armed(void);

/**
 * @brief Cek apakah masih menerima respons MSP_RC yang valid dalam max_age_ms.
 */
bool msp_is_fresh(uint32_t max_age_ms);

#ifdef __cplusplus
}
#endif
