#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "driver/uart.h"
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define ELRS_DEFAULT_BAUD 420000
#define ELRS_MAX_CHANNELS 16
#define ELRS_CH_MIN_US 1000
#define ELRS_CH_MID_US 1500
#define ELRS_CH_MAX_US 2000

typedef struct {
    uart_port_t uart_num;
    int rx_pin;
    uint32_t baud;
} elrs_config_t;

esp_err_t elrs_init(const elrs_config_t *cfg);
uint16_t elrs_get_channel(uint8_t ch);
/* Valid RC frame freshness only; does not establish RF failsafe status. */
bool elrs_link_ok(uint32_t timeout_ms);
typedef struct {
    uint32_t rc_frames, checksum_errors, discarded_bytes, uart_read_errors;
} elrs_diagnostics_t;
bool elrs_get_diagnostics(elrs_diagnostics_t *out);
bool elrs_get_snapshot(uint16_t channels[ELRS_MAX_CHANNELS], uint32_t timeout_ms);

#ifdef __cplusplus
}
#endif
