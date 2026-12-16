#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "driver/uart.h"
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MSP_DEFAULT_BAUD 115200
#define MSP_MAX_CHANNELS 16
#define MSP_DEFAULT_ARM_CHANNEL 5
#define MSP_DEFAULT_ARM_THRESH_US 1700
#define MSP_ARM_SWITCH_MAX_AGE_MS 150U

typedef struct {
    uart_port_t uart_num;
    int tx_pin;
    int rx_pin;
    uint32_t baud;
    uint8_t arm_channel;
    uint16_t arm_threshold_us;
} msp_config_t;

esp_err_t msp_init(const msp_config_t *cfg);
uint16_t msp_get_channel(uint8_t ch);
int32_t msp_get_altitude_cm(void);
bool msp_get_altitude_snapshot(int32_t *altitude_cm, uint32_t max_age_ms);
/* RC switch intent only; NOT FC armed status or RF failsafe status. */
bool msp_is_armed(void);
typedef struct {
    uint32_t rc_frames, altitude_frames, invalid_rc_frames;
    uint32_t checksum_errors, parser_timeouts, oversized_frames;
    uint32_t uart_read_errors, uart_write_errors;
} msp_diagnostics_t;
bool msp_get_diagnostics(msp_diagnostics_t *out);
bool msp_is_fresh(uint32_t max_age_ms);
bool msp_get_snapshot(uint16_t channels[MSP_MAX_CHANNELS], uint32_t max_age_ms);

#ifdef __cplusplus
}
#endif
