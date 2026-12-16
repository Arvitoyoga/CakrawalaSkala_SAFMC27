#include <string.h>
#include "elrs_rx.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define CRSF_FRAME_BYTES 26U
#define CRSF_RC_ADDRESS 0xC8U
#define CRSF_RC_LENGTH 24U
#define CRSF_RC_TYPE 0x16U
#define CRSF_CRC8_POLY 0xD5U
#define ELRS_RX_BUFFER 512
#define ELRS_TASK_STACK 3072
#define ELRS_TASK_PRIORITY 5
#define ELRS_READ_MS 10

static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static uart_port_t s_uart = UART_NUM_MAX;
static bool s_initialized;
static bool s_has_frame;
static int64_t s_last_frame_us;
static uint16_t s_channels[ELRS_MAX_CHANNELS];
static elrs_diagnostics_t s_diag;
#define ELRS_COUNT(field) do { portENTER_CRITICAL(&s_lock); ++s_diag.field; portEXIT_CRITICAL(&s_lock); } while (0)

bool elrs_get_diagnostics(elrs_diagnostics_t *out)
{
    if (!out) return false;
    portENTER_CRITICAL(&s_lock);
    *out = s_diag;
    bool ready = s_initialized;
    portEXIT_CRITICAL(&s_lock);
    return ready;
}

static uint8_t crsf_crc8(const uint8_t *data, size_t len)
{
    uint8_t crc = 0;
    for (size_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (unsigned b = 0; b < 8; ++b) {
            crc = (uint8_t)((crc << 1) ^ ((crc & 0x80U) ? CRSF_CRC8_POLY : 0U));
        }
    }
    return crc;
}

static uint16_t raw_to_us(uint16_t raw)
{
    uint32_t us = ((uint32_t)raw * 5U) / 8U + 881U;
    if (us < ELRS_CH_MIN_US) return ELRS_CH_MIN_US;
    if (us > ELRS_CH_MAX_US) return ELRS_CH_MAX_US;
    return (uint16_t)us;
}

static void publish(const uint8_t *payload)
{
    uint16_t channels[ELRS_MAX_CHANNELS];
    uint32_t bitbuf = 0;
    unsigned bits = 0;
    unsigned idx = 0;
    for (unsigned i = 0; i < ELRS_MAX_CHANNELS; ++i) {
        while (bits < 11U) {
            bitbuf |= (uint32_t)payload[idx++] << bits;
            bits += 8U;
        }
        channels[i] = raw_to_us((uint16_t)(bitbuf & 0x7FFU));
        bitbuf >>= 11U;
        bits -= 11U;
    }
    int64_t now = esp_timer_get_time();
    portENTER_CRITICAL(&s_lock);
    memcpy(s_channels, channels, sizeof(s_channels));
    s_last_frame_us = now;
    s_has_frame = true;
    ++s_diag.rc_frames;
    portEXIT_CRITICAL(&s_lock);
}

static void elrs_rx_task(void *arg)
{
    (void)arg;
    uint8_t rx[64];
    uint8_t frame[CRSF_FRAME_BYTES];
    size_t pos = 0;
    TickType_t wait = pdMS_TO_TICKS(ELRS_READ_MS);
    for (;;) {
        int n = uart_read_bytes(s_uart, rx, sizeof(rx), wait ? wait : 1);
        if (n < 0) ELRS_COUNT(uart_read_errors);
        if (n <= 0) continue;
        for (int i = 0; i < n; ++i) {
            frame[pos++] = rx[i];
            while (pos && (frame[0] != CRSF_RC_ADDRESS ||
                   (pos >= 2 && frame[1] != CRSF_RC_LENGTH) ||
                   (pos >= 3 && frame[2] != CRSF_RC_TYPE))) {
                ELRS_COUNT(discarded_bytes);
                memmove(frame, frame + 1, --pos);
            }
            if (pos != sizeof(frame)) continue;
            if (crsf_crc8(frame + 2, CRSF_RC_LENGTH - 1U) == frame[CRSF_FRAME_BYTES - 1U]) {
                publish(frame + 3);
                pos = 0;
            } else {
                ELRS_COUNT(checksum_errors);
                ELRS_COUNT(discarded_bytes);
                memmove(frame, frame + 1, --pos);
                while (pos && (frame[0] != CRSF_RC_ADDRESS ||
                       (pos >= 2 && frame[1] != CRSF_RC_LENGTH) ||
                       (pos >= 3 && frame[2] != CRSF_RC_TYPE))) {
                    ELRS_COUNT(discarded_bytes);
                    memmove(frame, frame + 1, --pos);
                }
            }
        }
    }
}

esp_err_t elrs_init(const elrs_config_t *cfg)
{
    if (!cfg || cfg->uart_num >= UART_NUM_MAX || cfg->rx_pin < 0) return ESP_ERR_INVALID_ARG;
    if (s_initialized) return ESP_ERR_INVALID_STATE;
    uart_config_t uart_cfg = {
        .baud_rate = (int)(cfg->baud ? cfg->baud : ELRS_DEFAULT_BAUD),
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT
    };
    esp_err_t err = uart_driver_install(cfg->uart_num, ELRS_RX_BUFFER, 0, 0, NULL, 0);
    if (err != ESP_OK) return err;
    err = uart_param_config(cfg->uart_num, &uart_cfg);
    if (err == ESP_OK) err = uart_set_pin(cfg->uart_num, UART_PIN_NO_CHANGE, cfg->rx_pin, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (err != ESP_OK) {
        uart_driver_delete(cfg->uart_num);
        return err;
    }
    s_uart = cfg->uart_num;
    portENTER_CRITICAL(&s_lock);
    for (unsigned i = 0; i < ELRS_MAX_CHANNELS; ++i) s_channels[i] = ELRS_CH_MID_US;
    s_has_frame = false;
    s_last_frame_us = 0;
    s_diag = (elrs_diagnostics_t){0};
    s_initialized = true;
    portEXIT_CRITICAL(&s_lock);
    if (xTaskCreate(elrs_rx_task, "elrs_rx", ELRS_TASK_STACK, NULL, ELRS_TASK_PRIORITY, NULL) != pdPASS) {
        portENTER_CRITICAL(&s_lock);
        s_initialized = false;
        portEXIT_CRITICAL(&s_lock);
        uart_driver_delete(cfg->uart_num);
        s_uart = UART_NUM_MAX;
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

uint16_t elrs_get_channel(uint8_t ch)
{
    if (!ch || ch > ELRS_MAX_CHANNELS) return 0;
    portENTER_CRITICAL(&s_lock);
    uint16_t value = s_initialized ? s_channels[ch - 1U] : 0;
    portEXIT_CRITICAL(&s_lock);
    return value;
}

bool elrs_get_snapshot(uint16_t channels[ELRS_MAX_CHANNELS], uint32_t timeout_ms)
{
    portENTER_CRITICAL(&s_lock);
    bool valid = s_initialized && s_has_frame;
    int64_t stamp = s_last_frame_us;
    if (channels) memcpy(channels, s_channels, sizeof(s_channels));
    portEXIT_CRITICAL(&s_lock);
    int64_t age = esp_timer_get_time() - stamp;
    return valid && age >= 0 && (uint64_t)age <= (uint64_t)timeout_ms * 1000ULL;
}

bool elrs_link_ok(uint32_t timeout_ms)
{
    return elrs_get_snapshot(NULL, timeout_ms);
}
