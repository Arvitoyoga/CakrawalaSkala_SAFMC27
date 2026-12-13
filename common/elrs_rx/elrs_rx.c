#include "elrs_rx.h"

#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/* Konstanta protokol CRSF */
#define CRSF_FRAME_MAX_LEN          64
#define CRSF_FRAMETYPE_RC_CHANNELS  0x16
#define CRSF_RC_PAYLOAD_LEN         22
#define CRSF_RC_FRAME_LEN           (1 + CRSF_RC_PAYLOAD_LEN + 1) /* type + payload + crc */
#define CRSF_CRC8_POLY              0xD5

/* Parameter driver & task */
#define ELRS_UART_RX_BUF_SIZE       256
#define ELRS_UART_READ_BUF_SIZE     64
#define ELRS_UART_READ_TIMEOUT_MS   20
#define ELRS_TASK_STACK_SIZE        2048
#define ELRS_TASK_PRIORITY          5

static uart_port_t       s_uart_num      = UART_NUM_MAX;
static volatile bool     s_initialized   = false;
static volatile bool     s_has_frame     = false;
static volatile int64_t  s_last_frame_us = 0;
static volatile uint16_t s_channels[ELRS_MAX_CHANNELS];

static uint8_t crsf_crc8(const uint8_t *data, size_t len)
{
    uint8_t crc = 0;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int b = 0; b < 8; b++) {
            crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ CRSF_CRC8_POLY)
                               : (uint8_t)(crc << 1);
        }
    }
    return crc;
}

static uint16_t crsf_raw_to_us(uint16_t raw)
{
    /* TODO(confirm): verifikasi rumus konversi raw CRSF -> us dengan RX ELRS nyata. */
    int32_t us = ((int32_t)raw * 5) / 8 + 881;
    if (us < ELRS_CH_MIN_US) {
        return ELRS_CH_MIN_US;
    }
    if (us > ELRS_CH_MAX_US) {
        return ELRS_CH_MAX_US;
    }
    return (uint16_t)us;
}

static void crsf_unpack_channels(const uint8_t *payload)
{
    uint32_t bitbuf = 0;
    uint8_t  bits   = 0;
    size_t   idx    = 0;

    for (uint8_t ch = 0; ch < ELRS_MAX_CHANNELS; ch++) {
        while (bits < 11) {
            bitbuf |= ((uint32_t)payload[idx++]) << bits;
            bits += 8;
        }
        uint16_t raw = (uint16_t)(bitbuf & 0x07FFu);
        bitbuf >>= 11;
        bits -= 11;
        s_channels[ch] = crsf_raw_to_us(raw);
    }

    s_last_frame_us = esp_timer_get_time();
    s_has_frame = true;
}

static void elrs_rx_task(void *arg)
{
    (void)arg;
    uint8_t rx_buf[ELRS_UART_READ_BUF_SIZE];
    uint8_t frame[CRSF_FRAME_MAX_LEN];
    uint8_t pos = 0;
    uint8_t expected_len = 0;

    while (true) {
        int n = uart_read_bytes(
            s_uart_num,
            rx_buf,
            sizeof(rx_buf),
            pdMS_TO_TICKS(ELRS_UART_READ_TIMEOUT_MS)
        );
        if (n <= 0) {
            continue;
        }

        for (int i = 0; i < n; i++) {
            uint8_t byte = rx_buf[i];

            if (pos == 0) {
                /* Byte 0: sync/address; byte 1: panjang (type + payload + crc) */
                frame[pos++] = byte;
                expected_len = 0;
            } else if (pos == 1) {
                if (byte < 2 || byte > (CRSF_FRAME_MAX_LEN - 2)) {
                    /* Panjang tidak valid; geser dan anggap byte ini kandidat sync */
                    pos = 0;
                    frame[pos++] = byte;
                } else {
                    frame[pos++] = byte;
                    expected_len = byte;
                }
            } else {
                frame[pos++] = byte;
                if (pos == (uint8_t)(expected_len + 2)) {
                    /* Cek hanya frame RC_CHANNELS_PACKED */
                    if (expected_len == CRSF_RC_FRAME_LEN &&
                        frame[2] == CRSF_FRAMETYPE_RC_CHANNELS) {
                        uint8_t crc = crsf_crc8(&frame[2], expected_len - 1);
                        if (crc == frame[pos - 1]) {
                            crsf_unpack_channels(&frame[3]);
                        }
                    }
                    pos = 0;
                    expected_len = 0;
                }
            }
        }
    }
}

esp_err_t elrs_init(const elrs_config_t *cfg)
{
    if (cfg == NULL || cfg->uart_num >= UART_NUM_MAX || cfg->rx_pin < 0) {
        return ESP_ERR_INVALID_ARG;
    }

    if (s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    uint32_t baud = (cfg->baud > 0) ? cfg->baud : ELRS_DEFAULT_BAUD;

    uart_config_t uart_cfg = {
        .baud_rate  = (int)baud,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    esp_err_t err = uart_driver_install(cfg->uart_num, ELRS_UART_RX_BUF_SIZE, 0, 0, NULL, 0);
    if (err != ESP_OK) {
        return err;
    }

    err = uart_param_config(cfg->uart_num, &uart_cfg);
    if (err != ESP_OK) {
        uart_driver_delete(cfg->uart_num);
        return err;
    }

    err = uart_set_pin(cfg->uart_num, UART_PIN_NO_CHANGE, cfg->rx_pin,
                       UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (err != ESP_OK) {
        uart_driver_delete(cfg->uart_num);
        return err;
    }

    for (uint8_t ch = 0; ch < ELRS_MAX_CHANNELS; ch++) {
        s_channels[ch] = ELRS_CH_MID_US;
    }

    s_uart_num      = cfg->uart_num;
    s_has_frame     = false;
    s_last_frame_us = 0;

    BaseType_t ok = xTaskCreate(
        elrs_rx_task,
        "elrs_rx",
        ELRS_TASK_STACK_SIZE,
        NULL,
        ELRS_TASK_PRIORITY,
        NULL
    );
    if (ok != pdPASS) {
        uart_driver_delete(cfg->uart_num);
        s_uart_num = UART_NUM_MAX;
        return ESP_ERR_NO_MEM;
    }

    s_initialized = true;
    return ESP_OK;
}

uint16_t elrs_get_channel(uint8_t ch)
{
    if (!s_initialized || ch < 1 || ch > ELRS_MAX_CHANNELS) {
        return 0;
    }
    return s_channels[ch - 1];
}

bool elrs_link_ok(uint32_t timeout_ms)
{
    if (!s_initialized || !s_has_frame) {
        return false;
    }
    int64_t age_us = esp_timer_get_time() - s_last_frame_us;
    if (age_us < 0) {
        return false;
    }
    return (uint64_t)age_us <= ((uint64_t)timeout_ms * 1000ULL);
}
