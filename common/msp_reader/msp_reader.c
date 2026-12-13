#include "msp_reader.h"

#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/* Konstanta protokol MSPv1 */
#define MSP_CMD_RC                  105
#define MSP_CMD_ALTITUDE            109
#define MSP_MAX_PAYLOAD_LEN         64

/* Parameter driver & task */
#define MSP_UART_RX_BUF_SIZE        256
#define MSP_UART_READ_BUF_SIZE      64
#define MSP_UART_READ_TIMEOUT_MS    10
#define MSP_REQUEST_INTERVAL_MS     20
#define MSP_TASK_STACK_SIZE         2048
#define MSP_TASK_PRIORITY           5

typedef enum {
    MSP_STATE_IDLE = 0,
    MSP_STATE_HEADER_M,
    MSP_STATE_HEADER_DIR,
    MSP_STATE_LENGTH,
    MSP_STATE_CMD,
    MSP_STATE_PAYLOAD,
    MSP_STATE_CRC,
} msp_parse_state_t;

static uart_port_t       s_uart_num      = UART_NUM_MAX;
static uint8_t           s_arm_ch        = MSP_DEFAULT_ARM_CHANNEL;
static uint16_t          s_arm_thresh_us = MSP_DEFAULT_ARM_THRESH_US;

static volatile bool     s_initialized   = false;
static volatile bool     s_has_rc        = false;
static volatile int64_t  s_last_rc_us    = 0;
static volatile int32_t  s_altitude_cm   = 0;
static volatile uint16_t s_channels[MSP_MAX_CHANNELS];

static void msp_send_request(uint8_t cmd)
{
    uint8_t req[6] = { '$', 'M', '<', 0, cmd, (uint8_t)(0 ^ cmd) };
    uart_write_bytes(s_uart_num, req, sizeof(req));
}

static void msp_handle_frame(uint8_t cmd, const uint8_t *payload, uint8_t len)
{
    if (cmd == MSP_CMD_RC) {
        uint8_t ch_count = len / 2;
        if (ch_count > MSP_MAX_CHANNELS) {
            ch_count = MSP_MAX_CHANNELS;
        }
        for (uint8_t i = 0; i < ch_count; i++) {
            uint16_t us = (uint16_t)payload[i * 2] |
                          ((uint16_t)payload[i * 2 + 1] << 8);
            s_channels[i] = us;
        }
        s_last_rc_us = esp_timer_get_time();
        s_has_rc = true;
    } else if (cmd == MSP_CMD_ALTITUDE && len >= 4) {
        int32_t alt = (int32_t)((uint32_t)payload[0] |
                                ((uint32_t)payload[1] << 8) |
                                ((uint32_t)payload[2] << 16) |
                                ((uint32_t)payload[3] << 24));
        s_altitude_cm = alt;
    }
}

static void msp_reader_task(void *arg)
{
    (void)arg;
    uint8_t rx_buf[MSP_UART_READ_BUF_SIZE];
    uint8_t payload[MSP_MAX_PAYLOAD_LEN];

    msp_parse_state_t state = MSP_STATE_IDLE;
    uint8_t len = 0;
    uint8_t cmd = 0;
    uint8_t crc = 0;
    uint8_t idx = 0;
    bool    dir_ok = false;

    int64_t last_req_us = 0;
    bool    req_alt_next = false;

    while (true) {
        int64_t now_us = esp_timer_get_time();
        if ((now_us - last_req_us) >= ((int64_t)MSP_REQUEST_INTERVAL_MS * 1000LL)) {
            msp_send_request(req_alt_next ? MSP_CMD_ALTITUDE : MSP_CMD_RC);
            req_alt_next = !req_alt_next;
            last_req_us = now_us;
        }

        int n = uart_read_bytes(
            s_uart_num,
            rx_buf,
            sizeof(rx_buf),
            pdMS_TO_TICKS(MSP_UART_READ_TIMEOUT_MS)
        );
        if (n <= 0) {
            continue;
        }

        for (int i = 0; i < n; i++) {
            uint8_t byte = rx_buf[i];

            switch (state) {
                case MSP_STATE_IDLE:
                    if (byte == '$') {
                        state = MSP_STATE_HEADER_M;
                    }
                    break;

                case MSP_STATE_HEADER_M:
                    state = (byte == 'M') ? MSP_STATE_HEADER_DIR : MSP_STATE_IDLE;
                    break;

                case MSP_STATE_HEADER_DIR:
                    if (byte == '>') {
                        dir_ok = true;
                        state = MSP_STATE_LENGTH;
                    } else if (byte == '!') {
                        /* Respons error dari FC: tetap parse lalu abaikan */
                        dir_ok = false;
                        state = MSP_STATE_LENGTH;
                    } else {
                        state = MSP_STATE_IDLE;
                    }
                    break;

                case MSP_STATE_LENGTH:
                    if (byte > MSP_MAX_PAYLOAD_LEN) {
                        state = MSP_STATE_IDLE;
                    } else {
                        len = byte;
                        crc = byte;
                        idx = 0;
                        state = MSP_STATE_CMD;
                    }
                    break;

                case MSP_STATE_CMD:
                    cmd = byte;
                    crc ^= byte;
                    state = (len > 0) ? MSP_STATE_PAYLOAD : MSP_STATE_CRC;
                    break;

                case MSP_STATE_PAYLOAD:
                    payload[idx++] = byte;
                    crc ^= byte;
                    if (idx >= len) {
                        state = MSP_STATE_CRC;
                    }
                    break;

                case MSP_STATE_CRC:
                    if (dir_ok && byte == crc) {
                        msp_handle_frame(cmd, payload, len);
                    }
                    state = MSP_STATE_IDLE;
                    break;
            }
        }
    }
}

esp_err_t msp_init(const msp_config_t *cfg)
{
    if (cfg == NULL || cfg->uart_num >= UART_NUM_MAX ||
        cfg->tx_pin < 0 || cfg->rx_pin < 0) {
        return ESP_ERR_INVALID_ARG;
    }

    if (s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    uint32_t baud = (cfg->baud > 0) ? cfg->baud : MSP_DEFAULT_BAUD;
    uint8_t arm_ch = (cfg->arm_channel > 0) ? cfg->arm_channel : MSP_DEFAULT_ARM_CHANNEL;
    if (arm_ch > MSP_MAX_CHANNELS) {
        return ESP_ERR_INVALID_ARG;
    }

    uart_config_t uart_cfg = {
        .baud_rate  = (int)baud,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    esp_err_t err = uart_driver_install(cfg->uart_num, MSP_UART_RX_BUF_SIZE, 0, 0, NULL, 0);
    if (err != ESP_OK) {
        return err;
    }

    err = uart_param_config(cfg->uart_num, &uart_cfg);
    if (err != ESP_OK) {
        uart_driver_delete(cfg->uart_num);
        return err;
    }

    err = uart_set_pin(cfg->uart_num, cfg->tx_pin, cfg->rx_pin,
                       UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (err != ESP_OK) {
        uart_driver_delete(cfg->uart_num);
        return err;
    }

    for (uint8_t ch = 0; ch < MSP_MAX_CHANNELS; ch++) {
        s_channels[ch] = 0;
    }

    s_uart_num      = cfg->uart_num;
    s_arm_ch        = arm_ch;
    s_arm_thresh_us = (cfg->arm_threshold_us > 0) ? cfg->arm_threshold_us
                                                  : MSP_DEFAULT_ARM_THRESH_US;
    s_has_rc        = false;
    s_last_rc_us    = 0;
    s_altitude_cm   = 0;

    BaseType_t ok = xTaskCreate(
        msp_reader_task,
        "msp_reader",
        MSP_TASK_STACK_SIZE,
        NULL,
        MSP_TASK_PRIORITY,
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

uint16_t msp_get_channel(uint8_t ch)
{
    if (!s_initialized || ch < 1 || ch > MSP_MAX_CHANNELS) {
        return 0;
    }
    return s_channels[ch - 1];
}

int32_t msp_get_altitude_cm(void)
{
    if (!s_initialized) {
        return 0;
    }
    return s_altitude_cm;
}

bool msp_is_armed(void)
{
    if (!s_initialized || !s_has_rc) {
        return false;
    }
    return s_channels[s_arm_ch - 1] >= s_arm_thresh_us;
}

bool msp_is_fresh(uint32_t max_age_ms)
{
    if (!s_initialized || !s_has_rc) {
        return false;
    }
    int64_t age_us = esp_timer_get_time() - s_last_rc_us;
    if (age_us < 0) {
        return false;
    }
    return (uint64_t)age_us <= ((uint64_t)max_age_ms * 1000ULL);
}
