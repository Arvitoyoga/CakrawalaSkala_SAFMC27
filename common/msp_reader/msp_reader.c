#include <string.h>
#include "msp_reader.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define MSP_CMD_RC 105U
#define MSP_CMD_ALTITUDE 109U
#define MSP_MAX_PAYLOAD_LEN 64U
#define MSP_MIN_RC_CHANNELS 14U
#define MSP_RX_BUFFER 512
#define MSP_READ_MS 5U
#define MSP_REQUEST_INTERVAL_MS 20U
#define MSP_TASK_STACK 3072
#define MSP_TASK_PRIORITY 5

typedef enum { WAIT_DOLLAR, WAIT_M, WAIT_DIR, WAIT_LEN, WAIT_CMD, WAIT_DATA, WAIT_CRC } parse_state_t;

static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static uart_port_t s_uart = UART_NUM_MAX;
static uint8_t s_arm_ch = MSP_DEFAULT_ARM_CHANNEL;
static uint16_t s_arm_thresh = MSP_DEFAULT_ARM_THRESH_US;
static bool s_initialized;
static bool s_has_rc;
static int64_t s_last_rc_us;
static int32_t s_altitude_cm;
static int64_t s_last_alt_us;
static bool s_has_alt;
static uint16_t s_channels[MSP_MAX_CHANNELS];
static msp_diagnostics_t s_diag;
#define MSP_COUNT(field) do { portENTER_CRITICAL(&s_lock); ++s_diag.field; portEXIT_CRITICAL(&s_lock); } while (0)

bool msp_get_diagnostics(msp_diagnostics_t *out)
{
    if (!out) return false;
    portENTER_CRITICAL(&s_lock);
    *out = s_diag;
    bool ready = s_initialized;
    portEXIT_CRITICAL(&s_lock);
    return ready;
}

static void request(uint8_t cmd)
{
    uint8_t frame[6] = {'$', 'M', '<', 0, cmd, cmd};
    if (uart_write_bytes(s_uart, frame, sizeof(frame)) != (int)sizeof(frame)) MSP_COUNT(uart_write_errors);
}

static void handle_frame(uint8_t cmd, const uint8_t *payload, uint8_t len)
{
    if (cmd == MSP_CMD_RC) {
        if (len < MSP_MIN_RC_CHANNELS * 2U || (len & 1U)) {
            portENTER_CRITICAL(&s_lock);
            s_has_rc = false;
            ++s_diag.invalid_rc_frames;
            portEXIT_CRITICAL(&s_lock);
            return;
        }
        uint16_t channels[MSP_MAX_CHANNELS] = {0};
        unsigned count = len / 2U;
        if (count > MSP_MAX_CHANNELS) count = MSP_MAX_CHANNELS;
        for (unsigned i = 0; i < count; ++i) {
            channels[i] = (uint16_t)((uint16_t)payload[i * 2U] | ((uint16_t)payload[i * 2U + 1U] << 8));
        }
        int64_t now = esp_timer_get_time();
        portENTER_CRITICAL(&s_lock);
        memcpy(s_channels, channels, sizeof(s_channels));
        s_last_rc_us = now;
        s_has_rc = true;
        ++s_diag.rc_frames;
        portEXIT_CRITICAL(&s_lock);
    } else if (cmd == MSP_CMD_ALTITUDE && len >= 4U) {
        int32_t alt = (int32_t)((uint32_t)payload[0] | ((uint32_t)payload[1] << 8) |
                      ((uint32_t)payload[2] << 16) | ((uint32_t)payload[3] << 24));
        portENTER_CRITICAL(&s_lock);
        s_altitude_cm = alt;
        s_last_alt_us = esp_timer_get_time();
        s_has_alt = true;
        ++s_diag.altitude_frames;
        portEXIT_CRITICAL(&s_lock);
    }
}

static void msp_task(void *arg)
{
    (void)arg;
    uint8_t rx[64], payload[MSP_MAX_PAYLOAD_LEN];
    parse_state_t state = WAIT_DOLLAR;
    uint8_t len = 0, cmd = 0, idx = 0, crc = 0;
    bool dir_ok = false;
    bool alt_next = false;
    int64_t last_request = 0;
    int64_t last_byte = 0;
    TickType_t wait = pdMS_TO_TICKS(MSP_READ_MS);
    for (;;) {
        int64_t now = esp_timer_get_time();
        if (now - last_request >= MSP_REQUEST_INTERVAL_MS * 1000LL) {
            request(alt_next ? MSP_CMD_ALTITUDE : MSP_CMD_RC);
            alt_next = !alt_next;
            last_request = now;
        }
        int n = uart_read_bytes(s_uart, rx, sizeof(rx), wait ? wait : 1);
        if (n < 0) MSP_COUNT(uart_read_errors);
        if (n <= 0) continue;
        now = esp_timer_get_time();
        if (now - last_byte > 50000LL && state != WAIT_DOLLAR) {
            MSP_COUNT(parser_timeouts);
            state = WAIT_DOLLAR;
        }
        last_byte = now;
        for (int i = 0; i < n; ++i) {
            uint8_t b = rx[i];
            switch (state) {
            case WAIT_DOLLAR:
                if (b == '$') state = WAIT_M;
                break;
            case WAIT_M:
                state = b == 'M' ? WAIT_DIR : b == '$' ? WAIT_M : WAIT_DOLLAR;
                break;
            case WAIT_DIR:
                if (b == '>' || b == '!') {
                    dir_ok = b == '>';
                    state = WAIT_LEN;
                } else state = b == '$' ? WAIT_M : WAIT_DOLLAR;
                break;
            case WAIT_LEN:
                if (b > MSP_MAX_PAYLOAD_LEN) {
                    MSP_COUNT(oversized_frames);
                    state = WAIT_DOLLAR;
                }
                else {
                    len = crc = b;
                    idx = 0;
                    state = WAIT_CMD;
                }
                break;
            case WAIT_CMD:
                cmd = b;
                crc ^= b;
                state = len ? WAIT_DATA : WAIT_CRC;
                break;
            case WAIT_DATA:
                payload[idx++] = b;
                crc ^= b;
                if (idx == len) state = WAIT_CRC;
                break;
            case WAIT_CRC:
                if (b != crc) MSP_COUNT(checksum_errors);
                else if (dir_ok) handle_frame(cmd, payload, len);
                state = WAIT_DOLLAR;
                break;
            }
        }
    }
}

esp_err_t msp_init(const msp_config_t *cfg)
{
    if (!cfg || cfg->uart_num >= UART_NUM_MAX || cfg->tx_pin < 0 || cfg->rx_pin < 0 || cfg->tx_pin == cfg->rx_pin) return ESP_ERR_INVALID_ARG;
    if (s_initialized) return ESP_ERR_INVALID_STATE;
    uint8_t arm_ch = cfg->arm_channel ? cfg->arm_channel : MSP_DEFAULT_ARM_CHANNEL;
    if (arm_ch > MSP_MAX_CHANNELS) return ESP_ERR_INVALID_ARG;
    uart_config_t uart_cfg = {
        .baud_rate = (int)(cfg->baud ? cfg->baud : MSP_DEFAULT_BAUD),
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT
    };
    esp_err_t err = uart_driver_install(cfg->uart_num, MSP_RX_BUFFER, 0, 0, NULL, 0);
    if (err != ESP_OK) return err;
    err = uart_param_config(cfg->uart_num, &uart_cfg);
    if (err == ESP_OK) err = uart_set_pin(cfg->uart_num, cfg->tx_pin, cfg->rx_pin, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (err != ESP_OK) {
        uart_driver_delete(cfg->uart_num);
        return err;
    }
    s_uart = cfg->uart_num;
    s_arm_ch = arm_ch;
    s_arm_thresh = cfg->arm_threshold_us ? cfg->arm_threshold_us : MSP_DEFAULT_ARM_THRESH_US;
    portENTER_CRITICAL(&s_lock);
    memset(s_channels, 0, sizeof(s_channels));
    s_last_rc_us = 0;
    s_has_rc = false;
    s_altitude_cm = 0;
    s_last_alt_us = 0;
    s_has_alt = false;
    s_diag = (msp_diagnostics_t){0};
    s_initialized = true;
    portEXIT_CRITICAL(&s_lock);
    if (xTaskCreate(msp_task, "msp_reader", MSP_TASK_STACK, NULL, MSP_TASK_PRIORITY, NULL) != pdPASS) {
        portENTER_CRITICAL(&s_lock);
        s_initialized = false;
        portEXIT_CRITICAL(&s_lock);
        uart_driver_delete(cfg->uart_num);
        s_uart = UART_NUM_MAX;
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

bool msp_get_snapshot(uint16_t channels[MSP_MAX_CHANNELS], uint32_t max_age_ms)
{
    portENTER_CRITICAL(&s_lock);
    bool valid = s_initialized && s_has_rc;
    int64_t stamp = s_last_rc_us;
    if (channels) memcpy(channels, s_channels, sizeof(s_channels));
    portEXIT_CRITICAL(&s_lock);
    int64_t age = esp_timer_get_time() - stamp;
    return valid && age >= 0 && (uint64_t)age <= (uint64_t)max_age_ms * 1000ULL;
}

uint16_t msp_get_channel(uint8_t ch)
{
    if (!ch || ch > MSP_MAX_CHANNELS) return 0;
    portENTER_CRITICAL(&s_lock);
    uint16_t value = s_initialized ? s_channels[ch - 1U] : 0;
    portEXIT_CRITICAL(&s_lock);
    return value;
}

int32_t msp_get_altitude_cm(void)
{
    portENTER_CRITICAL(&s_lock);
    int32_t value = s_initialized ? s_altitude_cm : 0;
    portEXIT_CRITICAL(&s_lock);
    return value;
}

bool msp_is_armed(void)
{
    portENTER_CRITICAL(&s_lock);
    int64_t age = esp_timer_get_time() - s_last_rc_us;
    uint16_t value = s_channels[s_arm_ch - 1U];
    bool armed = s_initialized && s_has_rc && age >= 0 &&
                 age <= MSP_ARM_SWITCH_MAX_AGE_MS * 1000LL &&
                 value >= s_arm_thresh && value <= 2100U;
    portEXIT_CRITICAL(&s_lock);
    return armed;
}

bool msp_is_fresh(uint32_t max_age_ms)
{
    return msp_get_snapshot(NULL, max_age_ms);
}


bool msp_get_altitude_snapshot(int32_t *altitude_cm, uint32_t max_age_ms)
{
    if (!altitude_cm) return false;
    portENTER_CRITICAL(&s_lock);
    bool valid = s_initialized && s_has_alt;
    int64_t stamp = s_last_alt_us;
    *altitude_cm = s_altitude_cm;
    portEXIT_CRITICAL(&s_lock);
    int64_t age = esp_timer_get_time() - stamp;
    return valid && age >= 0 && (uint64_t)age <= (uint64_t)max_age_ms * 1000ULL;
}
