#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "msp_reader.h"

/* TODO(confirm): isi UART & pin MSP sesuai skema Drone / PRS_Pin_Mapping. */
#define MSP_UART_NUM            UART_NUM_1
#define PIN_MSP_TX              6
#define PIN_MSP_RX              5

/* TODO(confirm): tuning batas kesegaran data MSP & interval log monitor (ms). */
#define MSP_FRESH_TIMEOUT_MS    500
#define LOG_INTERVAL_MS         500

/* Parameter task FreeRTOS */
#define DRONE_TASK_STACK        3072
#define DRONE_TASK_PRIO         5
#define DRONE_LOOP_MS           20

static const char *TAG = "drone";

static int64_t now_ms(void)
{
    return esp_timer_get_time() / 1000LL;
}

static void drone_task(void *arg)
{
    (void)arg;
    int64_t last_log_ms = 0;

    while (true) {
        int64_t t = now_ms();
        bool fresh = msp_is_fresh(MSP_FRESH_TIMEOUT_MS);

        if (fresh) {
            uint16_t ch5  = msp_get_channel(5);
            uint16_t ch7  = msp_get_channel(7);
            uint16_t ch8  = msp_get_channel(8);
            uint16_t ch10 = msp_get_channel(10);
            uint16_t ch11 = msp_get_channel(11);
            uint16_t ch12 = msp_get_channel(12);
            uint16_t ch13 = msp_get_channel(13);
            uint16_t ch14 = msp_get_channel(14);
            int32_t  alt_cm = msp_get_altitude_cm();
            bool     armed  = msp_is_armed();

            if ((t - last_log_ms) >= LOG_INTERVAL_MS) {
                last_log_ms = t;
                ESP_LOGI(TAG,
                         "[%s] alt=%ld cm | ch5=%u ch7=%u ch8=%u ch10=%u ch11=%u ch12=%u ch13=%u ch14=%u",
                         armed ? "ARMED" : "DISARM",
                         (long)alt_cm,
                         ch5, ch7, ch8, ch10, ch11, ch12, ch13, ch14);
            }

            /* TODO: cek ID drone (ch7), logika servo OPEN/CLOSE/DROP & laser. */
        } else {
            if ((t - last_log_ms) >= LOG_INTERVAL_MS) {
                last_log_ms = t;
                ESP_LOGW(TAG, "MSP link timeout / belum ada data dari FC");
            }
            /* Default aman: tahan servo netral/aman & laser OFF saat link MSP hilang. */
        }

        vTaskDelay(pdMS_TO_TICKS(DRONE_LOOP_MS));
    }
}

void app_main(void)
{
    msp_config_t msp_cfg = {
        .uart_num = MSP_UART_NUM,
        .tx_pin   = PIN_MSP_TX,
        .rx_pin   = PIN_MSP_RX,
        /* baud, arm_channel, arm_threshold_us = 0 (pakai default) */
    };

    esp_err_t err = msp_init(&msp_cfg);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "msp_init skipped/failed (%s) - cek PIN_MSP_*", esp_err_to_name(err));
    }

    xTaskCreate(drone_task, "drone_task", DRONE_TASK_STACK, NULL, DRONE_TASK_PRIO, NULL);
}
