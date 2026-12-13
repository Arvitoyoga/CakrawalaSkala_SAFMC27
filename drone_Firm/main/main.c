#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "msp_reader.h"

/* TODO(confirm): isi UART & pin MSP sesuai skema Drone / PRS_Pin_Mapping. */
#define MSP_UART_NUM            UART_NUM_1
#define PIN_MSP_TX              -1
#define PIN_MSP_RX              -1

/* TODO(confirm): tuning batas kesegaran data MSP (ms). */
#define MSP_FRESH_TIMEOUT_MS    500

#define DRONE_TASK_STACK        3072
#define DRONE_TASK_PRIO         5
#define DRONE_LOOP_MS           20

static const char *TAG = "drone";

static void drone_task(void *arg)
{
    (void)arg;

    while (true) {
        if (msp_is_fresh(MSP_FRESH_TIMEOUT_MS)) {
            uint16_t ch7  = msp_get_channel(7);
            uint16_t ch10 = msp_get_channel(10);
            uint16_t ch12 = msp_get_channel(12);
            uint16_t ch13 = msp_get_channel(13);
            uint16_t ch14 = msp_get_channel(14);
            int32_t  alt  = msp_get_altitude_cm();
            bool     arm  = msp_is_armed();

            ESP_LOGD(TAG, "arm=%d alt=%ldcm ch7=%u ch10=%u ch12=%u ch13=%u ch14=%u",
                     arm, (long)alt, ch7, ch10, ch12, ch13, ch14);
            /* TODO: cek ID drone (ch7), logika servo OPEN/CLOSE/DROP & laser. */
        } else {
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
