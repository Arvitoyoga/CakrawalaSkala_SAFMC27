#include "elrs_rx.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/* TODO(confirm): isi UART & pin RX sesuai PRS_Pin_Mapping (sheet Ice Maker). */
#define ELRS_UART_NUM           UART_NUM_1
#define PIN_ELRS_RX             -1

/* TODO(confirm): tuning batas waktu link hilang (ms). */
#define LINK_TIMEOUT_MS         500

#define PRS_TASK_STACK          3072
#define PRS_TASK_PRIO           5
#define PRS_LOOP_MS             20

static const char *TAG = "prs_icemaker";

static void icemaker_task(void *arg)
{
    (void)arg;

    while (true) {
        if (elrs_link_ok(LINK_TIMEOUT_MS)) {
            uint16_t ch10 = elrs_get_channel(10);
            uint16_t ch11 = elrs_get_channel(11);
            uint16_t ch12 = elrs_get_channel(12);
            uint16_t ch13 = elrs_get_channel(13);
            uint16_t ch14 = elrs_get_channel(14);
            ESP_LOGD(TAG, "ch10=%u ch11=%u ch12=%u ch13=%u ch14=%u",
                     ch10, ch11, ch12, ch13, ch14);
            /* TODO: cek limit switch dock, deteksi edge cmd (1,3,7,6), motor 6 jalur. */
        } else {
            /* Default aman: pastikan semua motor OFF saat link hilang. */
        }
        vTaskDelay(pdMS_TO_TICKS(PRS_LOOP_MS));
    }
}

void app_main(void)
{
    elrs_config_t elrs_cfg = {
        .uart_num = ELRS_UART_NUM,
        .rx_pin   = PIN_ELRS_RX,
        .baud     = ELRS_DEFAULT_BAUD,
    };

    esp_err_t err = elrs_init(&elrs_cfg);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "elrs_init skipped/failed (%s) - cek PIN_ELRS_RX", esp_err_to_name(err));
    }

    xTaskCreate(icemaker_task, "icemaker_task", PRS_TASK_STACK, NULL, PRS_TASK_PRIO, NULL);
}
