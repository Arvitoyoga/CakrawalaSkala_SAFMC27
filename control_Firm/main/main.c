#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "pedal_reader.h"
#include "ppm_out.h"

/* TODO(confirm): isi nomor GPIO sesuai skema Control / PRS_Pin_Mapping. */
#define PIN_PEDAL_LEFT          -1
#define PIN_PEDAL_RIGHT         -1
#define PIN_PPM_OUT             -1

#define CONTROL_TASK_STACK      3072
#define CONTROL_TASK_PRIO       5
#define CONTROL_LOOP_MS         5

static const char *TAG = "control";

static void control_task(void *arg)
{
    (void)arg;
    pedal_event_t ev;

    while (true) {
        if (pedal_poll(&ev)) {
            ESP_LOGI(TAG, "pedal side=%d taps=%u hold=%d hold_side=%d",
                     ev.side, ev.taps, ev.hold_active, ev.hold_side);
            /* TODO: petakan event pedal ke ch8, ch10..ch14 lewat ppm_set_channel(). */
        }
        vTaskDelay(pdMS_TO_TICKS(CONTROL_LOOP_MS));
    }
}

void app_main(void)
{
    /* Nilai awal PPM: ch8=1000, ch10..ch13=1500, ch14=1000 */
    const uint16_t init_us[PPM_DEFAULT_CHANNELS] = {
        1000, 1500, 1500, 1500, 1500, 1000
    };
    ppm_config_t ppm_cfg = {
        .gpio         = PIN_PPM_OUT,
        .num_channels = PPM_DEFAULT_CHANNELS,
        .init_us      = init_us,
    };

    esp_err_t err = ppm_init(&ppm_cfg);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "ppm_init skipped/failed (%s) - cek PIN_PPM_OUT", esp_err_to_name(err));
    }

    err = pedal_begin(PIN_PEDAL_LEFT, PIN_PEDAL_RIGHT);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "pedal_begin skipped/failed (%s) - cek PIN_PEDAL_*", esp_err_to_name(err));
    }

    xTaskCreate(control_task, "control_task", CONTROL_TASK_STACK, NULL, CONTROL_TASK_PRIO, NULL);
}
