#include <stdlib.h>
#include "elrs_rx.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/* TODO(confirm): isi UART & pin RX sesuai PRS_Pin_Mapping (sheet Pantry). */
#define ELRS_UART_NUM           UART_NUM_1
#define PIN_ELRS_RX             20

/* TODO(confirm): tuning batas waktu link hilang & interval log monitor (ms). */
#define LINK_TIMEOUT_MS         500
#define LOG_INTERVAL_MS         500

/* Nilai channel & toleransi deteksi edge (AGENTS.md §5) */
#define CH_TOL_US               100
#define CH10_IDLE_US            1500
#define CH10_CMD1_US            1000
#define CH10_CMD2_US            2000
#define CH11_IDLE_US            1500
#define CH11_CMD3_US            1000
#define CH11_CMD4_US            2000
#define CH12_IDLE_US            1500
#define CH12_CMD7_US            1000
#define CH12_CMD8_US            2000
#define CH14_IDLE_US            1000
#define CH14_CMD6_US            1500

/* Parameter task FreeRTOS */
#define PRS_TASK_STACK          3072
#define PRS_TASK_PRIO           5
#define PRS_LOOP_MS             20

static const char *TAG = "prs_pantry";

static int64_t now_ms(void)
{
    return esp_timer_get_time() / 1000LL;
}

static bool ch_near(uint16_t val, uint16_t target)
{
    return abs((int)val - (int)target) <= CH_TOL_US;
}

/* Dekode ch13 (1000,1200,1400,1600,1800,2000) -> 1..6; kembalikan 0 jika tidak valid / idle 1500 */
static uint8_t decode_ch13(uint16_t val)
{
    if (ch_near(val, 1500)) {
        return 0;
    }
    int n = ((int)val - 1000 + 100) / 200 + 1;
    if (n < 1 || n > 6) {
        return 0;
    }
    uint16_t expected = (uint16_t)(1000 + (n - 1) * 200);
    return ch_near(val, expected) ? (uint8_t)n : 0;
}

static void pantry_task(void *arg)
{
    (void)arg;
    int64_t last_log_ms = 0;

    /* Armed flags untuk edge-trigger: cmd baru hanya dipicu setelah channel kembali ke idle */
    bool ch10_armed = true;
    bool ch11_armed = true;
    bool ch12_armed = true;
    bool ch14_armed = true;

    while (true) {
        int64_t t = now_ms();

        if (elrs_link_ok(LINK_TIMEOUT_MS)) {
            uint16_t ch8  = elrs_get_channel(8);
            uint16_t ch10 = elrs_get_channel(10);
            uint16_t ch11 = elrs_get_channel(11);
            uint16_t ch12 = elrs_get_channel(12);
            uint16_t ch13 = elrs_get_channel(13);
            uint16_t ch14 = elrs_get_channel(14);

            /* Log berkala nilai channel */
            if ((t - last_log_ms) >= LOG_INTERVAL_MS) {
                last_log_ms = t;
                ESP_LOGI(TAG, "ch8=%u ch10=%u ch11=%u ch12=%u ch13=%u ch14=%u",
                         ch8, ch10, ch11, ch12, ch13, ch14);
            }

            /* Deteksi edge ch10 (CMD 1 / CMD 2) */
            if (ch_near(ch10, CH10_IDLE_US)) {
                ch10_armed = true;
            } else if (ch10_armed && ch_near(ch10, CH10_CMD1_US)) {
                ch10_armed = false;
                ESP_LOGI(TAG, "CMD 1 masuk (Pick 1 Hijau) | ch10=%u", ch10);
                /* TODO: cek limit switch, putar dock hijau, jalankan 1 motor hijau */
            } else if (ch10_armed && ch_near(ch10, CH10_CMD2_US)) {
                ch10_armed = false;
                ESP_LOGI(TAG, "CMD 2 masuk (Pick 1 Merah) | ch10=%u", ch10);
                /* TODO: cek limit switch, putar dock merah, jalankan 1 motor merah */
            }

            /* Deteksi edge ch11 (CMD 3 / CMD 4) */
            if (ch_near(ch11, CH11_IDLE_US)) {
                ch11_armed = true;
            } else if (ch11_armed && ch_near(ch11, CH11_CMD3_US)) {
                ch11_armed = false;
                ESP_LOGI(TAG, "CMD 3 masuk (Pick 6 Hijau) | ch11=%u", ch11);
                /* TODO: cek limit switch, putar dock hijau, jalankan 6 motor hijau */
            } else if (ch11_armed && ch_near(ch11, CH11_CMD4_US)) {
                ch11_armed = false;
                ESP_LOGI(TAG, "CMD 4 masuk (Pick 6 Merah) | ch11=%u", ch11);
                /* TODO: cek limit switch, putar dock merah, jalankan 6 motor merah */
            }

            /* Deteksi edge ch12 (CMD 7 / CMD 8 + jumlah dari ch13) */
            if (ch_near(ch12, CH12_IDLE_US)) {
                ch12_armed = true;
            } else if (ch12_armed && ch_near(ch12, CH12_CMD7_US)) {
                ch12_armed = false;
                uint8_t n = decode_ch13(ch13);
                ESP_LOGI(TAG, "CMD 7 masuk (Pick n=%u Hijau) | ch12=%u ch13=%u", n, ch12, ch13);
                /* TODO: cek limit switch, putar dock hijau, jalankan n motor hijau */
            } else if (ch12_armed && ch_near(ch12, CH12_CMD8_US)) {
                ch12_armed = false;
                uint8_t n = decode_ch13(ch13);
                ESP_LOGI(TAG, "CMD 8 masuk (Pick n=%u Merah) | ch12=%u ch13=%u", n, ch12, ch13);
                /* TODO: cek limit switch, putar dock merah, jalankan n motor merah */
            }

            /* Deteksi edge ch14 (CMD 6 Reset) */
            if (ch_near(ch14, CH14_IDLE_US)) {
                ch14_armed = true;
            } else if (ch14_armed && ch_near(ch14, CH14_CMD6_US)) {
                ch14_armed = false;
                ESP_LOGI(TAG, "CMD 6 masuk (Reset) | ch14=%u", ch14);
                /* TODO: reset semua variabel runtime PRS (lane_used[], motor OFF) */
            }
        } else {
            if ((t - last_log_ms) >= LOG_INTERVAL_MS) {
                last_log_ms = t;
                ESP_LOGW(TAG, "ELRS link timeout / belum ada frame CRSF valid");
            }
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

    xTaskCreate(pantry_task, "pantry_task", PRS_TASK_STACK, NULL, PRS_TASK_PRIO, NULL);
}
