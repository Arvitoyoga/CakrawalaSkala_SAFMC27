#include "ppm_out.h"

#include <stddef.h>

#include "driver/gpio.h"
#include "driver/rmt_encoder.h"
#include "driver/rmt_tx.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "soc/soc_caps.h"

#define PPM_MIN_SYNC_GAP_US     2000U
#define PPM_RMT_MAX_DURATION_US 32767U

/* Validate the full range before generating any waveform. */
static inline bool ppm_frame_valid(uint8_t n, uint32_t frame, uint16_t pulse)
{
    return n > 0 && n <= PPM_MAX_CHANNELS &&
           pulse > 0 && pulse < PPM_CH_MIN_US &&
           frame >= (uint32_t)n * PPM_CH_MAX_US + pulse + PPM_MIN_SYNC_GAP_US &&
           frame <= (uint32_t)n * PPM_CH_MIN_US + pulse + PPM_RMT_MAX_DURATION_US;
}

static inline uint16_t ppm_clamp_us(uint16_t us)
{
    if (us < PPM_CH_MIN_US) {
        return PPM_CH_MIN_US;
    }
    if (us > PPM_CH_MAX_US) {
        return PPM_CH_MAX_US;
    }
    return us;
}

#define PPM_RMT_RESOLUTION_HZ 1000000U
#define PPM_TASK_STACK_SIZE   3072
#define PPM_TASK_PRIORITY     7
#define PPM_TX_DEPTH          2U /* One outstanding TX; retain driver queue capacity. */
#define PPM_WAIT_MARGIN_MS    100U

static const char *TAG = "ppm_out";
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static rmt_channel_handle_t s_tx;
static rmt_encoder_handle_t s_enc;
static uint8_t s_n;
static uint32_t s_frame, s_timeout;
static uint16_t s_pulse;
static uint16_t s_ch[PPM_MAX_CHANNELS];
static uint16_t s_idle[PPM_MAX_CHANNELS];
static bool s_invert, s_running, s_started;
static int64_t s_last_update;
static ppm_diagnostics_t s_diag;

/* Called with s_mux held. Avoid reviving stale channels on partial updates. */
static bool expired_at(int64_t now)
{
    return s_timeout && now - s_last_update >= s_timeout;
}

static void clear_expired_channels(int64_t now)
{
    if (expired_at(now)) {
        for (uint8_t i = 0; i < s_n; ++i) s_ch[i] = s_idle[i];
    }
}

bool ppm_get_diagnostics(ppm_diagnostics_t *out)
{
    if (!out) return false;
    portENTER_CRITICAL(&s_mux);
    bool started = s_started;
    *out = s_diag;
    int64_t now = esp_timer_get_time() / 1000;
    int64_t age = now - s_last_update;
    out->publisher_age_ms = !started || age < 0 ? 0 : age > UINT32_MAX ? UINT32_MAX : (uint32_t)age;
    out->running = s_running;
    portEXIT_CRITICAL(&s_mux);
    return started;
}

/* Immutable while the current RMT transaction is in flight. */
static uint16_t s_frame_channels[PPM_MAX_CHANNELS];

bool ppm_is_running(void)
{
    portENTER_CRITICAL(&s_mux);
    bool running = s_running;
    portEXIT_CRITICAL(&s_mux);
    return running;
}

static void snapshot(uint16_t *out)
{
    int64_t now = esp_timer_get_time() / 1000;
    portENTER_CRITICAL(&s_mux);
    bool expired = expired_at(now);
    s_diag.fallback_active = expired;
    if (expired) ++s_diag.fallback_frames;
    for (uint8_t i = 0; i < s_n; i++) {
        out[i] = expired ? s_idle[i] : s_ch[i];
    }
    portEXIT_CRITICAL(&s_mux);
}

/* Simple encoder, based on the previous season's PPM-esp approach.
 * The callback may run in interrupt context. It uses only the immutable
 * transaction data and the configuration established by ppm_init().
 */
static size_t RMT_ENCODER_FUNC_ATTR ppm_encoder_callback(
    const void *data, size_t data_size, size_t symbols_written,
    size_t symbols_free, rmt_symbol_word_t *symbols, bool *done, void *arg)
{
    (void)arg;
    const uint16_t *channels = data;
    const size_t n = s_n;
    const size_t frame_symbols = n + 1U;
    const uint8_t idle = s_invert ? 1U : 0U;

    *done = false;
    if (data == NULL || data_size != n * sizeof(uint16_t)) {
        *done = true;
        return 0;
    }
    if (symbols_written >= frame_symbols) {
        *done = true;
        return 0;
    }

    size_t count = 0;
    while (count < symbols_free && symbols_written + count < frame_symbols) {
        const size_t i = symbols_written + count;
        uint32_t gap;

        if (i < n) {
            /* snapshot() contains only clamped values. */
            gap = channels[i] - s_pulse;
        } else {
            uint32_t total = 0;
            for (size_t j = 0; j < n; j++) {
                total += channels[j];
            }
            gap = s_frame - total - s_pulse;
        }

        symbols[count].level0 = !idle;
        symbols[count].duration0 = s_pulse;
        symbols[count].level1 = idle;
        symbols[count].duration1 = gap;
        count++;
    }

    *done = symbols_written + count == frame_symbols;
    return count;
}

static void tx_task(void *arg)
{
    (void)arg;
    const rmt_transmit_config_t tx_cfg = {
        .loop_count = 0,
        .flags = {
            .eot_level = s_invert ? 1 : 0,
        },
    };
    const int wait_ms = (int)((s_frame + 999U) / 1000U + PPM_WAIT_MARGIN_MS);

    ESP_LOGI(TAG, "PPM simple encoder: %u channels frame=%lu us pulse=%u us",
             (unsigned)s_n, (unsigned long)s_frame, (unsigned)s_pulse);

    esp_err_t err = ESP_OK;
    int64_t last_submit = 0;
    while (err == ESP_OK) {
        snapshot(s_frame_channels);
        int64_t submitted = esp_timer_get_time();
        if (last_submit) {
            int64_t interval = submitted - last_submit;
            portENTER_CRITICAL(&s_mux);
            if (interval > s_diag.max_submit_interval_us)
                s_diag.max_submit_interval_us = interval > UINT32_MAX ? UINT32_MAX : (uint32_t)interval;
            portEXIT_CRITICAL(&s_mux);
        }
        last_submit = submitted;
        err = rmt_transmit(s_tx, s_enc, s_frame_channels,
                           s_n * sizeof(uint16_t), &tx_cfg);
        if (err == ESP_OK) {
            /* Wait for completion before reusing the transaction buffer.
             * ESP-IDF expects milliseconds, not FreeRTOS ticks.
             */
            err = rmt_tx_wait_all_done(s_tx, wait_ms);
            if (err == ESP_OK) {
                portENTER_CRITICAL(&s_mux);
                ++s_diag.frames_completed;
                portEXIT_CRITICAL(&s_mux);
            }
        }
    }

    portENTER_CRITICAL(&s_mux);
    s_running = false;
    ++s_diag.tx_errors;
    s_diag.last_error = err;
    portEXIT_CRITICAL(&s_mux);
    esp_err_t stop_err = rmt_disable(s_tx);
    ESP_LOGE(TAG, "PPM stopped: %s; disable: %s",
             esp_err_to_name(err), esp_err_to_name(stop_err));

    /* Do not restart or free a buffer automatically after a TX fault. */
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

esp_err_t ppm_init(const ppm_config_t *cfg)
{
    if (!cfg || !GPIO_IS_VALID_OUTPUT_GPIO(cfg->gpio)) {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_started) {
        return ESP_ERR_INVALID_STATE;
    }

    uint8_t n = cfg->num_channels ? cfg->num_channels : PPM_DEFAULT_CHANNELS;
    uint32_t frame = cfg->frame_us ? cfg->frame_us : PPM_DEFAULT_FRAME_US;
    uint16_t pulse = cfg->pulse_us ? cfg->pulse_us : PPM_DEFAULT_PULSE_US;
    if (!ppm_frame_valid(n, frame, pulse)) {
        return ESP_ERR_INVALID_ARG;
    }

    s_n = n;
    s_frame = frame;
    s_pulse = pulse;
    s_invert = cfg->invert;
    s_timeout = cfg->update_timeout_ms;
    for (uint8_t i = 0; i < n; i++) {
        s_ch[i] = s_idle[i] = ppm_clamp_us(cfg->init_us ? cfg->init_us[i] : PPM_CH_MID_US);
    }

    const rmt_tx_channel_config_t channel_cfg = {
        .gpio_num = cfg->gpio,
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = PPM_RMT_RESOLUTION_HZ,
        .mem_block_symbols = SOC_RMT_MEM_WORDS_PER_CHANNEL,
        .trans_queue_depth = PPM_TX_DEPTH,
        .flags.init_level = cfg->invert ? 1 : 0,
    };
    esp_err_t err = rmt_new_tx_channel(&channel_cfg, &s_tx);
    if (err != ESP_OK) {
        return err;
    }

    const rmt_simple_encoder_config_t encoder_cfg = {
        .callback = ppm_encoder_callback,
        .min_chunk_size = 1,
    };
    err = rmt_new_simple_encoder(&encoder_cfg, &s_enc);
    if (err != ESP_OK) {
        rmt_del_channel(s_tx);
        return err;
    }

    err = rmt_enable(s_tx);
    if (err != ESP_OK) {
        goto delete_driver;
    }

    s_last_update = esp_timer_get_time() / 1000;
    portENTER_CRITICAL(&s_mux);
    s_diag = (ppm_diagnostics_t){0};
    s_started = true;
    s_running = true;
    portEXIT_CRITICAL(&s_mux);

    if (xTaskCreate(tx_task, "ppm_out", PPM_TASK_STACK_SIZE, NULL,
                    PPM_TASK_PRIORITY, NULL) != pdPASS) {
        portENTER_CRITICAL(&s_mux);
        s_started = false;
        s_running = false;
        portEXIT_CRITICAL(&s_mux);
        rmt_disable(s_tx);
        err = ESP_ERR_NO_MEM;
        goto delete_driver;
    }
    return ESP_OK;

delete_driver:
    rmt_del_encoder(s_enc);
    rmt_del_channel(s_tx);
    return err;
}

void ppm_set_channel(uint8_t ch, uint16_t us)
{
    int64_t now = esp_timer_get_time() / 1000;
    portENTER_CRITICAL(&s_mux);
    if (s_running && ch >= 1 && ch <= s_n) {
        clear_expired_channels(now);
        s_ch[ch - 1] = ppm_clamp_us(us);
        s_last_update = now;
    }
    portEXIT_CRITICAL(&s_mux);
}

void ppm_set_all(const uint16_t *us, uint8_t n)
{
    if (!us || !n) {
        return;
    }
    int64_t now = esp_timer_get_time() / 1000;
    portENTER_CRITICAL(&s_mux);
    if (s_running) {
        clear_expired_channels(now);
        if (n > s_n) {
            n = s_n;
        }
        for (uint8_t i = 0; i < n; i++) {
            s_ch[i] = ppm_clamp_us(us[i]);
        }
        s_last_update = now;
    }
    portEXIT_CRITICAL(&s_mux);
}
