#include "ppm_out.h"

#include "driver/rmt_encoder.h"
#include "driver/rmt_tx.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define PPM_RMT_RESOLUTION_HZ   1000000  /* 1 tick = 1 us */
#define PPM_RMT_MEM_BLOCK_SYMS  64
#define PPM_RMT_TRANS_QUEUE     2
#define PPM_RMT_MAX_DUR_US      32767    /* batas 15-bit per field duration rmt_symbol_word_t */
#define PPM_MIN_SYNC_GAP_US     2000

#define PPM_TASK_STACK_SIZE     2048
#define PPM_TASK_PRIORITY       6

static rmt_channel_handle_t s_tx_chan     = NULL;
static rmt_encoder_handle_t s_copy_enc    = NULL;
static uint8_t              s_num_ch      = PPM_DEFAULT_CHANNELS;
static uint32_t             s_frame_us    = PPM_DEFAULT_FRAME_US;
static uint16_t             s_pulse_us    = PPM_DEFAULT_PULSE_US;
static bool                 s_invert      = false;
static volatile bool        s_initialized = false;
static volatile uint16_t    s_channels[PPM_MAX_CHANNELS];

static uint16_t ppm_clamp_us(uint16_t us)
{
    if (us < PPM_CH_MIN_US) {
        return PPM_CH_MIN_US;
    }
    if (us > PPM_CH_MAX_US) {
        return PPM_CH_MAX_US;
    }
    return us;
}

static void ppm_tx_task(void *arg)
{
    (void)arg;
    /* Maks: PPM_MAX_CHANNELS + 1 pulsa sync penutup */
    rmt_symbol_word_t syms[PPM_MAX_CHANNELS + 2];
    rmt_transmit_config_t tx_cfg = {
        .loop_count = 0,
    };

    uint16_t pulse_lvl = s_invert ? 0 : 1;
    uint16_t gap_lvl   = s_invert ? 1 : 0;

    while (true) {
        uint32_t total_us = 0;
        size_t count = 0;

        for (uint8_t i = 0; i < s_num_ch; i++) {
            uint16_t ch_us = s_channels[i];
            if (ch_us <= s_pulse_us) {
                ch_us = s_pulse_us + 1;
            }
            uint16_t gap_us = ch_us - s_pulse_us;

            syms[count].level0    = pulse_lvl;
            syms[count].duration0 = s_pulse_us;
            syms[count].level1    = gap_lvl;
            syms[count].duration1 = gap_us;
            count++;

            total_us += ch_us;
        }

        uint32_t sync_gap_us = (s_frame_us > (total_us + s_pulse_us))
                                   ? (s_frame_us - total_us - s_pulse_us)
                                   : PPM_MIN_SYNC_GAP_US;

        if (sync_gap_us <= PPM_RMT_MAX_DUR_US) {
            syms[count].level0    = pulse_lvl;
            syms[count].duration0 = s_pulse_us;
            syms[count].level1    = gap_lvl;
            syms[count].duration1 = (uint16_t)sync_gap_us;
            count++;
        } else {
            /* Pecah gap panjang agar tidak melewati batas 15-bit RMT */
            uint32_t first_gap = PPM_RMT_MAX_DUR_US;
            uint32_t rem_gap   = sync_gap_us - first_gap;
            if (rem_gap > PPM_RMT_MAX_DUR_US) {
                rem_gap = PPM_RMT_MAX_DUR_US;
            }
            syms[count].level0    = pulse_lvl;
            syms[count].duration0 = s_pulse_us;
            syms[count].level1    = gap_lvl;
            syms[count].duration1 = (uint16_t)first_gap;
            count++;

            syms[count].level0    = gap_lvl;
            syms[count].duration0 = (uint16_t)rem_gap;
            syms[count].level1    = gap_lvl;
            syms[count].duration1 = 0;
            count++;
        }

        if (rmt_transmit(s_tx_chan, s_copy_enc, syms,
                         count * sizeof(rmt_symbol_word_t), &tx_cfg) == ESP_OK) {
            rmt_tx_wait_all_done(s_tx_chan, portMAX_DELAY);
        } else {
            vTaskDelay(pdMS_TO_TICKS(5));
        }
    }
}

esp_err_t ppm_init(const ppm_config_t *cfg)
{
    if (cfg == NULL || cfg->gpio < 0) {
        return ESP_ERR_INVALID_ARG;
    }

    if (s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    uint8_t num_ch = (cfg->num_channels > 0) ? cfg->num_channels : PPM_DEFAULT_CHANNELS;
    if (num_ch > PPM_MAX_CHANNELS) {
        return ESP_ERR_INVALID_ARG;
    }

    uint32_t frame_us = (cfg->frame_us > 0) ? cfg->frame_us : PPM_DEFAULT_FRAME_US;
    uint16_t pulse_us = (cfg->pulse_us > 0) ? cfg->pulse_us : PPM_DEFAULT_PULSE_US;
    if (pulse_us >= PPM_CH_MIN_US) {
        return ESP_ERR_INVALID_ARG;
    }

    for (uint8_t i = 0; i < num_ch; i++) {
        uint16_t v = (cfg->init_us != NULL) ? cfg->init_us[i] : PPM_CH_MID_US;
        s_channels[i] = ppm_clamp_us(v);
    }

    rmt_tx_channel_config_t tx_chan_cfg = {
        .clk_src           = RMT_CLK_SRC_DEFAULT,
        .gpio_num          = cfg->gpio,
        .mem_block_symbols = PPM_RMT_MEM_BLOCK_SYMS,
        .resolution_hz     = PPM_RMT_RESOLUTION_HZ,
        .trans_queue_depth = PPM_RMT_TRANS_QUEUE,
        .flags = {
            .invert_out = 0,
        },
    };

    esp_err_t err = rmt_new_tx_channel(&tx_chan_cfg, &s_tx_chan);
    if (err != ESP_OK) {
        return err;
    }

    rmt_copy_encoder_config_t copy_cfg = {};
    err = rmt_new_copy_encoder(&copy_cfg, &s_copy_enc);
    if (err != ESP_OK) {
        rmt_del_channel(s_tx_chan);
        s_tx_chan = NULL;
        return err;
    }

    err = rmt_enable(s_tx_chan);
    if (err != ESP_OK) {
        rmt_del_encoder(s_copy_enc);
        rmt_del_channel(s_tx_chan);
        s_copy_enc = NULL;
        s_tx_chan  = NULL;
        return err;
    }

    s_num_ch   = num_ch;
    s_frame_us = frame_us;
    s_pulse_us = pulse_us;
    s_invert   = cfg->invert;

    BaseType_t ok = xTaskCreate(
        ppm_tx_task,
        "ppm_out",
        PPM_TASK_STACK_SIZE,
        NULL,
        PPM_TASK_PRIORITY,
        NULL
    );
    if (ok != pdPASS) {
        rmt_disable(s_tx_chan);
        rmt_del_encoder(s_copy_enc);
        rmt_del_channel(s_tx_chan);
        s_copy_enc = NULL;
        s_tx_chan  = NULL;
        return ESP_ERR_NO_MEM;
    }

    s_initialized = true;
    return ESP_OK;
}

void ppm_set_channel(uint8_t ch, uint16_t us)
{
    if (!s_initialized || ch < 1 || ch > s_num_ch) {
        return;
    }
    s_channels[ch - 1] = ppm_clamp_us(us);
}

void ppm_set_all(const uint16_t *us, uint8_t n)
{
    if (!s_initialized || us == NULL) {
        return;
    }
    if (n > s_num_ch) {
        n = s_num_ch;
    }
    for (uint8_t i = 0; i < n; i++) {
        s_channels[i] = ppm_clamp_us(us[i]);
    }
}
