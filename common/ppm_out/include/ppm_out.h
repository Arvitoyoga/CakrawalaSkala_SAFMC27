#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#ifdef __cplusplus
extern "C" {
#endif
#define PPM_MAX_CHANNELS 16
#define PPM_CH_MIN_US 1000
#define PPM_CH_MID_US 1500
#define PPM_CH_MAX_US 2000
#define PPM_DEFAULT_CHANNELS 6
#define PPM_DEFAULT_FRAME_US 22500
#define PPM_DEFAULT_PULSE_US 300

typedef struct {
    int gpio;
    uint8_t num_channels; /* 0 = default */
    uint32_t frame_us;    /* 0 = default */
    uint16_t pulse_us;    /* 0 = default */
    bool invert;
    const uint16_t *init_us; /* copied during init, also refresh fallback */
    uint32_t update_timeout_ms; /* 0 = disabled; stale publisher => initial snapshot */
} ppm_config_t;
esp_err_t ppm_init(const ppm_config_t *cfg);
void ppm_set_channel(uint8_t ch,uint16_t us); /* 1-based */
void ppm_set_all(const uint16_t *us,uint8_t n); /* atomic snapshot update */
typedef struct {
    uint32_t frames_completed;
    uint32_t tx_errors;
    uint32_t fallback_frames;
    uint32_t max_submit_interval_us; /* software timing, not GPIO waveform */
    uint32_t publisher_age_ms;
    esp_err_t last_error;
    bool fallback_active;
    bool running;
} ppm_diagnostics_t;
bool ppm_get_diagnostics(ppm_diagnostics_t *out);
bool ppm_is_running(void); /* local driver state, NOT radio/receiver status */
#ifdef __cplusplus
}
#endif
