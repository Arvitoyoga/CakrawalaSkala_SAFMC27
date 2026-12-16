#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "pedal_reader.h"

#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "ppm_out.h"
#include "oled.h"

#define PIN_PEDAL_LEFT              20
#define PIN_PEDAL_RIGHT             21
#define PIN_PPM_OUT                 2
#define PIN_BUZZER                  8
#define PEDAL_ACTIVE_LOW            true

#define CONTROL_LOOP_MS             5
#define PEDAL_DEBOUNCE_MS           20
#define PEDAL_TAP_WINDOW_MS         300
#define PEDAL_HOLD_MS               500
#define PEDAL_BOTH_WINDOW_MS        80
#define CONTROL_LOG_MS              1000

#define CONTROL_PPM_FRAME_US        20000U
#define CONTROL_PPM_PULSE_US        100U
#define CONTROL_PPM_INVERT          false

#define CONTROL_STARTUP_IDLE_MS     500U
#define CONTROL_BATCH_SETUP_MS      200U
#define CONTROL_CMD_PULSE_MS        250U
#define CONTROL_IDLE_GAP_MS         200U
#define CONTROL_REFRESH_TIMEOUT_MS  100U

#define CONTROL_OLED_ENABLED        true
#define CONTROL_BUZZER_ENABLED      true
#define BUZZER_ACTIVE_LEVEL         1
#define BUZZER_SHORT_MS             55U
#define BUZZER_GAP_MS               90U
#define BUZZER_BATCH_MS             45U
#define BUZZER_BATCH_GAP_MS         55U
#define BUZZER_RESET_MS             250U
#define BUZZER_STARTUP_ENABLED      true

#define OLED_PAGES                  8U
#define OLED_TEXT_COLS              21U
#define OLED_ROW_BUFFER             40U
#define OLED_TASK_STACK             4096U
#define OLED_TASK_PRIORITY          2U
#define OLED_POLL_MS                100U
#define OLED_BATCH_MAX              6U

typedef enum {
    CMD_NONE = 0,
    CMD_LEFT_ONE,
    CMD_RIGHT_ONE,
    CMD_LEFT_ALL,
    CMD_RIGHT_ALL,
    CMD_CAMERA,
    CMD_RESET,
    CMD_LEFT_BATCH,
    CMD_RIGHT_BATCH
} control_cmd_t;

typedef struct {
    control_cmd_t cmd;
    uint8_t count;
} control_event_t;

enum {
    PPM_CAM = 0,
    PPM_SINGLE,
    PPM_ALL,
    PPM_BATCH,
    PPM_COUNT,
    PPM_RESET,
    PPM_COUNT_CHANNELS
};

typedef enum {
    TX_STARTUP,
    TX_IDLE,
    TX_PREPARE,
    TX_PULSE,
    TX_GAP
} tx_phase_t;

typedef struct {
    tx_phase_t phase;
    uint64_t deadline_ms;
    uint16_t cam;
    uint16_t ch[PPM_COUNT_CHANNELS];
    control_event_t event;
} control_tx_t;

static inline control_event_t control_decode(pedal_event_t e)
{
    control_event_t out = {CMD_NONE, 0};

    if (e.hold_active) {
        if (e.taps < 1 || e.taps > 6) {
            return out;
        }

        if (e.hold_side == PEDAL_LEFT && e.side == PEDAL_RIGHT) {
            out.cmd = CMD_LEFT_BATCH;
        } else if (e.hold_side == PEDAL_RIGHT && e.side == PEDAL_LEFT) {
            out.cmd = CMD_RIGHT_BATCH;
        } else {
            return out;
        }

        out.count = e.taps;
        return out;
    }

    if (e.side == PEDAL_LEFT && e.taps == 1) {
        out = (control_event_t){CMD_LEFT_ONE, 1};
    } else if (e.side == PEDAL_RIGHT && e.taps == 1) {
        out = (control_event_t){CMD_RIGHT_ONE, 1};
    } else if (e.side == PEDAL_LEFT && e.taps == 2) {
        out = (control_event_t){CMD_LEFT_ALL, 6};
    } else if (e.side == PEDAL_RIGHT && e.taps == 2) {
        out = (control_event_t){CMD_RIGHT_ALL, 6};
    } else if (e.side == PEDAL_BOTH && e.taps == 1) {
        out.cmd = CMD_CAMERA;
    } else if (e.side == PEDAL_BOTH && e.taps == 2) {
        out.cmd = CMD_RESET;
    }

    return out;
}

static inline void control_idle(uint16_t *ch, uint16_t cam)
{
    ch[PPM_CAM] = cam;
    ch[PPM_SINGLE] = 1500;
    ch[PPM_ALL] = 1500;
    ch[PPM_BATCH] = 1500;
    ch[PPM_COUNT] = 1500;
    ch[PPM_RESET] = 1000;
}

static inline void control_preview(control_event_t e, uint16_t *cam, uint16_t *ch)
{
    if (e.cmd == CMD_CAMERA) {
        *cam = (*cam == 1000) ? 1500 : 1000;
    }

    control_idle(ch, *cam);

    switch (e.cmd) {
    case CMD_LEFT_ONE:
        ch[PPM_SINGLE] = 1000;
        break;
    case CMD_RIGHT_ONE:
        ch[PPM_SINGLE] = 2000;
        break;
    case CMD_LEFT_ALL:
        ch[PPM_ALL] = 1000;
        break;
    case CMD_RIGHT_ALL:
        ch[PPM_ALL] = 2000;
        break;
    case CMD_RESET:
        ch[PPM_RESET] = 1500;
        break;
    case CMD_LEFT_BATCH:
    case CMD_RIGHT_BATCH:
        if (e.count >= 1 && e.count <= 6) {
            ch[PPM_BATCH] = e.cmd == CMD_LEFT_BATCH ? 1000 : 2000;
            ch[PPM_COUNT] = 1000 + (e.count - 1) * 200;
        }
        break;
    default:
        break;
    }
}

static inline void control_tx_init(control_tx_t *s, uint64_t now)
{
    *s = (control_tx_t){
        .phase = TX_STARTUP,
        .deadline_ms = now + CONTROL_STARTUP_IDLE_MS,
        .cam = 1000
    };
    control_idle(s->ch, s->cam);
}

static inline bool control_tx_submit(control_tx_t *s, control_event_t e, uint64_t now)
{
    if (s->phase != TX_IDLE || e.cmd < CMD_LEFT_ONE || e.cmd > CMD_RIGHT_BATCH) {
        return false;
    }

    if ((e.cmd == CMD_LEFT_BATCH || e.cmd == CMD_RIGHT_BATCH) &&
        (e.count < 1 || e.count > 6)) {
        return false;
    }

    s->event = e;

    if (e.cmd == CMD_LEFT_BATCH || e.cmd == CMD_RIGHT_BATCH) {
        control_idle(s->ch, s->cam);
        s->ch[PPM_COUNT] = (uint16_t)(1000 + (e.count - 1) * 200);
        s->phase = TX_PREPARE;
        s->deadline_ms = now + CONTROL_BATCH_SETUP_MS;
    } else {
        control_preview(e, &s->cam, s->ch);
        s->phase = e.cmd == CMD_CAMERA ? TX_GAP : TX_PULSE;
        s->deadline_ms = now + (e.cmd == CMD_CAMERA ? CONTROL_IDLE_GAP_MS : CONTROL_CMD_PULSE_MS);
    }

    return true;
}

static inline bool control_tx_step(control_tx_t *s, uint64_t now)
{
    if (s->phase == TX_IDLE || now < s->deadline_ms) {
        return false;
    }

    switch (s->phase) {
    case TX_PREPARE:

        if (now - s->deadline_ms >= CONTROL_REFRESH_TIMEOUT_MS) {
            control_idle(s->ch, s->cam);
            s->phase = TX_GAP;
            s->deadline_ms = now + CONTROL_IDLE_GAP_MS;
            break;
        }
        control_preview(s->event, &s->cam, s->ch);
        s->phase = TX_PULSE;
        s->deadline_ms = now + CONTROL_CMD_PULSE_MS;
        break;
    case TX_PULSE:
        control_idle(s->ch, s->cam);
        s->phase = TX_GAP;
        s->deadline_ms = now + CONTROL_IDLE_GAP_MS;
        break;
    case TX_STARTUP:
    case TX_GAP:
        control_idle(s->ch, s->cam);
        s->phase = TX_IDLE;
        break;
    case TX_IDLE:
        break;
    }

    return true;
}

static const char *TAG = "CONTROL_PPM";
static const char *const names[] = {
    "NONE", "LEFT_ONE", "RIGHT_ONE", "LEFT_ALL", "RIGHT_ALL",
    "CAMERA", "RESET", "LEFT_BATCH", "RIGHT_BATCH"
};
static const char *const phases[] = {
    "STARTUP", "IDLE", "PREPARE", "PULSE", "GAP"
};

static uint64_t now_ms(void)
{
    return (uint64_t)(esp_timer_get_time() / 1000);
}

static void log_channels(const control_tx_t *s)
{
    const uint16_t *ch = s->ch;

    ESP_LOGI(TAG, "%s CH7=%u CH10=%u CH11=%u CH12=%u CH13=%u CH14=%u",
             phases[s->phase],
             (unsigned)ch[0], (unsigned)ch[1], (unsigned)ch[2],
             (unsigned)ch[3], (unsigned)ch[4], (unsigned)ch[5]);
}

typedef enum {
    FEEDBACK_WAIT,
    FEEDBACK_ACCEPTED,
    FEEDBACK_INVALID,
    FEEDBACK_BUSY,
    FEEDBACK_PEDAL_FAULT,
    FEEDBACK_PPM_FAULT
} feedback_status_t;

typedef struct {
    control_tx_t tx;
    control_event_t last;
    feedback_status_t status;
    bool ppm_running;
    pedal_status_t pedal;
} display_state_t;

typedef struct {
    bool enabled;
    bool on;
    uint8_t remaining;
    bool startup_active;
    uint8_t startup_index;
    uint32_t on_ms;
    uint32_t gap_ms;
    uint64_t deadline_ms;
} buzzer_state_t;

typedef struct {
    uint16_t on_ms;
    uint16_t gap_ms;
} buzzer_note_t;

static const buzzer_note_t startup_pattern[] = {
    {110, 70}, {110, 90}, {170, 70}, {80, 55},
    {80, 80}, {150, 65}, {220, 0}
};

static QueueHandle_t s_display_queue;

static void buzzer_write(buzzer_state_t *b, bool on)
{
    if (b->enabled) {
        gpio_set_level(PIN_BUZZER, on ? BUZZER_ACTIVE_LEVEL : !BUZZER_ACTIVE_LEVEL);
    }
    b->on = on && b->enabled;
}

static void buzzer_stop(buzzer_state_t *b)
{
    buzzer_write(b, false);
    b->remaining = 0;
    b->startup_active = false;
    b->startup_index = 0;
}

static void buzzer_init(buzzer_state_t *b)
{
    if (!CONTROL_BUZZER_ENABLED) {
        return;
    }

    esp_err_t err = gpio_set_level(PIN_BUZZER, !BUZZER_ACTIVE_LEVEL);
    if (err == ESP_OK) {
        err = gpio_set_direction(PIN_BUZZER, GPIO_MODE_OUTPUT);
    }
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Buzzer unavailable: %s", esp_err_to_name(err));
        return;
    }
    b->enabled = true;
    buzzer_stop(b);
}

static void buzzer_startup(buzzer_state_t *b, uint64_t now)
{
    if (!b->enabled || !BUZZER_STARTUP_ENABLED) {
        return;
    }

    buzzer_stop(b);
    b->startup_active = true;
    buzzer_write(b, true);
    b->deadline_ms = now + startup_pattern[0].on_ms;
}

static void buzzer_start(buzzer_state_t *b, control_event_t event, uint64_t now)
{
    if (!b->enabled) {
        return;
    }
    buzzer_stop(b);
    b->on_ms = BUZZER_SHORT_MS;
    b->gap_ms = BUZZER_GAP_MS;
    switch (event.cmd) {
    case CMD_LEFT_ONE:
    case CMD_RIGHT_ONE:
        b->remaining = 1;
        break;
    case CMD_LEFT_ALL:
    case CMD_RIGHT_ALL:
        b->remaining = 2;
        break;
    case CMD_CAMERA:
        b->remaining = 3;
        break;
    case CMD_RESET:
        b->remaining = 1;
        b->on_ms = BUZZER_RESET_MS;
        break;
    case CMD_LEFT_BATCH:
    case CMD_RIGHT_BATCH:
        if (event.count < 1 || event.count > 6) {
            return;
        }
        b->remaining = event.count;
        b->on_ms = BUZZER_BATCH_MS;
        b->gap_ms = BUZZER_BATCH_GAP_MS;
        break;
    default:
        return;
    }
    buzzer_write(b, true);
    b->deadline_ms = now + b->on_ms;
}

static void buzzer_step(buzzer_state_t *b, uint64_t now)
{
    if (!b->enabled || now < b->deadline_ms) {
        return;
    }

    if (b->startup_active) {
        const buzzer_note_t *note = &startup_pattern[b->startup_index];
        if (b->on) {
            buzzer_write(b, false);
            if (b->startup_index + 1U >= sizeof(startup_pattern) / sizeof(startup_pattern[0])) {
                buzzer_stop(b);
                return;
            }
            b->deadline_ms = now + note->gap_ms;
        } else {
            b->startup_index++;
            buzzer_write(b, true);
            b->deadline_ms = now + startup_pattern[b->startup_index].on_ms;
        }
        return;
    }

    if (!b->remaining) {
        return;
    }
    if (b->on) {
        buzzer_write(b, false);
        b->remaining--;
        b->deadline_ms = now + b->gap_ms;
    } else {
        buzzer_write(b, true);
        b->deadline_ms = now + b->on_ms;
    }
}

static const char *const oled_phases[] = {
    "BOOT", "IDLE", "PREP", "PULSE", "GAP"
};

static const char *const oled_cmd_names[] = {
    "NONE", "L-ONE", "R-ONE", "L-ALL", "R-ALL",
    "CAMERA", "RESET", "L-BATCH", "R-BATCH"
};

static const char *const oled_status_names[] = {
    "WAIT", "OK", "BAD", "BUSY", "P-ERR", "TX-ERR"
};

static bool pedal_status_changed(pedal_status_t a, pedal_status_t b)
{
    return a.ready != b.ready ||
           a.left_down != b.left_down ||
           a.right_down != b.right_down ||
           a.hold_active != b.hold_active ||
           a.hold_side != b.hold_side ||
           a.batch_count != b.batch_count ||
           a.blocked != b.blocked;
}

static const char *pedal_label(const pedal_status_t *p, pedal_side_t side)
{
    if (!p->ready) {
        return "--";
    }
    if (p->hold_active && p->hold_side == side) {
        return "HOLD";
    }
    return (side == PEDAL_LEFT ? p->left_down : p->right_down) ? "ON" : "OFF";
}

static void display_rows(const display_state_t *d,
                         char rows[OLED_PAGES][OLED_ROW_BUFFER])
{
    const uint16_t *ch = d->tx.ch;
    const pedal_status_t *p = &d->pedal;
    memset(rows, 0, OLED_PAGES * OLED_ROW_BUFFER);

    if (d->ppm_running) {
        snprintf(rows[0], sizeof(rows[0]), "CAKSA PPM:RUN %s",
                 oled_phases[d->tx.phase]);
    } else {
        snprintf(rows[0], sizeof(rows[0]), "CAKSA PPM:OFF");
    }

    snprintf(rows[1], sizeof(rows[1]), "L:%-4s R:%-4s CAM:%u",
             d->ppm_running ? pedal_label(p, PEDAL_LEFT) : "--",
             d->ppm_running ? pedal_label(p, PEDAL_RIGHT) : "--",
             d->tx.cam == 1000 ? 1U : 2U);
    snprintf(rows[2], sizeof(rows[2]), "---- CMD / STATUS ---");

    if (d->ppm_running && p->blocked) {
        snprintf(rows[3], sizeof(rows[3]), "INVALID GESTURE");
    } else if (d->ppm_running && p->hold_active) {
        snprintf(rows[3], sizeof(rows[3]), "%s-BATCH %u/%u WAIT",
                 p->hold_side == PEDAL_LEFT ? "L" : "R",
                 (unsigned)p->batch_count, OLED_BATCH_MAX);
    } else if (d->ppm_running && d->status == FEEDBACK_WAIT && d->tx.phase == TX_IDLE) {
        snprintf(rows[3], sizeof(rows[3]), "READY");
    } else if (d->last.count > 0) {
        snprintf(rows[3], sizeof(rows[3]), "%u %s N:%u %s",
                 (unsigned)d->last.cmd, oled_cmd_names[d->last.cmd],
                 (unsigned)d->last.count, oled_status_names[d->status]);
    } else {
        snprintf(rows[3], sizeof(rows[3]), "%u %s %s",
                 (unsigned)d->last.cmd, oled_cmd_names[d->last.cmd],
                 oled_status_names[d->status]);
    }

    snprintf(rows[4], sizeof(rows[4]), "---- CHANNEL US -----");

    if (!d->ppm_running) {
        snprintf(rows[5], sizeof(rows[5]), "CH07:----   CH10:----");
        snprintf(rows[6], sizeof(rows[6]), "CH11:----   CH12:----");
        snprintf(rows[7], sizeof(rows[7]), "CH13:----   CH14:----");
        return;
    }

    snprintf(rows[5], sizeof(rows[5]), "CH07:%04u   CH10:%04u",
             (unsigned)ch[PPM_CAM], (unsigned)ch[PPM_SINGLE]);
    snprintf(rows[6], sizeof(rows[6]), "CH11:%04u   CH12:%04u",
             (unsigned)ch[PPM_ALL], (unsigned)ch[PPM_BATCH]);
    snprintf(rows[7], sizeof(rows[7]), "CH13:%04u   CH14:%04u",
             (unsigned)ch[PPM_COUNT], (unsigned)ch[PPM_RESET]);
}

static void oled_task(void *arg)
{
    (void)arg;
    oled_init();
    oled_clear();

    char previous[OLED_PAGES][OLED_ROW_BUFFER] = {0};
    char rows[OLED_PAGES][OLED_ROW_BUFFER];
    display_state_t state;

    TickType_t period = pdMS_TO_TICKS(OLED_POLL_MS);
    if (period == 0) {
        period = 1;
    }

    for (;;) {
        if (xQueueReceive(s_display_queue, &state, portMAX_DELAY) != pdTRUE) {
            continue;
        }

        display_rows(&state, rows);
        for (uint8_t page = 0; page < OLED_PAGES; page++) {
            rows[page][OLED_TEXT_COLS] = '\0';
            if (strcmp(rows[page], previous[page]) == 0) {
                continue;
            }
            oled_printf(0, page, "%s", rows[page]);
            memcpy(previous[page], rows[page], sizeof(previous[page]));
        }
        vTaskDelay(period);
    }
}

static void display_init(void)
{
    if (!CONTROL_OLED_ENABLED) return;
    s_display_queue = xQueueCreate(1, sizeof(display_state_t));
    if (!s_display_queue) {
        ESP_LOGW(TAG, "OLED queue allocation failed");
        return;
    }
    if (xTaskCreate(oled_task, "control_oled", OLED_TASK_STACK, NULL,
                    OLED_TASK_PRIORITY, NULL) != pdPASS) {
        vQueueDelete(s_display_queue);
        s_display_queue = NULL;
        ESP_LOGW(TAG, "OLED task allocation failed");
    }
}

static void display_publish(const control_tx_t *s, control_event_t last,
                            feedback_status_t status, bool running)
{
    if (!s_display_queue) return;
    const display_state_t snapshot = {
        .tx = *s, .last = last, .status = status, .ppm_running = running,
        .pedal = pedal_get_status(),
    };
    (void)xQueueOverwrite(s_display_queue, &snapshot);
}

void app_main(void)
{
    ESP_LOGI(TAG, "CAKSA Control V0.3.6 OLED + BUZZER BENCH; keep RF and actuators disabled");

    buzzer_state_t buzzer = {0};
    buzzer_init(&buzzer);
    display_init();
    control_tx_t s;
    control_tx_init(&s, now_ms());
    control_event_t last_event = {CMD_NONE, 0};
    feedback_status_t feedback = FEEDBACK_WAIT;
    display_publish(&s, last_event, feedback, false);

    const pedal_config_t pedal_cfg = {
        .gpio_left = PIN_PEDAL_LEFT,
        .gpio_right = PIN_PEDAL_RIGHT,
        .active_low = PEDAL_ACTIVE_LOW,
        .debounce_ms = PEDAL_DEBOUNCE_MS,
        .tap_window_ms = PEDAL_TAP_WINDOW_MS,
        .hold_ms = PEDAL_HOLD_MS,
        .both_window_ms = PEDAL_BOTH_WINDOW_MS
    };

    esp_err_t err = pedal_begin_cfg(&pedal_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Pedal init: %s", esp_err_to_name(err));
        display_publish(&s, last_event, FEEDBACK_PEDAL_FAULT, false);
        buzzer_stop(&buzzer);
        return;
    }

    const ppm_config_t ppm_cfg = {
        .gpio = PIN_PPM_OUT,
        .num_channels = PPM_COUNT_CHANNELS,
        .frame_us = CONTROL_PPM_FRAME_US,
        .pulse_us = CONTROL_PPM_PULSE_US,
        .invert = CONTROL_PPM_INVERT,
        .init_us = s.ch,
        .update_timeout_ms = CONTROL_REFRESH_TIMEOUT_MS
    };

    err = ppm_init(&ppm_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "PPM init: %s", esp_err_to_name(err));
        display_publish(&s, last_event, FEEDBACK_PPM_FAULT, false);
        buzzer_stop(&buzzer);
        return;
    }

    control_tx_init(&s, now_ms());
    ESP_LOGI(TAG, "GPIO%d, 6 channels, frame=%u us pulse=%u us",
             PIN_PPM_OUT, CONTROL_PPM_FRAME_US, CONTROL_PPM_PULSE_US);
    log_channels(&s);
    display_publish(&s, last_event, feedback, true);

    uint64_t last = now_ms();
    if (ppm_is_running()) {
        buzzer_startup(&buzzer, last);
    }
    TickType_t period = pdMS_TO_TICKS(CONTROL_LOOP_MS);
    if (!period) {
        period = 1;
    }

    for (;;) {
        if (!ppm_is_running()) {
            buzzer_stop(&buzzer);
            display_publish(&s, last_event, FEEDBACK_PPM_FAULT, false);
            ESP_LOGE(TAG, "PPM stopped; reboot required after checking fault");
            return;
        }

        uint64_t now = now_ms();
        bool changed = control_tx_step(&s, now);
        bool feedback_changed = false;
        bool accepted = false;
        pedal_event_t raw;
        const pedal_status_t before = pedal_get_status();

        if (pedal_poll(&raw)) {
            control_event_t e = control_decode(raw);
            feedback_changed = true;
            if (e.cmd == CMD_NONE) {
                feedback = FEEDBACK_INVALID;
                ESP_LOGW(TAG, "Ignored gesture");
            } else if (control_tx_submit(&s, e, now)) {
                changed = true;
                accepted = true;
                last_event = e;
                feedback = FEEDBACK_ACCEPTED;
                ESP_LOGI(TAG, "CMD=%u %s count=%u",
                         (unsigned)e.cmd, names[e.cmd], (unsigned)e.count);
            } else {
                feedback = FEEDBACK_BUSY;
                ESP_LOGW(TAG, "Busy/startup: event discarded (no queue)");
            }
        }

        ppm_set_all(s.ch, PPM_COUNT_CHANNELS);

        if (accepted) {
            buzzer_start(&buzzer, last_event, now);
        }
        buzzer_step(&buzzer, now);
        if (changed || feedback_changed ||
            pedal_status_changed(before, pedal_get_status())) {
            display_publish(&s, last_event, feedback, true);
        }

        if (changed || now - last >= CONTROL_LOG_MS) {
            log_channels(&s);
            last = now;
        }

        vTaskDelay(period);
    }
}
