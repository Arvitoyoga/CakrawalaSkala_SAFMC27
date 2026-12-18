#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "elrs_rx.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#define PANTRY_RX_WIRING_CONFIRMED   true
#define PANTRY_ACTUATORS_ENABLED     true
#define PANTRY_RED_ODD               false
#define PIN_ELRS_RX                  5
#define ELRS_UART_NUM                UART_NUM_1
#define PIN_SR_LATCH                 0
#define PIN_SR_CLK                   3
#define PIN_SR_DATA                  10
#define PIN_EN_MOTOR                 1
#define PIN_DOCK_SERVO               20
#define PIN_DOCK_SWITCH              21
#define PIN_MANUAL_BUTTON            9
#define BUTTON_DEBOUNCE_MS           30
#define UNDOCK_GREEN_DELAY_MS        10000
#define CONSOLE_POLL_MS              20
#define CONSOLE_QUEUE_DEPTH          8
#define CAL_MIN_US                   2000
#define CAL_MAX_US                   2300
#define CH5_DISARM_MAX_US            1300
#define DOCK_ACTIVE_LEVEL            0
#define DOCK_DEBOUNCE_MS             30
#define SR_EDGE_DELAY_US             5
#define DOCK_SERVO_GREEN_US          2300
#define DOCK_SERVO_RED_US            2000
#define SERVO_PWM_HZ                 50
#define SERVO_PWM_BITS               13
#define DOCK_SETTLE_MS               100
#define MOTOR_BACKUP_MS              100
#define MOTOR_PULL_MS                (4669 + MOTOR_BACKUP_MS)
#define MOTOR_BACKUP_MARGIN_MS       500
#define PICK_CLOSE_MARGIN_MS         1000
#define PICK_CLOSE_SETTLE_MS         250
#define PICK_CYCLE_MS                (DOCK_SETTLE_MS + MOTOR_PULL_MS + PICK_CLOSE_MARGIN_MS + PICK_CLOSE_SETTLE_MS)
#define LINK_TIMEOUT_MS              150
#define CH9_RUN_US                   1000
#define CH_TOL_US                    100
#define CH13_TOL_US                  50
#define CH13_IDLE_TOL_US             49
#define BATCH_LATCH_MS               60
#define PRS_LOOP_MS                  5
#define LOG_INTERVAL_MS              500
#define PRS_TASK_STACK               4096
#define PRS_TASK_PRIORITY            5

static const char *TAG = "prs_pantry";
static const uint8_t motor_bit[12] = {14, 8, 5, 4, 7, 6, 1, 2, 0, 3, 9, 10};

typedef struct {
    uint8_t cmd;
    uint8_t count;
} command_t;

typedef struct {
    bool ready;
    bool armed[4];
    uint8_t batch_cmd;
    int64_t batch_due;
} edge_state_t;

static bool near_us(uint16_t value, uint16_t target, unsigned tolerance)
{
    return (unsigned)abs((int)value - (int)target) <= tolerance;
}

static uint8_t decode_ch13(uint16_t value)
{
    for (uint8_t n = 1; n <= 6; ++n) {
        if (near_us(value, (uint16_t)(1000 + 200 * (n - 1)), CH13_TOL_US)) {
            return n;
        }
    }
    return 0;
}

static bool edge_idle(const uint16_t *ch)
{
    return near_us(ch[9], 1500, CH_TOL_US) &&
           near_us(ch[10], 1500, CH_TOL_US) &&
           near_us(ch[11], 1500, CH_TOL_US) &&
           near_us(ch[12], 1500, CH13_IDLE_TOL_US) &&
           near_us(ch[13], 1000, CH_TOL_US);
}

static command_t poll_command(edge_state_t *s, const uint16_t *ch,
                              bool eligible, int64_t now)
{
    command_t none = {0};
    if (!s->ready) {
        if (edge_idle(ch)) {
            s->ready = true;
            for (unsigned i = 0; i < 4; ++i) s->armed[i] = true;
        }
        return none;
    }

    const uint16_t idle[4] = {1500, 1500, 1500, 1000};
    const uint8_t low[4] = {1, 3, 7, 0};
    const uint8_t high[4] = {2, 4, 8, 0};
    uint8_t new_cmd = 0;
    unsigned edges = 0;
    bool reset = false;

    for (unsigned i = 0; i < 4; ++i) {
        uint16_t v = ch[9 + (i == 3 ? 4 : i)];
        if (near_us(v, idle[i], CH_TOL_US)) {
            s->armed[i] = true;
            continue;
        }
        if (!s->armed[i]) continue;
        if (i == 3) {
            if (near_us(v, 1500, CH_TOL_US)) {
                s->armed[i] = false;
                reset = true;
            }
        } else {
            uint8_t c = near_us(v, 1000, CH_TOL_US) ? low[i] :
                        near_us(v, 2000, CH_TOL_US) ? high[i] : 0;
            if (c) {
                s->armed[i] = false;
                ++edges;
                new_cmd = c;
            }
        }
    }

    if (reset) {
        s->batch_cmd = 0;
        return (command_t){6, 0};
    }
    if (!eligible) {
        s->batch_cmd = 0;
        return none;
    }
    if (edges > 1 || (edges && s->batch_cmd)) {
        s->batch_cmd = 0;
        return none;
    }
    if (s->batch_cmd) {
        uint16_t expected = s->batch_cmd == 7 ? 1000 : 2000;
        if (!near_us(ch[11], expected, CH_TOL_US)) {
            s->batch_cmd = 0;
            return none;
        }
        if (now >= s->batch_due) {
            uint8_t cmd = s->batch_cmd;
            uint8_t count = decode_ch13(ch[12]);
            s->batch_cmd = 0;
            return (command_t){cmd, count};
        }
        return none;
    }
    if (new_cmd == 7 || new_cmd == 8) {
        s->batch_cmd = new_cmd;
        s->batch_due = now + BATCH_LATCH_MS;
        return none;
    }
    if (new_cmd) return (command_t){new_cmd, new_cmd <= 2 ? 1 : 6};
    return none;
}

typedef enum {
    PICK_IDLE,
    PICK_SETTLE,
    PICK_RUNNING,
    PICK_WAIT_CLOSE,
    PICK_MANUAL,
    PICK_BUTTON_TEST
} pick_phase_t;

typedef struct {
    pick_phase_t phase;
    bool used[12];
    bool recovery_required;
    uint16_t lane_mask;
    uint16_t sr_mask;
    int64_t due_ms;
    int64_t cycle_due_ms;
    bool maintenance;
    bool dock_pose_known;
    bool dock_red;
    int64_t undock_since;
    uint32_t received, accepted, rejected, completed, aborted, timeouts, manual_runs;
} pantry_state_t;

static esp_timer_handle_t normal_timer;
static esp_timer_handle_t backup_timer;
static portMUX_TYPE motor_mux = portMUX_INITIALIZER_UNLOCKED;
static bool motor_armed;
static bool motor_backup_stop;
static int64_t motor_deadline_us;
static int64_t motor_backup_us;
static bool hw_ready;

static int64_t now_ms(void)
{
    return esp_timer_get_time() / 1000LL;
}

static bool dock_raw(void)
{
    return gpio_get_level(PIN_DOCK_SWITCH) == DOCK_ACTIVE_LEVEL;
}

static bool dock_stable(int64_t now)
{
    static bool previous;
    static int64_t changed;
    bool raw = dock_raw();
    if (raw != previous) {
        previous = raw;
        changed = now;
    }
    return raw && now - changed >= DOCK_DEBOUNCE_MS;
}

static esp_err_t pin_output_low(int pin)
{
    esp_err_t err = gpio_set_level(pin, 0);
    if (err == ESP_OK) err = gpio_set_direction(pin, GPIO_MODE_OUTPUT);
    return err;
}

static esp_err_t sr_write(uint16_t value)
{
    esp_err_t err = gpio_set_level(PIN_SR_CLK, 0);
    if (err == ESP_OK) err = gpio_set_level(PIN_SR_LATCH, 0);
    esp_rom_delay_us(SR_EDGE_DELAY_US);
    for (int bit = 15; bit >= 0 && err == ESP_OK; --bit) {
        err = gpio_set_level(PIN_SR_DATA, (value >> bit) & 1U);
        esp_rom_delay_us(SR_EDGE_DELAY_US);
        if (err == ESP_OK) err = gpio_set_level(PIN_SR_CLK, 1);
        esp_rom_delay_us(SR_EDGE_DELAY_US);
        if (err == ESP_OK) err = gpio_set_level(PIN_SR_CLK, 0);
    }
    if (err == ESP_OK) err = gpio_set_level(PIN_SR_LATCH, 1);
    esp_rom_delay_us(SR_EDGE_DELAY_US);
    if (err == ESP_OK) err = gpio_set_level(PIN_SR_LATCH, 0);
    return err;
}

static esp_err_t dock_servo_us(uint32_t us)
{
    if (us < CAL_MIN_US || us > CAL_MAX_US) return ESP_ERR_INVALID_ARG;
    if (!PANTRY_ACTUATORS_ENABLED) return ESP_OK;
    uint32_t duty = (uint32_t)(((uint64_t)us * ((1U << SERVO_PWM_BITS) - 1U) + 10000U) / 20000U);
    esp_err_t err = ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, duty);
    if (err == ESP_OK) err = ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
    return err;
}

static esp_err_t dock_servo(bool red)
{
    return dock_servo_us(red ? DOCK_SERVO_RED_US : DOCK_SERVO_GREEN_US);
}

static bool ground_run(void)
{
    uint16_t ch[ELRS_MAX_CHANNELS];
    return elrs_get_snapshot(ch, LINK_TIMEOUT_MS) &&
           near_us(ch[8], CH9_RUN_US, CH_TOL_US) &&
           ch[4] >= 900 && ch[4] <= CH5_DISARM_MAX_US;
}

static void motor_timer_expired(void *arg)
{
    bool backup = arg != NULL;
    int64_t now = esp_timer_get_time();
    portENTER_CRITICAL(&motor_mux);
    if (motor_armed && now >= (backup ? motor_backup_us : motor_deadline_us)) {
        if (PANTRY_ACTUATORS_ENABLED) gpio_set_level(PIN_EN_MOTOR, 0);
        motor_backup_stop = now >= motor_backup_us;
        motor_armed = false;
    }
    portEXIT_CRITICAL(&motor_mux);
}

static void motor_off(void)
{
    portENTER_CRITICAL(&motor_mux);
    gpio_set_level(PIN_EN_MOTOR, 0);
    motor_armed = false;
    portEXIT_CRITICAL(&motor_mux);
    if (normal_timer) (void)esp_timer_stop(normal_timer);
    if (backup_timer) (void)esp_timer_stop(backup_timer);
    if (PANTRY_ACTUATORS_ENABLED && hw_ready) (void)sr_write(0);
}

/* Local unloaded motor test works with or without RF. With RF, STOP/ARM still inhibit it. */
static bool motor_start_allowed(pick_phase_t mode, bool button_link)
{
    if (!hw_ready) return false;
    if (mode == PICK_BUTTON_TEST) {
        uint16_t ch[ELRS_MAX_CHANNELS];
        bool fresh = elrs_get_snapshot(ch, LINK_TIMEOUT_MS);
        /* Do not start across a link transition, including during timer setup. */
        return fresh == button_link && gpio_get_level(PIN_MANUAL_BUTTON) == 0 &&
               (!fresh || (near_us(ch[8], CH9_RUN_US, CH_TOL_US) &&
                           ch[4] >= 900 && ch[4] <= CH5_DISARM_MAX_US));
    }
    return dock_raw() != (mode == PICK_MANUAL) && ground_run() &&
           gpio_get_level(PIN_MANUAL_BUTTON) != 0;
}

static bool motor_start_mode(uint16_t mask, pick_phase_t mode, bool button_link)
{
    if (!mask || !motor_start_allowed(mode, button_link)) return false;
    motor_off();
    if (PANTRY_ACTUATORS_ENABLED && sr_write(mask) != ESP_OK) {
        motor_off();
        return false;
    }
    int64_t start = esp_timer_get_time();
    portENTER_CRITICAL(&motor_mux);
    motor_deadline_us = start + (int64_t)MOTOR_PULL_MS * 1000LL;
    motor_backup_us = motor_deadline_us + (int64_t)MOTOR_BACKUP_MARGIN_MS * 1000LL;
    motor_backup_stop = false;
    motor_armed = true;
    portEXIT_CRITICAL(&motor_mux);
    esp_err_t err = esp_timer_start_once(backup_timer, (uint64_t)(MOTOR_PULL_MS + MOTOR_BACKUP_MARGIN_MS) * 1000ULL);
    if (err == ESP_OK) err = esp_timer_start_once(normal_timer, (uint64_t)MOTOR_PULL_MS * 1000ULL);
    if (err != ESP_OK || !motor_start_allowed(mode, button_link)) {
        motor_off();
        return false;
    }
    portENTER_CRITICAL(&motor_mux);
    bool ok = motor_armed && esp_timer_get_time() < motor_deadline_us;
    if (ok && PANTRY_ACTUATORS_ENABLED) ok = gpio_set_level(PIN_EN_MOTOR, 1) == ESP_OK;
    portEXIT_CRITICAL(&motor_mux);
    if (!ok) motor_off();
    return ok;
}

static bool motor_start(uint16_t mask)
{
    return motor_start_mode(mask, PICK_RUNNING, false);
}

static bool motor_finished(bool *backup)
{
    portENTER_CRITICAL(&motor_mux);
    int64_t now = esp_timer_get_time();
    if (motor_armed && now >= motor_deadline_us) {
        gpio_set_level(PIN_EN_MOTOR, 0);
        motor_backup_stop = now >= motor_backup_us;
        motor_armed = false;
    }
    bool finished = !motor_armed;
    *backup = motor_backup_stop;
    portEXIT_CRITICAL(&motor_mux);
    return finished;
}

static void abort_pick(pantry_state_t *s, const char *reason)
{
    bool was_running = s->phase == PICK_RUNNING || s->phase == PICK_MANUAL || s->phase == PICK_BUTTON_TEST;
    bool was_busy = s->phase != PICK_IDLE;
    motor_off();
    if (was_running) s->recovery_required = true;
    if (was_busy) ++s->aborted;
    s->dock_pose_known = false;
    s->undock_since = 0;
    s->phase = PICK_IDLE;
    s->lane_mask = 0;
    s->sr_mask = 0;
    if (PANTRY_ACTUATORS_ENABLED && hw_ready) {
        (void)ledc_stop(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, 0);
    }
    if (was_busy) ESP_LOGW(TAG, "PICK ABORT: %s; recovery=%u", reason, (unsigned)s->recovery_required);
}

static void reset_pantry(pantry_state_t *s)
{
    abort_pick(s, "CMD6");
    *s = (pantry_state_t){0};
    ESP_LOGI(TAG, "CMD6 RESET: motors OFF; stock R=6 G=6 restored; refill manually before next pick");

    /* Explicit reset is distinct from automatic return: the dock may be occupied.
     * Keep STOP, link freshness, disarm and the physical motor-test button as interlocks. */
    if (!hw_ready || !ground_run() || gpio_get_level(PIN_MANUAL_BUTTON) == 0) {
        ESP_LOGW(TAG, "CMD6: dock GREEN deferred; require fresh RUN, disarm and released GPIO9");
        return;
    }
    if (dock_servo(false) == ESP_OK) {
        s->dock_pose_known = true;
        s->dock_red = false;
        ESP_LOGI(TAG, "CMD6: dock returned GREEN");
    } else {
        abort_pick(s, "CMD6 dock GREEN failed");
        s->recovery_required = true;
        ESP_LOGW(TAG, "CMD6: dock servo error; inspect hardware before retry");
    }
}

static void accept_pick(pantry_state_t *s, command_t cmd, int64_t now)
{
    ++s->received;
    if (!cmd.count || cmd.count > 6) {
        ++s->rejected;
        ESP_LOGW(TAG, "CMD%u rejected: invalid CH13", (unsigned)cmd.cmd);
        return;
    }
    if (s->phase != PICK_IDLE || s->recovery_required || s->maintenance) {
        ++s->rejected;
        ESP_LOGW(TAG, "CMD%u rejected: busy or recovery required", (unsigned)cmd.cmd);
        return;
    }
    bool red = cmd.cmd == 2 || cmd.cmd == 4 || cmd.cmd == 8;
    unsigned parity = (red == PANTRY_RED_ODD) ? 0U : 1U;
    unsigned count = 0;
    uint16_t lanes = 0, bits = 0;
    for (unsigned slot = 0; slot < 6 && count < cmd.count; ++slot) {
        unsigned lane = 2 * slot + parity;
        if (!s->used[lane]) {
            lanes |= (uint16_t)(1U << lane);
            bits |= (uint16_t)(1U << motor_bit[lane]);
            ++count;
        }
    }
    if (!count) {
        ++s->rejected;
        ESP_LOGW(TAG, "CMD%u rejected: no unused lane", (unsigned)cmd.cmd);
        return;
    }
    if (!dock_raw() || !ground_run() || dock_servo(red) != ESP_OK) {
        ++s->rejected;
        abort_pick(s, "DOCK/SERVO");
        return;
    }
    ++s->accepted;
    s->dock_pose_known = true;
    s->dock_red = red;
    s->lane_mask = lanes;
    s->sr_mask = bits;
    s->phase = PICK_SETTLE;
    s->due_ms = now + DOCK_SETTLE_MS;
    s->cycle_due_ms = now + PICK_CYCLE_MS;
    ESP_LOGI(TAG, "CMD%u %s requested=%u planned=%u lanes=0x%03X sr_mask=0x%04X [%s]",
             (unsigned)cmd.cmd, red ? "RED" : "GREEN", (unsigned)cmd.count,
             count, (unsigned)lanes, (unsigned)bits,
             PANTRY_ACTUATORS_ENABLED ? "BENCH" : "DRY RUN");
}

static void step_pick(pantry_state_t *s, int64_t now)
{
    if (s->phase == PICK_SETTLE && now >= s->due_ms) {
        if (!motor_start(s->sr_mask)) {
            s->recovery_required = true;
            abort_pick(s, "MOTOR START FAILED");
            return;
        }
        ESP_LOGI(TAG, "PICK OUTPUT: lanes=0x%03X sr_mask=0x%04X mode=%s",
                 (unsigned)s->lane_mask, (unsigned)s->sr_mask,
                 PANTRY_ACTUATORS_ENABLED ? "BENCH" : "DRY RUN");
        for (unsigned lane = 0; lane < 12; ++lane) {
            if (s->lane_mask & (1U << lane)) {
                s->used[lane] = true;
                ESP_LOGI(TAG, "MOTOR lane=%u bit=%u ON timer=%u ms",
                         lane + 1, (unsigned)motor_bit[lane], (unsigned)MOTOR_PULL_MS);
            }
        }
        s->phase = PICK_RUNNING;
    }
    if (s->phase == PICK_RUNNING) {
        bool backup;
        if (motor_finished(&backup)) {
            motor_off();
            if (backup) {
                ++s->timeouts;
                s->recovery_required = true;
                abort_pick(s, "BACKUP TIMER");
                return;
            }
            s->phase = PICK_WAIT_CLOSE;
            ESP_LOGI(TAG, "MOTORS OFF: timer expired; payload arrival NOT confirmed");
        } else if (PANTRY_ACTUATORS_ENABLED && hw_ready) {
            (void)sr_write(s->sr_mask);
        }
    }
    if (s->phase == PICK_WAIT_CLOSE && now >= s->cycle_due_ms) {
        s->phase = PICK_IDLE;
        s->lane_mask = 0;
        s->sr_mask = 0;
        ++s->completed;
        ESP_LOGI(TAG, "PICK CYCLE IDLE");
    }
}

static esp_err_t hardware_init(void)
{
    esp_err_t err = pin_output_low(PIN_EN_MOTOR);
    if (err != ESP_OK) return err;
    gpio_config_t dock_cfg = {
        .pin_bit_mask = (1ULL << PIN_DOCK_SWITCH) | (1ULL << PIN_MANUAL_BUTTON),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    err = gpio_config(&dock_cfg);
    if (err != ESP_OK) return err;
    if (PANTRY_ACTUATORS_ENABLED) {
        const int pins[] = {PIN_SR_LATCH, PIN_SR_CLK, PIN_SR_DATA, PIN_DOCK_SERVO};
        for (unsigned i = 0; i < sizeof(pins) / sizeof(pins[0]); ++i) {
            err = pin_output_low(pins[i]);
            if (err != ESP_OK) return err;
        }
        err = sr_write(0);
        if (err != ESP_OK) return err;
        ledc_timer_config_t pwm = {
            .speed_mode = LEDC_LOW_SPEED_MODE,
            .duty_resolution = LEDC_TIMER_13_BIT,
            .timer_num = LEDC_TIMER_0,
            .freq_hz = SERVO_PWM_HZ,
            .clk_cfg = LEDC_AUTO_CLK
        };
        err = ledc_timer_config(&pwm);
        if (err != ESP_OK) return err;
        ledc_channel_config_t servo = {
            .gpio_num = PIN_DOCK_SERVO,
            .speed_mode = LEDC_LOW_SPEED_MODE,
            .channel = LEDC_CHANNEL_0,
            .intr_type = LEDC_INTR_DISABLE,
            .timer_sel = LEDC_TIMER_0,
            .duty = 0,
            .hpoint = 0
        };
        err = ledc_channel_config(&servo);
        if (err != ESP_OK) return err;
    }
    esp_timer_create_args_t normal = {.callback = motor_timer_expired, .name = "motor_stop"};
    esp_timer_create_args_t backup = {.callback = motor_timer_expired, .arg = (void *)1, .name = "motor_backup"};
    err = esp_timer_create(&normal, &normal_timer);
    if (err == ESP_OK) err = esp_timer_create(&backup, &backup_timer);
    hw_ready = err == ESP_OK;
    return err;
}

typedef enum { CON_STATUS, CON_STOP, CON_MAINT_ON, CON_MAINT_OFF, CON_MANUAL,
               CON_GREEN, CON_RED, CON_US } console_op_t;
typedef struct { console_op_t op; unsigned us; } console_cmd_t;
static QueueHandle_t console_q;

static void console_help(void)
{
    ESP_LOGI(TAG, "status | stop | maint on | maint off | manual12 | dock green | dock red | dock us 2000..2300 | help");
}

static void parse_console(const char *line)
{
    console_cmd_t c = {0};
    if (!strcmp(line, "status") || !strcmp(line, "dock status") || !strcmp(line, "stats")) c.op = CON_STATUS;
    else if (!strcmp(line, "stop")) c.op = CON_STOP;
    else if (!strcmp(line, "maint on")) c.op = CON_MAINT_ON;
    else if (!strcmp(line, "maint off")) c.op = CON_MAINT_OFF;
    else if (!strcmp(line, "manual12")) c.op = CON_MANUAL;
    else if (!strcmp(line, "dock green")) c.op = CON_GREEN;
    else if (!strcmp(line, "dock red")) c.op = CON_RED;
    else if (!strncmp(line, "dock us ", 8)) {
        char *end;
        unsigned long us = strtoul(line + 8, &end, 10);
        if (end == line + 8 || *end || us < CAL_MIN_US || us > CAL_MAX_US) {
            ESP_LOGW(TAG, "Invalid calibration pulse");
            return;
        }
        c.op = CON_US;
        c.us = (unsigned)us;
    } else { console_help(); return; }
    BaseType_t sent = c.op == CON_STOP ? xQueueSendToFront(console_q, &c, 0) : xQueueSend(console_q, &c, 0);
    if (sent != pdPASS) ESP_LOGW(TAG, "Console queue full; use GPIO9 STOP");
}

static void console_task(void *arg)
{
    (void)arg;
    char line[64];
    size_t pos = 0;
    bool overflow = false;
    console_help();
    for (;;) {
        int c = getchar();
        if (c == EOF) {
            clearerr(stdin);
            vTaskDelay(pdMS_TO_TICKS(CONSOLE_POLL_MS));
            continue;
        }
        if (c == '\r' || c == '\n') {
            if (!overflow && pos) { line[pos] = 0; parse_console(line); }
            pos = 0;
            overflow = false;
        } else if (c == 8 || c == 127) {
            if (pos) --pos;
        } else if (c >= 32 && c <= 126) {
            if (pos < sizeof(line) - 1) line[pos++] = (char)c;
            else overflow = true;
        }
    }
}

static void print_status(const pantry_state_t *s)
{
    unsigned red = 0, green = 0;
    for (unsigned i = 0; i < 12; ++i) {
        if (!s->used[i]) {
            if (((i % 2U) == 0U) == PANTRY_RED_ODD) ++red;
            else ++green;
        }
    }
    int64_t deadline;
    portENTER_CRITICAL(&motor_mux);
    deadline = motor_deadline_us;
    portEXIT_CRITICAL(&motor_mux);
    int64_t left = s->phase == PICK_RUNNING || s->phase == PICK_MANUAL || s->phase == PICK_BUTTON_TEST ? deadline / 1000 - now_ms() : s->phase == PICK_IDLE ? 0 : (s->phase == PICK_WAIT_CLOSE ? s->cycle_due_ms : s->due_ms) - now_ms();
    ESP_LOGI(TAG, "STATUS phase=%u dock_raw=%u dock_pose=%s maint=%u recovery=%u stock R=%u G=%u lanes=0x%03X timer=%lldms PICK_RX=%lu OK=%lu REJECT=%lu DONE=%lu ABORT=%lu BACKUP=%lu MANUAL=%lu",
             (unsigned)s->phase, (unsigned)dock_raw(), s->dock_pose_known ? (s->dock_red ? "RED" : "GREEN") : "UNKNOWN", (unsigned)s->maintenance,
             (unsigned)s->recovery_required, red, green, (unsigned)s->lane_mask,
             (long long)(left > 0 ? left : 0), (unsigned long)s->received,
             (unsigned long)s->accepted, (unsigned long)s->rejected,
             (unsigned long)s->completed, (unsigned long)s->aborted,
             (unsigned long)s->timeouts, (unsigned long)s->manual_runs);
}

static void local_stop(pantry_state_t *s, const char *reason)
{
    abort_pick(s, reason);
    s->maintenance = false;
    s->recovery_required = true;
    ESP_LOGW(TAG, "LOCAL STOP: %s; inspect hardware, then CMD6", reason);
}

static bool maintenance_allowed(const pantry_state_t *s, bool ground)
{
    return ground && !dock_raw() && s->phase == PICK_IDLE &&
           gpio_get_level(PIN_MANUAL_BUTTON) != 0;
}

static void manual_start(pantry_state_t *s, bool ground)
{
    if (!s->maintenance || !maintenance_allowed(s, ground)) {
        ESP_LOGW(TAG, "MANUAL12 rejected: require maint on, empty dock, disarm, RUN");
        return;
    }
    uint16_t mask = 0;
    for (unsigned i = 0; i < 12; ++i) mask |= (uint16_t)(1U << motor_bit[i]);
    s->recovery_required = true;
    s->lane_mask = 0xFFF;
    s->sr_mask = mask;
    if (!motor_start_mode(mask, PICK_MANUAL, false)) { local_stop(s, "manual start failed"); return; }
    s->phase = PICK_MANUAL;
    ++s->manual_runs;
    ESP_LOGI(TAG, "MANUAL12 ON %u ms; [%s]", (unsigned)MOTOR_PULL_MS, PANTRY_ACTUATORS_ENABLED ? "BENCH" : "DRY RUN");
}

static void service_manual(pantry_state_t *s)
{
    if (s->phase != PICK_MANUAL && s->phase != PICK_BUTTON_TEST) return;
    bool backup;
    if (motor_finished(&backup)) {
        if (backup) ++s->timeouts;
        motor_off();
        s->phase = PICK_IDLE;
        s->lane_mask = s->sr_mask = 0;
        ESP_LOGW(TAG, "MANUAL12 OFF; inspect carrier; CMD6 required before pick");
    } else if (PANTRY_ACTUATORS_ENABLED && hw_ready) {
        (void)sr_write(s->sr_mask);
    }
}

/* Hold GPIO9 to test all 12 unloaded motors, online or offline. Release to stop.
 * No dock or maintenance prerequisite. With RF, RUN and disarm are required.
 * Any link transition stops the test; a new deliberate press is required. */
static void service_button(pantry_state_t *s, bool fresh, bool ground, int64_t now)
{
    static bool initialized, last, press_armed, last_fresh;
    static int64_t changed;
    bool raw = gpio_get_level(PIN_MANUAL_BUTTON) == 0;
    if (!initialized) {
        initialized = true;
        last = raw;
        last_fresh = fresh;
        changed = now;
    }
    if (raw != last) { last = raw; changed = now; }
    bool link_changed = fresh != last_fresh;
    last_fresh = fresh;
    if (link_changed) press_armed = false;

    if (s->phase == PICK_BUTTON_TEST) {
        if (!raw || link_changed || (fresh && !ground)) {
            press_armed = false;
            local_stop(s, !raw ? "GPIO9 released" : link_changed ? "RF link changed" : "CH5/CH9 STOP");
        } else service_manual(s);
    } else if (raw && s->phase != PICK_IDLE) {
        press_armed = false;
        local_stop(s, "GPIO9");
    }

    if (!raw) {
        if (now - changed >= BUTTON_DEBOUNCE_MS) press_armed = true;
        return;
    }
    if (s->phase != PICK_IDLE) { press_armed = false; return; }
    if (!press_armed || now - changed < BUTTON_DEBOUNCE_MS) return;
    press_armed = false; /* one start per press; no restart after timeout */
    if (fresh && !ground) {
        ESP_LOGW(TAG, "GPIO9 rejected: RF connected but CH5/CH9 not disarm/RUN");
        return;
    }

    uint16_t mask = 0;
    for (unsigned i = 0; i < 12; ++i) mask |= (uint16_t)(1U << motor_bit[i]);
    s->maintenance = false;
    s->recovery_required = true; /* physical carrier position is unverified */
    if (!motor_start_mode(mask, PICK_BUTTON_TEST, fresh)) {
        local_stop(s, "GPIO9 test start failed");
        return;
    }
    s->phase = PICK_BUTTON_TEST;
    s->lane_mask = 0xFFF;
    s->sr_mask = mask;
    ++s->manual_runs;
    ESP_LOGI(TAG, "GPIO9: 12 motors ON while held, max %u ms; [%s]",
             (unsigned)MOTOR_PULL_MS, PANTRY_ACTUATORS_ENABLED ? "BENCH" : "DRY RUN");
}

static void service_console(pantry_state_t *s, bool ground)
{
    console_cmd_t c;
    if (!console_q || xQueueReceive(console_q, &c, 0) != pdPASS) return;
    if (c.op == CON_STATUS) { print_status(s); return; }
    if (c.op == CON_STOP) { local_stop(s, "serial STOP"); xQueueReset(console_q); return; }
    if (c.op == CON_MAINT_OFF) {
        if (s->phase != PICK_IDLE) local_stop(s, "maintenance off");
        s->maintenance = false;
        return;
    }
    if (!maintenance_allowed(s, ground)) { ESP_LOGW(TAG, "Maintenance rejected: dock/busy/STOP"); return; }
    if (c.op == CON_MAINT_ON) { s->maintenance = true; s->undock_since = 0; ESP_LOGW(TAG, "MAINTENANCE ON: remote pick blocked"); return; }
    if (!s->maintenance) { ESP_LOGW(TAG, "Use maint on first"); return; }
    if (c.op == CON_MANUAL) { manual_start(s, ground); return; }
    uint32_t us = c.op == CON_GREEN ? DOCK_SERVO_GREEN_US : c.op == CON_RED ? DOCK_SERVO_RED_US : c.us;
    if (dock_servo_us(us) != ESP_OK) { local_stop(s, "dock calibration failed"); return; }
    s->dock_pose_known = us == DOCK_SERVO_GREEN_US || us == DOCK_SERVO_RED_US;
    s->dock_red = us == DOCK_SERVO_RED_US;
    ESP_LOGI(TAG, "Dock calibration %lu us; temporary only", (unsigned long)us);
}

/* Boot/recovery: default GREEN only when the dock is safely empty and RUN is fresh.
 * After a RED pick, keep the existing 10 s undock delay. No motor is started here. */
static void service_return(pantry_state_t *s, bool run, bool docked, int64_t now)
{
    if (!run || docked || dock_raw() || s->maintenance || s->recovery_required ||
        s->phase != PICK_IDLE || gpio_get_level(PIN_MANUAL_BUTTON) == 0 ||
        (s->dock_pose_known && !s->dock_red)) {
        s->undock_since = 0;
        return;
    }
    /* Reuse the timer: debounce an empty dock before initializing an unknown pose. */
    if (!s->undock_since) s->undock_since = now;
    bool initializing = !s->dock_pose_known;
    int64_t delay_ms = initializing ? DOCK_DEBOUNCE_MS : UNDOCK_GREEN_DELAY_MS;
    if (now - s->undock_since < delay_ms) return;

    /* Recheck fresh RUN and the raw switch immediately before issuing PWM. */
    uint16_t ch[ELRS_MAX_CHANNELS];
    if (!elrs_get_snapshot(ch, LINK_TIMEOUT_MS) ||
        !near_us(ch[8], CH9_RUN_US, CH_TOL_US) || dock_raw() ||
        gpio_get_level(PIN_MANUAL_BUTTON) == 0) {
        s->undock_since = 0;
        return;
    }
    s->undock_since = 0;
    if (dock_servo(false) == ESP_OK) {
        s->dock_pose_known = true;
        s->dock_red = false;
        ESP_LOGI(TAG, "%s", initializing ? "DOCK INIT: default GREEN" : "UNDOCK: dock returned GREEN");
    } else local_stop(s, initializing ? "dock init failed" : "dock return failed");
}

static void pantry_task(void *arg)
{
    (void)arg;
    pantry_state_t s = {0};
    edge_state_t edge = {0};
    int64_t last_log = 0;
    bool previous_dock = false;
    bool previous_ground = false;
    bool previous_run = false;
    while (true) {
        int64_t now = now_ms();
        uint16_t ch[ELRS_MAX_CHANNELS];
        bool fresh = elrs_get_snapshot(ch, LINK_TIMEOUT_MS);
        bool run = fresh && near_us(ch[8], CH9_RUN_US, CH_TOL_US);
        bool ground = run && ch[4] >= 900 && ch[4] <= CH5_DISARM_MAX_US;
        bool docked = dock_stable(now);
        /* Process the physical stop before changing RF-driven state. */
        service_button(&s, fresh, ground, now);
        if (s.phase != PICK_BUTTON_TEST) {
            if (!ground) {
                if (s.phase != PICK_IDLE || s.maintenance || (!run && previous_run)) abort_pick(&s, "LINK/CH5/CH9 STOP");
                s.maintenance = false;
            } else if (s.phase == PICK_MANUAL ? dock_raw() : (!docked && s.phase != PICK_IDLE)) {
                abort_pick(&s, "DOCK CHANGE");
            } else if (s.maintenance && dock_raw()) local_stop(&s, "DOCK in maintenance");
        }
        service_console(&s, ground);
        if (!run || s.phase == PICK_BUTTON_TEST || gpio_get_level(PIN_MANUAL_BUTTON) == 0) edge = (edge_state_t){0};
        else {
            bool eligible = ground && docked && previous_dock && previous_ground && !s.maintenance && gpio_get_level(PIN_MANUAL_BUTTON) != 0;
            command_t cmd = poll_command(&edge, ch, eligible, now);
            if (cmd.cmd == 6 && gpio_get_level(PIN_MANUAL_BUTTON) != 0) reset_pantry(&s);
            else if (cmd.cmd && eligible) accept_pick(&s, cmd, now);
            if (ground && s.phase == PICK_MANUAL) service_manual(&s);
            else if (ground && docked) step_pick(&s, now);
        }
        service_return(&s, run, docked, now);
        if (docked != previous_dock) ESP_LOGI(TAG, "DOCK %s", docked ? "PRESENT" : "EMPTY");
        previous_dock = docked;
        previous_ground = ground;
        previous_run = run;
        if (now - last_log >= LOG_INTERVAL_MS) {
            last_log = now;
            if (fresh) ESP_LOGI(TAG, "link=OK run=%u ground=%u ch7=%u ch8=%u ch9=%u ch10=%u ch11=%u ch12=%u ch13=%u ch14=%u",
                (unsigned)run, (unsigned)ground, (unsigned)ch[6], (unsigned)ch[7], (unsigned)ch[8], (unsigned)ch[9], (unsigned)ch[10], (unsigned)ch[11], (unsigned)ch[12], (unsigned)ch[13]);
            else ESP_LOGW(TAG, "ELRS stale; %s", s.phase == PICK_BUTTON_TEST ? "GPIO9 local bench" : "motors OFF");
            print_status(&s);
        }
        TickType_t delay = pdMS_TO_TICKS(PRS_LOOP_MS);
        vTaskDelay(delay ? delay : 1);
    }
}

void app_main(void)
{
    esp_err_t err = pin_output_low(PIN_EN_MOTOR);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Motor EN initialization failed");
        return;
    }
    if (!PANTRY_RX_WIRING_CONFIRMED || PIN_ELRS_RX == PIN_DOCK_SERVO ||
        PIN_ELRS_RX == PIN_DOCK_SWITCH || PIN_ELRS_RX == PIN_MANUAL_BUTTON || PIN_ELRS_RX == PIN_EN_MOTOR ||
        PIN_ELRS_RX == PIN_SR_CLK || PIN_ELRS_RX == PIN_SR_LATCH || PIN_ELRS_RX == PIN_SR_DATA ||
        !GPIO_IS_VALID_GPIO(PIN_ELRS_RX)) {
        ESP_LOGE(TAG, "Confirm RX wiring; GPIO20 is reserved for dock servo. Motors OFF");
        return;
    }
    err = hardware_init();
    if (err != ESP_OK) {
        motor_off();
        ESP_LOGE(TAG, "Hardware init failed: %s", esp_err_to_name(err));
        return;
    }
    elrs_config_t cfg = {.uart_num = ELRS_UART_NUM, .rx_pin = PIN_ELRS_RX, .baud = ELRS_DEFAULT_BAUD};
    err = elrs_init(&cfg);
    if (err != ESP_OK) {
        motor_off();
        ESP_LOGE(TAG, "ELRS init failed: %s", esp_err_to_name(err));
        return;
    }
    console_q = xQueueCreate(CONSOLE_QUEUE_DEPTH, sizeof(console_cmd_t));
    if (!console_q || xTaskCreate(console_task, "pantry_console", 3072, NULL, 3, NULL) != pdPASS) {
        ESP_LOGW(TAG, "Console unavailable; GPIO9 STOP remains");
    }
    if (xTaskCreate(pantry_task, "pantry", PRS_TASK_STACK, NULL, PRS_TASK_PRIORITY, NULL) != pdPASS) {
        motor_off();
        ESP_LOGE(TAG, "Task creation failed");
        return;
    }
    ESP_LOGI(TAG, "Pantry V1.4 ELRS FIXED MOTOR-PULL OLD PCB SHIFT REGISTER; %s",
             PANTRY_ACTUATORS_ENABLED ? "BENCH ACTUATORS" : "DRY RUN");
}