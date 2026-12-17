#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "msp_reader.h"

#define DRONE_ACTUATORS_ENABLED     true
#define DRONE_UNIT_ID               1
#define DRONE_SELECT_CHANNEL        8
#define DRONE_1_SELECT_US           2000
#define DRONE_2_SELECT_US           1500
#define DRONE_3_SELECT_US           1000
#define MSP_UART_NUM                UART_NUM_1
#define PIN_MSP_TX                  6
#define PIN_MSP_RX                  5
#define MSP_FRESH_TIMEOUT_MS        150
#define CH9_RUN_US                  1000
#define CH5_DISARM_MAX_US           1300
#define CH5_ARM_MIN_US              1700
#define CH_TOL_US                   100
#define CH13_TOL_US                 50
#define CH13_IDLE_TOL_US            49
#define BATCH_LATCH_MS              60
#define SLOT_COUNT                  6
#define SERVO_STARTUP_GAP_MS        250
#define LASER_ENABLED               false
#define PIN_LASER                   (-1)
#define LASER_ACTIVE_LEVEL          1
#define LASER_ALT_MIN_CM            0
#define LASER_ALT_MAX_CM            0
#define LASER_BLINK_MS              250
#define LASER_ALT_FRESH_MS          150
#define SERVO_PWM_HZ                50
#define SERVO_PWM_BITS              14
#define SERVO_MIN_US                450
#define SERVO_MAX_US                2500
#define DOCK_SETTLE_MS              100
#define MOTOR_PULL_MS               4669
#define PICK_CLOSE_MARGIN_MS        1000
#define PICK_CLOSE_SETTLE_MS        250
#define PICK_CLOSE_WAIT_MS          (DOCK_SETTLE_MS + MOTOR_PULL_MS + PICK_CLOSE_MARGIN_MS)
#define DROP_HOLD_MS                1000
#define DRONE_LOOP_MS               5
#define LOG_INTERVAL_MS             500
#define DRONE_TASK_STACK            4096
#define DRONE_TASK_PRIORITY         5

static const char *TAG = "drone";
static const int servo_pins[SLOT_COUNT] = {0, 21, 20, 10, 3, 1};

typedef struct {
    uint16_t open_us;
    uint16_t close_us;
    uint16_t drop_us;
} servo_cal_t;

static const servo_cal_t servo_cal[SLOT_COUNT] = {
    {1850, 1200, 2400},
    {1050,  450, 1725},
    {1250,  500, 1800},
    {1200,  540, 1825},
    {1275,  675, 1950},
    {1300,  580, 1925}
};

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

typedef enum { SERVO_CLOSE, SERVO_OPEN, SERVO_DROP } servo_pose_t;
typedef enum { DRONE_IDLE, DRONE_PICK_WAIT, DRONE_PICK_SETTLE, DRONE_DROP_WAIT, DRONE_STARTUP } drone_phase_t;

typedef struct {
    drone_phase_t phase;
    uint8_t next_slot;
    uint8_t dropping_slot;
    uint8_t pick_mask;
    bool slot_occupied[SLOT_COUNT];
    int64_t due_ms;
    bool fault;
    bool outputs_active;
    uint8_t startup_next;
    uint32_t received, accepted, rejected, completed, aborted, skipped, resets;
} drone_state_t;

static bool pwm_ready[SLOT_COUNT];
static bool pose_known[SLOT_COUNT];
static servo_pose_t poses[SLOT_COUNT];
static bool laser_ready;

static int64_t now_ms(void)
{
    return esp_timer_get_time() / 1000LL;
}

static esp_err_t servo_write(unsigned slot, servo_pose_t pose)
{
    if (slot >= SLOT_COUNT) return ESP_ERR_INVALID_ARG;
    const servo_cal_t *cal = &servo_cal[slot];
    uint16_t us = pose == SERVO_OPEN ? cal->open_us :
                  pose == SERVO_DROP ? cal->drop_us : cal->close_us;
    if (us < SERVO_MIN_US || us > SERVO_MAX_US) return ESP_ERR_INVALID_ARG;
    if (!DRONE_ACTUATORS_ENABLED) { poses[slot] = pose; pose_known[slot] = true; return ESP_OK; }
    if (!pwm_ready[slot]) return ESP_ERR_INVALID_STATE;
    uint32_t duty = (uint32_t)(((uint64_t)us * (1U << SERVO_PWM_BITS) + 10000U) / 20000U);
    esp_err_t err = ledc_set_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)slot, duty);
    if (err == ESP_OK) err = ledc_update_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)slot);
    if (err == ESP_OK) { poses[slot] = pose; pose_known[slot] = true; }
    return err;
}

static bool pwm_off(void)
{
    bool ok = true;
    for (unsigned i = 0; i < SLOT_COUNT; ++i) {
        pose_known[i] = false;
        if (DRONE_ACTUATORS_ENABLED && pwm_ready[i]) {
            esp_err_t err = ledc_stop(LEDC_LOW_SPEED_MODE, (ledc_channel_t)i, 0);
            if (err != ESP_OK) {
                ok = false;
                ESP_LOGE(TAG, "PWM OFF failed slot=%u: %s", i + 1U, esp_err_to_name(err));
            }
        }
    }
    return ok;
}

/* STOP cancels motion; do not send a CLOSE pulse before disabling PWM. */
static void emergency_stop(drone_state_t *s, const char *reason)
{
    bool active = s->outputs_active || s->phase != DRONE_IDLE;
    if (s->phase != DRONE_IDLE && s->phase != DRONE_STARTUP) ++s->aborted;
    s->phase = DRONE_IDLE;
    s->due_ms = 0;
    s->pick_mask = 0;
    s->startup_next = 0;
    s->outputs_active = false;
    if (!pwm_off()) {
        s->fault = true;
        ESP_LOGE(TAG, "FAILSAFE PWM OFF error; isolate actuator power");
    } else if (active) {
        ESP_LOGW(TAG, "FAILSAFE: 6 SERVO PWM OFF (%s)", reason);
    }
}

static bool servo_mask(drone_state_t *s, uint8_t mask, servo_pose_t pose)
{
    for (unsigned i = 0; i < SLOT_COUNT; ++i) {
        if ((mask & (1U << i)) == 0) continue;
        esp_err_t err = servo_write(i, pose);
        if (err != ESP_OK) {
            s->fault = true;
            pwm_off();
            s->outputs_active = false;
            ESP_LOGE(TAG, "Servo %u failed: %s", i + 1U, esp_err_to_name(err));
            return false;
        }
    }
    s->outputs_active = true;
    return true;
}

static uint8_t plan_pick_mask(const drone_state_t *s, uint8_t count)
{
    uint8_t mask = 0;
    uint8_t planned = 0;
    for (uint8_t step = 0; step < SLOT_COUNT && planned < count; ++step) {
        uint8_t slot = (uint8_t)((s->next_slot + step) % SLOT_COUNT);
        if (!s->slot_occupied[slot]) {
            mask |= (uint8_t)(1U << slot);
            ++planned;
        }
    }
    return mask;
}

static void safe_close(drone_state_t *s, const char *reason)
{
    if (s->phase == DRONE_STARTUP) return;
    bool busy = s->phase != DRONE_IDLE;
    if (busy) ++s->aborted;
    s->phase = DRONE_IDLE;
    s->pick_mask = 0;
    s->startup_next = 0;
    if (!s->fault) {
        for (unsigned i = 0; i < SLOT_COUNT; ++i) {
            if (pose_known[i] && poses[i] != SERVO_CLOSE &&
                servo_write(i, SERVO_CLOSE) != ESP_OK) {
                s->fault = true;
                pwm_off();
                s->outputs_active = false;
                break;
            }
        }
    }
    if (busy) ESP_LOGW(TAG, "SAFE CLOSE: %s", reason);
}

static void startup_step(drone_state_t *s, int64_t now)
{
    if (s->fault || s->outputs_active) return;
    if (s->phase == DRONE_IDLE) {
        ESP_LOGI(TAG, "SERVO STARTUP: fresh MSP, CH9 RUN, CH5 DISARM, commands idle");
        s->phase = DRONE_STARTUP;
        s->startup_next = 0;
        s->due_ms = now;
    }
    if (s->phase != DRONE_STARTUP || now < s->due_ms) return;
    if (s->startup_next == SLOT_COUNT) {
        s->outputs_active = true;
        s->phase = DRONE_IDLE;
        ESP_LOGI(TAG, "SERVO STARTUP DONE; CLOSE commands issued");
        return;
    }
    unsigned i = s->startup_next;
    if (servo_write(i, SERVO_CLOSE) != ESP_OK) {
        s->fault = true;
        s->phase = DRONE_IDLE;
        pwm_off();
        ESP_LOGE(TAG, "SERVO STARTUP FAILED slot=%u", i + 1U);
        return;
    }
    ++s->startup_next;
    s->due_ms = now + SERVO_STARTUP_GAP_MS;
    ESP_LOGI(TAG, "SERVO STARTUP slot=%u CLOSE %u us", i + 1U, (unsigned)servo_cal[i].close_us);
}

/* Recovery is allowed only on the ground with idle command channels.
 * Never resume an interrupted pick/drop or start PWM while armed. */
static bool service_output_permission(drone_state_t *s, edge_state_t *edge,
                                      const uint16_t *ch, bool run,
                                      bool disarmed, int64_t now)
{
    if (!run || s->fault) {
        if (s->outputs_active || s->phase != DRONE_IDLE || s->fault)
            emergency_stop(s, "MSP/CH5/CH9 STOP or servo fault");
        *edge = (edge_state_t){0};
        return false;
    }
    if (!s->outputs_active) {
        *edge = (edge_state_t){0};
        if (!disarmed || !edge_idle(ch)) {
            if (s->phase == DRONE_STARTUP)
                emergency_stop(s, "startup permission lost");
            return false;
        }
        startup_step(s, now);
        return false; /* Only process new commands on a later iteration. */
    }
    return true;
}

static void reset_drone(drone_state_t *s)
{
    safe_close(s, "CMD6");
    s->next_slot = 0;
    memset(s->slot_occupied, 0, sizeof(s->slot_occupied));
    ++s->resets;
    ESP_LOGI(TAG, "CMD6 RESET: next_slot=1, occupied cleared; hardware faults require reboot");
}

static void accept_command(drone_state_t *s, command_t cmd, bool armed, int64_t now)
{
    ++s->received;
    if (!cmd.count || cmd.count > SLOT_COUNT || s->fault || !s->outputs_active) {
        ++s->rejected;
        ESP_LOGW(TAG, "CMD%u rejected: invalid count or servo fault", (unsigned)cmd.cmd);
        return;
    }
    if (s->phase != DRONE_IDLE) {
        ++s->rejected;
        ESP_LOGW(TAG, "CMD%u rejected: busy", (unsigned)cmd.cmd);
        return;
    }
    if (!armed) {
        uint8_t mask = plan_pick_mask(s, cmd.count);
        if (mask == 0) {
            ++s->rejected;
            ESP_LOGW(TAG, "CMD%u rejected: all 6 slots already occupied", (unsigned)cmd.cmd);
            return;
        }
        if (!servo_mask(s, mask, SERVO_OPEN)) { ++s->rejected; return; }
        ++s->accepted;
        s->pick_mask = mask;
        s->phase = DRONE_PICK_WAIT;
        s->due_ms = now + PICK_CLOSE_WAIT_MS;
        ESP_LOGI(TAG, "CMD%u PICK: open mask=0x%02X (requested=%u); close in %u ms [%s]",
                 (unsigned)cmd.cmd, (unsigned)mask, (unsigned)cmd.count, PICK_CLOSE_WAIT_MS,
                 DRONE_ACTUATORS_ENABLED ? "BENCH" : "DRY RUN");
        return;
    }
    if (cmd.cmd == 7 || cmd.cmd == 8) {
        ++s->accepted;
        ++s->completed;
        s->skipped += cmd.count;
        s->next_slot = (uint8_t)((s->next_slot + cmd.count) % SLOT_COUNT);
        ESP_LOGI(TAG, "CMD%u SKIP %u: next_slot=%u", (unsigned)cmd.cmd,
                 (unsigned)cmd.count, (unsigned)s->next_slot + 1U);
        return;
    }
    if (cmd.cmd != 1 && cmd.cmd != 2) {
        ++s->rejected;
        ESP_LOGI(TAG, "CMD%u ignored in armed phase", (unsigned)cmd.cmd);
        return;
    }
    unsigned slot = s->next_slot;
    esp_err_t err = servo_write(slot, SERVO_DROP);
    if (err != ESP_OK) {
        s->fault = true;
        pwm_off();
        s->outputs_active = false;
        ++s->rejected;
        ESP_LOGE(TAG, "DROP servo failed: %s", esp_err_to_name(err));
        return;
    }
    ++s->accepted;
    s->slot_occupied[slot] = false;
    s->dropping_slot = (uint8_t)slot;
    s->next_slot = (uint8_t)((slot + 1U) % SLOT_COUNT);
    s->phase = DRONE_DROP_WAIT;
    s->due_ms = now + DROP_HOLD_MS;
    ESP_LOGI(TAG, "CMD%u DROP slot=%u, next=%u [%s]", (unsigned)cmd.cmd,
             slot + 1U, (unsigned)s->next_slot + 1U,
             DRONE_ACTUATORS_ENABLED ? "BENCH" : "DRY RUN");
}

static void step_servo(drone_state_t *s, int64_t now)
{
    if (s->phase == DRONE_IDLE || s->phase == DRONE_STARTUP || now < s->due_ms) return;
    if (s->phase == DRONE_PICK_WAIT) {
        uint8_t mask = s->pick_mask;
        if (!servo_mask(s, mask, SERVO_CLOSE)) {
            s->pick_mask = 0;
            s->phase = DRONE_IDLE;
            return;
        }
        for (unsigned i = 0; i < SLOT_COUNT; ++i) {
            if (mask & (1U << i)) s->slot_occupied[i] = true;
        }
        s->pick_mask = 0;
        s->phase = DRONE_PICK_SETTLE;
        s->due_ms = now + PICK_CLOSE_SETTLE_MS;
        ESP_LOGI(TAG, "PICK CLOSE mask=0x%02X: no arrival confirmation", (unsigned)mask);
    } else if (s->phase == DRONE_PICK_SETTLE) {
        s->phase = DRONE_IDLE;
        ++s->completed;
        ESP_LOGI(TAG, "PICK CYCLE IDLE");
    } else if (s->phase == DRONE_DROP_WAIT) {
        esp_err_t err = servo_write(s->dropping_slot, SERVO_CLOSE);
        if (err != ESP_OK) {
            s->fault = true;
            pwm_off();
            s->outputs_active = false;
            ESP_LOGE(TAG, "DROP return failed: %s", esp_err_to_name(err));
        } else {
            ++s->completed;
            ESP_LOGI(TAG, "DROP CLOSE slot=%u", (unsigned)s->dropping_slot + 1U);
        }
        s->phase = DRONE_IDLE;
    }
}

static esp_err_t servo_init(void)
{
    if (!DRONE_ACTUATORS_ENABLED) return ESP_OK;
    for (unsigned i = 0; i < SLOT_COUNT; ++i) {
        if (!GPIO_IS_VALID_OUTPUT_GPIO(servo_pins[i]) ||
            servo_pins[i] == PIN_MSP_RX || servo_pins[i] == PIN_MSP_TX) return ESP_ERR_INVALID_ARG;
        for (unsigned j = 0; j < i; ++j) {
            if (servo_pins[i] == servo_pins[j]) return ESP_ERR_INVALID_ARG;
        }
        esp_err_t err = gpio_set_level(servo_pins[i], 0);
        if (err == ESP_OK) err = gpio_set_direction(servo_pins[i], GPIO_MODE_OUTPUT);
        if (err != ESP_OK) return err;
    }
    ledc_timer_config_t timer = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_14_BIT,
        .timer_num = LEDC_TIMER_0,
        .freq_hz = SERVO_PWM_HZ,
        .clk_cfg = LEDC_AUTO_CLK
    };
    esp_err_t err = ledc_timer_config(&timer);
    if (err != ESP_OK) return err;
    for (unsigned i = 0; i < SLOT_COUNT; ++i) {
        ledc_channel_config_t channel = {
            .gpio_num = servo_pins[i],
            .speed_mode = LEDC_LOW_SPEED_MODE,
            .channel = (ledc_channel_t)i,
            .intr_type = LEDC_INTR_DISABLE,
            .timer_sel = LEDC_TIMER_0,
            .duty = 0,
            .hpoint = 0
        };
        err = ledc_channel_config(&channel);
        if (err != ESP_OK) {
            pwm_off();
            return err;
        }
        pwm_ready[i] = true;
    }
    return ESP_OK;
}

static uint8_t selected_drone(uint16_t us)
{
    if (near_us(us, DRONE_1_SELECT_US, CH_TOL_US)) return 1;
    if (near_us(us, DRONE_2_SELECT_US, CH_TOL_US)) return 2;
    if (near_us(us, DRONE_3_SELECT_US, CH_TOL_US)) return 3;
    return 0;
}

static const char *pose_label(unsigned i)
{
    if (!pose_known[i]) return "OFF";
    return poses[i] == SERVO_OPEN ? "OPEN" : poses[i] == SERVO_DROP ? "DROP" : "CLOSE";
}

static const char *phase_label(drone_phase_t phase)
{
    switch (phase) {
    case DRONE_IDLE: return "IDLE";
    case DRONE_PICK_WAIT: return "PICK OPEN";
    case DRONE_PICK_SETTLE: return "PICK CLOSE";
    case DRONE_DROP_WAIT: return "DROP";
    case DRONE_STARTUP: return "STARTUP";
    default: return "UNKNOWN";
    }
}

static void print_status(const drone_state_t *s, int64_t now)
{
    int64_t left = s->phase != DRONE_IDLE && s->due_ms > now ? s->due_ms - now : 0;
    ESP_LOGI(TAG, "SERVO CMD [%s %s %s %s %s %s] occ=[%u%u%u%u%u%u] phase=%s timer=%lldms next=%u fault=%u RX=%lu OK=%lu REJECT=%lu DONE=%lu ABORT=%lu SKIP=%lu RESET=%lu",
             pose_label(0), pose_label(1), pose_label(2), pose_label(3), pose_label(4), pose_label(5),
             (unsigned)s->slot_occupied[0], (unsigned)s->slot_occupied[1], (unsigned)s->slot_occupied[2],
             (unsigned)s->slot_occupied[3], (unsigned)s->slot_occupied[4], (unsigned)s->slot_occupied[5],
             phase_label(s->phase), (long long)left, (unsigned)s->next_slot + 1U, (unsigned)s->fault,
             (unsigned long)s->received, (unsigned long)s->accepted, (unsigned long)s->rejected,
             (unsigned long)s->completed, (unsigned long)s->aborted, (unsigned long)s->skipped, (unsigned long)s->resets);
}

static void laser_init(void)
{
    if (!LASER_ENABLED || !DRONE_ACTUATORS_ENABLED) return;
    int pin = PIN_LASER;
    if (!GPIO_IS_VALID_OUTPUT_GPIO(pin) || pin == PIN_MSP_TX || pin == PIN_MSP_RX ||
        LASER_ALT_MIN_CM <= 0 || LASER_ALT_MAX_CM <= LASER_ALT_MIN_CM || LASER_BLINK_MS <= 0) {
        ESP_LOGW(TAG, "Laser disabled: confirm GPIO, polarity and altitude range");
        return;
    }
    for (unsigned i = 0; i < SLOT_COUNT; ++i) {
        if (pin == servo_pins[i]) { ESP_LOGW(TAG, "Laser pin conflict"); return; }
    }
    if (gpio_set_level(pin, !LASER_ACTIVE_LEVEL) == ESP_OK && gpio_set_direction(pin, GPIO_MODE_OUTPUT) == ESP_OK) laser_ready = true;
}

static void laser_step(bool permit, int64_t now)
{
    if (!laser_ready) return;
    int32_t alt;
    bool valid = msp_get_altitude_snapshot(&alt, LASER_ALT_FRESH_MS);
    bool on = permit && valid;
    if (on && alt >= LASER_ALT_MIN_CM && alt <= LASER_ALT_MAX_CM) on = (now / LASER_BLINK_MS) % 2 == 0;
    (void)gpio_set_level(PIN_LASER, on ? LASER_ACTIVE_LEVEL : !LASER_ACTIVE_LEVEL);
}

static void drone_task(void *arg)
{
    (void)arg;
    drone_state_t s = {0};
    edge_state_t edge = {0};
    bool prev_run = false;
    bool prev_selected = false;
    bool prev_armed = false;
    int64_t last_log = 0;
    while (true) {
        int64_t now = now_ms();
        uint16_t ch[MSP_MAX_CHANNELS];
        bool fresh = msp_get_snapshot(ch, MSP_FRESH_TIMEOUT_MS);
        bool armed = fresh && ch[4] >= CH5_ARM_MIN_US && ch[4] <= 2100;
        bool disarmed = fresh && ch[4] >= 900 && ch[4] <= CH5_DISARM_MAX_US;
        bool run = fresh && (armed || disarmed) && near_us(ch[8], CH9_RUN_US, CH_TOL_US);
        uint8_t selected = fresh ? selected_drone(ch[DRONE_SELECT_CHANNEL - 1]) : 0;
        bool mine = run && selected == DRONE_UNIT_ID;
        if (service_output_permission(&s, &edge, ch, run, disarmed, now)) {
            bool context_change = !prev_run || mine != prev_selected || armed != prev_armed;
            if (context_change) {
                if (prev_selected) safe_close(&s, "CONTEXT CHANGE");
                edge = (edge_state_t){0};
            }
            command_t cmd = poll_command(&edge, ch, mine && !context_change, now);
            if (cmd.cmd == 6) reset_drone(&s);
            else if (cmd.cmd && mine) accept_command(&s, cmd, armed, now);
            if (mine && !s.fault) step_servo(&s, now);
        }
        laser_step(mine && armed && s.outputs_active && !s.fault, now);
        if (now - last_log >= LOG_INTERVAL_MS) {
            last_log = now;
            if (fresh) {
                ESP_LOGI(TAG, "MSP OK selected=%u my_id=%u armed_switch=%u run=%u state=%u next=%u alt=%ldcm ch7=%u ch8=%u ch9=%u ch10=%u ch11=%u ch12=%u ch13=%u ch14=%u",
                         (unsigned)selected, DRONE_UNIT_ID, (unsigned)armed, (unsigned)run,
                         (unsigned)s.phase, (unsigned)s.next_slot + 1U, (long)msp_get_altitude_cm(),
                         (unsigned)ch[6], (unsigned)ch[7], (unsigned)ch[8], (unsigned)ch[9], (unsigned)ch[10], (unsigned)ch[11],
                         (unsigned)ch[12], (unsigned)ch[13]);
            } else ESP_LOGW(TAG, "MSP stale or incomplete RC data");
            print_status(&s, now);
        }
        prev_run = run;
        prev_selected = mine;
        prev_armed = armed;
        TickType_t delay = pdMS_TO_TICKS(DRONE_LOOP_MS);
        vTaskDelay(delay ? delay : 1);
    }
}

void app_main(void)
{
    if (DRONE_UNIT_ID < 1 || DRONE_UNIT_ID > 3) {
        ESP_LOGE(TAG, "Invalid drone ID");
        return;
    }
    esp_err_t err = servo_init();
    if (err != ESP_OK) {
        pwm_off();
        ESP_LOGE(TAG, "Servo init failed: %s", esp_err_to_name(err));
        return;
    }
    if (!pwm_off()) {
        ESP_LOGE(TAG, "Initial PWM OFF failed; isolate actuator power");
        return;
    }
    laser_init();
    msp_config_t cfg = {
        .uart_num = MSP_UART_NUM,
        .tx_pin = PIN_MSP_TX,
        .rx_pin = PIN_MSP_RX,
        .baud = MSP_DEFAULT_BAUD,
        .arm_channel = 5,
        .arm_threshold_us = CH5_ARM_MIN_US
    };
    err = msp_init(&cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "MSP init failed: %s; PWM remains OFF, RC commands disabled", esp_err_to_name(err));
    }
    if (xTaskCreate(drone_task, "drone", DRONE_TASK_STACK, NULL, DRONE_TASK_PRIORITY, NULL) != pdPASS) {
        pwm_off();
        ESP_LOGE(TAG, "Task creation failed");
        return;
    }
    ESP_LOGI(TAG, "Drone V1.4 SEQUENTIAL-OPEN ID=%u OLD ESP32-C3; %s; laser=%s",
             DRONE_UNIT_ID, DRONE_ACTUATORS_ENABLED ? "BENCH ACTUATORS" : "DRY RUN", laser_ready ? "configured" : "disabled");
}