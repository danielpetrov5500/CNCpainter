#include "painter_motors.h"

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#include "sdkconfig.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_check.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "nvs.h"

enum { SHOULDER, ELBOW, WRIST, TABLE, JOINT_COUNT };
enum {
    SERVO_COUNT = 3,
    SERVO_HZ = 50,
    SERVO_DUTY_COUNTS = 1 << 14,
    SERVO_PERIOD_US = 1000000 / SERVO_HZ,
    MAX_SEGMENT_MS = 100,
    /* Operator-chosen exploration range, wider than a MG996R's roughly
     * 500-2500 working range. Motion stays within the joint bounds below. */
    PULSE_TEST_MIN_US = 0,
    PULSE_TEST_MAX_US = 10000,
    PULSE_TEST_MAX_MS = 200
};
/* Joint angles are degrees from the zero position. Toward the table is negative.
 * The wrist angle is the brush holder's angle to the table, not to the forearm:
 * the firmware turns the wrist against the shoulder and the elbow to keep it.
 * Shoulder scale from one measurement with a level: limb 1 stands 41 degrees behind zero
 * when the right servo is on 2000 us (the left then on about 1738 us). */
#define US_PER_DEGREE (416.667 / 41.0)
#define LEFT_ZERO_US 2155.0
#define ELBOW_ZERO_US 1500.0
/* Measured on the elbow with a level: 173.5 degrees between 500 and 2400 us. */
#define ELBOW_US_PER_DEGREE (1900.0 / 173.5)
#define ELBOW_DEG(us) ((ELBOW_ZERO_US - (us)) / ELBOW_US_PER_DEGREE)
#define END_MARGIN_US 25
#define SHOULDER_DEG(left_us) ((LEFT_ZERO_US - (left_us)) / US_PER_DEGREE)
/* Pulses measured on the two shoulder servos (GPIO9 left, GPIO11 right) at the
 * same arm position: full forward, zero, a middle position and full backward.
 * The right servo follows these pairs so the two do not work against each other. */
static const double shoulder_pulses[][3] = {
    { SHOULDER_DEG(2500), 2500, 1155 },
    { 0, LEFT_ZERO_US, 1500 },
    { SHOULDER_DEG(1655), 1655, 2100 },
    { SHOULDER_DEG(1195), 1195, 2500 },
};
static const double max_speed = 20.0;
/* The outputs follow the commanded path with limited speed and acceleration, so
 * the arm starts and stops gently and a late command does not make it jerk. */
static const double follow_speed = 25.0;
static const double follow_acceleration = 12.0;
/* The outputs are the average of the follower's last positions (0.3 s), which
 * rounds the start and end of every acceleration. It cannot overshoot. */
#define SMOOTH_SAMPLES 15
/* The wrist stepper is mounted so that counting its steps up tips the airbrush down. */
#define WRIST_MOTOR_SIGN (-1.0)
#define WRIST_STEPS_PER_TURN 4096
/* The wrist timer. A half step is made every 5 to 50 ticks, chosen so the steps
 * of one servo period are spread evenly: at most 500 a second, 44 degrees. */
#define WRIST_TICK_US 400
#define WRIST_FASTEST_TICKS 5
#define WRIST_TICKS_PER_PERIOD (SERVO_PERIOD_US / WRIST_TICK_US)
/* How fast a levelling correction from the operator is applied. */
static const double trim_speed = 20.0;
/* The left shoulder moved from GPIO10 to GPIO9 after GPIO10 was damaged. */
static const gpio_num_t servo_pins[] = { GPIO_NUM_9, GPIO_NUM_11, GPIO_NUM_12 };
static const gpio_num_t wrist_pins[] = { GPIO_NUM_4, GPIO_NUM_5, GPIO_NUM_6, GPIO_NUM_7 };
/* Turntable: SY35ST26 (1.8 degrees per step) on an A4988.
 * On this board GPIO35-37 also reach the unused PSRAM chip, which stays deselected. */
#define TABLE_DIR GPIO_NUM_35
#define TABLE_STEP GPIO_NUM_36
#define TABLE_ENABLE GPIO_NUM_37 /* Active low. */
/* Must match the A4988's MS1-MS3 pins: all three high is 16, all low (or open) is 1. */
#define TABLE_MICROSTEPS 1
#define TABLE_STEPS_PER_TURN (200 * TABLE_MICROSTEPS)
#define TABLE_MAX_RPM 30
/* The turntable stops by itself when the PC stops repeating the spin command. */
#define TABLE_TIMEOUT_US 5000000
static const uint8_t phases[] = { 1, 3, 2, 6, 4, 12, 8, 9 };
/* Both stay a little inside their measured ends: the shoulder's pulse pairs above,
 * the elbow's 500 us (folded back) and 2400 us (folded down toward the table).
 * painter.urdf uses the same limits. */
static const double bounds[][2] = {
    { SHOULDER_DEG(2500 - END_MARGIN_US), SHOULDER_DEG(1195 + END_MARGIN_US) },
    { ELBOW_DEG(2400 - END_MARGIN_US), ELBOW_DEG(500 + END_MARGIN_US) }, { -3600, 3600 }, { -3600, 3600 }
};
/* Where the follower is now, and how fast it is moving. */
static double position[JOINT_COUNT];
static double velocity[JOINT_COUNT];
/* The follower's recent positions and their average, which is what the motors get. */
static double recent[SMOOTH_SAMPLES][JOINT_COUNT];
static double output[JOINT_COUNT];
static unsigned recent_next;
/* The commanded path: a straight line from ramp_from to ramp_to over ramp_duration_us. */
static double ramp_from[JOINT_COUNT];
static double ramp_to[JOINT_COUNT];
static int64_t ramp_start_us;
static int64_t ramp_duration_us;
static SemaphoreHandle_t motion_lock;
static void motion_task(void *unused);
static esp_timer_handle_t table_timer;
static double table_rpm;
static int64_t table_command_us;
static void table_step(void *unused);
static volatile long wrist_steps;
static volatile long wrist_goal_steps;
static volatile int wrist_step_ticks = WRIST_TICKS_PER_PERIOD;
static esp_timer_handle_t wrist_timer;
static void wrist_step(void *unused);
/* The operator's levelling correction, and how much of it has been applied. */
static double wrist_trim;
static double wrist_trim_now;
/* 1, or -1 when the operator reversed the way the wrist works against the arm. */
static double wrist_level_sign = 1;
/* The wrist stays still after power-up until the arm goes to zero or the operator levels it. */
static bool wrist_active;
/* Kept in flash once the operator confirmed the level: the correction that was
 * confirmed, and where the motor stands, so the level survives switching off. */
static bool wrist_confirmed;
static double wrist_confirmed_trim;
static long wrist_saved_steps;
static bool wrist_save_now;
#ifdef CONFIG_PAINTER_ENABLE_TURNTABLE
static long table_steps;
#endif
static bool referenced;
static bool has_moved;

static void output_pin(gpio_num_t pin, int level)
{
    ESP_ERROR_CHECK(gpio_set_level(pin, level));
    ESP_ERROR_CHECK(gpio_set_direction(pin, GPIO_MODE_OUTPUT));
}

static void load_wrist(void)
{
    nvs_handle_t store;
    int32_t steps = 0, trim = 0;
    int8_t sign = 1;
    uint8_t confirmed = 0;
    if (nvs_open("wrist", NVS_READONLY, &store) != ESP_OK) {
        return;
    }
    nvs_get_i8(store, "sign", &sign);
    if (nvs_get_u8(store, "level", &confirmed) == ESP_OK && confirmed
        && nvs_get_i32(store, "steps", &steps) == ESP_OK && nvs_get_i32(store, "trim", &trim) == ESP_OK) {
        wrist_confirmed = true;
        wrist_steps = wrist_goal_steps = wrist_saved_steps = steps;
        wrist_trim = wrist_trim_now = wrist_confirmed_trim = trim / 1000.0;
    }
    wrist_level_sign = sign < 0 ? -1 : 1;
    nvs_close(store);
}

/* Flash writes take a few milliseconds, so this is only called while the wrist rests. */
static void save_wrist(void)
{
    nvs_handle_t store;
    if (nvs_open("wrist", NVS_READWRITE, &store) != ESP_OK) {
        return;
    }
    long steps = wrist_steps;
    nvs_set_i8(store, "sign", wrist_level_sign < 0 ? -1 : 1);
    if (wrist_confirmed) {
        nvs_set_u8(store, "level", 1);
        nvs_set_i32(store, "steps", steps);
        nvs_set_i32(store, "trim", lround(wrist_confirmed_trim * 1000));
    }
    if (nvs_commit(store) == ESP_OK) {
        wrist_saved_steps = steps;
    }
    nvs_close(store);
}

void painter_motors_init(void)
{
    for (int i = 0; i < 4; ++i) {
        output_pin(wrist_pins[i], 0);
    }
    output_pin(TABLE_ENABLE, 1);
    output_pin(TABLE_STEP, 0);
    output_pin(TABLE_DIR, 0);
    const esp_timer_create_args_t table_timer_settings = { .callback = table_step, .name = "turntable" };
    ESP_ERROR_CHECK(esp_timer_create(&table_timer_settings, &table_timer));
    const esp_timer_create_args_t wrist_timer_settings = { .callback = wrist_step, .name = "wrist" };
    ESP_ERROR_CHECK(esp_timer_create(&wrist_timer_settings, &wrist_timer));
    load_wrist();
    ESP_ERROR_CHECK(esp_timer_start_periodic(wrist_timer, WRIST_TICK_US));
    ledc_timer_config_t timer = {
        .speed_mode = LEDC_LOW_SPEED_MODE, .duty_resolution = LEDC_TIMER_14_BIT,
        .timer_num = LEDC_TIMER_0, .freq_hz = SERVO_HZ, .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer));
    for (int i = 0; i < SERVO_COUNT; ++i) {
        output_pin(servo_pins[i], 0);
        ledc_channel_config_t channel = {
            .gpio_num = servo_pins[i], .speed_mode = LEDC_LOW_SPEED_MODE,
            .channel = i, .timer_sel = LEDC_TIMER_0, .duty = 0,
        };
        ESP_ERROR_CHECK(ledc_channel_config(&channel));
    }
    motion_lock = xSemaphoreCreateMutex();
    configASSERT(motion_lock);
    configASSERT(xTaskCreate(motion_task, "painter_motion", 4096, NULL, 5, NULL) == pdPASS);
}

static double servo_pulse(int i, double position_deg)
{
    if (i == 2) {
        return ELBOW_ZERO_US - position_deg * ELBOW_US_PER_DEGREE;
    }
    int next = 1;
    while (next < 3 && position_deg > shoulder_pulses[next][0]) {
        ++next;
    }
    const double *low = shoulder_pulses[next - 1], *high = shoulder_pulses[next];
    return low[i + 1] + (position_deg - low[0]) / (high[0] - low[0]) * (high[i + 1] - low[i + 1]);
}

static const char *check_target(const double *target)
{
    for (int i = 0; i < JOINT_COUNT; ++i) {
        if (!isfinite(target[i]) || target[i] < bounds[i][0] || target[i] > bounds[i][1]) {
            return "joint_angle_out_of_range";
        }
    }
#ifndef CONFIG_PAINTER_ENABLE_TURNTABLE
    if (target[TABLE] != position[TABLE]) {
        return "turntable_pins_not_enabled";
    }
#endif
    return NULL;
}

static void write_servos(const double *target)
{
    for (int i = 0; i < SERVO_COUNT; ++i) {
        uint32_t duty = lround(servo_pulse(i, target[i < 2 ? SHOULDER : ELBOW]) * SERVO_DUTY_COUNTS / SERVO_PERIOD_US);
        ESP_ERROR_CHECK(ledc_set_duty(LEDC_LOW_SPEED_MODE, i, duty));
    }
    for (int i = 0; i < SERVO_COUNT; ++i) {
        ESP_ERROR_CHECK(ledc_update_duty(LEDC_LOW_SPEED_MODE, i));
    }
}

/* Timer callback: evenly spaced half steps toward where the wrist should be. */
static void wrist_step(void *unused)
{
    /* The gearbox holds the airbrush by friction, so the coils are switched off
     * after half a second without a step and the motor stays cool. */
    static bool powered;
    static int idle_ticks, waited_ticks;
    long goal = wrist_goal_steps, steps = wrist_steps;
    if (steps == goal) {
        waited_ticks = 0;
        if (powered && ++idle_ticks >= 500000 / WRIST_TICK_US) {
            for (int i = 0; i < 4; ++i) {
                gpio_set_level(wrist_pins[i], 0);
            }
            powered = false;
        }
        return;
    }
    idle_ticks = 0;
    if (++waited_ticks < wrist_step_ticks) {
        return;
    }
    waited_ticks = 0;
    if (powered) {
        steps += steps < goal ? 1 : -1;
        wrist_steps = steps;
    }
    /* After a pause the first turn only switches the coils back on where the motor stands. */
    powered = true;
    unsigned phase = phases[(unsigned long)steps & 7U];
    for (int i = 0; i < 4; ++i) {
        gpio_set_level(wrist_pins[i], (phase >> i) & 1);
    }
}

/* Where the wrist motor should be, as the airbrush's angle against the forearm. */
static void write_wrist(double degrees)
{
    long goal = lround(WRIST_MOTOR_SIGN * degrees * WRIST_STEPS_PER_TURN / 360);
    long behind = labs(goal - wrist_steps);
    int ticks = behind ? WRIST_TICKS_PER_PERIOD / behind : WRIST_TICKS_PER_PERIOD;
    wrist_step_ticks = ticks < WRIST_FASTEST_TICKS ? WRIST_FASTEST_TICKS : ticks;
    wrist_goal_steps = goal;
}

static void write_steppers(const double *target)
{
#ifdef CONFIG_PAINTER_ENABLE_TURNTABLE
    long table = lround(target[TABLE] * 200 / 360);
    if (table != table_steps) {
        int increment = table > table_steps ? 1 : -1;
        gpio_set_level(GPIO_NUM_35, increment > 0);
        gpio_set_level(GPIO_NUM_37, 0);
        esp_rom_delay_us(3);
        while (table != table_steps) {
            gpio_set_level(GPIO_NUM_36, 1);
            esp_rom_delay_us(3);
            gpio_set_level(GPIO_NUM_36, 0);
            esp_rom_delay_us(3);
            table_steps += increment;
        }
    }
#endif
}

/* Call with motion_lock held. */
static double commanded(int joint, int64_t now)
{
    if (now - ramp_start_us >= ramp_duration_us) {
        return ramp_to[joint];
    }
    return ramp_from[joint] + (ramp_to[joint] - ramp_from[joint]) * (now - ramp_start_us) / (double)ramp_duration_us;
}

/* Runs once per servo period. Once the arm is at zero it keeps every output
 * following the commanded path. */
static void motion_task(void *unused)
{
    const double dt = SERVO_PERIOD_US / 1e6;
    const double max_change = follow_acceleration * dt;
    int wrist_rest_periods = 0;
    TickType_t wake = xTaskGetTickCount();
    for (;;) {
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(SERVO_PERIOD_US / 1000));
        double sample[JOINT_COUNT];
        xSemaphoreTake(motion_lock, portMAX_DELAY);
        bool active = referenced;
        int64_t now = esp_timer_get_time();
        for (int i = 0; active && i < JOINT_COUNT; ++i) {
            double error = commanded(i, now) - position[i];
            /* The fastest speed that can still brake to a stop at the target. */
            double wanted = copysign(fmin(follow_speed, sqrt(1.6 * follow_acceleration * fabs(error))), error);
            double change = wanted - velocity[i];
            velocity[i] += change > max_change ? max_change : change < -max_change ? -max_change : change;
            if (fabs(error) < max_change * dt && fabs(velocity[i]) <= max_change) {
                position[i] += error;
                velocity[i] = 0;
            } else {
                position[i] += velocity[i] * dt;
            }
        }
        if (active) {
            memcpy(recent[recent_next], position, sizeof(position));
            recent_next = (recent_next + 1) % SMOOTH_SAMPLES;
            for (int i = 0; i < JOINT_COUNT; ++i) {
                double sum = 0;
                for (int n = 0; n < SMOOTH_SAMPLES; ++n) {
                    sum += recent[n][i];
                }
                output[i] = sum / SMOOTH_SAMPLES;
            }
        }
        memcpy(sample, output, sizeof(sample));
        double trim_change = wrist_trim - wrist_trim_now, trim_limit = trim_speed * dt;
        wrist_trim_now += trim_change > trim_limit ? trim_limit : trim_change < -trim_limit ? -trim_limit : trim_change;
        /* What the wrist motor has to do for the airbrush to keep its angle to the table. */
        double wrist = sample[WRIST] + wrist_trim_now - wrist_level_sign * (sample[SHOULDER] + sample[ELBOW]);
        bool wrist_on = wrist_active;
        xSemaphoreGive(motion_lock);
        if (active) {
            write_servos(sample);
            write_steppers(sample);
        }
        if (wrist_on) {
            write_wrist(wrist);
        }
        /* Remember where the motor stands once it has rested for a second. */
        wrist_rest_periods = wrist_steps == wrist_goal_steps ? wrist_rest_periods + 1 : 0;
        if (wrist_rest_periods >= SERVO_HZ && (wrist_save_now || (wrist_confirmed && wrist_steps != wrist_saved_steps))) {
            wrist_save_now = false;
            save_wrist();
        }
    }
}

/* Extend the commanded path to target, to be reached duration_ms from now.
 * Replies at once; the motion task does the moving. */
static const char *move(unsigned duration_ms, const double *target)
{
    const char *error = check_target(target);
    if (error) {
        return error;
    }
    xSemaphoreTake(motion_lock, portMAX_DELAY);
    for (int i = 0; i < JOINT_COUNT; ++i) {
        if (fabs(target[i] - ramp_to[i]) > max_speed * duration_ms / 1000 + 0.0001) {
            xSemaphoreGive(motion_lock);
            return "joint_speed_out_of_range";
        }
    }
    int64_t now = esp_timer_get_time();
    double from[JOINT_COUNT];
    for (int i = 0; i < JOINT_COUNT; ++i) {
        from[i] = commanded(i, now);
    }
    memcpy(ramp_from, from, sizeof(ramp_from));
    memcpy(ramp_to, target, sizeof(ramp_to));
    ramp_start_us = now;
    ramp_duration_us = (int64_t)duration_ms * 1000;
    xSemaphoreGive(motion_lock);
    return NULL;
}

static bool read_number(const char *text, double *value)
{
    char *end;
    *value = strtod(text, &end);
    return end != text && *end == '\0' && isfinite(*value);
}

/* A hobby servo reports no position, so the first command makes each servo run
 * to its zero pulse at its own speed. After that the pose is known. */
static const char *go_to_zero(void)
{
    xSemaphoreTake(motion_lock, portMAX_DELAY);
    for (int joint = SHOULDER; joint <= ELBOW; ++joint) {
        position[joint] = velocity[joint] = ramp_from[joint] = ramp_to[joint] = output[joint] = 0;
        for (int n = 0; n < SMOOTH_SAMPLES; ++n) {
            recent[n][joint] = 0;
        }
    }
    referenced = true;
    has_moved = true;
    wrist_active = true;
    xSemaphoreGive(motion_lock);
    return NULL;
}

/* The operator's wrist commands. They work in any arm position, zeroed or not. */
static const char *wrist_command(const char *command, char *const *values, int count)
{
    double change = 0;
    bool trim = !strcmp(command, "TRIM");
    if (trim ? count != 1 || !read_number(values[0], &change) || fabs(change) > 90 : count != 0) {
        return "invalid_wrist_command";
    }
    xSemaphoreTake(motion_lock, portMAX_DELAY);
    wrist_active = true;
    if (trim) {
        /* Turn the wrist: the operator levels the airbrush by eye. */
        wrist_trim += change;
    } else if (!strcmp(command, "LEVEL")) {
        /* The airbrush is level now. Keep that through a power cut. */
        wrist_confirmed = true;
        wrist_confirmed_trim = wrist_trim;
        wrist_save_now = true;
    } else {
        /* REVERSE: the wrist worked with the arm instead of against it. */
        wrist_level_sign = -wrist_level_sign;
        wrist_save_now = true;
    }
    xSemaphoreGive(motion_lock);
    return NULL;
}

static void stop_table(void)
{
    esp_timer_stop(table_timer); /* Reports an error when it was not running, which is fine. */
    table_rpm = 0;
    gpio_set_level(TABLE_ENABLE, 1);
}

static void table_step(void *unused)
{
    if (esp_timer_get_time() - table_command_us > TABLE_TIMEOUT_US) {
        stop_table();
        return;
    }
    gpio_set_level(TABLE_STEP, 1);
    esp_rom_delay_us(3);
    gpio_set_level(TABLE_STEP, 0);
}

/* Spin the turntable continuously, apart from the arm. Positive is clockwise,
 * zero stops and releases the motor. Repeat the command to keep it turning. */
static const char *spin_table(char *const *values, int count)
{
    double rpm;
    if (count != 1 || !read_number(values[0], &rpm) || fabs(rpm) > TABLE_MAX_RPM) {
        return "invalid_turntable_speed";
    }
    table_command_us = esp_timer_get_time();
    if (rpm == table_rpm) {
        return NULL;
    }
    stop_table();
    if (rpm != 0) {
        gpio_set_level(TABLE_DIR, rpm > 0);
        gpio_set_level(TABLE_ENABLE, 0);
        table_rpm = rpm;
        ESP_ERROR_CHECK(esp_timer_start_periodic(table_timer, llround(60e6 / (fabs(rpm) * TABLE_STEPS_PER_TURN))));
    }
    return NULL;
}

/* Drive one servo for a moment and release it, so the operator can see which
 * way it wants to go from where the arm is held without it running into a stop.
 * The pulse where the twitch disappears is the pulse for that position. */
static const char *pulse_test(char *const *values, int count)
{
    double servo, pulse, ms;
    if (has_moved) {
        return "restart_esp32_before_pulse_test";
    }
    if (count != 3 || !read_number(values[0], &servo) || servo != floor(servo) || servo < 0 || servo >= SERVO_COUNT
        || !read_number(values[1], &pulse) || pulse < PULSE_TEST_MIN_US || pulse > PULSE_TEST_MAX_US
        || !read_number(values[2], &ms) || ms < SERVO_PERIOD_US / 1000 || ms > PULSE_TEST_MAX_MS) {
        return "invalid_pulse_test";
    }
    /* The joint may have moved, so the pose is no longer known. */
    referenced = false;
    ledc_channel_t channel = (ledc_channel_t)servo;
    uint32_t duty = lround(pulse * SERVO_DUTY_COUNTS / SERVO_PERIOD_US);
    esp_err_t result = ledc_set_duty(LEDC_LOW_SPEED_MODE, channel, duty);
    if (result == ESP_OK) {
        result = ledc_update_duty(LEDC_LOW_SPEED_MODE, channel);
    }
    vTaskDelay(pdMS_TO_TICKS((uint32_t)ms));
    /* Always release the servo, even if switching it on reported an error. */
    ESP_ERROR_CHECK(ledc_set_duty(LEDC_LOW_SPEED_MODE, channel, 0));
    ESP_ERROR_CHECK(ledc_update_duty(LEDC_LOW_SPEED_MODE, channel));
    return result == ESP_OK ? NULL : "pulse_output_failed";
}

static const char *handle_command(const char *command, char *const *values, int count)
{
    if (!strcmp(command, "SPIN")) {
        return spin_table(values, count);
    }
    if (!strcmp(command, "PULSE")) {
        return pulse_test(values, count);
    }
    if (!strcmp(command, "TRIM") || !strcmp(command, "LEVEL") || !strcmp(command, "REVERSE")) {
        return wrist_command(command, values, count);
    }
    if (!strcmp(command, "HOME") && count == 0) {
        return referenced ? "already_referenced" : go_to_zero();
    }
    if (!referenced) {
        return "not_referenced";
    }
    if (!strcmp(command, "STATUS") && count == 0) {
        return NULL;
    }
    bool moving = !strcmp(command, "MOVE");
    if (!moving && strcmp(command, "CHECK")) {
        return "unknown_command";
    }
    if (count != JOINT_COUNT + moving) {
        return "expected_four_joint_angles";
    }
    double target[JOINT_COUNT];
    for (int i = 0; i < JOINT_COUNT; ++i) {
        if (!read_number(values[i + moving], target + i)) {
            return "joint_angle_out_of_range";
        }
    }
    if (!moving) {
        return check_target(target);
    }
    double ms;
    if (!read_number(values[0], &ms) || ms < 1 || ms > MAX_SEGMENT_MS || ms != floor(ms)) {
        return "segment_duration_out_of_range";
    }
    return move((unsigned)ms, target);
}

void painter_handle_frame(char *request, char *reply, size_t capacity)
{
    reply[0] = '\0';
    const char *delimiters = " \t\r\n";
    char *context;
    char *prefix = strtok_r(request, delimiters, &context);
    char *id = strtok_r(NULL, delimiters, &context);
    char *command = strtok_r(NULL, delimiters, &context);
    if (!prefix || strcmp(prefix, "@PAINTER") || !id || strlen(id) != 8
        || strspn(id, "0123456789abcdef") != 8 || !command) {
        return;
    }
    char *values[9];
    int count = 0;
    char *value;
    while ((value = strtok_r(NULL, delimiters, &context))) {
        if (count == 9) {
            snprintf(reply, capacity, "@PAINTER %s ERR too_many_arguments", id);
            return;
        }
        values[count++] = value;
    }
    if (!strcmp(command, "VERSION") && count == 0) {
        snprintf(reply, capacity, "@PAINTER %s OK 1", id);
        return;
    }
    const char *error = handle_command(command, values, count);
    if (error) {
        snprintf(reply, capacity, "@PAINTER %s ERR %s", id, error);
    } else {
        double now[JOINT_COUNT];
        xSemaphoreTake(motion_lock, portMAX_DELAY);
        memcpy(now, output, sizeof(now));
        xSemaphoreGive(motion_lock);
        snprintf(reply, capacity, "@PAINTER %s OK %.9f %.9f %.9f %.9f", id, now[0], now[1], now[2], now[3]);
    }
}
