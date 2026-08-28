"""Host regression tests for the motor class/backends; no real hardware is driven."""

import os
from pathlib import Path
import shutil
import subprocess
import sys


ROOT = Path(__file__).resolve().parents[1]
BUILD = ROOT / "build" / "motor_host_tests"

STUBS = {
    "esp_err.h": """
#pragma once
typedef int esp_err_t;
#define ESP_OK 0
#define ESP_FAIL -1
#define ESP_ERR_NO_MEM 0x101
#define ESP_ERR_INVALID_ARG 0x102
#define ESP_ERR_INVALID_STATE 0x103
static inline const char *esp_err_to_name(esp_err_t error) { (void)error; return "test"; }
""",
    "esp_log.h": """
#pragma once
static inline void test_log(const char *format, ...) { (void)format; }
#define ESP_LOGI(tag, ...) do { (void)(tag); test_log(__VA_ARGS__); } while (0)
#define ESP_LOGE(tag, ...) ESP_LOGI(tag, __VA_ARGS__)
#define ESP_LOGW(tag, ...) ESP_LOGI(tag, __VA_ARGS__)
""",
    "esp_timer.h": """
#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
typedef void *esp_timer_handle_t;
typedef enum { ESP_TIMER_TASK } esp_timer_dispatch_t;
typedef struct {
    void (*callback)(void *);
    void *arg;
    esp_timer_dispatch_t dispatch_method;
    const char *name;
    bool skip_unhandled_events;
} esp_timer_create_args_t;
esp_err_t esp_timer_create(const esp_timer_create_args_t *args, esp_timer_handle_t *handle);
esp_err_t esp_timer_start_periodic(esp_timer_handle_t handle, uint64_t period_us);
esp_err_t esp_timer_delete(esp_timer_handle_t handle);
int64_t esp_timer_get_time(void);
""",
    "driver/gpio.h": """
#pragma once
#include <stdint.h>
#include "esp_err.h"
#define GPIO_MODE_OUTPUT 1
typedef int gpio_num_t;
#define GPIO_MODE_INPUT 2
#define GPIO_NUM_48 48
#define GPIO_IS_VALID_GPIO(pin) ((pin) >= 0 && (pin) <= 48)
#define GPIO_IS_VALID_OUTPUT_GPIO(pin) GPIO_IS_VALID_GPIO(pin)
esp_err_t gpio_set_direction(int pin, int mode);
esp_err_t gpio_reset_pin(int pin);
esp_err_t gpio_set_level(int pin, uint32_t level);
int gpio_get_level(int pin);
""",
    "esp_rom_sys.h": """
#pragma once
#include <stdint.h>
void esp_rom_delay_us(uint32_t us);
""",
    "freertos/FreeRTOS.h": """
#pragma once
#include <stdint.h>
typedef uint32_t TickType_t;
typedef int BaseType_t;
#define pdTRUE 1
#define pdFALSE 0
#define pdPASS 1
#define tskIDLE_PRIORITY 0
#define portMAX_DELAY UINT32_MAX
#define pdMS_TO_TICKS(ms) ((TickType_t)(ms))
""",
    "freertos/task.h": """
#pragma once
#include "FreeRTOS.h"
typedef void (*TaskFunction_t)(void *);
BaseType_t xTaskCreate(TaskFunction_t task, const char *name, uint32_t stack_depth,
                       void *parameter, unsigned priority, void *task_handle);
void vTaskDelay(TickType_t ticks);
TickType_t xTaskGetTickCount(void);
void vTaskDelayUntil(TickType_t *previous_wake, TickType_t increment);
""",
    "freertos/queue.h": """
#pragma once
#include <stddef.h>
#include "FreeRTOS.h"
typedef void *QueueHandle_t;
QueueHandle_t xQueueCreate(unsigned length, size_t item_size);
BaseType_t xQueueSend(QueueHandle_t queue, const void *item, TickType_t wait);
BaseType_t xQueueReceive(QueueHandle_t queue, void *item, TickType_t wait);
""",
    "hal/spi_types.h": """
#pragma once
typedef enum { SPI1_HOST, SPI2_HOST, SPI3_HOST } spi_host_device_t;
""",
    "driver/spi_master.h": """
#pragma once
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"
#include "hal/spi_types.h"
typedef struct spi_device_s *spi_device_handle_t;
typedef struct {
    int mosi_io_num, miso_io_num, sclk_io_num, quadwp_io_num, quadhd_io_num, max_transfer_sz;
} spi_bus_config_t;
typedef struct {
    int clock_speed_hz, mode, spics_io_num, queue_size;
    unsigned flags, cs_ena_pretrans, cs_ena_posttrans;
} spi_device_interface_config_t;
typedef struct { size_t length, rxlength; void *rx_buffer; } spi_transaction_t;
#define SPI_DMA_DISABLED 0
#define SPI_DEVICE_HALFDUPLEX (1u << 3)
esp_err_t spi_bus_initialize(spi_host_device_t host, const spi_bus_config_t *config, int dma);
esp_err_t spi_bus_free(spi_host_device_t host);
esp_err_t spi_bus_add_device(spi_host_device_t host, const spi_device_interface_config_t *config,
                           spi_device_handle_t *device);
esp_err_t spi_bus_remove_device(spi_device_handle_t device);
esp_err_t spi_device_transmit(spi_device_handle_t device, spi_transaction_t *transaction);
""",
    "test_rig.h": """
#pragma once
#include "motor.h"
#ifdef __cplusplus
extern "C" {
#endif
typedef struct {
    motor_config_t config;
    bool follow_scan, read_fails, init_fails, encoder_init_fails, foc_live, encoder_live;
    int direction, enable_level, foc_calls, reads;
    float raw_angle, previous_electrical, last_vq, last_ud, last_electrical;
} test_rig_t;
extern test_rig_t rigs[2];
extern int64_t now_us;
extern int gpio_calls;
void test_reset(int first_direction, int second_direction);
int run_motor_tests(void);
#ifdef __cplusplus
}
#endif
""",
}

HARNESS = r"""
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "motor.h"
#include "motors.h"
#include "test_rig.h"
#include "freertos/task.h"

#define TAU (2.0f * (float)M_PI)
#define MOTOR_CONFIG MOTOR_CONFIGS[0]
struct foc_handle_s { int index; };
struct mt6701_handle_s { int index; };
static struct foc_handle_s foc_stub[2] = {{0}, {1}};
static struct mt6701_handle_s encoder_stub[2] = {{0}, {1}};
test_rig_t rigs[2];
int64_t now_us;
int gpio_calls;

static float wrap(float value)
{
    value = fmodf(value, TAU);
    return value < 0 ? value + TAU : value;
}

static void near(double actual, double expected, double tolerance)
{
    if (!isfinite(actual) || fabs(actual - expected) > tolerance) {
        fprintf(stderr, "actual %.10f, expected %.10f, tolerance %.10f\n",
                actual, expected, tolerance);
        assert(0);
    }
}

void test_reset(int first_direction, int second_direction)
{
    for (int i = 0; i < 2; ++i) {
        assert(!rigs[i].foc_live && !rigs[i].encoder_live);
        rigs[i] = (test_rig_t){
            .config = MOTOR_CONFIG,
            .follow_scan = true,
            .direction = i == 0 ? first_direction : second_direction,
            .raw_angle = 6.1f,  /* 校准与运行都覆盖 0 / 2pi 边界。 */
            .previous_electrical = 1.5f * (float)M_PI,
        };
        /* 原有速度回归保持 1 r/s；实际应用默认改为位置调试。 */
        rigs[i].config.startup.mode = MOTOR_MODE_SPEED;
        rigs[i].config.startup.speed_rps = 1.0f;
    }
    /* 仅供测试的虚拟接线，不写回用户的第二台配置模板。 */
    rigs[1].config.name = "test_motor2";
    rigs[1].config.foc.group = FOC_MCPWM_GROUP_1;
    rigs[1].config.foc.gpio_u = 5;
    rigs[1].config.foc.gpio_v = 6;
    rigs[1].config.foc.gpio_w = 7;
    rigs[1].config.enable_gpio = 4;
    rigs[1].config.encoder.host = SPI3_HOST;
    rigs[1].config.encoder.do_gpio = 8;
    rigs[1].config.encoder.clk_gpio = 9;
    rigs[1].config.encoder.csn_gpio = 10;
    gpio_calls = 0;
    now_us = 0;
}

static void reset_stubs(int sensor_direction) { test_reset(sensor_direction, -1); }

esp_err_t gpio_set_direction(int pin, int mode)
{
    (void)pin; (void)mode;
    ++gpio_calls;
    return ESP_OK;
}
esp_err_t gpio_set_level(int pin, uint32_t level)
{
    ++gpio_calls;
    for (int i = 0; i < 2; ++i) {
        if (pin == rigs[i].config.enable_gpio) {
            rigs[i].enable_level = (int)level;
            return ESP_OK;
        }
    }
    assert(0);
    return ESP_FAIL;
}
int64_t esp_timer_get_time(void) { return now_us; }
void vTaskDelay(TickType_t ticks) { now_us += (int64_t)ticks * 1000; }

foc_handle_t foc_init(const foc_init_config_t *config)
{
    int i = config->group;
    assert(i >= 0 && i < 2 && !rigs[i].foc_live);
    near(config->dc_bus_voltage, rigs[i].config.foc.dc_bus_voltage, 1e-6);
    if (rigs[i].init_fails) return NULL;
    rigs[i].foc_live = true;
    return &foc_stub[i];
}
void foc_run(foc_handle_t foc, float ud, float uq, float theta)
{
    test_rig_t *rig = &rigs[foc->index];
    assert(rig->foc_live);
    ++rig->foc_calls;
    rig->last_ud = ud;
    rig->last_vq = uq;
    rig->last_electrical = theta;
    if (rig->follow_scan) {
        float delta = theta - rig->previous_electrical;
        if (delta > (float)M_PI) delta -= TAU;
        if (delta < -(float)M_PI) delta += TAU;
        rig->raw_angle = wrap(rig->raw_angle + rig->direction * delta / rig->config.pole_pairs);
        rig->previous_electrical = theta;
    }
}
void foc_stop(foc_handle_t foc) { if (foc) rigs[foc->index].last_vq = 0; }
void foc_deinit(foc_handle_t foc) { if (foc) rigs[foc->index].foc_live = false; }
mt6701_handle_t mt6701_init(const mt6701_config_t *config)
{
    int i = config->host == SPI2_HOST ? 0 : 1;
    assert(!rigs[i].encoder_live);
    if (rigs[i].encoder_init_fails) return NULL;
    rigs[i].encoder_live = true;
    return &encoder_stub[i];
}
float mt6701_get_raw_radians(mt6701_handle_t encoder)
{
    test_rig_t *rig = &rigs[encoder->index];
    assert(rig->encoder_live);
    ++rig->reads;
    return rig->read_fails ? -1.0f : rig->raw_angle;
}
size_t mt6701_copy_recent_frames(mt6701_handle_t encoder,
                                 mt6701_diagnostic_frame_t *frames, size_t max_frames)
{
    (void)encoder;
    (void)frames;
    (void)max_frames;
    return 0;
}
void mt6701_deinit(mt6701_handle_t encoder) { if (encoder) rigs[encoder->index].encoder_live = false; }

/* 原有单电机测试复用第一套 fixture，双实例测试使用同一组外设桩。 */
#define follow_scan rigs[0].follow_scan
#define read_fails rigs[0].read_fails
#define init_fails rigs[0].init_fails
#define foc_live rigs[0].foc_live
#define encoder_live rigs[0].encoder_live
#define sensor_polarity rigs[0].direction
#define enable_level rigs[0].enable_level
#define foc_calls rigs[0].foc_calls
#define reads rigs[0].reads
#define raw_angle rigs[0].raw_angle
#define previous_electrical rigs[0].previous_electrical
#define last_vq rigs[0].last_vq
#define last_ud rigs[0].last_ud
#define last_electrical rigs[0].last_electrical

static motor_state_t state_of(motor_handle_t motor)
{
    motor_state_t state;
    int reads_before = reads;
    assert(motor_get_state(motor, &state) == ESP_OK);
    assert(reads == reads_before);  /* getter 不访问硬件。 */
    return state;
}

static void test_lifecycle_and_feedback(int sensor_direction)
{
    reset_stubs(sensor_direction);
    motor_handle_t motor = NULL;
    assert(motor_init(&MOTOR_CONFIG, &motor) == ESP_OK);
    assert(enable_level == 0);
    assert(motor_set_vq(motor, 5) == ESP_ERR_INVALID_STATE);
    assert(motor_calibrate(motor) == ESP_OK);
    motor_state_t state = state_of(motor);
    assert(state.calibrated && !state.enabled && enable_level == 0);
    assert(state.sensor_direction == sensor_direction);
    near(state.position_rad, 0, 1e-9);
    near(state.vq_limit_v, 12 / sqrt(3.0), 1e-6);
    follow_scan = false;

    assert(motor_set_vq(motor, 5) == ESP_OK);
    assert(motor_set_vq(motor, 7) == ESP_ERR_INVALID_ARG);
    assert(motor_set_vq(motor, NAN) == ESP_ERR_INVALID_ARG);
    assert(motor_set_vq(motor, INFINITY) == ESP_ERR_INVALID_ARG);
    near(state_of(motor).vq_v, 5, 1e-6);

    /* 同一时间戳采到的位移也必须计入后续速度窗口。 */
    raw_angle = wrap(raw_angle + 0.1f);
    assert(motor_update(motor) == ESP_OK);
    now_us += 1000000;
    raw_angle = wrap(raw_angle + 0.1f);
    assert(motor_update(motor) == ESP_OK);
    near(state_of(motor).velocity_rad_s, 0.2, 1e-4);

    double origin = state_of(motor).position_rad;
    for (int i = 0; i < 2000; ++i) {
        int dt_us = i % 2 ? 1200 : 800;
        now_us += dt_us;
        raw_angle = wrap(raw_angle + 50.0f * dt_us / 1000000.0f);
        assert(motor_update(motor) == ESP_OK);
    }
    state = state_of(motor);
    near(state.position_rad - origin, 100.0, 0.003);
    near(state.velocity_rad_s, 50.0, 0.003);
    near(last_ud, 0, 1e-9);
    near(last_vq, 5, 1e-6);
    assert(enable_level == 1);
    assert(last_electrical >= 0 && last_electrical < TAU);

    assert(motor_set_vq(motor, -2) == ESP_OK);
    for (int i = 0; i < 2000; ++i) {
        now_us += 1000;
        raw_angle = wrap(raw_angle - 0.05f);
        assert(motor_update(motor) == ESP_OK);
    }
    state = state_of(motor);
    near(state.position_rad, origin, 0.005);
    near(state.velocity_rad_s, -50, 0.003);
    near(last_vq, -2, 1e-6);

    motor_stop(motor);
    int calls_before = foc_calls;
    assert(enable_level == 0 && state_of(motor).calibrated);
    now_us += 1000;
    raw_angle = wrap(raw_angle + 0.1f);
    assert(motor_update(motor) == ESP_OK);
    assert(foc_calls == calls_before && enable_level == 0);
    assert(motor_set_vq(motor, 0) == ESP_OK);
    now_us += 1000;
    assert(motor_update(motor) == ESP_OK);
    assert(enable_level == 1);
    near(last_vq, 0, 1e-9);

    read_fails = true;
    assert(motor_update(motor) == ESP_FAIL);
    state = state_of(motor);
    assert(!state.enabled && !state.calibrated && state.fault == ESP_FAIL);
    assert(enable_level == 0);
    read_fails = false;
    assert(motor_update(motor) == ESP_ERR_INVALID_STATE);
    assert(motor_set_vq(motor, 1) == ESP_ERR_INVALID_STATE);
    assert(enable_level == 0);

    follow_scan = true;
    previous_electrical = 1.5f * (float)M_PI;
    assert(motor_calibrate(motor) == ESP_OK);
    state = state_of(motor);
    assert(state.fault == ESP_OK && !state.enabled);
    near(state.position_rad, 0, 1e-9);
    motor_deinit(motor);
    assert(!foc_live && !encoder_live && enable_level == 0);
}

static void test_zero_crossing_jump_guard(void)
{
    reset_stubs(1);
    motor_handle_t motor = NULL;
    assert(motor_init(&MOTOR_CONFIG, &motor) == ESP_OK);
    assert(motor_calibrate(motor) == ESP_OK);
    follow_scan = false;
    assert(motor_set_vq(motor, 1.0f) == ESP_OK);

    raw_angle = 6.20f;
    now_us += 1000;
    assert(motor_update(motor) == ESP_OK);
    motor_state_t before = state_of(motor);

    /* 359° 附近跳到 200° 时，不能被累计为反向 159°。 */
    raw_angle = 3.50f;
    now_us += 1000;
    assert(motor_update(motor) == ESP_OK);
    motor_state_t rejected = state_of(motor);
    near(rejected.position_deg, before.position_deg, 1e-6);
    near(rejected.encoder_angle_rad, before.encoder_angle_rad, 1e-6);
    near(rejected.vq_v, 0, 1e-6);
    assert(rejected.calibrated && rejected.enabled && rejected.fault == ESP_OK);
    motor_zero_cross_diagnostic_t diagnostic = {};
    assert(motor_get_zero_cross_diagnostic(motor, &diagnostic) == ESP_OK);
    assert(diagnostic.sequence == 1 && diagnostic.frame_count == 0);
    assert(diagnostic.captured_at_us == now_us);
    near(diagnostic.previous_angle_rad, 6.20f, 1e-6);
    near(diagnostic.rejected_delta_rad, 3.50f - 6.20f, 1e-6);

    raw_angle = 6.22f;
    now_us += 1000;
    assert(motor_update(motor) == ESP_OK);
    motor_deinit(motor);
}

static void test_failure_paths(void)
{
    reset_stubs(1);
    motor_handle_t motor = NULL;
    motor_config_t bad = MOTOR_CONFIG;
    bad.encoder.do_gpio = bad.encoder.clk_gpio;
    assert(motor_init(&bad, &motor) == ESP_ERR_INVALID_ARG && !motor);
    bad = MOTOR_CONFIG;
    bad.pole_pairs = 0;
    assert(motor_init(&bad, &motor) == ESP_ERR_INVALID_ARG && !motor);
    bad = MOTOR_CONFIG;
    bad.align_voltage_v = 8;
    assert(motor_init(&bad, &motor) == ESP_ERR_INVALID_ARG && !motor);
    bad = MOTOR_CONFIG;
    bad.speed.filter_time_s = 0;
    assert(motor_init(&bad, &motor) == ESP_ERR_INVALID_ARG && !motor);
    bad = MOTOR_CONFIG;
    bad.speed.ki = NAN;
    assert(motor_init(&bad, &motor) == ESP_ERR_INVALID_ARG && !motor);
    init_fails = true;
    assert(motor_init(&MOTOR_CONFIG, &motor) == ESP_FAIL && !motor);
    assert(!encoder_live && !foc_live && enable_level == 0);
    init_fails = false;
    assert(motor_init(&MOTOR_CONFIG, &motor) == ESP_OK);
    follow_scan = false;  /* 锁死、不动时必须拒绝校准。 */
    assert(motor_calibrate(motor) == ESP_FAIL);
    assert(enable_level == 0 && !state_of(motor).calibrated);
    motor_deinit(motor);
}

/* 一阶测试电机：1 V 对应空载稳态 1 r/s，时间常数 150 ms。
 * 仅验证软件闭环和极性，不代替真实功率级、电流或机械系统模型。
 */
static void simulate_speed(motor_handle_t motor, float *speed, float load, int samples)
{
    for (int i = 0; i < samples; ++i) {
        motor_state_t before = state_of(motor);
        /* 应用可以每轮重复同一指令，不能因此不断清空 PI 积分。 */
        assert(motor_set_speed(motor, before.target_speed_rps) == ESP_OK);
        assert(motor_set_direction(motor, before.direction) == ESP_OK);
        int dt_us = i % 2 ? 1200 : 800;
        float dt_s = dt_us / 1000000.0f;
        float input = enable_level ? last_vq : 0;
        *speed += (input - *speed - load) * dt_s / 0.15f;
        raw_angle = wrap(raw_angle + sensor_polarity * *speed * TAU * dt_s);
        now_us += dt_us;
        assert(motor_update(motor) == ESP_OK);
        motor_state_t state = state_of(motor);
        assert(state.mode == MOTOR_MODE_SPEED);
        assert(isfinite(state.vq_v));
        assert(fabsf(state.vq_v) <= MOTOR_CONFIG.speed.voltage_limit_v + 1e-6f);
        assert(fabsf(state.reference_speed_rps - before.reference_speed_rps)
               <= MOTOR_CONFIG.speed.acceleration_rps2 * dt_s + 1e-6f);
    }
}

static void test_speed_control(int sensor_direction)
{
    reset_stubs(sensor_direction);
    motor_handle_t motor = NULL;
    assert(motor_init(&MOTOR_CONFIG, &motor) == ESP_OK);
    assert(motor_set_speed(motor, 1) == ESP_ERR_INVALID_STATE);
    assert(motor_set_direction(motor, MOTOR_DIRECTION_REVERSE) == ESP_OK);
    assert(motor_calibrate(motor) == ESP_OK);
    assert(state_of(motor).direction == MOTOR_DIRECTION_REVERSE);
    assert(enable_level == 0);
    follow_scan = false;

    assert(motor_set_direction(motor, MOTOR_DIRECTION_FORWARD) == ESP_OK);
    assert(motor_set_speed(motor, 1) == ESP_OK);
    assert(motor_set_speed(motor, -1) == ESP_ERR_INVALID_ARG);
    assert(motor_set_speed(motor, NAN) == ESP_ERR_INVALID_ARG);
    assert(motor_set_speed(motor, INFINITY) == ESP_ERR_INVALID_ARG);
    assert(motor_set_speed(motor, MOTOR_CONFIG.speed.max_speed_rps + 1) == ESP_ERR_INVALID_ARG);
    assert(motor_set_direction(motor, (motor_direction_t)0) == ESP_ERR_INVALID_ARG);
    near(state_of(motor).target_speed_rps, 1, 1e-6);
    float speed = 0;
    simulate_speed(motor, &speed, 0, 6000);
    near(speed, 1, 0.02);
    near(state_of(motor).speed_rps, 1, 0.02);

    /* 增加负载后仍恢复目标转速，Vq 应相应增加。 */
    simulate_speed(motor, &speed, 0.8f, 6000);
    near(speed, 1, 0.02);
    near(last_vq, 1.8, 0.03);
    assert(motor_set_direction(motor, MOTOR_DIRECTION_REVERSE) == ESP_OK);
    simulate_speed(motor, &speed, 0.8f, 6000);
    near(speed, -1, 0.02);
    near(state_of(motor).speed_rps, -1, 0.02);
    assert(state_of(motor).sensor_direction == sensor_direction);

    assert(motor_set_speed(motor, 0) == ESP_OK);
    simulate_speed(motor, &speed, 0, 6000);
    near(speed, 0, 0.02);
    assert(state_of(motor).enabled && enable_level == 1);  /* 零速不是禁用驱动。 */

    assert(motor_set_vq(motor, 0.8f) == ESP_OK);
    assert(state_of(motor).mode == MOTOR_MODE_VQ);
    assert(state_of(motor).direction == MOTOR_DIRECTION_FORWARD);
    now_us += 1000;
    assert(motor_update(motor) == ESP_OK);
    near(last_vq, 0.8, 1e-6);
    assert(motor_set_direction(motor, MOTOR_DIRECTION_REVERSE) == ESP_OK);
    now_us += 1000;
    assert(motor_update(motor) == ESP_OK);
    near(last_vq, -0.8, 1e-6);

    motor_stop(motor);
    assert(motor_set_direction(motor, MOTOR_DIRECTION_FORWARD) == ESP_OK);
    assert(!state_of(motor).enabled && enable_level == 0);
    assert(motor_set_speed(motor, 1) == ESP_OK);
    now_us += 21000;
    assert(motor_update(motor) == ESP_ERR_INVALID_STATE);
    assert(enable_level == 0 && !state_of(motor).calibrated);
    assert(motor_set_speed(motor, 1) == ESP_ERR_INVALID_STATE);
    motor_deinit(motor);
}

static void test_speed_anti_windup(void)
{
    reset_stubs(1);
    motor_handle_t motor = NULL;
    assert(motor_init(&MOTOR_CONFIG, &motor) == ESP_OK);
    assert(motor_calibrate(motor) == ESP_OK);
    follow_scan = false;
    assert(motor_set_speed(motor, 4) == ESP_OK);
    /* 让模拟编码器保持不动，输出饱和后不应再累积同向积分。 */
    for (int i = 0; i < 6000; ++i) {
        now_us += 1000;
        assert(motor_update(motor) == ESP_OK);
        assert(last_vq <= MOTOR_CONFIG.speed.voltage_limit_v);
    }
    near(last_vq, MOTOR_CONFIG.speed.voltage_limit_v, 1e-6);
    /* 转速误差归零后，输出应退出饱和；若积分曾无限累积会继续顶在上限。 */
    for (int i = 0; i < 600; ++i) {
        raw_angle = wrap(raw_angle + 4.0f * TAU / 1000.0f);
        now_us += 1000;
        assert(motor_update(motor) == ESP_OK);
    }
    near(state_of(motor).speed_rps, 4, 0.01);
    assert(last_vq < 4.0f);
    read_fails = true;
    assert(motor_update(motor) == ESP_FAIL);
    assert(enable_level == 0);
    near(state_of(motor).vq_v, 0, 1e-9);
    near(state_of(motor).target_speed_rps, 0, 1e-9);
    motor_deinit(motor);
}

int run_motor_tests(void)
{
    test_lifecycle_and_feedback(1);
    test_lifecycle_and_feedback(-1);
    test_zero_crossing_jump_guard();
    test_failure_paths();
    test_speed_control(1);
    test_speed_control(-1);
    test_speed_anti_windup();
    puts("PASS: Vq lifecycle, speed tracking/load/reversal, ramp, saturation, feedback and faults");
    return 0;
}
"""


CPP_HARNESS = r"""
#include <cassert>
#include <cmath>
#include <cstdio>
#include <initializer_list>
#include <numbers>
#include <type_traits>
#include "Motor.hpp"
#include "motors.h"
#include "test_rig.h"

static_assert(!std::is_copy_constructible_v<Motor>);
static_assert(!std::is_move_constructible_v<Motor>);
constexpr float tau = 6.283185307179586f;

static void near(double actual, double expected, double tolerance = 1e-5)
{
    if (!std::isfinite(actual) || std::fabs(actual - expected) > tolerance) {
        std::fprintf(stderr, "actual %.8f expected %.8f tolerance %.8f\n", actual, expected, tolerance);
        assert(false);
    }
}

static Motor::State state_of(const Motor& motor)
{
    Motor::State state{};
    assert(motor.getState(state) == ESP_OK);
    return state;
}

static void test_config_and_lifetime()
{
    test_reset(1, -1);
    {
        Motor disabled(MOTOR_CONFIGS[1]);
        assert(disabled.init() == ESP_ERR_INVALID_STATE);
        assert(gpio_calls == 0);
    }
    auto config = rigs[0].config;
    {
        Motor motor(config);
        config.pole_pairs = 1;  // 对象已经复制，不随原配置改变。
        config.startup.speed_rps = 5;
        assert(!motor.isInitialized() && gpio_calls == 0);
        assert(motor.calibrate() == ESP_ERR_INVALID_STATE);
        assert(motor.start() == ESP_ERR_INVALID_STATE);
        assert(motor.update() == ESP_ERR_INVALID_STATE);
        assert(motor.init() == ESP_OK);
        assert(motor.init() == ESP_ERR_INVALID_STATE);
        assert(motor.start() == ESP_ERR_INVALID_STATE);
        assert(motor.calibrate() == ESP_OK);
        rigs[0].follow_scan = false;
        assert(motor.start() == ESP_OK);
        near(state_of(motor).target_speed_rps, rigs[0].config.startup.speed_rps);
        now_us += 1000;
        assert(motor.update() == ESP_OK);
        assert(rigs[0].enable_level == 1);
    } // 析构即释放，不能留下继续输出的硬件。
    assert(!rigs[0].foc_live && !rigs[0].encoder_live && rigs[0].enable_level == 0);

    auto invalid = rigs[0].config;
    invalid.foc.dc_bus_voltage = 0; // 不再使用隐含的全局母线电压。
    Motor bad(invalid);
    int calls_before = gpio_calls;
    assert(bad.init() == ESP_ERR_INVALID_ARG && gpio_calls == calls_before);
}

static void test_conflicts_and_failed_init()
{
    test_reset(1, -1);
    Motor first(rigs[0].config);
    assert(first.init() == ESP_OK && first.calibrate() == ESP_OK);
    rigs[0].follow_scan = false;
    assert(first.setVq(1.0f) == ESP_OK && first.update() == ESP_OK);

    auto rejected = [&](const Motor::Config& config) {
        int writes_before = gpio_calls;
        Motor conflict(config);
        assert(conflict.init() == ESP_ERR_INVALID_STATE);
        assert(gpio_calls == writes_before);
        assert(rigs[0].enable_level == 1);
        near(rigs[0].last_vq, 1);
    };
    rejected(rigs[0].config);
    auto conflict = rigs[1].config;
    conflict.encoder.host = SPI2_HOST;
    rejected(conflict);
    conflict = rigs[1].config;
    conflict.enable_gpio = rigs[0].config.enable_gpio;
    rejected(conflict);

    Motor second(rigs[1].config);
    rigs[1].encoder_init_fails = true;
    assert(second.init() == ESP_FAIL);
    assert(rigs[0].encoder_live && rigs[0].foc_live && rigs[0].enable_level == 1);
    rigs[1].encoder_init_fails = false;
    rigs[1].init_fails = true;
    assert(second.init() == ESP_FAIL);
    assert(!rigs[1].encoder_live && !rigs[1].foc_live);
    assert(rigs[0].encoder_live && rigs[0].foc_live && rigs[0].enable_level == 1);
    rigs[1].init_fails = false;
    assert(second.init() == ESP_OK); // 失败后资源登记也已释放，可以重试。
    int64_t time_before = now_us;
    assert(second.calibrate() == ESP_ERR_INVALID_STATE);
    assert(now_us == time_before && rigs[0].enable_level == 1);
    first.stop();
    assert(second.calibrate() == ESP_OK);
    second.deinit();
    second.deinit();
    assert(second.setSpeed(1) == ESP_ERR_INVALID_STATE);
    assert(rigs[0].foc_live && rigs[0].encoder_live);
}

static void advance_plant(int i, float& speed, float load)
{
    auto& rig = rigs[i];
    float input = rig.enable_level ? rig.last_vq : 0;
    speed += (input - speed - load) * 0.001f / 0.15f;
    rig.raw_angle = std::fmod(rig.raw_angle + rig.direction * speed * tau * 0.001f, tau);
    if (rig.raw_angle < 0) rig.raw_angle += tau;
}

static void test_two_independent_speed_loops()
{
    test_reset(1, -1);
    auto& second_config = rigs[1].config;
    second_config.pole_pairs = 7;
    second_config.foc.dc_bus_voltage = 9;
    second_config.align_voltage_v = 2;
    second_config.speed.kp = 0.8f;
    second_config.speed.ki = 3.0f;
    second_config.speed.voltage_limit_v = 3;
    second_config.startup.speed_rps = 2;
    second_config.startup.direction = MOTOR_DIRECTION_REVERSE;

    Motor first(rigs[0].config), second(second_config);
    assert(first.init() == ESP_OK && second.init() == ESP_OK);
    assert(first.calibrate() == ESP_OK && second.calibrate() == ESP_OK);
    rigs[0].follow_scan = rigs[1].follow_scan = false;
    now_us += 5000000; // 校准第二台和等待，都不能导致第一台一启动就超时。
    assert(first.start() == ESP_OK && second.start() == ESP_OK);
    float speeds[2]{};
    for (int i = 0; i < 10000; ++i) {
        advance_plant(0, speeds[0], 0.4f);
        advance_plant(1, speeds[1], 0.2f);
        now_us += 1000;
        assert(first.update() == ESP_OK && second.update() == ESP_OK);
        assert(std::fabs(state_of(first).vq_v) <= rigs[0].config.speed.voltage_limit_v);
        assert(std::fabs(state_of(second).vq_v) <= second_config.speed.voltage_limit_v);
    }
    near(speeds[0], 1, 0.02);
    near(speeds[1], -2, 0.02);
    near(state_of(first).speed_rps, 1, 0.02);
    near(state_of(second).speed_rps, -2, 0.02);
    near(state_of(second).vq_limit_v, 9 / std::sqrt(3.0));
    assert(state_of(first).sensor_direction == 1 && state_of(second).sensor_direction == -1);

    int second_reads = rigs[1].reads;
    float second_vq = rigs[1].last_vq;
    rigs[0].read_fails = true;
    now_us += 1000;
    assert(first.update() == ESP_FAIL);
    assert(rigs[1].reads == second_reads && rigs[1].enable_level == 1);
    near(rigs[1].last_vq, second_vq);
    first.deinit();
    for (int i = 0; i < 1000; ++i) {
        advance_plant(1, speeds[1], 0.2f);
        now_us += 1000;
        assert(second.update() == ESP_OK);
    }
    near(speeds[1], -2, 0.02);
    assert(!rigs[0].foc_live && rigs[1].foc_live && rigs[1].encoder_live);
    assert(state_of(second).fault == ESP_OK);
}

static void test_sampling_limits_are_per_instance()
{
    test_reset(1, -1);
    rigs[1].config.speed.max_sample_interval_ms = 40;
    Motor first(rigs[0].config), second(rigs[1].config);
    assert(first.init() == ESP_OK && second.init() == ESP_OK);
    assert(first.calibrate() == ESP_OK && second.calibrate() == ESP_OK);
    rigs[0].follow_scan = rigs[1].follow_scan = false;
    assert(first.start() == ESP_OK && second.start() == ESP_OK);
    now_us += 21000;
    assert(first.update() == ESP_ERR_INVALID_STATE);
    assert(second.update() == ESP_OK);
    assert(!state_of(first).calibrated && state_of(second).enabled);
}

static void simulate_position(Motor& motor, float& speed, int samples, float load = 0.2f)
{
    for (int i = 0; i < samples; ++i) {
        auto before = state_of(motor);
        assert(motor.setPosition(before.target_position_deg) == ESP_OK);
        // 位置方向来自误差，存储速度模式方向不能破坏当前位置 PI 的积分。
        assert(motor.setDirection(i % 2 ? MOTOR_DIRECTION_FORWARD : MOTOR_DIRECTION_REVERSE) == ESP_OK);
        advance_plant(0, speed, load);
        now_us += 1000;
        assert(motor.update() == ESP_OK);
        auto state = state_of(motor);
        assert(state.mode == MOTOR_MODE_POSITION);
        assert(std::fabs(state.vq_v) <= motor.config().speed.voltage_limit_v);
        assert(std::fabs(state.reference_speed_rps) <= motor.config().position.max_speed_rps + 1e-6f);
        assert(std::fabs(state.reference_speed_rps - before.reference_speed_rps)
               <= motor.config().speed.acceleration_rps2 * 0.001f + 1e-6f);
    }
}

static void test_position_control(int sensor_direction)
{
    test_reset(sensor_direction, -1);
    auto config = rigs[0].config;
    config.position.wrap_enabled = false;
    config.startup.mode = MOTOR_MODE_POSITION;
    config.startup.position_deg = 90;
    config.startup.direction = MOTOR_DIRECTION_REVERSE;
    Motor motor(config);
    assert(motor.setPosition(90) == ESP_ERR_INVALID_STATE);
    assert(motor.init() == ESP_OK);
    assert(motor.setPosition(90) == ESP_ERR_INVALID_STATE);
    assert(motor.calibrate() == ESP_OK);
    rigs[0].follow_scan = false;
    now_us += 5000000;
    assert(motor.start() == ESP_OK);
    near(state_of(motor).target_position_deg, 90);
    assert(motor.setPosition(NAN) == ESP_ERR_INVALID_ARG);
    assert(motor.setPosition(INFINITY) == ESP_ERR_INVALID_ARG);
    near(state_of(motor).target_position_deg, 90);
    for (double invalid : {-0.01, 359.91, 360.0, 720.0, -90.0}) {
        assert(motor.setPosition(invalid) == ESP_ERR_INVALID_ARG);
        near(state_of(motor).target_position_deg, 90);
    }
    float speed = 0;
    simulate_position(motor, speed, 8000);
    near(state_of(motor).position_deg, 90, 1.0);
    near(speed, 0, 0.01);
    near(rigs[0].last_vq, 0.2, 0.03); // 保持外加载荷需要保留速度环积分。

    const double targets[] = {180, 270, 0, 359.9, 90};
    for (double target : targets) {
        assert(motor.setPosition(target) == ESP_OK);
        simulate_position(motor, speed, 10000);
        near(state_of(motor).position_deg, target, 1.0);
        near(speed, 0, 0.01);
        near(state_of(motor).position_rad * sensor_direction * 180.0 / std::numbers::pi,
             state_of(motor).position_deg);
    }
    // 模拟外力将轴推离 45°，仍应返回原目标。
    rigs[0].raw_angle = std::fmod(rigs[0].raw_angle + sensor_direction * tau / 8 + tau, tau);
    simulate_position(motor, speed, 10000);
    near(state_of(motor).position_deg, 90, 1.0);

    assert(motor.setSpeed(0.5f) == ESP_OK);
    assert(state_of(motor).mode == MOTOR_MODE_SPEED);
    assert(motor.setVq(-1) == ESP_OK);
    assert(state_of(motor).mode == MOTOR_MODE_VQ);
    assert(motor.setPosition(90) == ESP_OK);
    near(state_of(motor).vq_v, 0);
    now_us += 21000;
    assert(motor.update() == ESP_ERR_INVALID_STATE);
    assert(!state_of(motor).enabled && rigs[0].enable_level == 0);
    assert(motor.setPosition(0) == ESP_ERR_INVALID_STATE);
    rigs[0].follow_scan = true;
    rigs[0].previous_electrical = 0.75f * tau;
    assert(motor.calibrate() == ESP_OK);
    near(state_of(motor).position_deg, 0);
    near(state_of(motor).target_position_deg, 0);
    rigs[0].follow_scan = false;
    assert(motor.start() == ESP_OK);
    rigs[0].read_fails = true;
    assert(motor.update() == ESP_FAIL);
    assert(!state_of(motor).enabled && rigs[0].enable_level == 0);
}

static void place_stopped_motor(Motor& motor, double degrees)
{
    motor.stop();
    double change = degrees - state_of(motor).position_deg;
    /* 与真实 1 ms 采样一致：每步不跨越零点保护的 45° 上限。 */
    int samples = (int)std::ceil(std::fabs(change) / 30.0);
    if (samples < 1) samples = 1;
    float delta = (float)(rigs[0].direction * change / samples / 360.0 * tau);
    for (int i = 0; i < samples; ++i) {
        rigs[0].raw_angle = std::fmod(rigs[0].raw_angle + delta + tau, tau);
        now_us += 1000;
        assert(motor.update() == ESP_OK);
    }
    for (int i = 0; i < 500; ++i) {
        now_us += 1000;
        assert(motor.update() == ESP_OK);
    }
    near(state_of(motor).position_deg, degrees, 0.01);
}

static void test_position_wrapping(int sensor_direction)
{
    test_reset(sensor_direction, -1);
    auto config = rigs[0].config;
    config.position.wrap_enabled = true;
    config.startup.mode = MOTOR_MODE_POSITION;
    config.startup.position_deg = 720; // 开启回绕后是 0°，不是两圈运动。
    Motor motor(config);
    assert(motor.init() == ESP_OK && motor.calibrate() == ESP_OK);
    rigs[0].follow_scan = false;
    assert(motor.start() == ESP_OK);
    near(state_of(motor).target_position_deg, 0);
    near(state_of(motor).resolved_target_deg, 0);
    assert(motor.setPosition(180) == ESP_OK);
    near(state_of(motor).resolved_target_deg, 180); // 等距离固定取正方向。
    rigs[0].raw_angle = std::fmod(rigs[0].raw_angle - sensor_direction * tau / 36000 + tau, tau);
    now_us += 1000;
    assert(motor.update() == ESP_OK);
    assert(motor.setPosition(540) == ESP_OK); // 等价目标不因跨过半圈边界而换路。
    near(state_of(motor).resolved_target_deg, 180);

    struct Route { double start, target, delta; };
    const Route routes[] = {
        {270, 0, 90}, {10, 350, -20}, {350, 10, 20}, {0, 270, -90},
        {990, 0, 90}, {-90, 0, 90}, {10, -10, -20}, {350, 370, 20},
    };
    for (const auto& route : routes) {
        place_stopped_motor(motor, route.start);
        assert(motor.setPosition(route.target) == ESP_OK);
        auto state = state_of(motor);
        near(state.resolved_target_deg - state.position_deg, route.delta, 0.01);
        assert(state.target_position_deg >= 0 && state.target_position_deg < 360);
        double chosen = state.resolved_target_deg;
        assert(motor.setPosition(route.target + 360) == ESP_OK);
        near(state_of(motor).resolved_target_deg, chosen);
    }

    place_stopped_motor(motor, 0);
    assert(motor.setPosition(0.1) == ESP_OK);
    rigs[0].raw_angle = std::fmod(
        rigs[0].raw_angle - sensor_direction * (179.95f / 360.0f) * tau + tau, tau);
    now_us += 1000;
    assert(motor.update() == ESP_OK);
    assert(motor.setPosition(360.1) == ESP_OK);
    near(state_of(motor).resolved_target_deg, 0.1);

    place_stopped_motor(motor, 0);
    assert(motor.setPosition(0) == ESP_OK);
    float speed = 0;
    const double targets[] = {90, 180, 270, 0, 90, 180, 270, 0};
    for (int i = 0; i < 8; ++i) {
        assert(motor.setPosition(targets[i]) == ESP_OK);
        near(state_of(motor).resolved_target_deg, (i + 1) * 90.0);
        simulate_position(motor, speed, 10000);
        near(state_of(motor).position_deg, (i + 1) * 90.0, 1.0);
        near(state_of(motor).target_position_deg, targets[i]);
    }
}

static void test_position_config_validation()
{
    test_reset(1, -1);
    auto invalid = rigs[0].config;
    invalid.position.kp = 0;
    Motor zero_gain(invalid);
    assert(zero_gain.init() == ESP_ERR_INVALID_ARG);
    invalid = rigs[0].config;
    invalid.position.max_speed_rps = invalid.speed.max_speed_rps + 1;
    Motor too_fast(invalid);
    assert(too_fast.init() == ESP_ERR_INVALID_ARG);
    invalid = rigs[0].config;
    invalid.position.tolerance_deg = -1;
    Motor negative_tolerance(invalid);
    assert(negative_tolerance.init() == ESP_ERR_INVALID_ARG);
    invalid = rigs[0].config;
    invalid.startup.position_deg = NAN;
    Motor invalid_target(invalid);
    assert(invalid_target.init() == ESP_ERR_INVALID_ARG);
    assert(gpio_calls == 0);
    for (double target : {-0.01, 359.91, 360.0}) {
        invalid = rigs[0].config;
        invalid.position.wrap_enabled = false;
        invalid.startup.position_deg = target;
        Motor outside_range(invalid);
        assert(outside_range.init() == ESP_ERR_INVALID_ARG);
        assert(gpio_calls == 0);
    }
}

static void test_position_and_speed_independence()
{
    test_reset(-1, 1);
    auto first_config = rigs[0].config;
    first_config.position.wrap_enabled = false;
    first_config.startup.mode = MOTOR_MODE_POSITION;
    first_config.startup.position_deg = 270;
    first_config.position.max_speed_rps = 0.75f;
    Motor first(first_config), second(rigs[1].config);
    assert(first.init() == ESP_OK && second.init() == ESP_OK);
    assert(first.calibrate() == ESP_OK && second.calibrate() == ESP_OK);
    rigs[0].follow_scan = rigs[1].follow_scan = false;
    assert(first.start() == ESP_OK && second.start() == ESP_OK);
    float speeds[2]{};
    for (int i = 0; i < 12000; ++i) {
        advance_plant(0, speeds[0], 0);
        advance_plant(1, speeds[1], 0);
        now_us += 1000;
        assert(first.update() == ESP_OK && second.update() == ESP_OK);
        assert(std::fabs(state_of(first).reference_speed_rps) <= 0.750001f);
    }
    near(state_of(first).position_deg, 270, 1.0);
    near(speeds[0], 0, 0.01);
    near(speeds[1], 1, 0.02);
    assert(state_of(second).mode == MOTOR_MODE_SPEED);
    near(state_of(second).target_speed_rps, 1);
}

static void test_wrap_config_is_per_motor()
{
    test_reset(1, -1);
    auto first_config = rigs[0].config;
    auto second_config = rigs[1].config;
    first_config.position.wrap_enabled = true;
    second_config.position.wrap_enabled = false;
    Motor first(first_config), second(second_config);
    assert(first.init() == ESP_OK && second.init() == ESP_OK);
    assert(first.calibrate() == ESP_OK && second.calibrate() == ESP_OK);
    rigs[0].follow_scan = rigs[1].follow_scan = false;
    assert(first.setPosition(270) == ESP_OK && second.setPosition(270) == ESP_OK);
    near(state_of(first).resolved_target_deg, -90);
    near(state_of(second).resolved_target_deg, 270);
    assert(first.setPosition(360) == ESP_OK);
    assert(second.setPosition(360) == ESP_ERR_INVALID_ARG);
    near(state_of(second).target_position_deg, 270);
}

static void test_startup_modes()
{
    test_reset(1, -1);
    auto config = rigs[0].config;
    config.startup.run = false;
    {
        Motor motor(config);
        assert(motor.init() == ESP_OK && motor.calibrate() == ESP_OK);
        rigs[0].follow_scan = false;
        assert(motor.start() == ESP_OK);
        assert(!state_of(motor).enabled && rigs[0].enable_level == 0);
    }
    test_reset(1, -1);
    config.startup.run = true;
    config.startup.mode = MOTOR_MODE_VQ;
    config.startup.direction = MOTOR_DIRECTION_REVERSE;
    config.startup.vq_v = 1.5f;
    Motor motor(config);
    assert(motor.init() == ESP_OK && motor.calibrate() == ESP_OK);
    rigs[0].follow_scan = false;
    assert(motor.start() == ESP_OK && motor.update() == ESP_OK);
    near(rigs[0].last_vq, -1.5);
    assert(state_of(motor).mode == MOTOR_MODE_VQ);
    motor.stop();
    now_us += 5000000;
    assert(motor.start() == ESP_OK);
    near(state_of(motor).vq_v, -1.5);
}

int main()
{
    assert(run_motor_tests() == 0);
    test_config_and_lifetime();
    test_conflicts_and_failed_init();
    test_two_independent_speed_loops();
    test_sampling_limits_are_per_instance();
    test_startup_modes();
    std::puts("PASS: Motor config/lifetime, two independent PI loops, resource conflicts and fault isolation");
    test_position_config_validation();
    test_position_control(1);
    test_position_control(-1);
    test_position_wrapping(1);
    test_position_wrapping(-1);
    test_wrap_config_is_per_motor();
    test_position_and_speed_independence();
    std::puts("PASS: position loop, shortest-path wrapping, bounded targets, holding, modes and faults");
}
"""


SPI_HARNESS = r"""
#include <assert.h>
#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "mt6701.h"

struct spi_device_s { spi_host_device_t host; };
static struct spi_device_s devices[3] = {{SPI1_HOST}, {SPI2_HOST}, {SPI3_HOST}};
static bool bus_live[3], device_live[3];
static int free_calls[3], fail_add_host = -1;
static int raw_override = -1;
static bool transfer_fails;
static uint8_t status_override, crc_override;
static unsigned anomaly_counts[3];
static mt6701_handle_t last_anomaly_encoder;

static void observe_anomaly(mt6701_handle_t encoder, mt6701_anomaly_t anomaly, void *context)
{
    assert(context == anomaly_counts && encoder);
    ++anomaly_counts[anomaly];
    last_anomaly_encoder = encoder;
}

esp_err_t spi_bus_initialize(spi_host_device_t host, const spi_bus_config_t *config, int dma)
{
    assert(host == SPI2_HOST || host == SPI3_HOST);
    assert(config->mosi_io_num == -1 && config->max_transfer_sz == 3 && dma == SPI_DMA_DISABLED);
    if (bus_live[host]) return ESP_ERR_INVALID_STATE;
    bus_live[host] = true;
    return ESP_OK;
}
esp_err_t spi_bus_free(spi_host_device_t host)
{
    assert(bus_live[host] && !device_live[host]);
    ++free_calls[host];
    bus_live[host] = false;
    return ESP_OK;
}
esp_err_t spi_bus_add_device(spi_host_device_t host, const spi_device_interface_config_t *config,
                           spi_device_handle_t *device)
{
    assert(bus_live[host] && !device_live[host]);
    assert(config->queue_size == 1 && config->clock_speed_hz == 1000000 && config->mode == 1);
    assert(config->spics_io_num == (host == SPI2_HOST ? 47 : 10));
    if ((int)host == fail_add_host) return ESP_FAIL;
    device_live[host] = true;
    *device = &devices[host];
    return ESP_OK;
}
esp_err_t spi_bus_remove_device(spi_device_handle_t device)
{
    assert(device_live[device->host]);
    device_live[device->host] = false;
    return ESP_OK;
}
esp_err_t spi_device_transmit(spi_device_handle_t device, spi_transaction_t *transaction)
{
    assert(device_live[device->host] && transaction->length == 24 && transaction->rxlength == 0);
    if (transfer_fails) return ESP_FAIL;
    uint16_t raw = raw_override >= 0 ? (uint16_t)raw_override
                                      : (device->host == SPI2_HOST ? 4096 : 12288);
    uint8_t *bytes = transaction->rx_buffer;
    bytes[0] = (uint8_t)(raw >> 6);
    bytes[1] = (uint8_t)((raw << 2) | (status_override >> 2));
    bytes[2] = (uint8_t)((status_override << 6) | crc_override);
    return ESP_OK;
}

static uint32_t gpio_levels[49];
static uint32_t gpio_input_bits;
static int gpio_input_bit_index;
static int gpio_delay_calls;
esp_err_t gpio_set_direction(int pin, int mode)
{
    assert(pin >= 0 && pin <= 48 && (mode == GPIO_MODE_INPUT || mode == GPIO_MODE_OUTPUT));
    return ESP_OK;
}
esp_err_t gpio_set_level(int pin, uint32_t level)
{
    assert(pin >= 0 && pin <= 48);
    gpio_levels[pin] = level;
    return ESP_OK;
}
int gpio_get_level(int pin)
{
    assert(pin >= 0 && pin <= 48);
    return (gpio_input_bits >> (23 - gpio_input_bit_index++)) & 1u;
}
void esp_rom_delay_us(uint32_t us)
{
    assert(us == 5);
    ++gpio_delay_calls;
}

int main(void)
{
    mt6701_set_anomaly_callback(observe_anomaly, anomaly_counts);
    const mt6701_config_t first_config = {
        .host = SPI2_HOST, .do_gpio = 38, .clk_gpio = 39, .csn_gpio = 47, .clock_hz = 1000000,
    };
    const mt6701_config_t second_config = {
        .host = SPI3_HOST, .do_gpio = 8, .clk_gpio = 9, .csn_gpio = 10, .clock_hz = 1000000,
    };
    mt6701_config_t invalid = first_config;
    invalid.host = SPI1_HOST;
    assert(!mt6701_init(&invalid));
    invalid = first_config;
    invalid.clock_hz = 0;
    assert(!mt6701_init(&invalid));

    mt6701_handle_t first = mt6701_init(&first_config);
    assert(first && !mt6701_init(&first_config)); // 不能释放已有实例占用的 SPI2。
    assert(bus_live[SPI2_HOST] && device_live[SPI2_HOST] && free_calls[SPI2_HOST] == 0);
    mt6701_handle_t second = mt6701_init(&second_config);
    assert(second);
    assert(fabsf(mt6701_get_raw_radians(first) - 0.5f * (float)M_PI) < 1e-5f);
    assert(fabsf(mt6701_get_raw_radians(second) - 1.5f * (float)M_PI) < 1e-5f);
    assert(anomaly_counts[MT6701_ANOMALY_ANGLE_JUMP] == 0); // 首帧和不同实例不互相比。
    mt6701_diagnostic_frame_t frames[MT6701_DIAGNOSTIC_FRAME_COUNT] = {};
    assert(mt6701_copy_recent_frames(first, frames, MT6701_DIAGNOSTIC_FRAME_COUNT) == 1);
    assert(frames[0].raw_angle == 4096 && frames[0].rx[0] == 0x40 && frames[0].rx[1] == 0);
    mt6701_deinit(first);
    assert(!bus_live[SPI2_HOST] && bus_live[SPI3_HOST] && device_live[SPI3_HOST]);
    assert(free_calls[SPI2_HOST] == 1 && free_calls[SPI3_HOST] == 0);

    fail_add_host = SPI2_HOST;
    assert(!mt6701_init(&first_config)); // add_device 失败只回滚本次申请的总线。
    assert(!bus_live[SPI2_HOST] && free_calls[SPI2_HOST] == 2);
    assert(fabsf(mt6701_get_raw_radians(second) - 1.5f * (float)M_PI) < 1e-5f);
    fail_add_host = -1;
    first = mt6701_init(&first_config);
    assert(first);
    mt6701_deinit(second);
    assert(bus_live[SPI2_HOST] && !bus_live[SPI3_HOST]);
    assert(fabsf(mt6701_get_raw_radians(first) - 0.5f * (float)M_PI) < 1e-5f);
    raw_override = 16380;
    assert(fabsf(mt6701_get_raw_radians(first)
                 - (float)16380 * (float)M_PI / 8192.0f) < 1e-5f);
    raw_override = 8194;
    assert(fabsf(mt6701_get_raw_radians(first)
                 - (float)2 * (float)M_PI / 8192.0f) < 1e-5f);
    raw_override = 8207;
    assert(fabsf(mt6701_get_raw_radians(first)
                 - (float)15 * (float)M_PI / 8192.0f) < 1e-5f);
    raw_override = 1364;
    assert(fabsf(mt6701_get_raw_radians(first)
                 - (float)1364 * (float)M_PI / 8192.0f) < 1e-5f);
    raw_override = 9563;
    assert(fabsf(mt6701_get_raw_radians(first)
                 - (float)1371 * (float)M_PI / 8192.0f) < 1e-5f);
    raw_override = 55;
    assert(fabsf(mt6701_get_raw_radians(first)
                 - (float)55 * (float)M_PI / 8192.0f) < 1e-5f);
    raw_override = 8247;
    assert(fabsf(mt6701_get_raw_radians(first)
                 - (float)55 * (float)M_PI / 8192.0f) < 1e-5f);
    raw_override = 8237;
    assert(fabsf(mt6701_get_raw_radians(first)
                 - (float)45 * (float)M_PI / 8192.0f) < 1e-5f);
    raw_override = 16380;
    assert(fabsf(mt6701_get_raw_radians(first)
                 - (float)16380 * (float)M_PI / 8192.0f) < 1e-5f);
    raw_override = -1;
    assert(anomaly_counts[MT6701_ANOMALY_ANGLE_JUMP] == 6); // 包括被 D13 修正掩盖的跳变。
    assert(last_anomaly_encoder == first);
    mt6701_deinit(first);

    first = mt6701_init(&first_config);
    assert(first);
    raw_override = 16380;
    assert(mt6701_get_raw_radians(first) > 0);
    raw_override = 2;
    assert(mt6701_get_raw_radians(first) > 0);
    raw_override = 16380;
    assert(mt6701_get_raw_radians(first) > 0);
    assert(anomaly_counts[MT6701_ANOMALY_ANGLE_JUMP] == 6); // 两个方向正常跨零不触发。
    raw_override = 2044; // 最短差恰好 45 deg，不触发。
    assert(mt6701_get_raw_radians(first) > 0);
    assert(anomaly_counts[MT6701_ANOMALY_ANGLE_JUMP] == 6);
    raw_override = 4093; // 超过阈值 1 count；只报告，返回值不变。
    assert(fabsf(mt6701_get_raw_radians(first) - 4093.0f * (float)M_PI / 8192.0f) < 1e-5f);
    assert(anomaly_counts[MT6701_ANOMALY_ANGLE_JUMP] == 7);
    transfer_fails = true;
    assert(mt6701_get_raw_radians(first) < 0);
    assert(anomaly_counts[MT6701_ANOMALY_TRANSFER_FAILED] == 1);
    transfer_fails = false;
    for (status_override = 1; status_override <= 3; ++status_override) {
        assert(mt6701_get_raw_radians(first) < 0);
    }
    assert(anomaly_counts[MT6701_ANOMALY_MAGNETIC_STATUS] == 3);
    for (status_override = 0; status_override <= 12; status_override += 4) {
        crc_override = 0x3f; // 未确认的 CRC 算法及 Mg 高位均不触发指示。
        assert(mt6701_get_raw_radians(first) > 0);
    }
    assert(anomaly_counts[MT6701_ANOMALY_ANGLE_JUMP] == 7);
    assert(anomaly_counts[MT6701_ANOMALY_MAGNETIC_STATUS] == 3);
    mt6701_set_anomaly_callback(NULL, NULL);
    transfer_fails = true;
    assert(mt6701_get_raw_radians(first) < 0);
    assert(anomaly_counts[MT6701_ANOMALY_TRANSFER_FAILED] == 1);
    transfer_fails = false;
    status_override = crc_override = 0;
    raw_override = -1;
    mt6701_deinit(first);

    mt6701_config_t software_config = first_config;
    software_config.use_software_ssi = true;
    gpio_input_bits = ((uint32_t)8194 << 10); /* D13..D0 + Mg=0 + CRC=0 */
    gpio_input_bit_index = gpio_delay_calls = 0;
    mt6701_handle_t software = mt6701_init(&software_config);
    assert(software && gpio_levels[47] == 1 && gpio_levels[39] == 0);
    assert(fabsf(mt6701_get_raw_radians(software)
                 - (float)8194 * (float)M_PI / 8192.0f) < 1e-5f);
    assert(gpio_input_bit_index == 24 && gpio_delay_calls == 49);
    mt6701_deinit(software);
    assert(gpio_levels[47] == 1 && gpio_levels[39] == 0 && !bus_live[SPI2_HOST]);
    puts("PASS: real MT6701 driver uses independent SPI hosts and software SSI diagnostic");
    puts("PASS: pre-correction jumps and SSI faults are observed without changing samples; wrap/CRC do not trigger");
}
"""


APP_MOTOR_STUB = r"""
#pragma once
#include "motor.h"
namespace app_test {
void created();
esp_err_t calibrated();
void started();
void commanded(double degrees);
esp_err_t updated();
void stopped();
uint32_t diagnostic_sequence();
}
// 这里只替换电机硬件对象，实际编译并运行 main/main.cpp 的调度逻辑。
class Motor {
public:
    using State = motor_state_t;
    using ZeroCrossDiagnostic = motor_zero_cross_diagnostic_t;

    explicit Motor(const motor_config_t& config) : config_(config) { app_test::created(); }
    ~Motor() { stop(); }
    esp_err_t init() { return ESP_OK; }
    esp_err_t calibrate() { return app_test::calibrated(); }
    esp_err_t start() { app_test::started(); return ESP_OK; }
    esp_err_t setPosition(double degrees) { app_test::commanded(degrees); return ESP_OK; }
    esp_err_t update() { return app_test::updated(); }
    esp_err_t getState(State& state) const {
        state = {};
        return ESP_OK;
    }
    esp_err_t getZeroCrossDiagnostic(ZeroCrossDiagnostic& diagnostic) const {
        diagnostic = {};
        diagnostic.sequence = app_test::diagnostic_sequence();
        return ESP_OK;
    }
    void stop() { app_test::stopped(); }
    const motor_config_t& config() const { return config_; }
    const char* name() const { return config_.name; }
private:
    motor_config_t config_;
};
"""

APP_HARNESS = r"""
#include <array>
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include "Motor.hpp"
#include "motors.h"
#include "esp_timer.h"
#include "driver/gpio.h"
#include "freertos/queue.h"
#include "freertos/task.h"

extern "C" void app_main(void);
namespace app_test {
struct Command { double degrees; int64_t time_us; };
std::array<Command, 8> commands{};
int command_count, update_count, object_count, stop_count;
int task_count, queue_count, telemetry_sends, diagnostic_sends;
std::array<unsigned, 3> queue_lengths{};
int64_t clock_us, started_us, last_update_us;
esp_timer_create_args_t probe_args{};
uint64_t probe_period_us;
int64_t next_probe_us;
bool probe_running, probe_output;
int probe_write_count;
uint32_t probe_level;
bool calibration_fails, quiet_run;
mt6701_anomaly_callback_t anomaly_callback;
void *anomaly_context;
void emit_anomaly(mt6701_anomaly_t anomaly) {
    assert(anomaly_callback);
    if (!quiet_run) anomaly_callback(nullptr, anomaly, anomaly_context);
}
void advance_time(int64_t until_us) {
    while (probe_running && next_probe_us <= until_us) {
        clock_us = next_probe_us;
        next_probe_us += probe_period_us;
        probe_args.callback(probe_args.arg);
    }
    clock_us = until_us;
}
void created() { assert(probe_running && anomaly_callback); ++object_count; }
esp_err_t calibrated() {
    advance_time(20001);
    assert(probe_level == 0);
    emit_anomaly(MT6701_ANOMALY_ANGLE_JUMP);
    advance_time(30000);
    assert(probe_level == (quiet_run ? 0u : 1u));
    advance_time(529999);
    assert(probe_level == (quiet_run ? 0u : 1u));
    advance_time(530000);
    assert(probe_level == 0); // 无后续异常时高电平维持 500 ms 后恢复低。
    advance_time(3404000);
    if (calibration_fails) {
        emit_anomaly(MT6701_ANOMALY_MAGNETIC_STATUS);
        return ESP_FAIL;
    }
    return ESP_OK;
}
void started() { started_us = last_update_us = clock_us; }
void commanded(double degrees) {
    assert(command_count < (int)commands.size());
    commands[command_count++] = {degrees, clock_us - started_us};
}
esp_err_t updated() {
    assert(clock_us - last_update_us == 1000); // 指示器不得阻塞控制更新。
    last_update_us = clock_us;
    ++update_count;
    if (update_count == 500 || update_count == 800) {
        emit_anomaly(MT6701_ANOMALY_ANGLE_JUMP);
    }
    if (update_count == 1250) assert(probe_level == (quiet_run ? 0u : 1u));
    if (update_count == 1350) assert(probe_level == 0); // 连续事件延长，停止后自动熄灭。
    if (clock_us - started_us >= 4500000) {
        emit_anomaly(MT6701_ANOMALY_TRANSFER_FAILED);
        return ESP_FAIL;
    }
    return ESP_OK;
}
void stopped() { ++stop_count; }
uint32_t diagnostic_sequence() { return (update_count >= 1500) + (update_count >= 3000); }
}
esp_err_t gpio_reset_pin(int pin) { assert(pin == 48); return ESP_OK; }
esp_err_t gpio_set_direction(int pin, int mode) {
    assert(pin == 48 && mode == GPIO_MODE_OUTPUT);
    app_test::probe_output = true;
    return ESP_OK;
}
esp_err_t gpio_set_level(int pin, uint32_t level) {
    using namespace app_test;
    assert(pin == 48 && level == (uint32_t)(probe_write_count % 2));
    ++probe_write_count;
    probe_level = level;
    return ESP_OK;
}
extern "C" void mt6701_set_anomaly_callback(mt6701_anomaly_callback_t callback, void *context) {
    assert(app_test::probe_running && app_test::object_count == 0);
    app_test::anomaly_callback = callback;
    app_test::anomaly_context = context;
}
esp_err_t esp_timer_create(const esp_timer_create_args_t *args, esp_timer_handle_t *handle) {
    assert(app_test::probe_output && args->callback);
    assert(args->dispatch_method == ESP_TIMER_TASK && args->skip_unhandled_events);
    app_test::probe_args = *args;
    *handle = &app_test::probe_args;
    return ESP_OK;
}
esp_err_t esp_timer_start_periodic(esp_timer_handle_t handle, uint64_t period_us) {
    assert(handle == &app_test::probe_args && period_us == 10000);
    app_test::probe_period_us = period_us;
    app_test::next_probe_us = app_test::clock_us + period_us;
    app_test::probe_running = true;
    return ESP_OK;
}
esp_err_t esp_timer_delete(esp_timer_handle_t) { assert(false); return ESP_FAIL; }
int64_t esp_timer_get_time(void) { return app_test::clock_us; }
TickType_t xTaskGetTickCount(void) { return (TickType_t)(app_test::clock_us / 1000); }
void vTaskDelay(TickType_t) { assert(false && "main must not sleep for the debug interval"); }
BaseType_t xTaskCreate(TaskFunction_t task, const char *name, uint32_t stack, void *queue,
                       unsigned priority, void *) {
    assert(task && queue && stack == 4096 && priority == tskIDLE_PRIORITY);
    assert(std::strcmp(name, "mt6701_uart") == 0 || std::strcmp(name, "mt6701_diag") == 0);
    ++app_test::task_count;
    return pdPASS;
}
QueueHandle_t xQueueCreate(unsigned length, size_t item_size) {
    using namespace app_test;
    assert(item_size > 0 && (length == 4 || length == 8));
    assert(++queue_count < (int)queue_lengths.size());
    queue_lengths[queue_count] = length;
    return reinterpret_cast<QueueHandle_t>(static_cast<uintptr_t>(queue_count));
}
BaseType_t xQueueSend(QueueHandle_t queue, const void *item, TickType_t wait) {
    using namespace app_test;
    assert(item && wait == 0);
    const auto index = reinterpret_cast<uintptr_t>(queue);
    assert(index > 0 && index <= static_cast<uintptr_t>(queue_count));
    if (queue_lengths[index] == 8) ++telemetry_sends;
    else ++diagnostic_sends;
    return pdFALSE; // 模拟队列持续满：仍须每 1 ms 更新，不能等待串口。
}
BaseType_t xQueueReceive(QueueHandle_t, void *, TickType_t) { return pdFALSE; }
void vTaskDelayUntil(TickType_t *previous_wake, TickType_t increment) {
    assert(increment == 1);
    *previous_wake += increment;
    app_test::advance_time((int64_t)*previous_wake * 1000);
}

int main(int argc, char **argv) {
    using namespace app_test;
    calibration_fails = argc > 1 && std::strcmp(argv[1], "calibration-fails") == 0;
    quiet_run = argc > 1 && std::strcmp(argv[1], "quiet") == 0;
    app_main();
    if (calibration_fails) {
        assert(object_count == 1 && update_count == 0 && stop_count > 0);
        advance_time(3410000);
        assert(probe_running && probe_level == 1);
        advance_time(3910000);
        assert(probe_level == 0 && probe_write_count == 5);
        std::puts("PASS: calibration SSI failure remains visible after motor cleanup, then clears");
        return 0;
    }
    assert(object_count == 1 && update_count == 4500);
    const int expected_tasks = MT6701_ABSOLUTE_POSITION_UART_ENABLED
                             + MT6701_ZERO_CROSS_DIAGNOSTIC_UART_ENABLED;
    assert(task_count == expected_tasks && queue_count == expected_tasks);
    const int expected_telemetry = MT6701_ABSOLUTE_POSITION_UART_ENABLED
        ? 1 + 4498 / MT6701_ABSOLUTE_POSITION_UART_INTERVAL_MS : 0;
    assert(telemetry_sends == expected_telemetry);
    assert(diagnostic_sends == (MT6701_ZERO_CROSS_DIAGNOSTIC_UART_ENABLED ? 2 : 0));
#if MOTOR1_POSITION_DEBUG_ENABLED
    constexpr int64_t command_interval_us = (int64_t)MOTOR1_POSITION_DEBUG_INTERVAL_MS * 1000;
    constexpr size_t target_count = sizeof(MOTOR1_POSITION_DEBUG_TARGETS_DEG)
                                  / sizeof(MOTOR1_POSITION_DEBUG_TARGETS_DEG[0]);
    assert(command_count == 1 + (4500000 - 1000) / command_interval_us);
    for (int i = 0; i < command_count; ++i) {
        assert(commands[i].degrees == MOTOR1_POSITION_DEBUG_TARGETS_DEG[i % target_count]);
        assert(commands[i].time_us == 1000 + (int64_t)i * command_interval_us);
    }
#else
    assert(command_count == 0);
#endif
    assert(stop_count > 0); // 主循环遇到更新故障停机并退出，析构同样执行。
    assert(probe_running && probe_level == 0);
    advance_time(7910000); // 读取故障已导致 app_main 返回，定时任务仍能显示并结束脉冲。
    assert(probe_level == (quiet_run ? 0u : 1u));
    advance_time(8410000);
    assert(probe_level == 0 && probe_write_count == (quiet_run ? 1 : 7));
    std::puts("PASS: GPIO48 is low without anomalies; 500 ms indication retriggers without blocking control");
    std::puts("PASS: real main loop preserves the configured debug-target mode while updating every 1 ms");
    std::puts("PASS: enabled log tasks retain 4096-byte stacks; full telemetry/diagnostic queues never block control");
}
"""


def run_app_tests(cxx, flags, env):
    app_stubs_dir = BUILD / "app_stubs"
    app_stubs_dir.mkdir(exist_ok=True)
    (app_stubs_dir / "Motor.hpp").write_text(APP_MOTOR_STUB, encoding="utf-8")
    app_harness = BUILD / "test_app.cpp"
    app_harness.write_text(APP_HARNESS, encoding="utf-8")
    app_executable = BUILD / ("test_app.exe" if os.name == "nt" else "test_app")
    subprocess.run([cxx, "-std=c++20", "-DOPEN_LOOP_TEST_ENABLED=0", f"-I{app_stubs_dir}", *flags,
                    str(ROOT / "main/main.cpp"), str(app_harness), "-o", str(app_executable)],
                   check=True, env=env)
    subprocess.run([str(app_executable)], check=True, env=env)
    subprocess.run([str(app_executable), "calibration-fails"], check=True, env=env)
    subprocess.run([str(app_executable), "quiet"], check=True, env=env)


def run_ssi_tests(compiler, flags, env):
    spi_harness = BUILD / "test_mt6701_hosts.c"
    spi_harness.write_text(SPI_HARNESS, encoding="utf-8")
    spi_executable = BUILD / ("test_mt6701.exe" if os.name == "nt" else "test_mt6701")
    subprocess.run([compiler, "-std=gnu11", *flags, str(ROOT / "usr/mt6701/mt6701.c"),
                    str(spi_harness), "-lm", "-o", str(spi_executable)], check=True, env=env)
    subprocess.run([str(spi_executable)], check=True, env=env)


def run_open_loop_tests(cxx, flags, env):
    executable = BUILD / ("test_open_loop.exe" if os.name == "nt" else "test_open_loop")
    subprocess.run([cxx, "-std=c++20", "-DOPEN_LOOP_TEST_ENABLED=1", *flags,
                    f"-I{ROOT / 'main'}", str(ROOT / "main/main.cpp"),
                    str(ROOT / "main/open_loop_test.cpp"), str(ROOT / "tests/test_open_loop.cpp"),
                    "-o", str(executable)], check=True, env=env)
    subprocess.run([str(executable)], check=True, env=env)


def main():
    compiler = shutil.which(os.environ.get("CC", "gcc"))
    if not compiler:
        raise SystemExit("A host C compiler is required (gcc, or set CC).")
    cxx = shutil.which(os.environ.get("CXX", "g++"))
    if not cxx:
        raise SystemExit("A host C++ compiler is required (g++, or set CXX).")
    BUILD.mkdir(parents=True, exist_ok=True)
    stubs_dir = BUILD / "stubs"
    for name, content in STUBS.items():
        target = stubs_dir / name
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text(content, encoding="utf-8")
    harness = BUILD / "test_motor.c"
    harness.write_text(HARNESS, encoding="utf-8")
    cpp_harness = BUILD / "test_motor_class.cpp"
    cpp_harness.write_text(CPP_HARNESS, encoding="utf-8")
    executable = BUILD / ("test_motor.exe" if os.name == "nt" else "test_motor")
    includes = [stubs_dir, ROOT / "usr/motor", ROOT / "usr/foc",
                ROOT / "usr/mt6701", ROOT / "config"]
    flags = ["-Wall", "-Wextra", "-Werror", "-O2"]
    flags.extend(f"-I{path}" for path in includes)
    env = dict(os.environ)
    env["PATH"] = os.pathsep.join([str(Path(compiler).parent), str(Path(cxx).parent),
                                  env.get("PATH", "")])
    if "--app-only" in sys.argv:
        run_app_tests(cxx, flags, env)
        return
    if "--diagnostic-only" in sys.argv:
        run_ssi_tests(compiler, flags, env)
        run_app_tests(cxx, flags, env)
        run_open_loop_tests(cxx, flags, env)
        return
    if "--open-loop-only" in sys.argv:
        run_open_loop_tests(cxx, flags, env)
        return
    objects = []
    for source in [ROOT / "usr/motor/motor.c", harness]:
        output = BUILD / (source.stem + ".o")
        subprocess.run([compiler, "-std=gnu11", *flags, "-c", str(source), "-o", str(output)],
                       check=True, env=env)
        objects.append(str(output))
    subprocess.run([cxx, "-std=c++20", *flags, str(ROOT / "usr/motor/Motor.cpp"),
                    str(cpp_harness), *objects, "-lm", "-o", str(executable)],
                   check=True, env=env)
    subprocess.run([str(executable)], check=True, env=env)
    run_ssi_tests(compiler, flags, env)
    run_app_tests(cxx, flags, env)
    run_open_loop_tests(cxx, flags, env)


if __name__ == "__main__":
    main()
