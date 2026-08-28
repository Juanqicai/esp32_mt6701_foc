#include "motor.h"
#include <math.h>
#include <stdlib.h>

#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define TWO_PI (2.0f * (float)M_PI)
#define POSITION_MAX_NO_WRAP_DEG 359.9
/* MT6701 单圈零点附近的正常跨越在 1 ms 内仅为几度。若一端处于零点附近、
 * 另一端却相差超过 45°，不能把该值作为真实机械位移交给位置环。
 */
#define ENCODER_ZERO_EDGE_RAD ((float)M_PI / 6.0f)
#define ENCODER_ZERO_CROSSING_MAX_STEP_RAD ((float)M_PI / 4.0f)

typedef struct {
    float previous;
    double continuous;
    bool valid;
} angle_tracker_t;

typedef enum {
    ANGLE_SAMPLE_OK,
    ANGLE_SAMPLE_REJECTED_AT_ZERO,
    ANGLE_SAMPLE_FAILED,
} angle_sample_result_t;

struct motor_s {
    motor_config_t config;
    foc_handle_t foc;
    mt6701_handle_t encoder;
    motor_state_t state;
    angle_tracker_t tracker;
    double position_origin;
    double speed_angle_sum;
    int64_t speed_time_sum_us;
    int64_t previous_sample_us;
    double fast_speed_angle_sum;
    float speed_integral_v;
    uint32_t zero_cross_rejection_count;
    motor_zero_cross_diagnostic_t zero_cross_diagnostic;
};

/* 仅记录外设所有权；控制状态、积分和编码器数据都在各实例内。 */
static motor_handle_t motors_by_group[2];

static float wrap_angle(float angle)
{
    angle = fmodf(angle, TWO_PI);
    return angle < 0.0f ? angle + TWO_PI : angle;
}

static float clamp_value(float value, float lower, float upper)
{
    return fminf(fmaxf(value, lower), upper);
}

static bool angle_is_near_zero(float angle)
{
    return angle < ENCODER_ZERO_EDGE_RAD || angle > TWO_PI - ENCODER_ZERO_EDGE_RAD;
}

static double wrap_degrees(double degrees)
{
    double wrapped = fmod(degrees, 360.0);
    if (wrapped < 0.0) {
        wrapped += 360.0;
    }
    /* 极小负数加 360 可能舍入为 360，仍需保证半开区间。 */
    return wrapped == 0.0 || wrapped >= 360.0 ? 0.0 : wrapped;
}

static bool position_target_is_valid(const motor_position_config_t *config, double degrees)
{
    return isfinite(degrees) && (config->wrap_enabled ||
           (degrees >= 0.0 && degrees <= POSITION_MAX_NO_WRAP_DEG));
}

/* 相邻采样之间不得转过半圈；累计使用 double，避免多圈后丢失小角度增量。 */
static angle_sample_result_t read_tracked_angle(
    mt6701_handle_t encoder, angle_tracker_t *tracker, float *rejected_delta)
{
    float angle = mt6701_get_raw_radians(encoder);
    if (!isfinite(angle) || angle < 0.0f || angle >= TWO_PI) {
        return ANGLE_SAMPLE_FAILED;
    }

    if (tracker->valid) {
        float delta = angle - tracker->previous;
        if (delta > (float)M_PI) {
            delta -= TWO_PI;
        } else if (delta < -(float)M_PI) {
            delta += TWO_PI;
        }
        if ((angle_is_near_zero(tracker->previous) || angle_is_near_zero(angle)) &&
            fabsf(delta) > ENCODER_ZERO_CROSSING_MAX_STEP_RAD) {
            if (rejected_delta) {
                *rejected_delta = delta;
            }
            return ANGLE_SAMPLE_REJECTED_AT_ZERO;
        }
        tracker->continuous += delta;
    } else {
        tracker->continuous = angle;
        tracker->valid = true;
    }
    tracker->previous = angle;
    return ANGLE_SAMPLE_OK;
}

static void capture_zero_cross_diagnostic(motor_handle_t motor, int64_t captured_at_us,
                                          float previous_angle, float rejected_delta)
{
    motor_zero_cross_diagnostic_t *diagnostic = &motor->zero_cross_diagnostic;
    ++diagnostic->sequence;
    diagnostic->captured_at_us = captured_at_us;
    diagnostic->previous_angle_rad = previous_angle;
    diagnostic->rejected_delta_rad = rejected_delta;
    diagnostic->frame_count = (uint8_t)mt6701_copy_recent_frames(
        motor->encoder, diagnostic->frames, MT6701_DIAGNOSTIC_FRAME_COUNT);
}

static bool config_is_valid(const motor_config_t *config)
{
    if (!config || !config->configured || !config->name || !config->name[0] ||
        config->pole_pairs == 0 ||
        !isfinite(config->encoder_angle_scale) || config->encoder_angle_scale <= 0.0f ||
        !isfinite(config->position_zero_offset_deg) || (config->position_zero_offset_deg < -1.0 || config->position_zero_offset_deg >= 360.0) ||
        !isfinite(config->align_voltage_v) || config->align_voltage_v <= 0.0f ||
        !isfinite(config->foc.dc_bus_voltage) || config->foc.dc_bus_voltage <= 0.0f ||
        config->foc.pwm_freq_hz == 0 || config->foc.pwm_resolution_bits == 0 ||
        config->foc.pwm_resolution_bits > 16 ||
        ((uint64_t)config->foc.pwm_freq_hz << config->foc.pwm_resolution_bits) > UINT32_MAX ||
        (config->encoder.host != SPI2_HOST && config->encoder.host != SPI3_HOST) ||
        config->encoder.clock_hz == 0 ||
        !isfinite(config->calibration_tolerance) ||
        config->calibration_tolerance <= 0.0f || config->calibration_tolerance >= 1.0f ||
        config->direction_scan_steps == 0 ||
        pdMS_TO_TICKS(config->align_hold_ms) == 0 ||
        pdMS_TO_TICKS(config->direction_scan_step_ms) == 0 ||
        config->speed_window_ms == 0 ||
        (config->foc.group != FOC_MCPWM_GROUP_0 && config->foc.group != FOC_MCPWM_GROUP_1)) {
        return false;
    }

    const motor_speed_config_t *speed = &config->speed;
    if (!isfinite(speed->kp) || speed->kp <= 0.0f ||
        !isfinite(speed->ki) || speed->ki < 0.0f ||
        !isfinite(speed->voltage_limit_v) || speed->voltage_limit_v <= 0.0f ||
        !isfinite(speed->max_speed_rps) || speed->max_speed_rps <= 0.0f ||
        !isfinite(speed->acceleration_rps2) || speed->acceleration_rps2 <= 0.0f ||
        !isfinite(speed->filter_time_s) || speed->filter_time_s <= 0.0f ||
        speed->max_sample_interval_ms == 0) {
        return false;
    }
    const motor_position_config_t *position = &config->position;
    if (!isfinite(position->kp) || position->kp <= 0.0f ||
        !isfinite(position->max_speed_rps) || position->max_speed_rps <= 0.0f ||
        position->max_speed_rps > speed->max_speed_rps ||
        !isfinite(position->tolerance_deg) || position->tolerance_deg < 0.0f) {
        return false;
    }
    const motor_startup_config_t *startup = &config->startup;
    if ((startup->mode != MOTOR_MODE_VQ && startup->mode != MOTOR_MODE_SPEED &&
         startup->mode != MOTOR_MODE_POSITION) ||
        (startup->direction != MOTOR_DIRECTION_FORWARD &&
         startup->direction != MOTOR_DIRECTION_REVERSE) ||
        !isfinite(startup->speed_rps) || startup->speed_rps < 0.0f ||
        startup->speed_rps > speed->max_speed_rps ||
        !isfinite(startup->vq_v) || startup->vq_v < 0.0f ||
        !position_target_is_valid(position, startup->position_deg)) {
        return false;
    }

    const int pins[] = {
        config->enable_gpio, config->foc.gpio_u, config->foc.gpio_v,
        config->foc.gpio_w, config->encoder.clk_gpio, config->encoder.csn_gpio,
        config->encoder.do_gpio,
    };
    const size_t count = sizeof(pins) / sizeof(pins[0]);
    for (size_t i = 0; i < count; ++i) {
        if (!GPIO_IS_VALID_GPIO(pins[i]) ||
            (i < count - 1 && !GPIO_IS_VALID_OUTPUT_GPIO(pins[i]))) {
            return false;
        }
        for (size_t j = 0; j < i; ++j) {
            if (pins[i] == pins[j]) {
                return false;
            }
        }
    }
    return true;
}

static uint64_t pin_mask(const motor_config_t *config)
{
    /* 仅在 GPIO 编号已通过校验后调用。 */
    return (UINT64_C(1) << config->enable_gpio)
         | (UINT64_C(1) << config->foc.gpio_u)
         | (UINT64_C(1) << config->foc.gpio_v)
         | (UINT64_C(1) << config->foc.gpio_w)
         | (UINT64_C(1) << config->encoder.do_gpio)
         | (UINT64_C(1) << config->encoder.clk_gpio)
         | (UINT64_C(1) << config->encoder.csn_gpio);
}

static bool resources_available(const motor_config_t *config)
{
    uint64_t requested_pins = pin_mask(config);
    for (size_t i = 0; i < 2; ++i) {
        motor_handle_t other = motors_by_group[i];
        if (other && (other->config.foc.group == config->foc.group ||
                      other->config.encoder.host == config->encoder.host ||
                      (requested_pins & pin_mask(&other->config)) != 0)) {
            return false;
        }
    }
    return true;
}

void motor_stop(motor_handle_t motor)
{
    if (!motor) {
        return;
    }

    /* 先禁用外部驱动器，不把 0 V 指令误当作关断功率桥。 */
    gpio_set_level(motor->config.enable_gpio, 0);
    foc_stop(motor->foc);
    motor->state.enabled = false;
    motor->state.vq_v = 0.0f;
    motor->state.target_speed_rps = 0.0f;
    motor->state.target_position_deg = motor->config.position.wrap_enabled
        ? wrap_degrees(motor->state.position_deg)
        : fmax(0.0, fmin(POSITION_MAX_NO_WRAP_DEG, motor->state.position_deg));
    motor->state.resolved_target_deg = motor->config.position.wrap_enabled
        ? motor->state.position_deg : motor->state.target_position_deg;
    motor->state.reference_speed_rps = 0.0f;
    motor->speed_integral_v = 0.0f;
}

static esp_err_t motor_fail(motor_handle_t motor, esp_err_t error, const char *reason)
{
    motor_stop(motor);
    motor->state.calibrated = false;
    motor->state.fault = error;
    ESP_LOGE(motor->config.name, "%s; drive disabled, recalibration required", reason);
    return error;
}

esp_err_t motor_init(const motor_config_t *config, motor_handle_t *out_motor)
{
    if (!out_motor) {
        return ESP_ERR_INVALID_ARG;
    }
    *out_motor = NULL;
    if (!config_is_valid(config)) {
        return ESP_ERR_INVALID_ARG;
    }

    float bus_voltage = config->foc.dc_bus_voltage;
    float voltage_limit = bus_voltage / sqrtf(3.0f);
    if (!isfinite(voltage_limit) || voltage_limit <= 0.0f ||
        config->align_voltage_v > voltage_limit || config->startup.vq_v > voltage_limit) {
        return ESP_ERR_INVALID_ARG;
    }
    /* 必须在写 GPIO 之前拒绝冲突，不能让第二次初始化停掉第一台。 */
    if (!resources_available(config)) {
        return ESP_ERR_INVALID_STATE;
    }

    motor_handle_t motor = calloc(1, sizeof(*motor));
    if (!motor) {
        return ESP_ERR_NO_MEM;
    }
    motor->config = *config;
    motor->config.foc.dc_bus_voltage = bus_voltage;
    motor->state.vq_limit_v = voltage_limit;
    motor->state.direction = config->startup.direction;
    motors_by_group[config->foc.group] = motor;

    /* PWM/编码器都准备好之前，不给功率驱动器使能。 */
    esp_err_t error = gpio_set_level(config->enable_gpio, 0);
    if (error == ESP_OK) {
        error = gpio_set_direction(config->enable_gpio, GPIO_MODE_OUTPUT);
    }
    if (error != ESP_OK) {
        motor_deinit(motor);
        return error;
    }

    motor->encoder = mt6701_init(&motor->config.encoder);
    if (!motor->encoder) {
        motor_deinit(motor);
        return ESP_FAIL;
    }
    motor->foc = foc_init(&motor->config.foc);
    if (!motor->foc) {
        motor_deinit(motor);
        return ESP_FAIL;
    }

    *out_motor = motor;
    return ESP_OK;
}

esp_err_t motor_calibrate(motor_handle_t motor)
{
    if (!motor) {
        return ESP_ERR_INVALID_ARG;
    }
    /* 校准会阻塞当前任务；同一任务管理的其他电机必须先停机。 */
    for (size_t i = 0; i < 2; ++i) {
        if (motors_by_group[i] && motors_by_group[i] != motor &&
            motors_by_group[i]->state.enabled) {
            return ESP_ERR_INVALID_STATE;
        }
    }
    motor_stop(motor);
    motor->state.calibrated = false;
    motor->state.fault = ESP_OK;

    const motor_config_t *config = &motor->config;
    const float align_angle = 1.5f * (float)M_PI;
    angle_tracker_t tracker = {0};
    if (read_tracked_angle(motor->encoder, &tracker, NULL) != ANGLE_SAMPLE_OK) {
        return motor_fail(motor, ESP_FAIL, "encoder read failed before calibration");
    }

    esp_err_t error = gpio_set_level(config->enable_gpio, 1);
    if (error != ESP_OK) {
        return motor_fail(motor, error, "driver enable failed");
    }
    ESP_LOGI(config->name, "settling rotor...");
    foc_run(motor->foc, 0.0f, config->align_voltage_v, align_angle);
    vTaskDelay(pdMS_TO_TICKS(config->align_hold_ms));
    if (read_tracked_angle(motor->encoder, &tracker, NULL) != ANGLE_SAMPLE_OK) {
        return motor_fail(motor, ESP_FAIL, "encoder read failed while settling");
    }
    double start_angle = tracker.continuous;

    ESP_LOGI(config->name, "calibrating sensor direction...");
    for (uint32_t i = 0;; ++i) {
        float angle = align_angle + TWO_PI * (float)i / (float)config->direction_scan_steps;
        foc_run(motor->foc, 0.0f, config->align_voltage_v, angle);
        vTaskDelay(pdMS_TO_TICKS(config->direction_scan_step_ms));
        if (read_tracked_angle(motor->encoder, &tracker, NULL) != ANGLE_SAMPLE_OK) {
            return motor_fail(motor, ESP_FAIL, "encoder read failed during forward scan");
        }
        if (i == config->direction_scan_steps) {
            break;
        }
    }
    double middle_angle = tracker.continuous;

    for (uint32_t i = config->direction_scan_steps;; --i) {
        float angle = align_angle + TWO_PI * (float)i / (float)config->direction_scan_steps;
        foc_run(motor->foc, 0.0f, config->align_voltage_v, angle);
        vTaskDelay(pdMS_TO_TICKS(config->direction_scan_step_ms));
        if (read_tracked_angle(motor->encoder, &tracker, NULL) != ANGLE_SAMPLE_OK) {
            return motor_fail(motor, ESP_FAIL, "encoder read failed during reverse scan");
        }
        if (i == 0) {
            break;
        }
    }
    double end_angle = tracker.continuous;

    float moved = (float)(fabs(middle_angle - end_angle) * config->encoder_angle_scale);
    float expected = TWO_PI / (float)config->pole_pairs;
    ESP_LOGI(config->name, "calibration: moved %.3f rad, expected %.3f rad, estimated pole pairs %.2f",
             moved, expected, moved > 0.001f ? TWO_PI / moved : 0.0f);
    ESP_LOGI(config->name, "calibration angles: start %.1f, middle %.1f, end %.1f deg",
             start_angle * 180.0 / M_PI, middle_angle * 180.0 / M_PI, end_angle * 180.0 / M_PI);
    if (fabsf(moved - expected) > expected * config->calibration_tolerance) {
        return motor_fail(motor, ESP_FAIL, "calibration movement outside tolerance");
    }

    int direction = middle_angle < end_angle ? -1 : 1;
    ESP_LOGI(config->name, "sensor direction: %s", direction > 0 ? "CW (+1)" : "CCW (-1)");
    foc_run(motor->foc, 0.0f, config->align_voltage_v, align_angle);
    vTaskDelay(pdMS_TO_TICKS(config->align_hold_ms));
    if (read_tracked_angle(motor->encoder, &tracker, NULL) != ANGLE_SAMPLE_OK) {
        return motor_fail(motor, ESP_FAIL, "encoder read failed while finding zero");
    }

    /* Uq 在 270° 输入角时沿 alpha 轴吸合转子，此处读数对应转子 d 轴零点。 */
    float zero = wrap_angle((float)direction * (float)config->pole_pairs * config->encoder_angle_scale * tracker.previous);
    motor_stop(motor);
    motor->state = (motor_state_t){
        .calibrated = true,
        .direction = motor->state.direction,
        .sensor_direction = direction,
        .electrical_zero_rad = zero,
        .encoder_angle_rad = tracker.previous,
        .vq_limit_v = motor->state.vq_limit_v,
    };
    motor->tracker = tracker;
    if (config->position_zero_offset_deg < 0.0) {
        motor->position_origin = tracker.continuous;
    } else {
        const double current_abs_deg = (double)direction * tracker.continuous
                                     * (double)config->encoder_angle_scale * (180.0 / M_PI);
        const double relative_deg = wrap_degrees(current_abs_deg - config->position_zero_offset_deg);
        const double signed_relative_deg = relative_deg > 180.0 ? relative_deg - 360.0 : relative_deg;
        motor->position_origin = tracker.continuous
                               - signed_relative_deg * (M_PI / 180.0)
                               / ((double)direction * (double)config->encoder_angle_scale);
    }
    motor->speed_angle_sum = 0.0;
    motor->speed_time_sum_us = 0;
    motor->previous_sample_us = esp_timer_get_time();
    motor->fast_speed_angle_sum = 0.0;

    ESP_LOGI(config->name, "FOC calibrated: electrical zero %.1f deg; motor stopped",
             zero * 180.0f / (float)M_PI);
    return ESP_OK;
}

esp_err_t motor_set_vq(motor_handle_t motor, float vq_v)
{
    if (!motor || !isfinite(vq_v) || fabsf(vq_v) > motor->state.vq_limit_v) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!motor->state.calibrated || motor->state.fault != ESP_OK) {
        return ESP_ERR_INVALID_STATE;
    }
    motor->state.vq_v = vq_v;
    motor->state.mode = MOTOR_MODE_VQ;
    if (vq_v != 0.0f) {
        motor->state.direction = vq_v > 0.0f ? MOTOR_DIRECTION_FORWARD : MOTOR_DIRECTION_REVERSE;
    }
    motor->state.target_speed_rps = 0.0f;
    motor->state.reference_speed_rps = 0.0f;
    motor->speed_integral_v = 0.0f;
    motor->state.enabled = true;
    return ESP_OK;
}

esp_err_t motor_set_speed(motor_handle_t motor, float speed_rps)
{
    if (!motor || !isfinite(speed_rps) || speed_rps < 0.0f ||
        speed_rps > motor->config.speed.max_speed_rps) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!motor->state.calibrated || motor->state.fault != ESP_OK) {
        return ESP_ERR_INVALID_STATE;
    }
    if (motor->state.mode != MOTOR_MODE_SPEED || !motor->state.enabled) {
        motor->speed_integral_v = 0.0f;
        motor->state.reference_speed_rps = clamp_value(
            motor->state.speed_rps, -motor->config.speed.max_speed_rps,
            motor->config.speed.max_speed_rps);
        motor->state.vq_v = 0.0f;
    }
    motor->state.target_speed_rps = speed_rps;
    motor->state.mode = MOTOR_MODE_SPEED;
    motor->state.enabled = true;
    return ESP_OK;
}

esp_err_t motor_set_speed_gains(motor_handle_t motor, float kp, float ki)
{
    if (!motor || !isfinite(kp) || kp <= 0.0f || !isfinite(ki) || ki < 0.0f) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!motor->state.calibrated || motor->state.fault != ESP_OK) {
        return ESP_ERR_INVALID_STATE;
    }
    motor->config.speed.kp = kp;
    motor->config.speed.ki = ki;
    motor->speed_integral_v = 0.0f;
    return ESP_OK;
}

esp_err_t motor_set_position_gain(motor_handle_t motor, float kp)
{
    if (!motor || !isfinite(kp) || kp <= 0.0f) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!motor->state.calibrated || motor->state.fault != ESP_OK) {
        return ESP_ERR_INVALID_STATE;
    }
    motor->config.position.kp = kp;
    motor->speed_integral_v = 0.0f;
    return ESP_OK;
}

esp_err_t motor_set_direction(motor_handle_t motor, motor_direction_t direction)
{
    if (!motor || (direction != MOTOR_DIRECTION_FORWARD &&
                   direction != MOTOR_DIRECTION_REVERSE)) {
        return ESP_ERR_INVALID_ARG;
    }
    if (motor->state.direction != direction) {
        motor->state.direction = direction;
        if (motor->state.mode != MOTOR_MODE_POSITION) {
            motor->speed_integral_v = 0.0f;
        }
        if (motor->state.mode == MOTOR_MODE_VQ) {
            motor->state.vq_v = (float)direction * fabsf(motor->state.vq_v);
        }
    }
    return ESP_OK;
}

esp_err_t motor_set_position(motor_handle_t motor, double position_deg)
{
    if (!motor || !position_target_is_valid(&motor->config.position, position_deg)) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!motor->state.calibrated || motor->state.fault != ESP_OK) {
        return ESP_ERR_INVALID_STATE;
    }
    bool entering_mode = motor->state.mode != MOTOR_MODE_POSITION || !motor->state.enabled;
    double target = motor->config.position.wrap_enabled ? wrap_degrees(position_deg) : position_deg;
    double difference = fabs(target - motor->state.target_position_deg);
    /* 0.1 与 360.1 取模后可能有舍入差，不能因此把等价指令当作新路径。 */
    bool target_changed = motor->config.position.wrap_enabled
        ? fmin(difference, 360.0 - difference) > 1e-9 : difference != 0.0;
    if (entering_mode || target_changed) {
        double resolved = target;
        if (motor->config.position.wrap_enabled) {
            double delta = target - wrap_degrees(motor->state.position_deg);
            if (delta > 180.0) {
                delta -= 360.0;
            } else if (delta <= -180.0) {
                delta += 360.0;
            }
            resolved = motor->state.position_deg + delta;
        }
        motor->state.resolved_target_deg = resolved;
    }
    if (entering_mode) {
        motor->speed_integral_v = 0.0f;
        motor->state.reference_speed_rps = clamp_value(
            motor->state.speed_rps, -motor->config.position.max_speed_rps,
            motor->config.position.max_speed_rps);
        motor->state.vq_v = 0.0f;
    }
    motor->state.target_position_deg = target;
    motor->state.target_speed_rps = 0.0f;
    motor->state.mode = MOTOR_MODE_POSITION;
    motor->state.enabled = true;
    return ESP_OK;
}

static float position_speed_target(motor_handle_t motor)
{
    const motor_position_config_t *config = &motor->config.position;
    /* 两者都沿正 Vq 方向，不能使用原始编码器方向的位置形成正反馈。 */
    double error_deg = motor->state.resolved_target_deg - motor->state.position_deg;
    if (fabs(error_deg) <= config->tolerance_deg) {
        return 0.0f;
    }
    double target_rps = config->kp * (error_deg / 360.0);
    return (float)fmax(-config->max_speed_rps, fmin(config->max_speed_rps, target_rps));
}

static void update_speed_pi(motor_handle_t motor, float target_rps, float dt_s)
{
    motor_state_t *state = &motor->state;
    const motor_speed_config_t *config = &motor->config.speed;
    float limit = fminf(config->voltage_limit_v, state->vq_limit_v);
    double max_step = (double)config->acceleration_rps2 * dt_s;
    double change = (double)target_rps - state->reference_speed_rps;
    state->reference_speed_rps += (float)fmax(-max_step, fmin(max_step, change));

    /* 反馈已乘校准方向，与正 Vq 的旋转方向一致，形成负反馈。 */
    double error = (double)state->reference_speed_rps - state->speed_rps;
    double proportional = (double)config->kp * error;
    double candidate = (double)motor->speed_integral_v + config->ki * error * dt_s;
    candidate = fmax(-limit, fmin(limit, candidate));
    double output = proportional + candidate;

    /* 饱和时只允许使输出退出饱和的积分方向，避免堵转后积分持续累积。 */
    if (!((output > limit && error > 0.0) || (output < -limit && error < 0.0))) {
        motor->speed_integral_v = (float)candidate;
    }
    state->vq_v = (float)fmax(-limit, fmin(limit, proportional + motor->speed_integral_v));
}

esp_err_t motor_update(motor_handle_t motor)
{
    if (!motor) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!motor->state.calibrated || motor->state.fault != ESP_OK) {
        return ESP_ERR_INVALID_STATE;
    }

    int64_t now_us = esp_timer_get_time();
    double previous_angle = motor->tracker.continuous;
    float rejected_delta = 0.0f;
    angle_sample_result_t sample_result =
        read_tracked_angle(motor->encoder, &motor->tracker, &rejected_delta);
    if (sample_result == ANGLE_SAMPLE_FAILED) {
        return motor_fail(motor, ESP_FAIL, "encoder read failed");
    }
    if (sample_result == ANGLE_SAMPLE_REJECTED_AT_ZERO) {
        if (motor->zero_cross_rejection_count == 0u) {
            capture_zero_cross_diagnostic(motor, now_us, motor->tracker.previous, rejected_delta);
        }
        /* 不允许异常跨零值重写位置；本周期将扭矩置零，避免位置环产生大电流。 */
        motor->speed_integral_v = 0.0f;
        motor->speed_angle_sum = 0.0;
        motor->speed_time_sum_us = 0;
        motor->previous_sample_us = now_us;
        motor->state.reference_speed_rps = 0.0f;
        motor->state.speed_rps = 0.0f;
        motor->state.velocity_rad_s = 0.0f;
        motor->state.vq_v = 0.0f;
        motor->fast_speed_angle_sum = 0.0;
        if (motor->zero_cross_rejection_count++ == 0u) {
            ESP_LOGW(motor->config.name,
                     "MT6701 zero-cross jump %.1f deg ignored; torque set to zero",
                     rejected_delta * 180.0f / (float)M_PI);
        }
        if (motor->state.enabled) {
            foc_run(motor->foc, 0.0f, 0.0f, motor->state.electrical_angle_rad);
        }
        return ESP_OK;
    }
    motor->zero_cross_rejection_count = 0;
    int64_t elapsed_us = now_us - motor->previous_sample_us;
    if (elapsed_us < 0) {
        return motor_fail(motor, ESP_ERR_INVALID_STATE, "sample time went backwards");
    }
    if (motor->state.enabled && motor->state.mode != MOTOR_MODE_VQ &&
        elapsed_us > (int64_t)motor->config.speed.max_sample_interval_ms * 1000) {
        return motor_fail(motor, ESP_ERR_INVALID_STATE, "closed-loop sample interval exceeded limit");
    }

    motor_state_t *state = &motor->state;
    state->encoder_angle_rad = motor->tracker.previous;
    state->electrical_angle_rad = wrap_angle(
        (float)state->sensor_direction * (float)motor->config.pole_pairs
        * state->encoder_angle_rad * motor->config.encoder_angle_scale - state->electrical_zero_rad);
    state->position_rad = (motor->tracker.continuous - motor->position_origin)
                       * motor->config.encoder_angle_scale;
    state->position_deg = (double)state->sensor_direction * state->position_rad * (180.0 / M_PI);

    /* 所有采样的位移都累计，打印/读取状态不影响速度计算。 */
    motor->speed_angle_sum += (motor->tracker.continuous - previous_angle)
                              * motor->config.encoder_angle_scale;
    motor->speed_time_sum_us += elapsed_us;
    motor->previous_sample_us = now_us;
    motor->fast_speed_angle_sum += (motor->tracker.continuous - previous_angle)
                                  * motor->config.encoder_angle_scale;
    if (elapsed_us > 0) {
        float dt_s = (float)elapsed_us / 1000000.0f;
        float measured_rps = (float)(state->sensor_direction * motor->fast_speed_angle_sum
                                    / ((double)TWO_PI * dt_s));
        float alpha = dt_s / (motor->config.speed.filter_time_s + dt_s);
        state->speed_rps += alpha * (measured_rps - state->speed_rps);
        motor->fast_speed_angle_sum = 0.0;
        if (state->enabled && state->mode != MOTOR_MODE_VQ) {
            float target_rps = state->mode == MOTOR_MODE_POSITION
                             ? position_speed_target(motor)
                             : (float)state->direction * state->target_speed_rps;
            update_speed_pi(motor, target_rps, dt_s);
        }
    }
    if (motor->speed_time_sum_us >= (int64_t)motor->config.speed_window_ms * 1000) {
        state->velocity_rad_s = (float)(motor->speed_angle_sum * 1000000.0
                                       / (double)motor->speed_time_sum_us);
        motor->speed_angle_sum = 0.0;
        motor->speed_time_sum_us = 0;
    }

    if (state->enabled) {
        foc_run(motor->foc, 0.0f, state->vq_v, state->electrical_angle_rad);
        esp_err_t error = gpio_set_level(motor->config.enable_gpio, 1);
        if (error != ESP_OK) {
            return motor_fail(motor, error, "driver enable failed");
        }
    }
    return ESP_OK;
}

esp_err_t motor_get_state(motor_handle_t motor, motor_state_t *state)
{
    if (!motor || !state) {
        return ESP_ERR_INVALID_ARG;
    }
    *state = motor->state;
    return ESP_OK;
}

esp_err_t motor_get_zero_cross_diagnostic(motor_handle_t motor,
                                          motor_zero_cross_diagnostic_t *diagnostic)
{
    if (!motor || !diagnostic) {
        return ESP_ERR_INVALID_ARG;
    }
    *diagnostic = motor->zero_cross_diagnostic;
    return ESP_OK;
}

void motor_deinit(motor_handle_t motor)
{
    if (!motor) {
        return;
    }
    motor_stop(motor);
    foc_deinit(motor->foc);
    mt6701_deinit(motor->encoder);
    if (motors_by_group[motor->config.foc.group] == motor) {
        motors_by_group[motor->config.foc.group] = NULL;
    }
    free(motor);
}
