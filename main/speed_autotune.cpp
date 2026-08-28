#include "speed_autotune.hpp"

#include <algorithm>
#include <cmath>

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/task.h"

#include "Motor.hpp"

namespace {
constexpr char kTag[] = "speed_tune";
constexpr float kMinimumMotionRps = 0.05f;
constexpr float kMaximumReverseRps = 0.05f;
constexpr float kBusVoltageToVq = 0.57735026919f;

struct PhaseResult {
    float mean_speed_rps = 0.0f;
    float peak_speed_rps = 0.0f;
    float peak_absolute_speed_rps = 0.0f;
};

static bool config_is_valid(const SpeedAutotuneConfig& config, TickType_t period_ticks)
{
    return period_ticks != 0 && std::isfinite(config.max_vq_v) && config.max_vq_v > 0.0f &&
           std::isfinite(config.max_speed_rps) && config.max_speed_rps > 0.0f &&
           std::isfinite(config.breakaway_start_v) && config.breakaway_start_v > 0.0f &&
           std::isfinite(config.breakaway_step_v) && config.breakaway_step_v > 0.0f &&
           std::isfinite(config.identification_step_v) && config.identification_step_v > 0.0f &&
           config.dwell_ms >= 100 && config.settle_ms >= 300 && config.validation_ms >= 500;
}

static esp_err_t update_and_check(Motor& motor, float maximum_speed_rps,
                                  bool require_forward, Motor::State& state)
{
    esp_err_t error = motor.update();
    if (error != ESP_OK) {
        return error;
    }
    error = motor.getState(state);
    if (error != ESP_OK) {
        return error;
    }
    if (!std::isfinite(state.speed_rps) || std::fabs(state.speed_rps) > maximum_speed_rps) {
        ESP_LOGE(kTag, "%s speed safety limit reached: %.3f rps", motor.name(), state.speed_rps);
        return ESP_FAIL;
    }
    if (require_forward && state.speed_rps < -kMaximumReverseRps) {
        ESP_LOGE(kTag, "%s turns opposite to positive Vq: %.3f rps",
                 motor.name(), state.speed_rps);
        return ESP_FAIL;
    }
    return ESP_OK;
}

static esp_err_t run_vq_phase(Motor& motor, TickType_t period_ticks, float vq_v,
                              uint32_t duration_ms, float maximum_speed_rps,
                              bool require_forward, PhaseResult& result)
{
    esp_err_t error = motor.setVq(vq_v);
    if (error != ESP_OK) {
        return error;
    }

    const int64_t start_us = esp_timer_get_time();
    const int64_t duration_us = static_cast<int64_t>(duration_ms) * 1000;
    TickType_t last_wake = xTaskGetTickCount();
    double speed_sum = 0.0;
    size_t speed_samples = 0;
    result = {};

    while (esp_timer_get_time() - start_us < duration_us) {
        vTaskDelayUntil(&last_wake, period_ticks);
        Motor::State state{};
        error = update_and_check(motor, maximum_speed_rps, require_forward, state);
        if (error != ESP_OK) {
            return error;
        }
        result.peak_speed_rps = std::max(result.peak_speed_rps, state.speed_rps);
        result.peak_absolute_speed_rps = std::max(result.peak_absolute_speed_rps, std::fabs(state.speed_rps));
        if (esp_timer_get_time() - start_us >= duration_us / 2) {
            speed_sum += state.speed_rps;
            ++speed_samples;
        }
    }
    if (speed_samples == 0) {
        return ESP_FAIL;
    }
    result.mean_speed_rps = static_cast<float>(speed_sum / speed_samples);
    return ESP_OK;
}

static esp_err_t measure_rise_times(Motor& motor, TickType_t period_ticks, float vq_v,
                                    float initial_speed_rps, float final_speed_rps,
                                    uint32_t timeout_ms, float maximum_speed_rps,
                                    float& delay_s, float& rise_63_s)
{
    const float delta_speed = final_speed_rps - initial_speed_rps;
    if (!std::isfinite(delta_speed) || delta_speed < kMinimumMotionRps) {
        return ESP_FAIL;
    }
    const float threshold_10 = initial_speed_rps + 0.10f * delta_speed;
    const float threshold_63 = initial_speed_rps + 0.632f * delta_speed;
    esp_err_t error = motor.setVq(vq_v);
    if (error != ESP_OK) {
        return error;
    }

    const int64_t start_us = esp_timer_get_time();
    const int64_t timeout_us = static_cast<int64_t>(timeout_ms) * 1000;
    TickType_t last_wake = xTaskGetTickCount();
    delay_s = -1.0f;
    rise_63_s = -1.0f;
    while (esp_timer_get_time() - start_us < timeout_us) {
        vTaskDelayUntil(&last_wake, period_ticks);
        Motor::State state{};
        error = update_and_check(motor, maximum_speed_rps, true, state);
        if (error != ESP_OK) {
            return error;
        }
        const float elapsed_s = static_cast<float>(esp_timer_get_time() - start_us) / 1000000.0f;
        if (delay_s < 0.0f && state.speed_rps >= threshold_10) {
            delay_s = elapsed_s;
        }
        if (rise_63_s < 0.0f && state.speed_rps >= threshold_63) {
            rise_63_s = elapsed_s;
            return ESP_OK;
        }
    }
    ESP_LOGE(kTag, "%s step response did not reach 63%% within %lu ms", motor.name(),
             static_cast<unsigned long>(timeout_ms));
    return ESP_FAIL;
}

static esp_err_t run_speed_phase(Motor& motor, TickType_t period_ticks, float target_rps,
                                 uint32_t duration_ms, float maximum_speed_rps,
                                 PhaseResult& result)
{
    esp_err_t error = motor.setDirection(MOTOR_DIRECTION_FORWARD);
    if (error == ESP_OK) {
        error = motor.setSpeed(target_rps);
    }
    if (error != ESP_OK) {
        return error;
    }

    const int64_t start_us = esp_timer_get_time();
    const int64_t duration_us = static_cast<int64_t>(duration_ms) * 1000;
    TickType_t last_wake = xTaskGetTickCount();
    double speed_sum = 0.0;
    size_t speed_samples = 0;
    result = {};
    while (esp_timer_get_time() - start_us < duration_us) {
        vTaskDelayUntil(&last_wake, period_ticks);
        Motor::State state{};
        error = update_and_check(motor, maximum_speed_rps, true, state);
        if (error != ESP_OK) {
            return error;
        }
        result.peak_speed_rps = std::max(result.peak_speed_rps, state.speed_rps);
        result.peak_absolute_speed_rps = std::max(result.peak_absolute_speed_rps, std::fabs(state.speed_rps));
        if (esp_timer_get_time() - start_us >= duration_us / 2) {
            speed_sum += state.speed_rps;
            ++speed_samples;
        }
    }
    if (speed_samples == 0) {
        return ESP_FAIL;
    }
    result.mean_speed_rps = static_cast<float>(speed_sum / speed_samples);
    return ESP_OK;
}
}  // namespace

esp_err_t speed_autotune_run(Motor& motor, TickType_t control_period_ticks,
                             const SpeedAutotuneConfig& config)
{
    if (!config_is_valid(config, control_period_ticks)) {
        ESP_LOGE(kTag, "invalid autotune configuration");
        return ESP_ERR_INVALID_ARG;
    }

    Motor::State initial_state{};
    esp_err_t error = motor.getState(initial_state);
    if (error != ESP_OK || !initial_state.calibrated || initial_state.fault != ESP_OK) {
        ESP_LOGE(kTag, "%s must be calibrated and fault-free before autotune", motor.name());
        return ESP_ERR_INVALID_STATE;
    }

    const Motor::Config& motor_config = motor.config();
    const float electrical_limit_v = motor_config.foc.dc_bus_voltage * kBusVoltageToVq;
    const float maximum_vq_v = std::min(config.max_vq_v, electrical_limit_v);
    const float maximum_speed_rps = std::min(config.max_speed_rps,
                                             motor_config.speed.max_speed_rps);
    if (maximum_vq_v < config.breakaway_start_v ||
        maximum_speed_rps <= kMinimumMotionRps) {
        ESP_LOGE(kTag, "%s autotune limits are unusable", motor.name());
        return ESP_ERR_INVALID_ARG;
    }

    const float old_kp = motor_config.speed.kp;
    const float old_ki = motor_config.speed.ki;
    const auto fail = [&](esp_err_t reason) {
        (void)motor.setSpeedGains(old_kp, old_ki);
        motor.stop();
        ESP_LOGE(kTag, "%s autotune failed: %s; restored kp=%.4f ki=%.4f",
                 motor.name(), esp_err_to_name(reason), old_kp, old_ki);
        return reason;
    };

    ESP_LOGW(kTag, "%s autotune: keep shaft unloaded and watch the supply; "
                   "limits Vq=%.2f V speed=%.2f rps",
             motor.name(), maximum_vq_v, maximum_speed_rps);

    PhaseResult phase{};
    error = run_vq_phase(motor, control_period_ticks, 0.0f, config.dwell_ms,
                         maximum_speed_rps, false, phase);
    if (error != ESP_OK || phase.peak_absolute_speed_rps > kMinimumMotionRps) {
        ESP_LOGE(kTag, "%s is not stationary before autotune", motor.name());
        return fail(error == ESP_OK ? ESP_FAIL : error);
    }

    float breakaway_v = 0.0f;
    for (float vq_v = config.breakaway_start_v; vq_v <= maximum_vq_v + 1e-6f;
         vq_v += config.breakaway_step_v) {
        error = run_vq_phase(motor, control_period_ticks, std::min(vq_v, maximum_vq_v),
                             config.dwell_ms, maximum_speed_rps, true, phase);
        if (error != ESP_OK) {
            return fail(error);
        }
        ESP_LOGI(kTag, "%s breakaway Vq=%.2f V speed=%.3f rps",
                 motor.name(), std::min(vq_v, maximum_vq_v), phase.mean_speed_rps);
        if (phase.mean_speed_rps >= kMinimumMotionRps) {
            breakaway_v = std::min(vq_v, maximum_vq_v);
            break;
        }
    }
    if (breakaway_v == 0.0f) {
        ESP_LOGE(kTag, "%s did not reach %.2f rps below %.2f V",
                 motor.name(), kMinimumMotionRps, maximum_vq_v);
        return fail(ESP_FAIL);
    }

    const float base_vq_v = breakaway_v + config.breakaway_step_v;
    const float step_vq_v = std::min(base_vq_v + config.identification_step_v, maximum_vq_v);
    if (step_vq_v - base_vq_v < 0.05f) {
        ESP_LOGE(kTag, "%s not enough Vq headroom for identification", motor.name());
        return fail(ESP_FAIL);
    }

    PhaseResult base{};
    error = run_vq_phase(motor, control_period_ticks, base_vq_v, config.settle_ms,
                         maximum_speed_rps, true, base);
    if (error != ESP_OK) {
        return fail(error);
    }
    ESP_LOGI(kTag, "%s identification base: Vq=%.3f V mean=%.4f peak=%.4f rps",
             motor.name(), base_vq_v, base.mean_speed_rps, base.peak_speed_rps);
    PhaseResult stepped{};
    error = run_vq_phase(motor, control_period_ticks, step_vq_v, config.settle_ms,
                         maximum_speed_rps, true, stepped);
    if (error != ESP_OK) {
        return fail(error);
    }
    ESP_LOGI(kTag, "%s identification step: Vq=%.3f V mean=%.4f peak=%.4f rps",
             motor.name(), step_vq_v, stepped.mean_speed_rps, stepped.peak_speed_rps);
    const float voltage_step_v = step_vq_v - base_vq_v;
    const float speed_step_rps = stepped.mean_speed_rps - base.mean_speed_rps;
    const float plant_gain = speed_step_rps / voltage_step_v;
    if (!std::isfinite(plant_gain) || plant_gain <= 0.1f) {
        ESP_LOGE(kTag, "%s Vq step has insufficient positive speed response: %.3f rps/V",
                 motor.name(), plant_gain);
        return fail(ESP_FAIL);
    }
    ESP_LOGI(kTag, "%s identification delta: dVq=%.3f V dspeed=%.4f rps K=%.4f rps/V",
             motor.name(), voltage_step_v, speed_step_rps, plant_gain);

    error = run_vq_phase(motor, control_period_ticks, base_vq_v, config.settle_ms,
                         maximum_speed_rps, true, phase);
    if (error != ESP_OK) {
        return fail(error);
    }
    float delay_s = 0.0f;
    float rise_63_s = 0.0f;
    error = measure_rise_times(motor, control_period_ticks, step_vq_v, base.mean_speed_rps,
                               stepped.mean_speed_rps, config.settle_ms, maximum_speed_rps,
                               delay_s, rise_63_s);
    if (error != ESP_OK) {
        return fail(error);
    }

    const float time_constant_s = std::max(0.005f, rise_63_s - delay_s);
    const float filter_s = std::max({0.015f, 1.5f * delay_s, 0.5f * time_constant_s});
    const float kp = time_constant_s / (plant_gain * (filter_s + delay_s));
    const float ki = kp / time_constant_s;
    ESP_LOGI(kTag, "%s model: delay=%.4f s rise63=%.4f s tau=%.4f s filter=%.4f s",
             motor.name(), delay_s, rise_63_s, time_constant_s, filter_s);
    ESP_LOGI(kTag, "%s candidate gains: kp=%.5f ki=%.5f",
             motor.name(), kp, ki);
    if (!std::isfinite(kp) || !std::isfinite(ki) || kp <= 0.0f || ki < 0.0f ||
        kp > 20.0f || ki > 200.0f) {
        ESP_LOGE(kTag, "%s generated unsafe gains kp=%.4f ki=%.4f",
                 motor.name(), kp, ki);
        return fail(ESP_FAIL);
    }

    error = motor.setSpeedGains(kp, ki);
    if (error != ESP_OK) {
        return fail(error);
    }
    error = run_vq_phase(motor, control_period_ticks, 0.0f, config.dwell_ms,
                         maximum_speed_rps, false, phase);
    if (error != ESP_OK) {
        return fail(error);
    }

    const float target_rps = std::min(maximum_speed_rps * 0.6f,
                                      std::max(0.2f, stepped.mean_speed_rps * 0.5f));
    PhaseResult validation{};
    error = run_speed_phase(motor, control_period_ticks, target_rps, config.validation_ms,
                            maximum_speed_rps, validation);
    if (error != ESP_OK) {
        return fail(error);
    }
    const float final_error_rps = std::fabs(validation.mean_speed_rps - target_rps);
    const float permitted_error_rps = std::max(0.05f, target_rps * 0.20f);
    const float permitted_peak_rps = target_rps * 1.25f + 0.05f;
    ESP_LOGI(kTag, "%s validation: target=%.4f mean=%.4f peak=%.4f error=%.4f rps",
             motor.name(), target_rps, validation.mean_speed_rps,
             validation.peak_speed_rps, final_error_rps);
    if (final_error_rps > permitted_error_rps || validation.peak_speed_rps > permitted_peak_rps) {
        ESP_LOGE(kTag, "%s validation target=%.3f mean=%.3f peak=%.3f",
                 motor.name(), target_rps, validation.mean_speed_rps,
                 validation.peak_speed_rps);
        return fail(ESP_FAIL);
    }

    motor.stop();
    ESP_LOGW(kTag, "%s autotune passed: K=%.3f rps/V L=%.3f s tau=%.3f s; "
                   "set speed.kp=%.4f speed.ki=%.4f in config/motors.h",
             motor.name(), plant_gain, delay_s, time_constant_s, kp, ki);
    return ESP_OK;
}
namespace {
struct PositionStepResult {
    bool settled = false;
    bool overshoot_limit_reached = false;
    float maximum_overshoot_deg = 0.0f;
    float settle_time_s = 0.0f;
};

static esp_err_t run_position_step(Motor& motor, TickType_t period_ticks, double target_degrees,
                                   uint32_t timeout_ms, uint32_t hold_ms,
                                   PositionStepResult& result)
{
    esp_err_t error = motor.setPosition(target_degrees);
    if (error != ESP_OK) {
        return error;
    }
    Motor::State state{};
    error = motor.getState(state);
    if (error != ESP_OK) {
        return error;
    }
    const double resolved_target = state.resolved_target_deg;
    const double initial_position = state.position_deg;
    const double direction = resolved_target >= initial_position ? 1.0 : -1.0;
    const double allowed_overshoot = std::max(
        static_cast<double>(motor.config().position.tolerance_deg),
        std::fabs(resolved_target - initial_position) * 0.10);
    const int64_t start_us = esp_timer_get_time();
    const int64_t timeout_us = static_cast<int64_t>(timeout_ms) * 1000;
    const int64_t hold_us = static_cast<int64_t>(hold_ms) * 1000;
    int64_t within_tolerance_since_us = 0;
    TickType_t last_wake = xTaskGetTickCount();
    result = {};

    while (esp_timer_get_time() - start_us < timeout_us) {
        vTaskDelayUntil(&last_wake, period_ticks);
        error = motor.update();
        if (error != ESP_OK) {
            return error;
        }
        error = motor.getState(state);
        if (error != ESP_OK || !std::isfinite(state.position_deg) ||
            !std::isfinite(state.speed_rps)) {
            return error == ESP_OK ? ESP_FAIL : error;
        }
        const double signed_overshoot = direction * (state.position_deg - resolved_target);
        result.maximum_overshoot_deg = std::max(
            result.maximum_overshoot_deg, static_cast<float>(std::max(0.0, signed_overshoot)));
        if (signed_overshoot > allowed_overshoot) {
            result.overshoot_limit_reached = true;
            ESP_LOGW(kTag, "%s position overshoot %.2f deg (limit %.2f deg)",
                     motor.name(), signed_overshoot, allowed_overshoot);
            return ESP_FAIL;
        }

        const bool at_target = std::fabs(state.position_deg - resolved_target)
                             <= motor.config().position.tolerance_deg;
        const bool nearly_still = std::fabs(state.speed_rps) <= 0.05f;
        if (at_target && nearly_still) {
            if (within_tolerance_since_us == 0) {
                within_tolerance_since_us = esp_timer_get_time();
            }
            if (esp_timer_get_time() - within_tolerance_since_us >= hold_us) {
                result.settled = true;
                result.settle_time_s = static_cast<float>(esp_timer_get_time() - start_us)
                                     / 1000000.0f;
                return ESP_OK;
            }
        } else {
            within_tolerance_since_us = 0;
        }
    }
    ESP_LOGW(kTag, "%s position step %.1f deg timed out: pos=%.2f target=%.2f err=%.2f speed=%.3f",
             motor.name(), target_degrees, state.position_deg, resolved_target,
             resolved_target - state.position_deg, state.speed_rps);
    return ESP_FAIL;
}
}  // namespace

esp_err_t position_autotune_run(Motor& motor, TickType_t control_period_ticks,
                                const PositionAutotuneConfig& config)
{
    if (control_period_ticks == 0 || !std::isfinite(config.initial_kp) ||
        !std::isfinite(config.maximum_kp) || !std::isfinite(config.kp_multiplier) ||
        !std::isfinite(config.step_degrees) || config.initial_kp <= 0.0f ||
        config.maximum_kp < config.initial_kp || config.kp_multiplier <= 1.0f ||
        std::fabs(config.step_degrees) < 5.0f || std::fabs(config.step_degrees) >= 170.0f ||
        config.settle_timeout_ms < 500 || config.settle_hold_ms < 100) {
        return ESP_ERR_INVALID_ARG;
    }

    Motor::State state{};
    esp_err_t error = motor.getState(state);
    if (error != ESP_OK || !state.calibrated || state.fault != ESP_OK) {
        return ESP_ERR_INVALID_STATE;
    }
    const float old_kp = motor.config().position.kp;
    const auto fail = [&](esp_err_t reason) {
        (void)motor.setPositionGain(old_kp);
        motor.stop();
        ESP_LOGE(kTag, "%s position autotune failed: %s; restored kp=%.4f",
                 motor.name(), esp_err_to_name(reason), old_kp);
        return reason;
    };

    ESP_LOGW(kTag, "%s position autotune: keep the travel clear; testing +/-%.1f deg",
             motor.name(), std::fabs(config.step_degrees));
    float best_kp = 0.0f;
    float kp = config.initial_kp;
    for (unsigned attempt = 0; attempt < 5 && kp <= config.maximum_kp + 1e-6f; ++attempt) {
        error = motor.setPositionGain(kp);
        if (error != ESP_OK) {
            return fail(error);
        }
        PositionStepResult outbound{};
        error = run_position_step(motor, control_period_ticks, config.step_degrees,
                                  config.settle_timeout_ms, config.settle_hold_ms, outbound);
        if (error != ESP_OK) {
            if (error != ESP_FAIL) {
                return fail(error);
            }
            if (outbound.overshoot_limit_reached) {
                break;
            }
            ESP_LOGI(kTag, "%s position kp=%.4f is too slow; trying a higher P",
                     motor.name(), kp);
            motor.stop();
            kp = std::min(config.maximum_kp, kp * config.kp_multiplier);
            continue;
        }
        PositionStepResult inbound{};
        error = run_position_step(motor, control_period_ticks, 0.0,
                                  config.settle_timeout_ms, config.settle_hold_ms, inbound);
        if (error != ESP_OK) {
            if (error != ESP_FAIL) {
                return fail(error);
            }
            if (inbound.overshoot_limit_reached) {
                break;
            }
            ESP_LOGI(kTag, "%s position kp=%.4f return is too slow; trying a higher P",
                     motor.name(), kp);
            motor.stop();
            kp = std::min(config.maximum_kp, kp * config.kp_multiplier);
            continue;
        }
        best_kp = kp;
        ESP_LOGI(kTag, "%s position kp=%.4f passed: out=%.3f s in=%.3f s "
                       "overshoot=%.2f/%.2f deg",
                 motor.name(), kp, outbound.settle_time_s, inbound.settle_time_s,
                 outbound.maximum_overshoot_deg, inbound.maximum_overshoot_deg);
        if (kp >= config.maximum_kp / config.kp_multiplier) {
            break;
        }
        kp = std::min(config.maximum_kp, kp * config.kp_multiplier);
    }
    if (best_kp == 0.0f) {
        return fail(error == ESP_OK ? ESP_FAIL : error);
    }

    error = motor.setPositionGain(best_kp);
    if (error != ESP_OK) {
        return fail(error);
    }
    motor.stop();
    ESP_LOGW(kTag, "%s position autotune passed: set position.kp=%.4f in config/motors.h",
             motor.name(), best_kp);
    return ESP_OK;
}

