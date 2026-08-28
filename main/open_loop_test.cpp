#include "open_loop_test.hpp"

#include <cmath>

#include "driver/gpio.h"
#include "esp_timer.h"
#include "freertos/task.h"

namespace {
constexpr int64_t kStartupWaitUs = 3000000;
constexpr int64_t kAlignmentUs = 1000000;
constexpr int64_t kVoltageRampUs = 500000;
constexpr int64_t kMaximumUpdateGapUs = 20000;
constexpr double kTwoPi = 6.2831853071795864769;

bool valid_config(const motor_config_t& motor, const OpenLoopTestConfig& test,
                  TickType_t period_ticks)
{
    if (!motor.configured || !motor.startup.run || motor.pole_pairs == 0 ||
        motor.pole_pairs > 64 || period_ticks == 0 || period_ticks != pdMS_TO_TICKS(1) ||
        !std::isfinite(motor.foc.dc_bus_voltage) || motor.foc.dc_bus_voltage <= 0.0f ||
        !std::isfinite(test.voltage_v) || test.voltage_v <= 0.0f || test.voltage_v > 1.0f ||
        test.voltage_v > motor.foc.dc_bus_voltage / std::sqrt(3.0f) ||
        !std::isfinite(test.speed_rps) || std::fabs(test.speed_rps) < 0.05f ||
        std::fabs(test.speed_rps) > 1.0f || test.rotate_ms < 1000 || test.rotate_ms > 10000) {
        return false;
    }
    const int pins[] = {motor.enable_gpio, motor.foc.gpio_u, motor.foc.gpio_v,
                        motor.foc.gpio_w};
    for (unsigned i = 0; i < 4; ++i) {
        if (!GPIO_IS_VALID_OUTPUT_GPIO(pins[i]) || pins[i] == GPIO_NUM_48) return false;
        for (unsigned j = 0; j < i; ++j) {
            if (pins[i] == pins[j]) return false;
        }
    }
    return true;
}

struct TestOutputs {
    gpio_num_t enable_gpio;
    foc_handle_t foc = nullptr;
    bool marker_initialized = false;

    ~TestOutputs()
    {
        // 与原 motor_stop 一致：先禁止功率桥，0 V 指令本身不等于断开驱动。
        (void)gpio_set_level(enable_gpio, 0);
        if (foc) {
            foc_stop(foc);
            foc_deinit(foc);
        }
        if (marker_initialized) (void)gpio_set_level(GPIO_NUM_48, 0);
    }
};
} // namespace

esp_err_t open_loop_test_run(const motor_config_t& motor, const OpenLoopTestConfig& test,
                             TickType_t period_ticks)
{
    if (!valid_config(motor, test, period_ticks)) return ESP_ERR_INVALID_ARG;

    TestOutputs outputs{static_cast<gpio_num_t>(motor.enable_gpio)};
    esp_err_t error = gpio_set_level(outputs.enable_gpio, 0);
    if (error != ESP_OK) return error;
    error = gpio_set_direction(outputs.enable_gpio, GPIO_MODE_OUTPUT);
    if (error != ESP_OK) return error;
    error = gpio_reset_pin(GPIO_NUM_48);
    if (error != ESP_OK) return error;
    outputs.marker_initialized = true;
    error = gpio_set_level(GPIO_NUM_48, 0);
    if (error != ESP_OK) return error;
    error = gpio_set_direction(GPIO_NUM_48, GPIO_MODE_OUTPUT);
    if (error != ESP_OK) return error;

    // 只初始化原有 PWM 后端；没有 Motor 对象、SSI 访问和自动校准。
    outputs.foc = foc_init(&motor.foc);
    if (!outputs.foc) return ESP_FAIL;
    const int64_t waiting_started_us = esp_timer_get_time();
    int64_t previous_us = waiting_started_us;
    int64_t energized_at_us = 0;
    bool energized = false;
    TickType_t last_wake = xTaskGetTickCount();

    while (true) {
        vTaskDelayUntil(&last_wake, period_ticks);
        const int64_t now_us = esp_timer_get_time();
        if (now_us < previous_us ||
            (energized && now_us - previous_us > kMaximumUpdateGapUs)) {
            // 任务恢复执行后立即关断，不补发过期的电角度步进。
            return ESP_ERR_INVALID_STATE;
        }
        previous_us = now_us;
        if (!energized) {
            if (now_us - waiting_started_us < kStartupWaitUs) continue;
            // 使能前先设置零幅值；后续从零连续增加电压，避免直接施加阶跃。
            foc_run(outputs.foc, 0.0f, 0.0f, 0.0f);
            error = gpio_set_level(outputs.enable_gpio, 1);
            if (error != ESP_OK) return error;
            error = gpio_set_level(GPIO_NUM_48, 1);
            if (error != ESP_OK) return error;
            energized_at_us = now_us;
            energized = true;
        }

        const int64_t elapsed_us = now_us - energized_at_us;
        if (elapsed_us >= kAlignmentUs + static_cast<int64_t>(test.rotate_ms) * 1000) {
            return ESP_OK;
        }
        const float voltage = test.voltage_v
            * std::fmin(1.0f, static_cast<float>(elapsed_us) / kVoltageRampUs);
        double angle = 0.0;
        if (elapsed_us > kAlignmentUs) {
            const double rotation_s = static_cast<double>(elapsed_us - kAlignmentUs) / 1000000.0;
            // 前 1 s 线性加速，积分得到相位；以后按实际时间推进，不依赖循环次数。
            const double integrated_s = rotation_s < 1.0 ? 0.5 * rotation_s * rotation_s
                                                        : rotation_s - 0.5;
            angle = std::fmod(kTwoPi * motor.pole_pairs * test.speed_rps * integrated_s, kTwoPi);
            if (angle < 0.0) angle += kTwoPi;
        }
        // theta 是人为生成的电角度，不用编码器比例、零点和传感器方向。
        foc_run(outputs.foc, voltage, 0.0f, static_cast<float>(angle));
    }
}
