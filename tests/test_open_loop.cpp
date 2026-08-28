// 主机测试：编译真实 app_main 与开环入口，不链接任何 Motor/MT6701 实现。
// 如果开环意外依赖编码器/闭环，链接就会失败；这里只替换时钟、GPIO 和 PWM 后端。
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <limits>

#include "open_loop_test.hpp"
#include "motors.h"
#include "driver/gpio.h"
#include "esp_timer.h"
#include "freertos/task.h"

extern "C" void app_main(void);
struct foc_handle_s {};

namespace {
enum class Failure { None, EnableDirection, MarkerReset, MarkerDirection, FocInit,
                     EnableHigh, MarkerHigh, Gap, Backwards };
Failure failure;
foc_handle_s handle;
motor_config_t motor;
OpenLoopTestConfig test;
int64_t now_us, enabled_at_us, disabled_at_us;
bool live, enabled, marker, injected, jitter;
unsigned gpio_calls, init_calls, stop_calls, deinit_calls, run_calls, enable_count, wait_calls;
double previous_angle, total_angle;
float maximum_voltage;

void reset()
{
    failure = Failure::None;
    motor = MOTOR_CONFIGS[0];
    test = {OPEN_LOOP_TEST_VOLTAGE_V, OPEN_LOOP_TEST_SPEED_RPS, OPEN_LOOP_TEST_ROTATE_MS};
    now_us = enabled_at_us = disabled_at_us = 0;
    live = enabled = marker = injected = jitter = false;
    gpio_calls = init_calls = stop_calls = deinit_calls = run_calls = enable_count = wait_calls = 0;
    previous_angle = total_angle = 0.0;
    maximum_voltage = 0.0f;
}

void assert_stopped()
{
    assert(!enabled && !live && !marker);
    assert(stop_calls == 1 && deinit_calls == 1);
}

void assert_normal_run()
{
    assert_stopped();
    assert(init_calls == 1 && enable_count == 1);
    const unsigned powered_ms = 1000 + test.rotate_ms;
    assert(enabled_at_us == 3000000 && disabled_at_us == 3000000 + powered_ms * 1000LL);
    assert(run_calls >= powered_ms - 1 && run_calls < powered_ms + 100);
    assert(std::fabs(maximum_voltage - test.voltage_v) < 1e-6);
    // 单次测试结束后未重新使能，也没有额外的持位阶段。
    assert(now_us == disabled_at_us);
}
} // namespace

esp_err_t gpio_reset_pin(int pin)
{
    ++gpio_calls;
    assert(pin == 48 && !enabled);
    return failure == Failure::MarkerReset ? ESP_FAIL : ESP_OK;
}

esp_err_t gpio_set_direction(int pin, int mode)
{
    ++gpio_calls;
    assert((pin == motor.enable_gpio || pin == 48) && mode == GPIO_MODE_OUTPUT && !enabled);
    if ((pin == motor.enable_gpio && failure == Failure::EnableDirection) ||
        (pin == 48 && failure == Failure::MarkerDirection)) return ESP_FAIL;
    return ESP_OK;
}

esp_err_t gpio_set_level(int pin, uint32_t level)
{
    ++gpio_calls;
    assert((pin == motor.enable_gpio || pin == 48) && level <= 1);
    if (pin == motor.enable_gpio) {
        if (level) {
            assert(live && !enabled && run_calls == 1 && now_us >= 3000000);
            if (failure == Failure::EnableHigh) return ESP_FAIL;
            enabled_at_us = now_us;
            ++enable_count;
        } else if (enabled) {
            disabled_at_us = now_us;
        }
        enabled = level;
    } else {
        if (level) {
            assert(enabled);
            if (failure == Failure::MarkerHigh) return ESP_FAIL;
        }
        marker = level;
    }
    return ESP_OK;
}

foc_handle_t foc_init(const foc_init_config_t *config)
{
    ++init_calls;
    assert(!enabled && !live);
    assert(config->gpio_u == motor.foc.gpio_u && config->gpio_v == motor.foc.gpio_v &&
           config->gpio_w == motor.foc.gpio_w && config->pwm_freq_hz == motor.foc.pwm_freq_hz &&
           config->dc_bus_voltage == motor.foc.dc_bus_voltage);
    if (failure == Failure::FocInit) return nullptr;
    live = true;
    return &handle;
}

void foc_run(foc_handle_t foc, float ud, float uq, float angle)
{
    constexpr double tau = 6.2831853071795864769;
    assert(foc == &handle && live && uq == 0.0f && std::isfinite(ud) && std::isfinite(angle));
    // double 相位转 float 时，接近 2pi 的值可能舍入为 float(2pi)。
    assert(ud >= 0.0f && ud <= test.voltage_v && angle >= 0.0f && angle <= static_cast<float>(tau));
    if (!enabled) {
        assert(run_calls == 0 && ud == 0.0f && angle == 0.0f); // 先零幅值，再使能。
    } else {
        assert(marker);
        const int64_t elapsed = now_us - enabled_at_us;
        assert(elapsed < 1000000 + static_cast<int64_t>(test.rotate_ms) * 1000);
        const double expected_voltage = test.voltage_v * std::min(1.0, elapsed / 500000.0);
        assert(std::fabs(ud - expected_voltage) < 1e-6);
        const double rotation_s = std::max(0.0, (elapsed - 1000000) / 1000000.0);
        const double ramp_area = rotation_s <= 1.0 ? rotation_s * rotation_s / 2.0
                                                 : rotation_s - 0.5;
        double expected_angle = std::fmod(tau * motor.pole_pairs * test.speed_rps * ramp_area, tau);
        if (expected_angle < 0) expected_angle += tau;
        assert(std::fabs(angle - expected_angle) < 1e-5);
        double delta = angle - previous_angle;
        if (delta > tau / 2) delta -= tau;
        if (delta < -tau / 2) delta += tau;
        total_angle += delta;
        previous_angle = angle;
        maximum_voltage = std::max(maximum_voltage, ud);
    }
    ++run_calls;
}

void foc_stop(foc_handle_t foc)
{
    assert(foc == &handle && live && !enabled); // 必须先拉低外部使能。
    ++stop_calls;
}

void foc_deinit(foc_handle_t foc)
{
    assert(foc == &handle && live && !enabled && stop_calls == 1);
    live = false;
    ++deinit_calls;
}

int64_t esp_timer_get_time(void) { return now_us; }
TickType_t xTaskGetTickCount(void) { return static_cast<TickType_t>(now_us / 1000); }
void vTaskDelayUntil(TickType_t *previous_wake, TickType_t increment)
{
    assert(increment == 1 && ++wait_calls < 15000);
    *previous_wake += increment;
    now_us = std::max(now_us, static_cast<int64_t>(*previous_wake) * 1000);
    if (!injected && enabled && now_us - enabled_at_us >= 2500000) {
        if (failure == Failure::Gap) { now_us += 25000; injected = true; }
        if (failure == Failure::Backwards) { now_us -= 2000; injected = true; }
    }
    if (jitter && enabled && wait_calls % 97 == 0) now_us += 1000;
}

int main()
{
    reset();
    app_main(); // 实际默认入口必须走开环，不创建 Motor、SSI 或 GPIO48 定时任务。
    assert_normal_run();
    assert(total_angle > 100.0);

    reset();
    jitter = true;
    assert(open_loop_test_run(motor, test, 1) == ESP_OK);
    assert_normal_run(); // 轻微晚调度时仍按绝对时间生成相位，而非循环次数。

    reset();
    test.speed_rps = -test.speed_rps;
    motor.encoder_angle_scale = std::numeric_limits<float>::quiet_NaN();
    motor.position_zero_offset_deg = std::numeric_limits<double>::quiet_NaN();
    motor.speed.kp = motor.speed.ki = std::numeric_limits<float>::quiet_NaN();
    assert(open_loop_test_run(motor, test, 1) == ESP_OK);
    assert_normal_run();
    assert(total_angle < -100.0); // 不依赖编码器比例、零点、PI；支持反方向。

    for (Failure value : {Failure::EnableDirection, Failure::MarkerReset, Failure::MarkerDirection,
                          Failure::FocInit, Failure::EnableHigh, Failure::MarkerHigh,
                          Failure::Gap, Failure::Backwards}) {
        reset();
        failure = value;
        assert(open_loop_test_run(motor, test, 1) != ESP_OK);
        assert(!enabled && !marker && !live);
        if (value == Failure::EnableHigh || value == Failure::MarkerHigh ||
            value == Failure::Gap || value == Failure::Backwards) assert_stopped();
        if (value == Failure::Gap || value == Failure::Backwards) {
            assert(injected && disabled_at_us == now_us && now_us < 6000000);
        }
    }

    for (int invalid = 0; invalid < 12; ++invalid) {
        reset();
        TickType_t period = 1;
        switch (invalid) {
        case 0: test.voltage_v = 1.1f; break;
        case 1: test.voltage_v = std::numeric_limits<float>::quiet_NaN(); break;
        case 2: test.speed_rps = 0.0f; break;
        case 3: test.speed_rps = 1.1f; break;
        case 4: test.rotate_ms = 10001; break;
        case 5: test.rotate_ms = 0; break;
        case 6: motor.enable_gpio = 48; break;
        case 7: motor.foc.gpio_u = motor.enable_gpio; break;
        case 8: motor.configured = false; break;
        case 9: motor.startup.run = false; break;
        case 10: motor.pole_pairs = 0; break;
        case 11: period = 0; break;
        }
        assert(open_loop_test_run(motor, test, period) == ESP_ERR_INVALID_ARG);
        assert(gpio_calls == 0 && init_calls == 0 && !enabled);
    }
    std::puts("PASS: open-loop entry has no encoder/PID dependencies; voltage/speed ramps and deadline verified");
    std::puts("PASS: GPIO48 marks drive enable; cleanup covers init faults, enable faults, late/backward time");
}
