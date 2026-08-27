#include <array>
#include <memory>
#include <new>

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "Motor.hpp"
#include "motors.h"

static const char *TAG = "app";

extern "C" void app_main(void)
{
    const TickType_t period_ticks = pdMS_TO_TICKS(MOTOR_CONTROL_PERIOD_MS);
    if (period_ticks == 0) {
        ESP_LOGE(TAG, "set CONFIG_FREERTOS_HZ=1000 for the 1 ms control loop");
        return;
    }
    const int64_t position_debug_interval_us = (int64_t)MOTOR1_POSITION_DEBUG_INTERVAL_MS * 1000;
    if (MOTOR1_POSITION_DEBUG_ENABLED && position_debug_interval_us <= 0) {
        ESP_LOGE(TAG, "position debug interval must be positive");
        return;
    }

    std::array<std::unique_ptr<Motor>, MOTOR_CONFIG_COUNT> motors{};
    size_t active_count = 0;

    /* 构造只复制配置；init 才分配外设。未配置条目不会触碰硬件。 */
    for (size_t i = 0; i < motors.size(); ++i) {
        if (!MOTOR_CONFIGS[i].configured) {
            continue;
        }
        motors[i].reset(new (std::nothrow) Motor(MOTOR_CONFIGS[i]));
        if (!motors[i]) {
            ESP_LOGE(TAG, "out of memory creating %s", MOTOR_CONFIGS[i].name);
            return;
        }
        esp_err_t error = motors[i]->init();
        if (error != ESP_OK) {
            ESP_LOGE(TAG, "%s init failed: %s", motors[i]->name(), esp_err_to_name(error));
            return;  // 已创建实例会析构，关闭驱动并释放资源。
        }
        ++active_count;
    }
    if (active_count == 0) {
        ESP_LOGI(TAG, "no motors configured in config/motors.h");
        return;
    }

    /* 校准是阻塞操作：全部校准结束后再启动，不能边运行一台边校准另一台。 */
    for (const auto& motor : motors) {
        if (!motor) continue;
        esp_err_t error = motor->calibrate();
        if (error != ESP_OK) {
            ESP_LOGE(TAG, "%s calibration failed: %s", motor->name(), esp_err_to_name(error));
            return;
        }
    }
    for (const auto& motor : motors) {
        if (!motor) continue;
        esp_err_t error = motor->start();
        if (error != ESP_OK) {
            ESP_LOGE(TAG, "%s start failed: %s", motor->name(), esp_err_to_name(error));
            return;
        }
    }

    const auto stop_all = [&motors]() {
        for (const auto& motor : motors) {
            if (motor) motor->stop();
        }
    };
    const bool position_debug_enabled = MOTOR1_POSITION_DEBUG_ENABLED && motors[0]
                                     && motors[0]->config().startup.run;
    constexpr size_t position_debug_target_count = sizeof(MOTOR1_POSITION_DEBUG_TARGETS_DEG)
                                                / sizeof(MOTOR1_POSITION_DEBUG_TARGETS_DEG[0]);
    static_assert(position_debug_target_count > 0);
    size_t position_debug_step = 0;
    int64_t next_position_debug_us = esp_timer_get_time();

    /* 运行时控制也在此任务调用。关闭调试序列后可设置自己的速度/位置目标。
     * 位置调试只改 1 号目标，不阻塞控制循环，也不修改 2 号的指令。
     */
    TickType_t last_wake = xTaskGetTickCount();
    while (true) {
        vTaskDelayUntil(&last_wake, period_ticks);
        if (position_debug_enabled) {
            int64_t now_us = esp_timer_get_time();
            if (now_us >= next_position_debug_us) {
                esp_err_t error = motors[0]->setPosition(
                    MOTOR1_POSITION_DEBUG_TARGETS_DEG[position_debug_step]);
                if (error != ESP_OK) {
                    stop_all();
                    ESP_LOGE(TAG, "motor1 position command failed: %s", esp_err_to_name(error));
                    return;
                }
                position_debug_step = (position_debug_step + 1) % position_debug_target_count;
                /* 不用 1 s 延时；晚调度时也不连续补发过期目标。 */
                next_position_debug_us = now_us + position_debug_interval_us;
            }
        }
        for (const auto& motor : motors) {
            if (!motor) continue;
            esp_err_t error = motor->update();
            if (error != ESP_OK) {
                /* 示例应用采用任一故障全部停机；先停机，再输出错误日志。 */
                stop_all();
                ESP_LOGE(TAG, "%s update failed: %s; all motors stopped",
                         motor->name(), esp_err_to_name(error));
                return;
            }
        }
    }
}
