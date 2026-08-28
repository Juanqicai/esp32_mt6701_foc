/*
 * 应用入口与控制任务。
 *
 * app_main() 负责创建和校准电机、启动正常运行，并以 MOTOR_CONTROL_PERIOD_MS
 * 为周期执行应用层指令和 Motor::update()。业务逻辑应写在主循环中标注的
 *“用户业务逻辑插入点”，不要修改遥测/诊断任务来实现运动控制。
 * Motor::update() 必须保持约 1 ms 调用一次；主循环中不得加入长时间阻塞。
 */

#include <array>
#include <atomic>
#include <cmath>
#include <memory>
#include <new>

#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#include "Motor.hpp"
#include "motors.h"
#include "open_loop_test.hpp"
#include "speed_autotune.hpp"

#if OPEN_LOOP_TEST_ENABLED
extern "C" void app_main(void)
{
    // 独立入口；无论成功或失败都返回，不进入原来的闭环、校准或 GPIO48 诊断任务。
    const OpenLoopTestConfig test{
        .voltage_v = OPEN_LOOP_TEST_VOLTAGE_V,
        .speed_rps = OPEN_LOOP_TEST_SPEED_RPS,
        .rotate_ms = OPEN_LOOP_TEST_ROTATE_MS,
    };
    (void)open_loop_test_run(MOTOR_CONFIGS[0], test, pdMS_TO_TICKS(MOTOR_CONTROL_PERIOD_MS));
}
#else
static const char *TAG = "app";

/* 静默异常指示：SSI 采样路径只置原子标志，GPIO 仅由定时任务更新。
 * 从电机初始化前开始生效；每次异常高电平约 500 ms，连续异常延长高电平。
 * 不新增 SSI 读取、不打印、不在控制任务中延时，也不改变角度/控制算法。
 */
static constexpr uint64_t kGpio48PollIntervalUs = 10000;
static constexpr int64_t kGpio48AnomalyHoldUs = 500000;
static std::atomic<bool> gpio48_anomaly_pending{false};
static esp_timer_handle_t gpio48_timer = nullptr;
static uint32_t gpio48_level = 0;
static int64_t gpio48_high_until_us = 0; // 只由 esp_timer 任务读写。

static void gpio48_encoder_anomaly(mt6701_handle_t, mt6701_anomaly_t, void *)
{
    gpio48_anomaly_pending.store(true, std::memory_order_relaxed);
}

static void gpio48_indicator_callback(void *)
{
    const int64_t now_us = esp_timer_get_time();
    if (gpio48_anomaly_pending.exchange(false, std::memory_order_relaxed)) {
        gpio48_high_until_us = now_us + kGpio48AnomalyHoldUs;
    }
    const uint32_t level = now_us < gpio48_high_until_us ? 1u : 0u;
    if (level != gpio48_level) {
        (void)gpio_set_level(GPIO_NUM_48, level);
        gpio48_level = level;
    }
}

static esp_err_t start_gpio48_anomaly_indicator()
{
    esp_err_t error = gpio_reset_pin(GPIO_NUM_48);
    if (error != ESP_OK) return error;
    error = gpio_set_level(GPIO_NUM_48, 0);
    if (error != ESP_OK) return error;
    error = gpio_set_direction(GPIO_NUM_48, GPIO_MODE_OUTPUT);
    if (error != ESP_OK) return error;

    const esp_timer_create_args_t timer_args = {
        .callback = gpio48_indicator_callback,
        .arg = nullptr,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "gpio48_anomaly",
        .skip_unhandled_events = true,
    };
    error = esp_timer_create(&timer_args, &gpio48_timer);
    if (error != ESP_OK) return error;
    error = esp_timer_start_periodic(gpio48_timer, kGpio48PollIntervalUs);
    if (error != ESP_OK) {
        (void)esp_timer_delete(gpio48_timer);
        gpio48_timer = nullptr;
    } else {
        mt6701_set_anomaly_callback(gpio48_encoder_anomaly, nullptr);
    }
    return error;
}

/* ESP-IDF 任务栈大小以字节计；为诊断/遥测的浮点日志格式化预留空间。 */
static constexpr uint32_t kMt6701LogTaskStackBytes = 4096;

struct Mt6701PositionSample {
    const char *motor_name;
    float angle_rad;
    double position_deg;
    double target_position_deg;
    double resolved_target_deg;
    float speed_rps;
    float reference_speed_rps;
    float vq_v;
};

struct ZeroCrossDiagnosticSample {
    const char *motor_name;
    motor_zero_cross_diagnostic_t diagnostic;
};

static void mt6701_zero_cross_diagnostic_task(void *argument)
{
    QueueHandle_t queue = static_cast<QueueHandle_t>(argument);
    constexpr float kRadiansToDegrees = 57.29577951308232f;
    while (true) {
        ZeroCrossDiagnosticSample sample{};
        if (xQueueReceive(queue, &sample, portMAX_DELAY) != pdTRUE) {
            continue;
        }
        const auto& diagnostic = sample.diagnostic;
        ESP_LOGW("MT6701_DIAG",
                 "%s zero-cross seq=%lu,captured_us=%lld,prev_deg=%.3f,delta_deg=%.3f,frames=%u",
                 sample.motor_name, static_cast<unsigned long>(diagnostic.sequence),
                 static_cast<long long>(diagnostic.captured_at_us),
                 static_cast<double>(diagnostic.previous_angle_rad * kRadiansToDegrees),
                 static_cast<double>(diagnostic.rejected_delta_rad * kRadiansToDegrees),
                 static_cast<unsigned>(diagnostic.frame_count));
        for (uint8_t i = 0; i < diagnostic.frame_count; ++i) {
            const auto& frame = diagnostic.frames[i];
            ESP_LOGW("MT6701_DIAG",
                     "%s frame=%u,rx=%02X%02X%02X,raw=%u,raw_deg=%.3f,mg=0x%X,"
                     "crc_rx=0x%02X,crc_calc=0x%02X,crc_match=%u",
                     sample.motor_name, static_cast<unsigned>(i), frame.rx[0], frame.rx[1],
                     frame.rx[2], static_cast<unsigned>(frame.raw_angle),
                     static_cast<double>(frame.raw_angle * 360.0f / 16384.0f),
                     static_cast<unsigned>(frame.magnetic_status),
                     static_cast<unsigned>(frame.crc_received),
                     static_cast<unsigned>(frame.crc_calculated),
                     static_cast<unsigned>(frame.crc_matches));
        }
    }
}

/* UART 发送可能等待 FIFO 空间，必须放在低优先级任务，不能阻塞 1 ms FOC 任务。 */
static void mt6701_uart_telemetry_task(void *argument)
{
    QueueHandle_t queue = static_cast<QueueHandle_t>(argument);
    constexpr float kRadiansToDegrees = 57.29577951308232f;
    constexpr unsigned kMt6701CountsPerRevolution = 16384;
    constexpr float kDegreesPerCount = 360.0f / kMt6701CountsPerRevolution;

    while (true) {
        Mt6701PositionSample sample{};
        if (xQueueReceive(queue, &sample, portMAX_DELAY) != pdTRUE) {
            continue;
        }
        const unsigned raw_count = static_cast<unsigned>(
            std::lround(sample.angle_rad * kRadiansToDegrees / kDegreesPerCount))
            % kMt6701CountsPerRevolution;
        ESP_LOGI("MT6701_ABS",
                 "%s,count=%u,raw_deg=%.3f,pos_deg=%.3f,target_deg=%.3f,resolved_deg=%.3f,"
                 "speed_rps=%.3f,ref_rps=%.3f,vq_v=%.3f",
                 sample.motor_name, raw_count,
                 static_cast<double>(sample.angle_rad * kRadiansToDegrees), sample.position_deg,
                 sample.target_position_deg, sample.resolved_target_deg, sample.speed_rps,
                 sample.reference_speed_rps, sample.vq_v);
    }
}

extern "C" void app_main(void)
{
    /* 先注册指示器；校准内的 SSI 异常也可见，停机返回后脉冲仍正常结束。 */
    if (start_gpio48_anomaly_indicator() != ESP_OK) {
        return;
    }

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
    const int64_t absolute_position_uart_interval_us =
        (int64_t)MT6701_ABSOLUTE_POSITION_UART_INTERVAL_MS * 1000;
    if (MT6701_ABSOLUTE_POSITION_UART_ENABLED && absolute_position_uart_interval_us <= 0) {
        ESP_LOGE(TAG, "MT6701 absolute-position UART interval must be positive");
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

    if (SPEED_AUTOTUNE_ENABLED) {
        constexpr size_t motor_index = static_cast<size_t>(SPEED_AUTOTUNE_MOTOR_INDEX);
        const auto stop_all_for_autotune = [&motors]() {
            for (const auto& motor : motors) {
                if (motor) motor->stop();
            }
        };
        if (motor_index >= motors.size() || !motors[motor_index]) {
            ESP_LOGE(TAG, "speed autotune motor index %u is not configured",
                     static_cast<unsigned>(motor_index));
            stop_all_for_autotune();
            return;
        }

        /* 调试入口只校准被选中的电机；其他实例保持已初始化、未使能状态。 */
        esp_err_t error = motors[motor_index]->calibrate();
        if (error != ESP_OK) {
            ESP_LOGE(TAG, "%s autotune calibration failed: %s", motors[motor_index]->name(),
                     esp_err_to_name(error));
            stop_all_for_autotune();
            return;
        }
        const SpeedAutotuneConfig autotune_config{
            .max_vq_v = SPEED_AUTOTUNE_MAX_VQ_V,
            .max_speed_rps = SPEED_AUTOTUNE_MAX_SPEED_RPS,
            .breakaway_start_v = SPEED_AUTOTUNE_BREAKAWAY_START_V,
            .breakaway_step_v = SPEED_AUTOTUNE_BREAKAWAY_STEP_V,
            .identification_step_v = SPEED_AUTOTUNE_IDENTIFICATION_STEP_V,
            .dwell_ms = SPEED_AUTOTUNE_DWELL_MS,
            .settle_ms = SPEED_AUTOTUNE_SETTLE_MS,
            .validation_ms = SPEED_AUTOTUNE_VALIDATION_MS,
        };
        error = speed_autotune_run(*motors[motor_index], period_ticks, autotune_config);
        stop_all_for_autotune();
        ESP_LOGI(TAG, "speed autotune finished: %s", esp_err_to_name(error));
        return;
    }

    if (POSITION_AUTOTUNE_ENABLED) {
        constexpr size_t motor_index = static_cast<size_t>(POSITION_AUTOTUNE_MOTOR_INDEX);
        const auto stop_all_for_autotune = [&motors]() {
            for (const auto& motor : motors) {
                if (motor) motor->stop();
            }
        };
        if (motor_index >= motors.size() || !motors[motor_index]) {
            ESP_LOGE(TAG, "position autotune motor index %u is not configured",
                     static_cast<unsigned>(motor_index));
            stop_all_for_autotune();
            return;
        }
        esp_err_t error = motors[motor_index]->calibrate();
        if (error != ESP_OK) {
            ESP_LOGE(TAG, "%s position autotune calibration failed: %s",
                     motors[motor_index]->name(), esp_err_to_name(error));
            stop_all_for_autotune();
            return;
        }
        const PositionAutotuneConfig autotune_config{
            .initial_kp = POSITION_AUTOTUNE_INITIAL_KP,
            .maximum_kp = POSITION_AUTOTUNE_MAXIMUM_KP,
            .kp_multiplier = POSITION_AUTOTUNE_KP_MULTIPLIER,
            .step_degrees = POSITION_AUTOTUNE_STEP_DEGREES,
            .settle_timeout_ms = POSITION_AUTOTUNE_SETTLE_TIMEOUT_MS,
            .settle_hold_ms = POSITION_AUTOTUNE_SETTLE_HOLD_MS,
        };
        error = position_autotune_run(*motors[motor_index], period_ticks, autotune_config);
        stop_all_for_autotune();
        ESP_LOGI(TAG, "position autotune finished: %s", esp_err_to_name(error));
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
    int64_t next_absolute_position_uart_us = esp_timer_get_time();
    QueueHandle_t zero_cross_diagnostic_queue = nullptr;
    if (MT6701_ZERO_CROSS_DIAGNOSTIC_UART_ENABLED) {
        zero_cross_diagnostic_queue = xQueueCreate(4, sizeof(ZeroCrossDiagnosticSample));
        if (!zero_cross_diagnostic_queue ||
            xTaskCreate(mt6701_zero_cross_diagnostic_task, "mt6701_diag", kMt6701LogTaskStackBytes,
                        zero_cross_diagnostic_queue, tskIDLE_PRIORITY, nullptr) != pdPASS) {
            ESP_LOGE(TAG, "failed to create MT6701 zero-cross diagnostic task");
            stop_all();
            return;
        }
    }
    std::array<uint32_t, MOTOR_CONFIG_COUNT> last_zero_cross_diagnostic_sequence{};

    QueueHandle_t telemetry_queue = nullptr;
    if (MT6701_ABSOLUTE_POSITION_UART_ENABLED) {
        telemetry_queue = xQueueCreate(8, sizeof(Mt6701PositionSample));
        if (!telemetry_queue ||
            xTaskCreate(mt6701_uart_telemetry_task, "mt6701_uart", kMt6701LogTaskStackBytes, telemetry_queue,
                        tskIDLE_PRIORITY, nullptr) != pdPASS) {
            ESP_LOGE(TAG, "failed to create MT6701 UART telemetry task");
            stop_all();
            return;
        }
    }

    /* 运行时控制也在此任务调用。关闭调试序列后可设置自己的速度/位置目标。
     * 位置调试只改 1 号目标，不阻塞控制循环，也不修改 2 号的指令。
     */
    TickType_t last_wake = xTaskGetTickCount();
    while (true) {
        /* 固定周期唤醒；不要在循环中使用长时间 vTaskDelay 或阻塞式打印。 */
        vTaskDelayUntil(&last_wake, period_ticks);

        /* ===== 逻辑插入点 =====
         * 在这里根据状态机、定时器或外部输入调用 setPosition()/setSpeed()/setVq()。
         * 指令只负责更新目标，真正的采样、位置 P、速度 PI 和 FOC 在下方 update() 中执行。
         * 如果启用了 position_debug_enabled，调试序列会覆盖 motor1 的位置目标。
         */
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
        /* 每个已配置电机必须每周期更新一次；此调用不能被跳过。 */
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

        /* 以下仅投递诊断快照，队列满时丢弃，不影响 1 ms 控制。 */
        if (zero_cross_diagnostic_queue) {
            for (size_t i = 0; i < motors.size(); ++i) {
                if (!motors[i]) continue;
                Motor::ZeroCrossDiagnostic diagnostic{};
                if (motors[i]->getZeroCrossDiagnostic(diagnostic) == ESP_OK &&
                    diagnostic.sequence != 0 &&
                    diagnostic.sequence != last_zero_cross_diagnostic_sequence[i]) {
                    last_zero_cross_diagnostic_sequence[i] = diagnostic.sequence;
                    const ZeroCrossDiagnosticSample sample{motors[i]->name(), diagnostic};
                    /* 队列满时丢弃诊断快照，控制任务绝不等待串口。 */
                    (void)xQueueSend(zero_cross_diagnostic_queue, &sample, 0);
                }
            }
        }

        /* 遥测只读取 update() 刚采样的缓存，不额外访问 SSI/SPI；
         * UART 发送在低优先级任务中执行，不阻塞 FOC 控制任务。
         * 只将 update() 刚采样的原始单圈角度放入队列，不额外读取 SSI/SPI，
         * 也不在此 1 ms FOC 任务中等待 UART。
         */
        if (telemetry_queue) {
            const int64_t now_us = esp_timer_get_time();
            if (now_us >= next_absolute_position_uart_us) {
                for (const auto& motor : motors) {
                    if (!motor) continue;
                    Motor::State state{};
                    if (motor->getState(state) == ESP_OK) {
                        const Mt6701PositionSample sample{
                            motor->name(), state.encoder_angle_rad, state.position_deg,
                            state.target_position_deg, state.resolved_target_deg, state.speed_rps,
                            state.reference_speed_rps, state.vq_v,
                        };
                        /* 队列满时丢弃旧周期的遥测，绝不等待控制任务。 */
                        (void)xQueueSend(telemetry_queue, &sample, 0);
                    }
                }
                /* 晚调度时跳到新的间隔，不连续补发过期遥测。 */
                next_absolute_position_uart_us = now_us + absolute_position_uart_interval_us;
            }
        }
    }
}
#endif // OPEN_LOOP_TEST_ENABLED
