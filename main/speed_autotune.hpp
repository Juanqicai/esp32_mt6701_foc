#pragma once

#include <stdint.h>

#include "esp_err.h"
#include "freertos/FreeRTOS.h"

class Motor;

/* 速度环自动整定仅用于轴可自由转动、有人监看的低速测试。
 * 它不会写 NVS；成功时只在本次上电期间应用新 PI 增益。 */
struct SpeedAutotuneConfig {
    float max_vq_v;
    float max_speed_rps;
    float breakaway_start_v;
    float breakaway_step_v;
    float identification_step_v;
    uint32_t dwell_ms;
    uint32_t settle_ms;
    uint32_t validation_ms;
};

/* 调用前电机必须已 init() 和 calibrate()；函数全程自行调用 update()。
 * 无论成功或失败都会调用 stop()，因此不会进入正常控制循环。
 * 失败时恢复调用前的运行时 PI 增益。 */
esp_err_t speed_autotune_run(Motor& motor, TickType_t control_period_ticks,
                             const SpeedAutotuneConfig& config);

/* 位置外环自动整定：在已整定速度 PI 的基础上，用小角度往返阶跃选择
 * 不超调且能在指定时间收敛的最大 position.kp。结果不写 NVS。 */
struct PositionAutotuneConfig {
    float initial_kp;
    float maximum_kp;
    float kp_multiplier;
    float step_degrees;
    uint32_t settle_timeout_ms;
    uint32_t settle_hold_ms;
};

esp_err_t position_autotune_run(Motor& motor, TickType_t control_period_ticks,
                                const PositionAutotuneConfig& config);
