#pragma once

#include "motor.h"
#include "freertos/FreeRTOS.h"

struct OpenLoopTestConfig {
    float voltage_v;
    float speed_rps;
    uint32_t rotate_ms;
};

/* 独占 motor1 的 MCPWM/使能和 GPIO48；必须在创建 Motor/SSI/指示定时器之前调用。
 * 上电等待 3 s；电压斜坡 0.5 s + 定向保持 0.5 s；旋转阶段前 1 s 加速。
 * 正常结束或检测到错误均拉低使能、停止并释放 MCPWM，不自动重试。
 * 无电流/位置/失步反馈，软件时限也不是硬件保护，必须外部限流并有人监看。
 */
esp_err_t open_loop_test_run(const motor_config_t& motor, const OpenLoopTestConfig& test,
                             TickType_t period_ticks);
