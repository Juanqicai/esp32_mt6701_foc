#pragma once

#include "motor.h"

/* 全部电机在同一个任务内依次更新，共用此调度周期。 */
#define MOTOR_CONTROL_PERIOD_MS 1

/* 1 号电机的位置调试：每秒换目标，不暂停 1 ms 控制更新。
 * 仅在 1 号已配置且 startup.run=true 时运行；设为 0 可关闭调试序列。
 * 路径由 position.wrap_enabled 决定；默认允许跨零走最短路径。
 */
#define MOTOR1_POSITION_DEBUG_ENABLED 0
#define MOTOR1_POSITION_DEBUG_INTERVAL_MS 1000
static const double MOTOR1_POSITION_DEBUG_TARGETS_DEG[] = {0.0, 90.0, 180.0, 270.0};

/* MT6701 单圈绝对位置遥测：通过 ESP-IDF 控制台 UART0（115200 baud）输出。
 * 每行格式：MT6701_ABS,<motor>,count=<0..16383>,deg=<0..360)。
 * 不改变 FOC 采样；只发送最近一次 motor.update() 已读取的编码器值。
 */
#define MT6701_ABSOLUTE_POSITION_UART_ENABLED 1
#define MT6701_ABSOLUTE_POSITION_UART_INTERVAL_MS 20

/*
 * 初始化与初始运行参数只在这里修改；参数在构造 Motor 时复制。
 * configured=false 的条目不会触碰任何 GPIO 或外设。
 * 当前实现每台占用一组 MCPWM 和一个 SPI host，最多启用两项。
 */
static const motor_config_t MOTOR_CONFIGS[] = {
    {
        .name = "motor1",
        .configured = true,
        .foc = {
            .group = FOC_MCPWM_GROUP_0,
            .gpio_u = 2,
            .gpio_v = 42,
            .gpio_w = 41,
            .dc_bus_voltage = 12.0f,
            .pwm_freq_hz = 20000,
            .pwm_resolution_bits = 10,
        },
        .encoder = {
            .host = SPI2_HOST,
            .do_gpio = 38,
            .clk_gpio = 39,
            .csn_gpio = 47,
            .clock_hz = 1000000,
            .use_software_ssi = false, /* 软件 SSI 诊断失败；默认恢复硬件 SPI Mode 1。 */
        },
        .enable_gpio = 1,
        .pole_pairs = 14,
        .align_voltage_v = 3.0f,
        .align_hold_ms = 700,
        .direction_scan_steps = 500,
        .direction_scan_step_ms = 2,
        .calibration_tolerance = 0.25f,
        .speed_window_ms = 1000,
        /* 待实机整定的速度环初值。 */
        .speed = {
            .kp = 1.0f,
            .ki = 2.0f,
            .voltage_limit_v = 5.0f,
            .max_speed_rps = 20.0f, /* D13 SSI 兼容补丁：1 ms 下勿超过 31.25 rps；改周期须重算。 */
            .acceleration_rps2 = 2.0f,
            .filter_time_s = 0.01f,
            .max_sample_interval_ms = 20,
        },
        .position = {
            .wrap_enabled = true,
            .kp = 3.0f,
            .max_speed_rps = 1.0f,
            .tolerance_deg = 0.5f,
        },
        .startup = {
            .run = true,
            .mode = MOTOR_MODE_POSITION,
            .direction = MOTOR_DIRECTION_FORWARD,
            .speed_rps = 0.0f,
            .vq_v = 0.0f,
            .position_deg = 0.0,
        },
    },
    {
        /* 第二台仅为模板：填写实际引脚和电机参数后再置 configured=true。 */
        .name = "motor2",
        .configured = false,
        .foc = {
            .group = FOC_MCPWM_GROUP_1,
            .gpio_u = -1,
            .gpio_v = -1,
            .gpio_w = -1,
            .dc_bus_voltage = 12.0f,
            .pwm_freq_hz = 20000,
            .pwm_resolution_bits = 10,
        },
        .encoder = {
            .host = SPI3_HOST,
            .do_gpio = -1,
            .clk_gpio = -1,
            .csn_gpio = -1,
            .clock_hz = 1000000,
            .use_software_ssi = false,
        },
        .enable_gpio = -1,
        .pole_pairs = 14,
        .align_voltage_v = 3.0f,
        .align_hold_ms = 700,
        .direction_scan_steps = 500,
        .direction_scan_step_ms = 2,
        .calibration_tolerance = 0.25f,
        .speed_window_ms = 1000,
        .speed = {
            .kp = 1.0f,
            .ki = 2.0f,
            .voltage_limit_v = 5.0f,
            .max_speed_rps = 20.0f,
            .acceleration_rps2 = 2.0f,
            .filter_time_s = 0.01f,
            .max_sample_interval_ms = 20,
        },
        .position = {
            .wrap_enabled = true,
            .kp = 3.0f,
            .max_speed_rps = 1.0f,
            .tolerance_deg = 0.5f,
        },
        .startup = {
            .run = false,
            .mode = MOTOR_MODE_SPEED,
            .direction = MOTOR_DIRECTION_FORWARD,
            .speed_rps = 0.0f,
            .vq_v = 0.0f,
            .position_deg = 0.0,
        },
    },
};

enum { MOTOR_CONFIG_COUNT = sizeof(MOTOR_CONFIGS) / sizeof(MOTOR_CONFIGS[0]) };
