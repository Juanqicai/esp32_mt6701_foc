#pragma once

#include "motor.h"

/* 全部电机在同一个任务内依次更新，共用此调度周期。 */
#define MOTOR_CONTROL_PERIOD_MS 1

/* 临时隔离测试：只运行 motor1 的低压、低速、限时开环；完全绕过 SSI、校准和 PID。
 * 1：上电等 3 s，建立磁场 1 s，旋转 6 s 后关闭驱动，不循环；复位会重新测试。
 * GPIO48 高电平表示正在通电测试，不再表示编码器异常。必须电源限流、轴可自由转动。
 * 改回 0 即恢复原有闭环和 GPIO48 异常指示，以下测试参数不影响原闭环配置。
 */
#ifndef OPEN_LOOP_TEST_ENABLED
#define OPEN_LOOP_TEST_ENABLED 0
#endif
#define OPEN_LOOP_TEST_VOLTAGE_V 0.6f  /* 指令电压，不是母线电压，也不是电流限制。 */
#define OPEN_LOOP_TEST_SPEED_RPS 0.5f  /* 同步时约 30 rpm；实际转速无反馈保证。 */
#define OPEN_LOOP_TEST_ROTATE_MS 6000  /* 含前 1 s 速度斜坡；实现限定 1..10 s。 */

/* 1 号电机的位置调试：每秒换目标，不暂停 1 ms 控制更新。
 * 仅在 1 号已配置且 startup.run=true 时运行；设为 0 可关闭调试序列。
 * 路径由 position.wrap_enabled 决定；默认允许跨零走最短路径。
 */
#define MOTOR1_POSITION_DEBUG_ENABLED 1
#define MOTOR1_POSITION_DEBUG_INTERVAL_MS 750
static const double MOTOR1_POSITION_DEBUG_TARGETS_DEG[] = {0.0, 90.0, 180.0, 270.0, 0.0, 180.0, 0.0, 270.0, 180.0, 90.0,};

/* 独立的速度 PI 自动整定入口。设为 1 后，main 只校准指定电机并运行整定，
 * 不启动正常位置/速度控制循环；结束后停机。必须轴可自由转动、有人监看且电源限流。
 * 成功日志会给出建议写回 speed.kp 和 speed.ki 的值；本次调试结果不写 NVS。 */
#define SPEED_AUTOTUNE_ENABLED 0
#define SPEED_AUTOTUNE_MOTOR_INDEX 0
#define SPEED_AUTOTUNE_MAX_VQ_V 6.0f
#define SPEED_AUTOTUNE_MAX_SPEED_RPS 20.0f
#define SPEED_AUTOTUNE_BREAKAWAY_START_V 0.01f
#define SPEED_AUTOTUNE_BREAKAWAY_STEP_V 0.01f
#define SPEED_AUTOTUNE_IDENTIFICATION_STEP_V 1.0f
#define SPEED_AUTOTUNE_DWELL_MS 500
#define SPEED_AUTOTUNE_SETTLE_MS 1500
#define SPEED_AUTOTUNE_VALIDATION_MS 10000

/* 独立的位置 P 外环整定入口；先完成并写回速度 PI，再设为 1。
 * 自动在 0 与 step_degrees 之间往返，选择无明显超调且完成收敛的最大 P。 */
#define POSITION_AUTOTUNE_ENABLED 0
#define POSITION_AUTOTUNE_MOTOR_INDEX 0
#define POSITION_AUTOTUNE_INITIAL_KP 3.0f
#define POSITION_AUTOTUNE_MAXIMUM_KP 24.0f
#define POSITION_AUTOTUNE_KP_MULTIPLIER 1.5f
#define POSITION_AUTOTUNE_STEP_DEGREES 90.0f
#define POSITION_AUTOTUNE_SETTLE_TIMEOUT_MS 2500
#define POSITION_AUTOTUNE_SETTLE_HOLD_MS 100

/* MT6701 单圈绝对位置遥测：通过 ESP-IDF 控制台 UART0（115200 baud）输出。
 * 默认关闭周期输出，不创建遥测任务和队列；需要调试时再设为 1。
 * 每行包含原始角度、机械位置、目标位置、速度和 Vq。
 * 不改变 FOC 采样；只发送最近一次 motor.update() 已读取的编码器值。
 */
#define MT6701_ABSOLUTE_POSITION_UART_ENABLED 0
#define MT6701_ABSOLUTE_POSITION_UART_INTERVAL_MS 20

/* 静默对照：关闭跨零诊断打印任务和队列，不影响采样检查、异常快照与停扭矩保护。
 * 全局日志和控制台也已在 sdkconfig / sdkconfig.defaults 中关闭。
 */
#define MT6701_ZERO_CROSS_DIAGNOSTIC_UART_ENABLED 0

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
        .pole_pairs = 7,
        .encoder_angle_scale = 2.0f,
        .position_zero_offset_deg = 0.0, /* -1: 校准结束位置作为零点，0-359设定绝对位置 */
        .align_voltage_v = 3.0f,
        .align_hold_ms = 700,
        .direction_scan_steps = 500,
        .direction_scan_step_ms = 2,
        .calibration_tolerance = 0.25f,
        .speed_window_ms = 1000,
        /* 整定的速度环。 */
        .speed = {
            .kp = 0.110f,
            .ki = 6.913f,
            .voltage_limit_v = 6.0f,
            .max_speed_rps = 20.0f, /* D13 SSI 兼容补丁：1 ms 下勿超过 31.25 rps；改周期须重算。 */
            .acceleration_rps2 = 20.0f,
            .filter_time_s = 0.01f,
            .max_sample_interval_ms = 20,
        },
        .position = {
            .wrap_enabled = true,
            .kp = 14.188f,
            .max_speed_rps = 10.0f,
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
        .encoder_angle_scale = 1.0f,
        .position_zero_offset_deg = -1.0,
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
            .kp = 12.288f,
            .max_speed_rps = 5.0f,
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
