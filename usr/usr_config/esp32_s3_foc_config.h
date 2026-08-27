#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief FOC 系统级配置
 *
 * 默认值写在 flash 中的 s_default_config，
 * 初始化时被读入运行时句柄，用户可在 foc_init_config_t 中覆盖。
 * 配置本身不会被运行时修改。
 */
typedef struct {
    float dc_bus_voltage;         /**< 直流母线电压 (V) */
    uint32_t pwm_freq_hz;         /**< PWM 频率 (Hz) */
    uint32_t pwm_resolution_bits; /**< PWM 分辨率 (bits) */
} foc_system_config_t;

#define FOC_SYSTEM_CONFIG_DEFAULT()                                        \
    {                                                                      \
        .dc_bus_voltage = 12.0f, .pwm_freq_hz = 20000,                    \
        .pwm_resolution_bits = 10,                                         \
    }

#ifdef __cplusplus
}
#endif
