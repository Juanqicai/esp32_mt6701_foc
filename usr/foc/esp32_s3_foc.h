#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 不透明句柄，每个电机一个实例 */
typedef struct foc_handle_s *foc_handle_t;

/**
 * @brief MCPWM 硬件组选择
 *
 * ESP32-S3 包含两个独立的 MCPWM 外设组 (group 0 / group 1)，
 * 每个组可以独立驱动一台电机（1 Timer + 3 Operator + 3 PWM 输出）。
 */
typedef enum {
    FOC_MCPWM_GROUP_0 = 0, /**< 电机 1: MCPWM group 0 */
    FOC_MCPWM_GROUP_1 = 1, /**< 电机 2: MCPWM group 1 */
} foc_mcpwm_group_t;

/**
 * @brief FOC 初始化参数
 *
 * @note gpio_u/v/w 为强制参数，必须提供有效 GPIO 编号。
 * @note 所有参数由所属电机的配置提供，不再使用全局默认母线电压或 PWM 参数。
 */
typedef struct {
    foc_mcpwm_group_t group; /**< MCPWM 组号 */
    int gpio_u;              /**< U 相 PWM 输出 GPIO */
    int gpio_v;              /**< V 相 PWM 输出 GPIO */
    int gpio_w;              /**< W 相 PWM 输出 GPIO */

    float dc_bus_voltage;        /**< 实际直流母线电压 (V)，必须大于 0 */
    uint32_t pwm_freq_hz;         /**< 请求的 PWM 频率 (Hz) */
    uint32_t pwm_resolution_bits; /**< 计数分辨率，1..16；实际时钟可能被 IDF 调整 */
} foc_init_config_t;

/**
 * @brief 初始化 FOC 实例
 *
 * 使用该实例配置中的母线电压和 PWM 参数。
 * 创建 MCPWM timer/operator/comparator/generator 并启动 PWM 输出。
 * 初始化后 PWM 比较值为 0，外部驱动器在 motor 层保持禁用。
 *
 * @param cfg  初始化参数（不可为 NULL）
 * @return     句柄，失败时返回 NULL
 */
foc_handle_t foc_init(const foc_init_config_t *cfg);

/**
 * @brief 执行 Ud/Uq → SVPWM → PWM 占空比变换
 *
 * 内部流程:
 *   Ud/Uq  -> 逆 Park 变换 -> Vα/Vβ
 *         -> 逆 Clarke + 零序注入 (SVPWM) -> Vu/Vv/Vw
 *         -> 归一化占空比 -> MCPWM compare value
 *
 * @param foc       FOC 实例句柄
 * @param ud        d 轴电压指令 (V)
 * @param uq        q 轴电压指令 (V)
 * @param theta_el  电角度 (rad)
 */
void foc_run(foc_handle_t foc, float ud, float uq, float theta_el);

/**
 * @brief 停止 PWM 输出
 *
 * 将三路 PWM 比较值设为 0；motor 层还会拉低驱动使能。
 * 再次调用 foc_run() 会更新比较值并恢复调制。
 */
void foc_stop(foc_handle_t foc);

/**
 * @brief 销毁 FOC 实例并释放所有 MCPWM 资源
 */
void foc_deinit(foc_handle_t foc);

#ifdef __cplusplus
}
#endif
