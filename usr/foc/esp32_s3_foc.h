#pragma once

#include <stdint.h>
#include "esp32_s3_foc_config.h"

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
 * @note dc_bus_voltage <= 0 时使用 config 中的默认值，
 *       > 0 时在运行时覆盖（不修改 config）。
 */
typedef struct {
    foc_mcpwm_group_t group; /**< MCPWM 组号 */
    int gpio_u;              /**< U 相 PWM 输出 GPIO */
    int gpio_v;              /**< V 相 PWM 输出 GPIO */
    int gpio_w;              /**< W 相 PWM 输出 GPIO */

    float dc_bus_voltage;    /**< 直流母线电压 (V).
                                  <= 0: 使用 config 默认值
                                  >  0: 运行时覆盖此值 */
} foc_init_config_t;

/**
 * @brief 初始化 FOC 实例
 *
 * 读取 config 中的 PWM 频率/分辨率等参数，然后应用 init_cfg 中的运行时覆盖。
 * 创建 MCPWM timer/operator/comparator/generator 并启动 PWM 输出。
 * 初始化后 PWM 输出为强制低电平，直到首次调用 foc_run()。
 *
 * @param cfg  初始化参数（不可为 NULL）
 * @return     句柄，失败时返回 NULL
 */
foc_handle_t foc_init(foc_init_config_t *cfg);

/**
 * @brief 执行 Id/Iq → SVPWM → PWM 占空比变换
 *
 * 内部流程:
 *   Id/Iq  -> 逆 Park 变换 -> Vα/Vβ
 *         -> 逆 Clarke + 零序注入 (SVPWM) -> Vu/Vv/Vw
 *         -> 归一化占空比 -> MCPWM compare value
 *
 * @param foc       FOC 实例句柄
 * @param id        d 轴电流指令（视为旋转坐标系下的 d 轴电压）
 * @param iq        q 轴电流指令（视为旋转坐标系下的 q 轴电压）
 * @param theta_el  电角度 (rad)
 */
void foc_run(foc_handle_t foc, float id, float iq, float theta_el);

/**
 * @brief 停止 PWM 输出
 *
 * 将三路 PWM 输出强制拉低，电机进入制动/自由状态。
 * 再次调用 foc_run() 会自动释放强制低电平并恢复输出。
 */
void foc_stop(foc_handle_t foc);

/**
 * @brief 销毁 FOC 实例并释放所有 MCPWM 资源
 */
void foc_deinit(foc_handle_t foc);

#ifdef __cplusplus
}
#endif
