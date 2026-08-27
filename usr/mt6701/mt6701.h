#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct mt6701_handle_s *mt6701_handle_t;

typedef enum {
    MT6701_MODE_ABZ,
    MT6701_MODE_I2C,
    MT6701_MODE_SSI,
} mt6701_mode_t;

typedef struct {
    mt6701_mode_t mode;

    /** ABZ 模式参数 */
    int gpio_a;                    /**< A 相 GPIO */
    int gpio_b;                    /**< B 相 GPIO */
    int gpio_z;                    /**< Z 相 GPIO (索引脉冲, -1 表示不用) */
    uint16_t abz_pulses_per_round; /**< ABZ 模式下每转脉冲数 (1~1024) */

    /** I2C 模式参数 */
    int i2c_sda;                   /**< I2C SDA GPIO */
    int i2c_scl;                   /**< I2C SCL GPIO */
    uint32_t i2c_clk_hz;           /**< I2C 时钟频率 (Hz) */

    /** SSI 参数 */
    int ssi_do;                    /**< SSI DO GPIO */
    int ssi_clk;                   /**< SSI CLK GPIO */
    int ssi_csn;                   /**< SSI CSN GPIO */
    uint32_t ssi_clk_hz;           /**< SSI 时钟频率 (Hz) */
} mt6701_config_t;

mt6701_handle_t mt6701_init(mt6701_config_t *cfg);

float mt6701_get_radians(mt6701_handle_t enc);

/**
 * @brief 读取编码器的绝对机械角度，不应用软件零点偏移
 *
 * 返回范围为 [0, 2π)，读取失败返回 -1。
 */
float mt6701_get_raw_radians(mt6701_handle_t enc);

float mt6701_get_degrees(mt6701_handle_t enc);

void mt6701_set_zero(mt6701_handle_t enc);

void mt6701_deinit(mt6701_handle_t enc);

#ifdef __cplusplus
}
#endif
