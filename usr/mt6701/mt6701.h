#pragma once

#include <stdint.h>
#include "hal/spi_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct mt6701_handle_s *mt6701_handle_t;

/* MT6701 的 SSI 接线参数。 */
typedef struct {
    spi_host_device_t host; /* 每个实例独占 SPI2_HOST 或 SPI3_HOST */
    int do_gpio;
    int clk_gpio;
    int csn_gpio;
    uint32_t clock_hz;
} mt6701_config_t;

/**
 * @brief 初始化 MT6701 SSI 接口
 *
 * 使用 SPI mode 1：数据在 CLK 上升沿变化，在下降沿采样。
 * CSN 空闲为高，每次读取 24 位帧时由 SPI 外设自动拉低。
 * 实例只释放自己初始化的 SPI host；不复用已被其他设备占用的总线。
 */
mt6701_handle_t mt6701_init(const mt6701_config_t *cfg);

/**
 * @brief 读取不带软件偏移的绝对机械角度
 *
 * @return 范围 [0, 2π)；SPI 通信失败或磁场状态异常时返回 -1。
 */
float mt6701_get_raw_radians(mt6701_handle_t encoder);

void mt6701_deinit(mt6701_handle_t encoder);

#ifdef __cplusplus
}
#endif
