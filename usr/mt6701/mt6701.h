#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "hal/spi_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct mt6701_handle_s *mt6701_handle_t;

/* 只观察现有采样，不改变返回值、D13 修正或故障处理。 */
typedef enum {
    MT6701_ANOMALY_ANGLE_JUMP,       /* 修正前与上次采纳角度的最短差 > 45 deg。 */
    MT6701_ANOMALY_TRANSFER_FAILED,
    MT6701_ANOMALY_MAGNETIC_STATUS,
} mt6701_anomaly_t;

typedef void (*mt6701_anomaly_callback_t)(mt6701_handle_t encoder,
                                         mt6701_anomaly_t anomaly, void *context);

/* 全局诊断观察者，覆盖所有实例及校准阶段。只可在没有采样正在执行时设置；
 * callback 在采样调用者任务中执行，不得阻塞、打印、重入驱动或保存 encoder。
 * callback/context 必须保持有效；传 NULL 可取消。未设置时不报告事件。
 */
void mt6701_set_anomaly_callback(mt6701_anomaly_callback_t callback, void *context);

/* 最近 SSI 帧诊断使用固定长度环形缓冲；不在采样路径打印。 */
#define MT6701_DIAGNOSTIC_FRAME_COUNT 8u

typedef struct {
    uint8_t rx[3];              /* SSI 接收的原始 24 bit，按传输顺序保存。 */
    uint16_t raw_angle;         /* D13..D0。 */
    uint8_t magnetic_status;    /* Mg3..Mg0。 */
    uint8_t crc_received;       /* CRC5..CRC0。 */
    uint8_t crc_calculated;     /* x^6+x+1、MSB first、初值/收尾异或均为 0 的诊断值。 */
    bool crc_matches;           /* 仅比较上述诊断算法；不改变控制故障策略。 */
} mt6701_diagnostic_frame_t;

/* MT6701 的 SSI 接线参数。 */
typedef struct {
    spi_host_device_t host; /* 每个实例独占 SPI2_HOST 或 SPI3_HOST */
    int do_gpio;
    int clk_gpio;
    int csn_gpio;
    uint32_t clock_hz;
    bool use_software_ssi; /* true：GPIO 生成 SSI 时序，仅用于诊断验证。 */
} mt6701_config_t;

/**
 * @brief 初始化 MT6701 SSI 接口
 *
 * use_software_ssi=false 时由硬件 SPI 使用 Mode 1；true 时由 GPIO 生成诊断用 SSI 波形。
 * CSN 空闲为高；硬件 SPI 模式每次读取由 SPI 外设自动拉低。
 * 实例只释放自己初始化的 SPI host；不复用已被其他设备占用的总线。
 */
mt6701_handle_t mt6701_init(const mt6701_config_t *cfg);

/**
 * @brief 读取不带软件偏移的绝对机械角度
 *
 * @return 范围 [0, 2π)；SPI 通信失败或磁场状态异常时返回 -1。
 */
float mt6701_get_raw_radians(mt6701_handle_t encoder);

/* 复制最近接收完成的 SSI 帧，按从旧到新的顺序输出；不访问 SPI、不打印。 */
size_t mt6701_copy_recent_frames(mt6701_handle_t encoder,
                                 mt6701_diagnostic_frame_t *frames,
                                 size_t max_frames);

void mt6701_deinit(mt6701_handle_t encoder);

#ifdef __cplusplus
}
#endif
