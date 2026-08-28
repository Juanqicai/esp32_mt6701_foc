#include <math.h>
#include <stdlib.h>

#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_rom_sys.h"
#include "esp_err.h"
#include "esp_log.h"

#include "mt6701.h"

#define MT6701_ANGLE_STEPS 16384u
#define TWO_PI             (2.0f * (float)M_PI)
#define SOFTWARE_SSI_HALF_PERIOD_US 5u
#define D13_HALF_TURN_COUNTS      (MT6701_ANGLE_STEPS / 2u)
#define D13_UNCORRECTED_MIN_DELTA (MT6701_ANGLE_STEPS / 4u)  /* 90 deg */
#define DIAGNOSTIC_MAX_STEP_COUNTS (MT6701_ANGLE_STEPS / 8u) /* 45 deg; 仅观察 */
/*
 * 历史兼容补丁而非 SSI 根因修复。它要求相邻成功采样的真实机械位移
 * 不超过 11.25 deg；在 1 ms 采样下等价于 31.25 rps (1875 rpm) 上限。
 * 当前配置限速 20 rps，仍须在修改控制周期或限速前按
 * max_rps = (11.25 / 360) / sample_period_s 重新验证。
 */
#define D13_CORRECTION_MAX_DELTA  (MT6701_ANGLE_STEPS / 32u) /* 11.25 deg */

static const char *TAG = "mt6701";
static mt6701_anomaly_callback_t anomaly_callback;
static void *anomaly_context;

void mt6701_set_anomaly_callback(mt6701_anomaly_callback_t callback, void *context)
{
    anomaly_callback = callback;
    anomaly_context = context;
}

static void report_anomaly(mt6701_handle_t encoder, mt6701_anomaly_t anomaly)
{
    if (anomaly_callback) {
        anomaly_callback(encoder, anomaly, anomaly_context);
    }
}

struct mt6701_handle_s {
    spi_host_device_t host;
    spi_device_handle_t spi;
    int do_gpio;
    int clk_gpio;
    int csn_gpio;
    bool software_ssi;
    uint32_t error_count;
    uint16_t last_raw_angle;
    bool has_last_raw_angle;
    mt6701_diagnostic_frame_t recent_frames[MT6701_DIAGNOSTIC_FRAME_COUNT];
    size_t next_frame;
    size_t frame_count;
};

static void report_ssi_fault(
    mt6701_handle_t encoder,
    const char *reason,
    const uint8_t response[3],
    uint8_t status)
{
    encoder->error_count++;

    /* 首次故障立即打印；持续故障时每 1000 次打印一次，避免淹没控制日志。 */
    if (encoder->error_count == 1 || encoder->error_count % 1000u == 0u) {
        ESP_LOGW(TAG, "SSI %s, rx=%02X %02X %02X, Mg=0x%X",
                 reason, response[0], response[1], response[2], status);
    }
}

/* CRC 多项式为 x^6+x+1、MSB first。手册未定义初值/收尾异或；
 * 以下固定记录零初值、零收尾异或的诊断值，不参与控制采样的接受或拒绝。 */
static uint8_t crc6_diagnostic(uint32_t data_18bit)
{
    uint8_t crc = 0;
    for (int bit = 17; bit >= 0; --bit) {
        uint8_t feedback = (uint8_t)(((data_18bit >> bit) ^ (crc >> 5)) & 1u);
        crc = (uint8_t)((crc << 1) & 0x3fu);
        if (feedback) {
            crc ^= 0x03u;
        }
    }
    return crc;
}

static void record_frame(mt6701_handle_t encoder, const uint8_t response[3])
{
    mt6701_diagnostic_frame_t *frame = &encoder->recent_frames[encoder->next_frame];
    frame->rx[0] = response[0];
    frame->rx[1] = response[1];
    frame->rx[2] = response[2];
    frame->raw_angle = ((uint16_t)response[0] << 6) | ((uint16_t)response[1] >> 2);
    frame->magnetic_status = (uint8_t)(((response[1] & 0x03u) << 2) | (response[2] >> 6));
    frame->crc_received = response[2] & 0x3fu;
    frame->crc_calculated = crc6_diagnostic(((uint32_t)frame->raw_angle << 4)
                                           | frame->magnetic_status);
    frame->crc_matches = frame->crc_received == frame->crc_calculated;
    encoder->next_frame = (encoder->next_frame + 1u) % MT6701_DIAGNOSTIC_FRAME_COUNT;
    if (encoder->frame_count < MT6701_DIAGNOSTIC_FRAME_COUNT) {
        ++encoder->frame_count;
    }
}

static int wrapped_delta_counts(uint16_t previous, uint16_t current)
{
    int delta = (int)current - (int)previous;
    if (delta < -(int)D13_HALF_TURN_COUNTS) {
        delta += (int)MT6701_ANGLE_STEPS;
    } else if (delta > (int)D13_HALF_TURN_COUNTS) {
        delta -= (int)MT6701_ANGLE_STEPS;
    }
    return delta;
}

/* 仅修正单独的 D13 位错误：原始角突跳、翻转 D13 后恢复连续。 */
static bool is_d13_bit_corruption(uint16_t previous, uint16_t received)
{
    const int received_delta = wrapped_delta_counts(previous, received);
    if (abs(received_delta) < (int)D13_UNCORRECTED_MIN_DELTA) {
        return false;
    }
    const uint16_t corrected = received ^ D13_HALF_TURN_COUNTS;
    return abs(wrapped_delta_counts(previous, corrected))
           <= (int)D13_CORRECTION_MAX_DELTA;
}

/*
 * 诊断用 GPIO SSI：CSN 后等待 5 us；每一位在上升沿让 MT6701 推出，
 * 再在下降沿后读取。100 kHz 的保守速率用于确认硬件 SPI 的首位是否错位，
 * 不是常规 FOC 运行方案。
 */
static esp_err_t software_ssi_receive(mt6701_handle_t encoder, uint8_t response[3])
{
    esp_err_t err = gpio_set_level(encoder->csn_gpio, 0);
    if (err != ESP_OK) {
        return err;
    }

    esp_rom_delay_us(SOFTWARE_SSI_HALF_PERIOD_US);
    for (int bit = 0; bit < 24; ++bit) {
        err = gpio_set_level(encoder->clk_gpio, 1);
        if (err != ESP_OK) {
            break;
        }
        esp_rom_delay_us(SOFTWARE_SSI_HALF_PERIOD_US);

        err = gpio_set_level(encoder->clk_gpio, 0);
        if (err != ESP_OK) {
            break;
        }
        response[bit / 8] = (uint8_t)((response[bit / 8] << 1)
                                     | (gpio_get_level(encoder->do_gpio) ? 1u : 0u));
        esp_rom_delay_us(SOFTWARE_SSI_HALF_PERIOD_US);
    }

    esp_err_t release_err = gpio_set_level(encoder->csn_gpio, 1);
    return err != ESP_OK ? err : release_err;
}

mt6701_handle_t mt6701_init(const mt6701_config_t *cfg)
{
    if (!cfg || (cfg->host != SPI2_HOST && cfg->host != SPI3_HOST) ||
        cfg->do_gpio < 0 || cfg->clk_gpio < 0 || cfg->csn_gpio < 0 ||
        cfg->clock_hz == 0) {
        return NULL;
    }

    mt6701_handle_t encoder = calloc(1, sizeof(*encoder));
    if (!encoder) {
        return NULL;
    }
    encoder->host = cfg->host;
    encoder->do_gpio = cfg->do_gpio;
    encoder->clk_gpio = cfg->clk_gpio;
    encoder->csn_gpio = cfg->csn_gpio;
    encoder->software_ssi = cfg->use_software_ssi;

    if (encoder->software_ssi) {
        /* 先设置输出锁存值，再切换输出方向，避免 CSN 配置瞬间出现低脉冲。 */
        esp_err_t err = gpio_set_level(encoder->clk_gpio, 0);
        if (err == ESP_OK) {
            err = gpio_set_level(encoder->csn_gpio, 1);
        }
        if (err == ESP_OK) {
            err = gpio_set_direction(encoder->do_gpio, GPIO_MODE_INPUT);
        }
        if (err == ESP_OK) {
            err = gpio_set_direction(encoder->clk_gpio, GPIO_MODE_OUTPUT);
        }
        if (err == ESP_OK) {
            err = gpio_set_direction(encoder->csn_gpio, GPIO_MODE_OUTPUT);
        }
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "software SSI GPIO init failed: %s", esp_err_to_name(err));
            free(encoder);
            return NULL;
        }
        return encoder;
    }

    spi_bus_config_t bus_cfg = {
        .mosi_io_num = -1,
        .miso_io_num = cfg->do_gpio,
        .sclk_io_num = cfg->clk_gpio,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 3,
    };
    esp_err_t err = spi_bus_initialize(encoder->host, &bus_cfg, SPI_DMA_DISABLED);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "SPI bus init failed: %s", esp_err_to_name(err));
        free(encoder);
        return NULL;
    }

    spi_device_interface_config_t device_cfg = {
        .clock_speed_hz = cfg->clock_hz,
        .mode = 1,
        .spics_io_num = cfg->csn_gpio,
        .queue_size = 1,
    };
    err = spi_bus_add_device(encoder->host, &device_cfg, &encoder->spi);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "SPI device init failed: %s", esp_err_to_name(err));
        spi_bus_free(encoder->host);
        free(encoder);
        return NULL;
    }

    return encoder;
}

float mt6701_get_raw_radians(mt6701_handle_t encoder)
{
    if (!encoder) {
        return -1.0f;
    }

    uint8_t response[3] = {0};
    esp_err_t err;
    if (encoder->software_ssi) {
        err = software_ssi_receive(encoder, response);
    } else {
        spi_transaction_t transaction = {
            .length = 24,
            .rx_buffer = response,
        };
        err = spi_device_transmit(encoder->spi, &transaction);
    }
    if (err != ESP_OK) {
        report_anomaly(encoder, MT6701_ANOMALY_TRANSFER_FAILED);
        report_ssi_fault(encoder, "transaction failed", response, 0);
        return -1.0f;
    }

    /*
     * 帧格式：D13...D0、Mg3...Mg0、CRC5...CRC0。
     * 现有 MT6701 资料未说明 CRC 初值和收尾异或，故不以 CRC 拒绝数据；
     * Mg[1:0] 明确标识磁场过强、过弱或无效，必须拒绝。
     */
    record_frame(encoder, response);
    const mt6701_diagnostic_frame_t *frame = &encoder->recent_frames[
        (encoder->next_frame + MT6701_DIAGNOSTIC_FRAME_COUNT - 1u)
        % MT6701_DIAGNOSTIC_FRAME_COUNT];
    uint8_t status = frame->magnetic_status;
    if ((status & 0x03u) != 0u) {
        report_anomaly(encoder, MT6701_ANOMALY_MAGNETIC_STATUS);
        report_ssi_fault(encoder, "magnetic field status invalid", response, status);
        return -1.0f;
    }
    encoder->error_count = 0;

    uint16_t raw_angle = frame->raw_angle;
    /* 在 D13 兼容修正之前观察，避免已修正的可疑读数被诊断漏掉。
     * 使用环绕最短差，正常 359 -> 0 deg 不会误报；首次有效采样无基准。
     * 固定角度阈值不能证明通信损坏，长采样间隔/真实大位移也可能触发。
     */
    if (encoder->has_last_raw_angle &&
        abs(wrapped_delta_counts(encoder->last_raw_angle, raw_angle))
            > (int)DIAGNOSTIC_MAX_STEP_COUNTS) {
        report_anomaly(encoder, MT6701_ANOMALY_ANGLE_JUMP);
    }
    if (encoder->has_last_raw_angle &&
        is_d13_bit_corruption(encoder->last_raw_angle, raw_angle)) {
        raw_angle ^= D13_HALF_TURN_COUNTS;
    }
    encoder->last_raw_angle = raw_angle;
    encoder->has_last_raw_angle = true;
    return (float)raw_angle * TWO_PI / (float)MT6701_ANGLE_STEPS;
}

size_t mt6701_copy_recent_frames(mt6701_handle_t encoder,
                                 mt6701_diagnostic_frame_t *frames,
                                 size_t max_frames)
{
    if (!encoder || !frames || max_frames == 0) {
        return 0;
    }
    size_t copied = encoder->frame_count < max_frames ? encoder->frame_count : max_frames;
    size_t first = encoder->frame_count == MT6701_DIAGNOSTIC_FRAME_COUNT
        ? encoder->next_frame : 0;
    if (copied < encoder->frame_count) {
        first = (first + encoder->frame_count - copied) % MT6701_DIAGNOSTIC_FRAME_COUNT;
    }
    for (size_t i = 0; i < copied; ++i) {
        frames[i] = encoder->recent_frames[(first + i) % MT6701_DIAGNOSTIC_FRAME_COUNT];
    }
    return copied;
}

void mt6701_deinit(mt6701_handle_t encoder)
{
    if (!encoder) {
        return;
    }

    if (encoder->software_ssi) {
        gpio_set_level(encoder->clk_gpio, 0);
        gpio_set_level(encoder->csn_gpio, 1);
    } else {
        spi_bus_remove_device(encoder->spi);
        spi_bus_free(encoder->host);
    }
    free(encoder);
}
