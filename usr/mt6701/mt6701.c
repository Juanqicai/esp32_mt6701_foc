#include <math.h>
#include <stdlib.h>
#include "esp_err.h"
#include "esp_log.h"
#include "driver/gpio.h"
#include "driver/pulse_cnt.h"
#include "driver/i2c_master.h"
#include "driver/spi_master.h"
#include "mt6701.h"

#define MT6701_I2C_ADDR        0x06
#define MT6701_REG_ANGLE6      0x03
#define MT6701_REG_ANGLE0      0x04
#define MT6701_ANGLE_RESOLUTION 16384u
#define MT6701_ABZ_MAX_PULSES  1024
#define MT6701_SSI_HOST        SPI2_HOST

static const char *TAG = "mt6701";

struct mt6701_handle_s {
    mt6701_mode_t mode;

    union {
        struct {
            pcnt_unit_handle_t pcnt_unit;
            pcnt_channel_handle_t pcnt_ch;
            uint16_t pulses_per_round;
            int gpio_z;
            int count_offset;
        } abz;

        struct {
            i2c_master_bus_handle_t bus;
            i2c_master_dev_handle_t dev;
        } i2c;

        struct {
            spi_device_handle_t dev;
            uint32_t error_count;
        } ssi;
    };

    float zero_offset;
};

static void mt6701_report_ssi_fault(
    mt6701_handle_t enc,
    const char *reason,
    const uint8_t rx[3],
    uint8_t status)
{
    enc->ssi.error_count++;

    /* 首次故障立即提示；持续故障时约每 1000 次打印一次，避免占满控制环。 */
    if (enc->ssi.error_count == 1 || enc->ssi.error_count % 1000u == 0u) {
        ESP_LOGW(TAG,
                 "SSI %s, rx=%02X %02X %02X, Mg=0x%X",
                 reason, rx[0], rx[1], rx[2], status);
    }
}

mt6701_handle_t mt6701_init(mt6701_config_t *cfg)
{
    if (!cfg) return NULL;

    mt6701_handle_t enc = calloc(1, sizeof(struct mt6701_handle_s));
    if (!enc) return NULL;

    enc->mode = cfg->mode;

    if (cfg->mode == MT6701_MODE_ABZ) {
        if (cfg->abz_pulses_per_round < 1 ||
            cfg->abz_pulses_per_round > MT6701_ABZ_MAX_PULSES) {
            free(enc);
            return NULL;
        }

        enc->abz.pulses_per_round = cfg->abz_pulses_per_round;
        enc->abz.gpio_z = cfg->gpio_z;

        int limit = (int)cfg->abz_pulses_per_round * 2;

        pcnt_unit_config_t unit_cfg = {
            .low_limit = -limit * 4,
            .high_limit = limit * 4,
        };
        ESP_ERROR_CHECK(pcnt_new_unit(&unit_cfg, &enc->abz.pcnt_unit));

        pcnt_chan_config_t chan_cfg = {
            .edge_gpio_num = cfg->gpio_a,
            .level_gpio_num = cfg->gpio_b,
        };
        ESP_ERROR_CHECK(pcnt_new_channel(
            enc->abz.pcnt_unit, &chan_cfg, &enc->abz.pcnt_ch));

        ESP_ERROR_CHECK(pcnt_channel_set_edge_action(
            enc->abz.pcnt_ch,
            PCNT_CHANNEL_EDGE_ACTION_INCREASE,
            PCNT_CHANNEL_EDGE_ACTION_DECREASE));

        ESP_ERROR_CHECK(pcnt_channel_set_level_action(
            enc->abz.pcnt_ch,
            PCNT_CHANNEL_LEVEL_ACTION_INVERSE,
            PCNT_CHANNEL_LEVEL_ACTION_KEEP));

        ESP_ERROR_CHECK(pcnt_unit_enable(enc->abz.pcnt_unit));
        ESP_ERROR_CHECK(pcnt_unit_clear_count(enc->abz.pcnt_unit));
        ESP_ERROR_CHECK(pcnt_unit_start(enc->abz.pcnt_unit));

    } else if (cfg->mode == MT6701_MODE_I2C) {
        i2c_master_bus_config_t bus_cfg = {
            .i2c_port = -1,
            .sda_io_num = cfg->i2c_sda,
            .scl_io_num = cfg->i2c_scl,
            .clk_source = I2C_CLK_SRC_DEFAULT,
            .glitch_ignore_cnt = 7,
            .flags.enable_internal_pullup = true,
        };
        ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &enc->i2c.bus));

        i2c_device_config_t dev_cfg = {
            .dev_addr_length = I2C_ADDR_BIT_LEN_7,
            .device_address = MT6701_I2C_ADDR,
            .scl_speed_hz = cfg->i2c_clk_hz ? cfg->i2c_clk_hz : 100000,
        };
        ESP_ERROR_CHECK(i2c_master_bus_add_device(
            enc->i2c.bus, &dev_cfg, &enc->i2c.dev));

    } else if (cfg->mode == MT6701_MODE_SSI) {
        spi_bus_config_t bus_cfg = {
            .mosi_io_num = -1,
            .miso_io_num = cfg->ssi_do,
            .sclk_io_num = cfg->ssi_clk,
            .quadwp_io_num = -1,
            .quadhd_io_num = -1,
            .max_transfer_sz = 3,
        };
        ESP_ERROR_CHECK(spi_bus_initialize(
            MT6701_SSI_HOST, &bus_cfg, SPI_DMA_DISABLED));

        spi_device_interface_config_t dev_cfg = {
            .clock_speed_hz = cfg->ssi_clk_hz ? cfg->ssi_clk_hz : 1000000,
            .mode = 1,
            .spics_io_num = cfg->ssi_csn,
            .queue_size = 1,
        };
        ESP_ERROR_CHECK(spi_bus_add_device(
            MT6701_SSI_HOST, &dev_cfg, &enc->ssi.dev));
    }

    return enc;
}

float mt6701_get_radians(mt6701_handle_t enc)
{
    if (!enc) return 0.0f;

    if (enc->mode == MT6701_MODE_ABZ) {
        int count;
        pcnt_unit_get_count(enc->abz.pcnt_unit, &count);
        count += enc->abz.count_offset;

        float angle = (float)count * (float)M_PI
                    / (float)enc->abz.pulses_per_round;
        angle -= enc->zero_offset;

        if (angle < 0.0f) angle += 2.0f * (float)M_PI;
        if (angle >= 2.0f * (float)M_PI) angle -= 2.0f * (float)M_PI;

        return angle;

    } else if (enc->mode == MT6701_MODE_I2C) {
        uint8_t reg = MT6701_REG_ANGLE6;
        uint8_t buf[2] = {0};

        esp_err_t err = i2c_master_transmit_receive(
            enc->i2c.dev, &reg, 1, buf, 2, 100);
        if (err != ESP_OK) return -1.0f;

        uint16_t raw = ((uint16_t)buf[0] << 6) | ((uint16_t)buf[1] >> 2);
        float angle = (float)raw * 2.0f * (float)M_PI
                    / (float)MT6701_ANGLE_RESOLUTION;
        angle -= enc->zero_offset;

        if (angle < 0.0f) angle += 2.0f * (float)M_PI;
        if (angle >= 2.0f * (float)M_PI) angle -= 2.0f * (float)M_PI;

        return angle;

    } else {
        uint8_t tx[3] = {0xFF, 0xFF, 0xFF};
        uint8_t rx[3] = {0};
        spi_transaction_t transaction = {
            .length = 24,
            .tx_buffer = tx,
            .rx_buffer = rx,
        };

        esp_err_t err = spi_device_transmit(enc->ssi.dev, &transaction);
        if (err != ESP_OK) return -1.0f;

        uint32_t frame = ((uint32_t)rx[0] << 16) |
                         ((uint32_t)rx[1] << 8) |
                         (uint32_t)rx[2];

        /* byte 1 的低两位是 Mg[3:2]，byte 2 的高两位是 Mg[1:0]。 */
        uint8_t status = (uint8_t)(((rx[1] & 0x03u) << 2) | (rx[2] >> 6));
        /* Mg[1:0]：0 正常，1 磁场过强，2 磁场太弱，3 保留/无效。 */
        if ((status & 0x03u) != 0u) {
            mt6701_report_ssi_fault(enc, "magnetic field status invalid", rx, status);
            return -1.0f;
        }
        enc->ssi.error_count = 0;

        uint16_t raw = (uint16_t)((frame >> 10) & 0x3FFFu);
        float angle = (float)raw * 2.0f * (float)M_PI
                    / (float)MT6701_ANGLE_RESOLUTION;
        angle -= enc->zero_offset;

        while (angle < 0.0f) angle += 2.0f * (float)M_PI;
        while (angle >= 2.0f * (float)M_PI) angle -= 2.0f * (float)M_PI;

        return angle;
    }
}

float mt6701_get_raw_radians(mt6701_handle_t enc)
{
    if (!enc) return -1.0f;

    /* 读取原始角度时临时忽略软件零点，供 FOC 校准计算电角度零点。 */
    float saved_zero = enc->zero_offset;
    enc->zero_offset = 0.0f;
    float angle = mt6701_get_radians(enc);
    enc->zero_offset = saved_zero;
    return angle;
}

float mt6701_get_degrees(mt6701_handle_t enc)
{
    return mt6701_get_radians(enc) * 180.0f / (float)M_PI;
}

void mt6701_set_zero(mt6701_handle_t enc)
{
    if (!enc) return;

    if (enc->mode == MT6701_MODE_ABZ) {
        int count;
        pcnt_unit_get_count(enc->abz.pcnt_unit, &count);
        enc->abz.count_offset = -count;
        enc->zero_offset = 0.0f;
    } else if (enc->mode == MT6701_MODE_I2C) {
        enc->zero_offset = mt6701_get_radians(enc);
    } else {
        enc->zero_offset = mt6701_get_radians(enc);
    }
}

void mt6701_deinit(mt6701_handle_t enc)
{
    if (!enc) return;

    if (enc->mode == MT6701_MODE_ABZ) {
        pcnt_unit_stop(enc->abz.pcnt_unit);
        pcnt_unit_disable(enc->abz.pcnt_unit);
        pcnt_del_channel(enc->abz.pcnt_ch);
        pcnt_del_unit(enc->abz.pcnt_unit);

    } else if (enc->mode == MT6701_MODE_I2C) {
        i2c_master_bus_rm_device(enc->i2c.dev);
        i2c_del_master_bus(enc->i2c.bus);
    } else {
        spi_bus_remove_device(enc->ssi.dev);
        spi_bus_free(MT6701_SSI_HOST);
    }

    free(enc);
}
