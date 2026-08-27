#include <math.h>
#include <stdlib.h>

#include "driver/spi_master.h"
#include "esp_err.h"
#include "esp_log.h"

#include "mt6701.h"

#define MT6701_ANGLE_STEPS 16384u
#define TWO_PI             (2.0f * (float)M_PI)

static const char *TAG = "mt6701";

struct mt6701_handle_s {
    spi_host_device_t host;
    spi_device_handle_t spi;
    uint32_t error_count;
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
    spi_transaction_t transaction = {
        .length = 24,
        .rx_buffer = response,
    };
    esp_err_t err = spi_device_transmit(encoder->spi, &transaction);
    if (err != ESP_OK) {
        report_ssi_fault(encoder, "transaction failed", response, 0);
        return -1.0f;
    }

    /*
     * 帧格式：D13...D0、Mg3...Mg0、CRC5...CRC0。
     * 现有 MT6701 资料未说明 CRC 初值和收尾异或，故不以 CRC 拒绝数据；
     * Mg[1:0] 明确标识磁场过强、过弱或无效，必须拒绝。
     */
    uint8_t status = (uint8_t)(((response[1] & 0x03u) << 2) | (response[2] >> 6));
    if ((status & 0x03u) != 0u) {
        report_ssi_fault(encoder, "magnetic field status invalid", response, status);
        return -1.0f;
    }
    encoder->error_count = 0;

    uint16_t raw_angle = ((uint16_t)response[0] << 6)
                       | ((uint16_t)response[1] >> 2);
    return (float)raw_angle * TWO_PI / (float)MT6701_ANGLE_STEPS;
}

void mt6701_deinit(mt6701_handle_t encoder)
{
    if (!encoder) {
        return;
    }

    spi_bus_remove_device(encoder->spi);
    spi_bus_free(encoder->host);
    free(encoder);
}
