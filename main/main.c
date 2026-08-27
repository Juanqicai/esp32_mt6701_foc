#include <stdio.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp32_s3_foc.h"
#include "mt6701.h"

/* 仅使用 MT6701 位置反馈进行有感 FOC 换相。 */

#define DT_MS          10
#define POLE_PAIRS     7
#define MOTOR_IQ       2.0f  /* FOC q 轴电压指令，增大可提高转矩 */

#define PIN_ENABLE     1
#define PIN_HIGH       39

void app_main(void)
{
    printf("MT6701 sensored FOC\n");

    gpio_set_direction(PIN_ENABLE, GPIO_MODE_OUTPUT);
    gpio_set_level(PIN_ENABLE, 1);

    gpio_set_direction(PIN_HIGH, GPIO_MODE_OUTPUT);
    gpio_set_level(PIN_HIGH, 1);

    gpio_set_direction(35, GPIO_MODE_OUTPUT);
    gpio_set_level(35, 0);

    mt6701_handle_t enc = mt6701_init(&(mt6701_config_t){
        .mode = MT6701_MODE_I2C,
        .i2c_sda = 36,
        .i2c_scl = 37,
        .i2c_clk_hz = 100000,
    });
    if (!enc) { printf("mt6701_init failed\n"); return; }

    foc_handle_t foc = foc_init(&(foc_init_config_t){
        .group = FOC_MCPWM_GROUP_0,
        .gpio_u = 2,
        .gpio_v = 42,
        .gpio_w = 41,
    });
    if (!foc) { printf("foc_init failed\n"); mt6701_deinit(enc); return; }

    float initial_angle = mt6701_get_radians(enc);
    if (initial_angle < 0.0f) {
        printf("initial MT6701 read failed\n");
        foc_deinit(foc);
        mt6701_deinit(enc);
        return;
    }

    /* 将当前转子位置作为本次上电的机械零点。 */
    mt6701_set_zero(enc);

    TickType_t last_wake = xTaskGetTickCount();

    while (1) {
        float angle_mech = mt6701_get_radians(enc);
        if (angle_mech < 0.0f) {
            printf("MT6701 read failed\n");
            foc_stop(foc);
        } else {
            float angle_el = angle_mech * (float)POLE_PAIRS;
            foc_run(foc, 0.0f, MOTOR_IQ, angle_el);
            printf("encoder: %.1f deg, electrical: %.1f deg\n",
                   angle_mech * 180.0f / (float)M_PI,
                   angle_el * 180.0f / (float)M_PI);
        }

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(DT_MS));
    }
}
