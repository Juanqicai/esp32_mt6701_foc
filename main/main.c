#include <stdio.h>
#include <math.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp32_s3_foc.h"
#include "mt6701.h"

/* 仅使用 MT6701 位置反馈进行有感 FOC 换相。 */

#define DT_MS          10
#define DT_SEC         (0.001f * (float)DT_MS)
#define POLE_PAIRS     7
#define MOTOR_IQ       4.0f  /* FOC q 轴电压指令，增大可提高转矩 */

#define TWO_PI         (2.0f * (float)M_PI)

#define PIN_ENABLE     1
#define PIN_HIGH       39

/* 将角度限制到 [0, 2π)，用于显示等需要固定范围的场景。 */
static float wrap_angle_0_to_2pi(float angle)
{
    angle = fmodf(angle, TWO_PI);
    if (angle < 0.0f) {
        angle += TWO_PI;
    }
    return angle;
}

/* 处理 0/2π 回绕，返回相邻采样之间的最短角度变化。 */
static float wrap_angle_delta(float delta)
{
    if (delta > (float)M_PI) {
        delta -= TWO_PI;
    } else if (delta < -(float)M_PI) {
        delta += TWO_PI;
    }
    return delta;
}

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
    float previous_angle = 0.0f;
    bool have_previous_angle = false;

    while (1) {
        float angle_mech = mt6701_get_radians(enc);
        if (angle_mech < 0.0f) {
            printf("MT6701 read failed\n");
            foc_stop(foc);
            /* 读数中断后不使用跨故障期间的角度差计算转速。 */
            have_previous_angle = false;
        } else {
            float angle_el = angle_mech * (float)POLE_PAIRS;
            float speed_rpm = 0.0f;

            if (have_previous_angle) {
                float delta_angle = wrap_angle_delta(angle_mech - previous_angle);
                speed_rpm = delta_angle / DT_SEC * 60.0f / TWO_PI;
            }

            previous_angle = angle_mech;
            have_previous_angle = true;

            foc_run(foc, 0.0f, MOTOR_IQ, angle_el);
            printf("encoder: %.1f deg, electrical: %.1f deg, speed: %.2f rpm\n",
                   angle_mech * 180.0f / (float)M_PI,
                   wrap_angle_0_to_2pi(angle_el) * 180.0f / (float)M_PI,
                   speed_rpm);
        }

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(DT_MS));
    }
}
