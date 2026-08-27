#include <stdio.h>
#include <math.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp32_s3_foc.h"
#include "mt6701.h"

/* 参考 SimpleFOC 的 initFOC() 流程，使用 MT6701 位置反馈进行有感 FOC 换相。 */

#define DT_MS          1
#define POLE_PAIRS     14    /* 校准实测一电周期约 25.2°，与 14 对极的 25.7° 一致 */
#define MOTOR_IQ       1.0f  /* 实际为 Vq 电压指令，先使用较保守值 */
#define ALIGN_VOLTAGE  3.0f  /* 参考 SimpleFOC 的 voltage_sensor_align */
#define ALIGN_TIME_MS  700   /* 固定电角度吸合时间 */
#define DIR_SCAN_STEPS 500   /* 一个电角度周期的扫描步数 */
#define DIR_SCAN_MS    2     /* 与 SimpleFOC 参考实现一致，每步延时 2 ms */
#define MIN_ANGLE_MOVED 0.062f /* 约等于参考库的 2π/101 */
#define SPEED_LOG_MS   1000   /* 串口输出周期 */

#define TWO_PI         (2.0f * (float)M_PI)

#define PIN_ENABLE     1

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

typedef struct {
    float previous;
    float continuous;
    bool valid;
} angle_tracker_t;

/* 将 MT6701 的 [0, 2π) 角度展开，避免校准和测速跨过 0° 时跳变。 */
static bool read_continuous_angle(mt6701_handle_t enc, angle_tracker_t *tracker)
{
    float angle = mt6701_get_raw_radians(enc);
    if (angle < 0.0f) return false;

    if (!tracker->valid) {
        tracker->previous = angle;
        tracker->continuous = angle;
        tracker->valid = true;
        return true;
    }

    tracker->continuous += wrap_angle_delta(angle - tracker->previous);
    tracker->previous = angle;
    return true;
}

/*
 * 对应 SimpleFOC 的 BLDCMotor::alignSensor()：
 * 1. 让定子磁场正向扫过一个电周期，再反向扫回；
 * 2. 根据中点和终点的机械角差判断传感器方向；
 * 3. 在固定的 3π/2 电角度吸合转子，记录电角度零点。
 */
static bool calibrate_sensor_and_electrical_zero(
    mt6701_handle_t enc,
    foc_handle_t foc,
    float *sensor_direction,
    float *zero_electric_angle)
{
    angle_tracker_t tracker = {0};

    if (!read_continuous_angle(enc, &tracker)) {
        printf("MT6701 read failed before calibration\n");
        return false;
    }

    /*
     * 先把转子吸到扫描起点。否则转子若在上电后仍停在随机磁极位置，
     * 第一个扫角度周期可能只让它在一个齿槽内抖动，无法测出方向。
     */
    printf("settling rotor at calibration start...\n");
    foc_run(foc, 0.0f, ALIGN_VOLTAGE, 1.5f * (float)M_PI);
    vTaskDelay(pdMS_TO_TICKS(ALIGN_TIME_MS));
    if (!read_continuous_angle(enc, &tracker)) {
        foc_stop(foc);
        printf("MT6701 read failed while settling rotor\n");
        return false;
    }
    float start_angle = tracker.continuous;

    printf("calibrating sensor direction...\n");

    for (int i = 0; i <= DIR_SCAN_STEPS; ++i) {
        float electrical_angle = 1.5f * (float)M_PI
                               + TWO_PI * (float)i / (float)DIR_SCAN_STEPS;
        /* 与 SimpleFOC setPhaseVoltage(Uq, Ud, angle) 对应：q 轴电压扫角度。 */
        foc_run(foc, 0.0f, ALIGN_VOLTAGE, electrical_angle);
        if (!read_continuous_angle(enc, &tracker)) {
            foc_stop(foc);
            printf("MT6701 read failed during forward calibration\n");
            return false;
        }
        vTaskDelay(pdMS_TO_TICKS(DIR_SCAN_MS));
    }

    if (!read_continuous_angle(enc, &tracker)) {
        foc_stop(foc);
        printf("MT6701 read failed after forward calibration\n");
        return false;
    }
    float middle_angle = tracker.continuous;

    for (int i = DIR_SCAN_STEPS; i >= 0; --i) {
        float electrical_angle = 1.5f * (float)M_PI
                               + TWO_PI * (float)i / (float)DIR_SCAN_STEPS;
        foc_run(foc, 0.0f, ALIGN_VOLTAGE, electrical_angle);
        if (!read_continuous_angle(enc, &tracker)) {
            foc_stop(foc);
            printf("MT6701 read failed during reverse calibration\n");
            return false;
        }
        vTaskDelay(pdMS_TO_TICKS(DIR_SCAN_MS));
    }

    if (!read_continuous_angle(enc, &tracker)) {
        foc_stop(foc);
        printf("MT6701 read failed after reverse calibration\n");
        return false;
    }
    float end_angle = tracker.continuous;

    foc_stop(foc);
    vTaskDelay(pdMS_TO_TICKS(200));

    float moved = fabsf(middle_angle - end_angle);
    float expected_moved = TWO_PI / (float)POLE_PAIRS;
    float estimated_pole_pairs = moved > 0.001f ? TWO_PI / moved : 0.0f;
    printf("calibration movement: %.3f rad (expected %.3f), estimated pole pairs: %.2f\n",
           moved, expected_moved, estimated_pole_pairs);
    printf("calibration angles: start %.1f deg, middle %.1f deg, end %.1f deg\n",
           start_angle * 180.0f / (float)M_PI,
           middle_angle * 180.0f / (float)M_PI,
           end_angle * 180.0f / (float)M_PI);

    if (moved < expected_moved * 0.5f || moved > expected_moved * 1.5f) {
        printf("warning: calibration movement is far from the %d-pole-pair expectation\n",
               POLE_PAIRS);
    }

    if (moved < MIN_ANGLE_MOVED) {
        printf("sensor direction calibration failed: motor did not move\n");
        return false;
    }

    /* 与 SimpleFOC 一致：mid < end 对应 CCW，即方向系数 -1。 */
    *sensor_direction = middle_angle < end_angle ? -1.0f : 1.0f;
    printf("sensor direction: %s\n",
           *sensor_direction < 0.0f ? "CCW (-1)" : "CW (+1)");

    printf("aligning rotor to electrical angle 270 deg...\n");
    foc_run(foc, 0.0f, ALIGN_VOLTAGE, 1.5f * (float)M_PI);
    vTaskDelay(pdMS_TO_TICKS(ALIGN_TIME_MS));

    float raw_angle = mt6701_get_raw_radians(enc);
    if (raw_angle < 0.0f) {
        foc_stop(foc);
        printf("MT6701 read failed while finding electrical zero\n");
        return false;
    }

    *zero_electric_angle = wrap_angle_0_to_2pi(
        *sensor_direction * (float)POLE_PAIRS * raw_angle);

    printf("electrical zero: %.3f rad (%.1f deg), raw encoder: %.1f deg\n",
           *zero_electric_angle,
           *zero_electric_angle * 180.0f / (float)M_PI,
           raw_angle * 180.0f / (float)M_PI);

    foc_stop(foc);
    vTaskDelay(pdMS_TO_TICKS(200));
    return true;
}

void app_main(void)
{
    printf("MT6701 sensored FOC\n");

    gpio_set_direction(PIN_ENABLE, GPIO_MODE_OUTPUT);
    gpio_set_level(PIN_ENABLE, 1);

    mt6701_handle_t enc = mt6701_init(&(mt6701_config_t){
        .mode = MT6701_MODE_SSI,
        .ssi_do = 38,
        .ssi_clk = 39,
        .ssi_csn = 47,
        .ssi_clk_hz = 1000000,
    });
    if (!enc) { printf("mt6701_init failed\n"); return; }

    foc_handle_t foc = foc_init(&(foc_init_config_t){
        .group = FOC_MCPWM_GROUP_0,
        .gpio_u = 2,
        .gpio_v = 42,
        .gpio_w = 41,
    });
    if (!foc) { printf("foc_init failed\n"); mt6701_deinit(enc); return; }

    float initial_angle = mt6701_get_raw_radians(enc);
    if (initial_angle < 0.0f) {
        printf("initial MT6701 read failed\n");
        foc_deinit(foc);
        mt6701_deinit(enc);
        return;
    }

    float sensor_direction = 0.0f;
    float zero_electric_angle = 0.0f;
    if (!calibrate_sensor_and_electrical_zero(
            enc, foc, &sensor_direction, &zero_electric_angle)) {
        foc_stop(foc);
        foc_deinit(foc);
        mt6701_deinit(enc);
        return;
    }

    printf("FOC calibration complete\n");

    TickType_t last_wake = xTaskGetTickCount();
    float previous_angle = 0.0f;
    bool have_previous_angle = false;
    TickType_t previous_sample_tick = 0;
    float speed_angle_sum = 0.0f;
    float speed_time_sum = 0.0f;

    while (1) {
        float angle_mech = mt6701_get_raw_radians(enc);
        if (angle_mech < 0.0f) {
            printf("MT6701 read failed\n");
            foc_stop(foc);
            /* 读数中断后不使用跨故障期间的角度差计算转速。 */
            have_previous_angle = false;
            speed_angle_sum = 0.0f;
            speed_time_sum = 0.0f;
        } else {
            /* SimpleFOC: normalize(sensor_direction * pole_pairs * mechanical - zero). */
            float angle_el = wrap_angle_0_to_2pi(
                sensor_direction * angle_mech * (float)POLE_PAIRS
                - zero_electric_angle);
            TickType_t sample_tick = xTaskGetTickCount();

            if (have_previous_angle) {
                float delta_angle = wrap_angle_delta(angle_mech - previous_angle);
                float sample_dt = (float)(sample_tick - previous_sample_tick)
                                * (float)portTICK_PERIOD_MS / 1000.0f;
                if (sample_dt > 0.0f) {
                    speed_angle_sum += delta_angle;
                    speed_time_sum += sample_dt;
                }
            }

            previous_angle = angle_mech;
            previous_sample_tick = sample_tick;
            have_previous_angle = true;

            foc_run(foc, 0.0f, MOTOR_IQ, angle_el);

            if (speed_time_sum >= (float)SPEED_LOG_MS / 1000.0f) {
                float speed_rps = speed_angle_sum / speed_time_sum / TWO_PI;
                printf("encoder: %.1f deg, electrical: %.1f deg, speed: %.3f r/s (%.1f rpm)\n",
                       angle_mech * 180.0f / (float)M_PI,
                       wrap_angle_0_to_2pi(angle_el) * 180.0f / (float)M_PI,
                       speed_rps,
                       speed_rps * 60.0f);
                speed_angle_sum = 0.0f;
                speed_time_sum = 0.0f;
            }
        }

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(DT_MS));
    }
}
