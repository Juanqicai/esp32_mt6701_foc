#include <math.h>
#include <stdbool.h>
#include <stdlib.h>
#include "esp_check.h"
#include "esp_err.h"
#include "driver/mcpwm_prelude.h"
#include "esp32_s3_foc.h"

static const char *TAG = "foc";

struct foc_handle_s {
    float dc_bus_voltage;
    uint32_t period_ticks;

    mcpwm_timer_handle_t timer;
    bool timer_enabled;
    bool timer_started;
    struct {
        mcpwm_oper_handle_t oper;
        mcpwm_cmpr_handle_t cmp;
        mcpwm_gen_handle_t gen;
    } phase[3];
};

static const float SQRT3_2 = 0.8660254037844386f;

foc_handle_t foc_init(const foc_init_config_t *cfg)
{
    if (!cfg || !isfinite(cfg->dc_bus_voltage) || cfg->dc_bus_voltage <= 0.0f ||
        cfg->pwm_freq_hz == 0 || cfg->pwm_resolution_bits == 0 ||
        cfg->pwm_resolution_bits > 16 ||
        ((uint64_t)cfg->pwm_freq_hz << cfg->pwm_resolution_bits) > UINT32_MAX ||
        (cfg->group != FOC_MCPWM_GROUP_0 && cfg->group != FOC_MCPWM_GROUP_1)) {
        return NULL;
    }

    foc_handle_t foc = calloc(1, sizeof(struct foc_handle_s));
    if (!foc) {
        return NULL;
    }

    foc->dc_bus_voltage = cfg->dc_bus_voltage;
    esp_err_t ret = ESP_OK;

    uint32_t freq = cfg->pwm_freq_hz;
    uint32_t bits = cfg->pwm_resolution_bits;
    uint32_t period = (1u << bits) - 1u;
    foc->period_ticks = period;

    uint32_t res_hz = freq * (1u << bits);

    mcpwm_timer_config_t timer_cfg = {
        .group_id = (int)cfg->group,
        .clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT,
        .resolution_hz = res_hz,
        .period_ticks = period,
        .count_mode = MCPWM_TIMER_COUNT_MODE_UP,
    };
    ESP_GOTO_ON_ERROR(mcpwm_new_timer(&timer_cfg, &foc->timer), fail, TAG, "FOC peripheral initialization failed");

    int gpio[] = {cfg->gpio_u, cfg->gpio_v, cfg->gpio_w};

    for (int i = 0; i < 3; i++) {
        mcpwm_operator_config_t op_cfg = {
            .group_id = (int)cfg->group,
        };
        ESP_GOTO_ON_ERROR(mcpwm_new_operator(&op_cfg, &foc->phase[i].oper), fail, TAG, "FOC peripheral initialization failed");
        ESP_GOTO_ON_ERROR(mcpwm_operator_connect_timer(
            foc->phase[i].oper, foc->timer), fail, TAG, "FOC peripheral initialization failed");

        mcpwm_comparator_config_t cmp_cfg = {
            .flags.update_cmp_on_tez = true,
        };
        ESP_GOTO_ON_ERROR(mcpwm_new_comparator(
            foc->phase[i].oper, &cmp_cfg, &foc->phase[i].cmp), fail, TAG, "FOC peripheral initialization failed");

        mcpwm_generator_config_t gen_cfg = {
            .gen_gpio_num = gpio[i],
        };
        ESP_GOTO_ON_ERROR(mcpwm_new_generator(
            foc->phase[i].oper, &gen_cfg, &foc->phase[i].gen), fail, TAG, "FOC peripheral initialization failed");

        ESP_GOTO_ON_ERROR(mcpwm_generator_set_action_on_timer_event(
            foc->phase[i].gen,
            MCPWM_GEN_TIMER_EVENT_ACTION(
                MCPWM_TIMER_DIRECTION_UP,
                MCPWM_TIMER_EVENT_EMPTY,
                MCPWM_GEN_ACTION_HIGH)), fail, TAG, "FOC peripheral initialization failed");

        ESP_GOTO_ON_ERROR(mcpwm_generator_set_action_on_compare_event(
            foc->phase[i].gen,
            MCPWM_GEN_COMPARE_EVENT_ACTION(
                MCPWM_TIMER_DIRECTION_UP,
                foc->phase[i].cmp,
                MCPWM_GEN_ACTION_LOW)), fail, TAG, "FOC peripheral initialization failed");

        ESP_GOTO_ON_ERROR(mcpwm_comparator_set_compare_value(foc->phase[i].cmp, 0),
                          fail, TAG, "set initial comparator failed");
    }

    ESP_GOTO_ON_ERROR(mcpwm_timer_enable(foc->timer), fail, TAG, "FOC peripheral initialization failed");
    foc->timer_enabled = true;
    ESP_GOTO_ON_ERROR(mcpwm_timer_start_stop(
        foc->timer, MCPWM_TIMER_START_NO_STOP), fail, TAG, "FOC peripheral initialization failed");
    foc->timer_started = true;

    return foc;

fail:
    /* 只释放本次已成功创建的对象，不 abort/reboot 其他正在运行的电机。 */
    ESP_LOGE(TAG, "init failed: %s", esp_err_to_name(ret));
    foc_deinit(foc);
    return NULL;
}

void foc_run(foc_handle_t foc, float ud, float uq, float theta_el)
{
    if (!foc) {
        return;
    }

    float c = cosf(theta_el);
    float s = sinf(theta_el);

    float V_alpha = ud * c - uq * s;
    float V_beta  = ud * s + uq * c;

    float Vu = V_alpha;
    float Vv = -0.5f * V_alpha + SQRT3_2 * V_beta;
    float Vw = -0.5f * V_alpha - SQRT3_2 * V_beta;

    float Vmin = fminf(fminf(Vu, Vv), Vw);
    float Vmax = fmaxf(fmaxf(Vu, Vv), Vw);
    float Voffset = -(Vmax + Vmin) * 0.5f;

    Vu += Voffset;
    Vv += Voffset;
    Vw += Voffset;

    float inv_Vdc = 1.0f / foc->dc_bus_voltage;
    float duty[3] = {
        Vu * inv_Vdc + 0.5f,
        Vv * inv_Vdc + 0.5f,
        Vw * inv_Vdc + 0.5f,
    };

    uint32_t period = foc->period_ticks;

    for (int i = 0; i < 3; i++) {
        if (duty[i] < 0.0f) {
            duty[i] = 0.0f;
        } else if (duty[i] > 1.0f) {
            duty[i] = 1.0f;
        }

        uint32_t cmp = (uint32_t)(duty[i] * (float)period);
        if (cmp > period) {
            cmp = period;
        }

        mcpwm_comparator_set_compare_value(foc->phase[i].cmp, cmp);
    }
}

void foc_stop(foc_handle_t foc)
{
    if (!foc) {
        return;
    }
    for (int i = 0; i < 3; i++) {
        mcpwm_comparator_set_compare_value(foc->phase[i].cmp, 0);
    }
}

void foc_deinit(foc_handle_t foc)
{
    if (!foc) {
        return;
    }

    if (foc->timer_started) {
        mcpwm_timer_start_stop(foc->timer, MCPWM_TIMER_STOP_EMPTY);
    }
    if (foc->timer_enabled) {
        mcpwm_timer_disable(foc->timer);
    }

    for (int i = 0; i < 3; i++) {
        if (foc->phase[i].gen) {
            mcpwm_del_generator(foc->phase[i].gen);
        }
        if (foc->phase[i].cmp) {
            mcpwm_del_comparator(foc->phase[i].cmp);
        }
        if (foc->phase[i].oper) {
            mcpwm_del_operator(foc->phase[i].oper);
        }
    }
    if (foc->timer) {
        mcpwm_del_timer(foc->timer);
    }

    free(foc);
}
