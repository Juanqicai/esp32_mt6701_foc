#include "Motor.hpp"

Motor::Motor(const Config& config) noexcept : config_(config) {}

Motor::~Motor()
{
    deinit();
}

esp_err_t Motor::init()
{
    if (handle_ || !config_.configured) {
        return ESP_ERR_INVALID_STATE;
    }
    return motor_init(&config_, &handle_);
}

esp_err_t Motor::calibrate()
{
    return handle_ ? motor_calibrate(handle_) : ESP_ERR_INVALID_STATE;
}

esp_err_t Motor::start()
{
    State state{};
    if (!handle_ || motor_get_state(handle_, &state) != ESP_OK ||
        !state.calibrated || state.fault != ESP_OK) {
        return ESP_ERR_INVALID_STATE;
    }
    if (!config_.startup.run) {
        stop();
        return ESP_OK;
    }

    /* 其他电机的阻塞校准可能已耗时数秒，启动前先在停机状态刷新采样时刻。 */
    esp_err_t error = state.enabled ? ESP_OK : motor_update(handle_);
    if (error == ESP_OK) {
        error = setDirection(config_.startup.direction);
    }
    if (error == ESP_OK) {
        switch (config_.startup.mode) {
        case MOTOR_MODE_SPEED:
            error = setSpeed(config_.startup.speed_rps);
            break;
        case MOTOR_MODE_POSITION:
            error = setPosition(config_.startup.position_deg);
            break;
        case MOTOR_MODE_VQ:
            error = setVq(static_cast<float>(config_.startup.direction) * config_.startup.vq_v);
            break;
        default:
            error = ESP_ERR_INVALID_ARG;
            break;
        }
    }
    return error;
}

esp_err_t Motor::setSpeed(float rps)
{
    return handle_ ? motor_set_speed(handle_, rps) : ESP_ERR_INVALID_STATE;
}

esp_err_t Motor::setSpeedGains(float kp, float ki)
{
    return handle_ ? motor_set_speed_gains(handle_, kp, ki) : ESP_ERR_INVALID_STATE;
}

esp_err_t Motor::setPositionGain(float kp)
{
    return handle_ ? motor_set_position_gain(handle_, kp) : ESP_ERR_INVALID_STATE;
}

esp_err_t Motor::setDirection(Direction direction)
{
    return handle_ ? motor_set_direction(handle_, direction) : ESP_ERR_INVALID_STATE;
}

esp_err_t Motor::setPosition(double degrees)
{
    return handle_ ? motor_set_position(handle_, degrees) : ESP_ERR_INVALID_STATE;
}

esp_err_t Motor::setVq(float volts)
{
    return handle_ ? motor_set_vq(handle_, volts) : ESP_ERR_INVALID_STATE;
}

esp_err_t Motor::update()
{
    return handle_ ? motor_update(handle_) : ESP_ERR_INVALID_STATE;
}

esp_err_t Motor::getState(State& state) const
{
    return handle_ ? motor_get_state(handle_, &state) : ESP_ERR_INVALID_STATE;
}

esp_err_t Motor::getZeroCrossDiagnostic(ZeroCrossDiagnostic& diagnostic) const
{
    return handle_ ? motor_get_zero_cross_diagnostic(handle_, &diagnostic) : ESP_ERR_INVALID_STATE;
}

void Motor::stop()
{
    motor_stop(handle_);
}

void Motor::deinit()
{
    motor_deinit(handle_);
    handle_ = nullptr;
}
