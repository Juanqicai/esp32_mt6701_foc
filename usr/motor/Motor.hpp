#pragma once

#include "motor.h"

/*
 * 每个对象独占一个 C 电机实例。构造函数只复制配置，不操作硬件；
 * init()/calibrate()/start() 分离，便于多台全部校准后再一起启动。
 * 接口由同一个控制任务串行调用；析构函数自动停止并释放本实例。
 */
class Motor final {
public:
    using Config = motor_config_t;
    using State = motor_state_t;
    using ZeroCrossDiagnostic = motor_zero_cross_diagnostic_t;
    using Direction = motor_direction_t;

    explicit Motor(const Config& config) noexcept;
    ~Motor();

    Motor(const Motor&) = delete;
    Motor& operator=(const Motor&) = delete;
    Motor(Motor&&) = delete;
    Motor& operator=(Motor&&) = delete;

    esp_err_t init();
    esp_err_t calibrate();
    esp_err_t start();           // 应用 config.startup；不会偷偷校准或创建后台任务
    esp_err_t setSpeed(float rps);
    esp_err_t setSpeedGains(float kp, float ki);
    esp_err_t setPositionGain(float kp);
    esp_err_t setPosition(double degrees); // 机械角度；路径和范围由 position.wrap_enabled 决定
    esp_err_t setDirection(Direction direction);
    esp_err_t setVq(float volts);
    esp_err_t update();
    esp_err_t getState(State& state) const;
    esp_err_t getZeroCrossDiagnostic(ZeroCrossDiagnostic& diagnostic) const;
    void stop();
    void deinit();

    bool isInitialized() const noexcept { return handle_ != nullptr; }
    const Config& config() const noexcept { return config_; }
    const char* name() const noexcept { return config_.name ? config_.name : "motor"; }

private:
    const Config config_;
    motor_handle_t handle_ = nullptr;
};
