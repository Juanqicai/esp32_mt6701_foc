#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "esp32_s3_foc.h"
#include "mt6701.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct motor_s *motor_handle_t;

typedef enum {
    MOTOR_DIRECTION_FORWARD = 1,  /* 正 Vq 驱动的旋转方向，不承诺观察视角下的顺时针 */
    MOTOR_DIRECTION_REVERSE = -1,
} motor_direction_t;

typedef enum {
    MOTOR_MODE_VQ = 0,
    MOTOR_MODE_SPEED,
    MOTOR_MODE_POSITION,
} motor_mode_t;

typedef struct {
    float kp;                    /* 速度 PI 比例增益，V / (转/秒) */
    float ki;                    /* 速度 PI 积分增益，V / 转 */
    float voltage_limit_v;       /* 速度环输出上限，另受母线线性调制上限约束 */
    float max_speed_rps;         /* 允许设置的最大速度幅值 */
    float acceleration_rps2;     /* 内部目标速度的最大变化率，转/秒² */
    float filter_time_s;         /* 快速测速的一阶低通时间常数，秒 */
    uint32_t max_sample_interval_ms; /* 速度环允许的最大采样间隔 */
} motor_speed_config_t;

typedef struct {
    bool wrap_enabled;          /* true：单圈最短路径；false：目标限制在 [0, 359.9] */
    float kp;                    /* 位置 P 增益，1/s；误差按机械转数换算为转/秒 */
    float max_speed_rps;         /* 位置环速度指令上限，不大于 speed.max_speed_rps */
    float tolerance_deg;         /* 误差在此范围内时速度目标为 0，仍闭环保持 */
} motor_position_config_t;

typedef struct {
    bool run;                    /* Motor::start() 是否启用输出 */
    motor_mode_t mode;
    motor_direction_t direction;
    float speed_rps;             /* 速度模式的初始幅值，转/秒 */
    float vq_v;                  /* Vq 模式的初始幅值，V；符号由 direction 决定 */
    double position_deg;         /* 位置模式初始目标，校准零点为 0°，遵循回绕配置 */
} motor_startup_config_t;

/* 结构体由 motor_init() 复制，之后修改原配置不会影响已创建的电机。 */
typedef struct {
    const char *name;                   /* 稳定字符串，如 config 中的字面量 */
    bool configured;                   /* false 的配置占位不允许初始化硬件 */
    foc_init_config_t foc;
    mt6701_config_t encoder;
    int enable_gpio;                    /* 高电平使能驱动器 */
    uint32_t pole_pairs;
    float encoder_angle_scale;          /* 编码器角到实际转子机械角的比例。 */
    double position_zero_offset_deg;    /* 机械绝对零点；-1 使用校准结束位置，0..360 为编码器机械角。 */
    float align_voltage_v;
    uint32_t align_hold_ms;
    uint32_t direction_scan_steps;
    uint32_t direction_scan_step_ms;
    float calibration_tolerance;        /* 校准位移相对误差上限，例如 0.25 */
    uint32_t speed_window_ms;           /* 平均速度的更新窗口 */
    motor_speed_config_t speed;         /* 速度闭环参数，不影响原有 Vq 直控 */
    motor_position_config_t position;   /* 位置 P 外环，串接现有速度 PI */
    motor_startup_config_t startup;     /* C++ 类 start() 使用的初始运行设置 */
} motor_config_t;

typedef struct {
    bool calibrated;
    bool enabled;                       /* 是否允许 motor_update() 输出 */
    motor_mode_t mode;
    motor_direction_t direction;        /* 用户命令方向，与 sensor_direction 不同 */
    esp_err_t fault;                     /* ESP_OK 表示无锁存故障 */
    int sensor_direction;               /* 校准得到的编码器方向：+1 / -1 */
    float electrical_zero_rad;
    float encoder_angle_rad;            /* MT6701 原始单圈角度 [0, 2π) */
    float electrical_angle_rad;         /* 送给 FOC 的电角度 [0, 2π) */
    double position_rad;                /* 校准后的累计位置，可超过一圈 */
    double position_deg;                /* 多圈机械位置，正方向与正 Vq 一致 */
    double target_position_deg;         /* 用户目标：回绕时归一化为 [0, 360) */
    double resolved_target_deg;         /* 选定的累计位置目标，供位置环实际控制 */
    float velocity_rad_s;               /* 最近一个完整窗口的平均速度 */
    float speed_rps;                    /* 快速滤波速度，正方向与正 Vq 一致 */
    float target_speed_rps;             /* 速度模式的非负目标；位置模式下为 0 */
    float reference_speed_rps;          /* 加减速后的有符号内部目标 */
    float vq_v;                         /* 直控指令或 PI 输出；不是电压测量值 */
    float vq_limit_v;                   /* 母线电压 / sqrt(3)，SVPWM 线性范围 */
} motor_state_t;

typedef struct {
    uint32_t sequence;
    int64_t captured_at_us;
    float previous_angle_rad;
    float rejected_delta_rad;
    uint8_t frame_count;
    mt6701_diagnostic_frame_t frames[MT6701_DIAGNOSTIC_FRAME_COUNT];
} motor_zero_cross_diagnostic_t;

/*
 * 所有接口由同一个任务调用；不在 ISR 或另一个任务中同时修改电机。
 * 支持 Vq 直控、速度 PI、位置 P + 速度 PI；Ud 固定为 0，没有电流环。
 * 每个实例使用独立的 MCPWM group、SPI host 和 GPIO；当前最多两台。
 * 多台实例的初始化/销毁/校准也必须在同一控制任务串行调用。
 */

/* 创建硬件和电机实例，保持驱动器禁用；失败时 *out_motor 为 NULL。 */
esp_err_t motor_init(const motor_config_t *config, motor_handle_t *out_motor);

/*
 * 阻塞执行方向/零点校准，电机会短暂运动；成功后保持停机并重置位置零点。
 * 初始化后、故障后都必须先校准，才可设置 Vq、速度或位置目标。
 * 其他电机仍处于使能状态时拒绝校准，避免阻塞它们的控制循环。
 */
esp_err_t motor_calibrate(motor_handle_t motor);

/*
 * 切换到 Vq 直控、设置 Vq（V）并允许输出，下一次 motor_update() 生效。
 * 正/负值改变转矩方向。0 V 仍保持桥使能；释放驱动请调用 motor_stop()。
 * 非零指令的符号同时更新 direction；调用后不再执行速度 PI。
 * 非有限值或超出 ±vq_limit_v 返回 ESP_ERR_INVALID_ARG，原指令不变。
 */
esp_err_t motor_set_vq(motor_handle_t motor, float vq_v);

/*
 * 设置速度幅值（转/秒，>= 0），切换到速度闭环并允许输出。
 * 方向由 motor_set_direction() 设置，初值来自 config.startup.direction。
 * rpm / 60 = 转/秒。
 * 0 表示闭环调节到零速，仍可能输出制动力；关断驱动请调用 motor_stop()。
 * 超过 config.speed.max_speed_rps 或非有限值返回 INVALID_ARG，原指令不变。
 * 重复调用不会清除积分或重新启动加速过程。
 */
esp_err_t motor_set_speed(motor_handle_t motor, float speed_rps);

/* 仅修改运行时速度 PI 增益；用于安全验证后的自动整定结果。
 * 不写入 NVS，也不改变编译期 config/motors.h 默认值。 */
esp_err_t motor_set_speed_gains(motor_handle_t motor, float kp, float ki);

/* 仅修改运行时位置 P 增益；用于安全验证后的自动整定结果。
 * 不写入 NVS，也不改变编译期 config/motors.h 默认值。 */
esp_err_t motor_set_position_gain(motor_handle_t motor, float kp);

/*
 * 设置机械位置（度），切换到位置闭环并允许输出，校准位置为 0°。
 * wrap_enabled=true：目标取模到 [0, 360)，按最近采样位置选择最短路径。
 * 恰好相差 180° 时取正方向；270° -> 0° 对应正向 90°。
 * wrap_enabled=false：只接受 [0, 359.9] 的绝对目标，不走跨零捷径。
 * 新目标才重新选择路径；重复等价目标不会换圈或清除 PI。
 * 到位后仍保持驱动使能，以位置 P -> 速度 PI -> Vq 抵抗外力偏移。
 * 使用 position.max_speed_rps 和 speed 中的加速度、电压限幅。
 * 非有限值或非回绕模式下的越界值返回 INVALID_ARG，原目标不变。
 */
esp_err_t motor_set_position(motor_handle_t motor, double position_deg);

/*
 * 设置命令方向，不改校准结果，也不会自行启动已停止的电机。
 * 速度模式：目标按加减速斜坡换向；Vq 模式：改变当前 Vq 的符号。
 * 可在校准之前设置；后续非零 motor_set_vq() 的符号会覆盖此方向。
 * 位置模式：只保存方向偏好供以后速度模式使用，不改变位置目标或 PI。
 */
esp_err_t motor_set_direction(motor_handle_t motor, motor_direction_t direction);

/*
 * 调用者约每 1 ms 执行一次：采样、更新位置/速度、执行有感 FOC。
 * 不创建后台任务，也不打印周期遥测。停止输出后仍可调用以跟踪位置。
 * 编码器异常会禁用驱动器并锁存故障，不自动恢复旋转。
 * 速度/位置模式运行时超过 speed.max_sample_interval_ms，同样锁存故障。
 */
esp_err_t motor_update(motor_handle_t motor);

/* 复制状态，不访问硬件；speed_rps 正方向同正 Vq，旧位置/平均速度沿用原始方向。 */
esp_err_t motor_get_state(motor_handle_t motor, motor_state_t *state);

/* 复制最新一次被跨零保护拒绝的 SSI 帧快照；sequence=0 表示尚未触发。 */
esp_err_t motor_get_zero_cross_diagnostic(motor_handle_t motor,
                                          motor_zero_cross_diagnostic_t *diagnostic);

/* 立即禁用驱动器、清零目标与 PI；正常停机保留校准、命令方向和累计位置。 */
void motor_stop(motor_handle_t motor);

/* 停机并释放资源；调用后句柄不可再使用。 */
void motor_deinit(motor_handle_t motor);

#ifdef __cplusplus
}
#endif
