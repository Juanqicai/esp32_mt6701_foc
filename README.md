# ESP32-S3 + MT6701 FOC 电机控制

本工程提供基于 ESP32-S3、MT6701 磁编码器和三相驱动器的无刷电机 FOC 控制。控制链路为：

`位置 P 外环 → 速度 PI 内环 → Vq 电压 → FOC/SVPWM`

工程支持 Vq 直控、速度闭环和位置闭环。控制任务默认每 1 ms 更新一次。

## 快速开始

### 1. 硬件与接线

第一台电机的当前接线如下：

| 功能 | GPIO |
| --- | ---: |
| 驱动使能（高电平有效） | 1 |
| U / V / W 三相 PWM | 2 / 42 / 41 |
| MT6701 DO / CLK / CSN | 38 / 39 / 47 |

供电电压必须与 `config/motors.h` 中 `foc.dc_bus_voltage` 一致。当前示例为 12 V。编码器和驱动器必须共地，三相线按驱动器标注连接。驱动器的使能逻辑、电源限流和散热条件由实际硬件负责；软件电压限幅不能替代硬件保护。

### 2. 修改配置

日常配置只修改 [`config/motors.h`](config/motors.h)：

- `configured`：是否启用该电机；
- PWM 引脚、MT6701 SPI 引脚、使能引脚；
- `foc.dc_bus_voltage`：实际母线电压；
- `pole_pairs`：电机极对数。当前 motor1 为 7；
- `encoder_angle_scale`：编码器角度到实际机械角的比例。当前 motor1 为 2.0；
- `position_zero_offset_deg`：机械绝对零点；设为 `-1.0` 使用校准结束位置，设为 `0.0–360.0` 将对应机械绝对角定义为位置 0°；
- `speed`：速度 PI、速度上限、加速度和电压限幅；
- `position`：位置 P、位置速度上限和到位容差；
- `startup`：校准后是否运行及初始模式。

`startup.mode` 可选 `MOTOR_MODE_VQ`、`MOTOR_MODE_SPEED`、`MOTOR_MODE_POSITION`。`startup.run=false` 表示校准后保持停机，但校准过程仍会通电转动。

### 绝对机械零点

`position_zero_offset_deg` 用于把编码器换算后的机械绝对角定义为位置 0°：

```cpp
.encoder_angle_scale = 2.0f,
.position_zero_offset_deg = 180.0, // 机械绝对 180° 对应 position_deg=0°
```

取值规则：

- `-1.0`：使用校准结束位置作为零点，保持默认行为；
- `0.0` 到小于 `360.0`：使用指定机械绝对角作为零点；
- 小于 `-1.0` 或大于等于 `360.0`：配置无效。

这里的角度是经过 `encoder_angle_scale` 换算、并按校准方向定义的机械角，不是未经换算的 `raw_deg`。例如 motor1 的比例为 2.0，原始编码器角度与机械角不是一一相等，零点应按实际机械角标定。校准仍会执行 FOC 电角零点定位；绝对零点只影响位置反馈、位置目标和遥测中的 `pos_deg`。

修改后重新编译烧录。上电校准完成后，可通过 UART 的 `pos_deg` 检查零点：将轴转到设定的机械绝对角时，`pos_deg` 应接近 0°。该设置保存在编译配置中，当前不会写入 NVS。


### 3. 编译、烧录和查看日志

在已配置 ESP-IDF 的终端执行：

```bash
idf.py set-target esp32s3   # 仅新工程首次执行
idf.py build
idf.py -p /dev/ttyUSB0 flash monitor
```

Windows 将串口替换为实际的 `COM` 端口。控制周期要求 `CONFIG_FREERTOS_HZ=1000`。日志中应先看到初始化和校准成功，再看到运行状态。

### 4. 基本运行

`position_zero_offset_deg=-1.0` 时，位置 0° 是本次校准结束位置；设置为 0～360° 后，校准仍负责 FOC 换相零点，但位置反馈会以指定机械绝对角为 0°。该角度按编码器换算后的机械角定义。
校准成功后，`main.cpp` 会启动所有 `configured=true` 的电机，并按 `startup` 设置运行。应用层可调用：

```cpp
motor.setSpeed(2.0f);       // 2 转/秒
motor.setDirection(MOTOR_DIRECTION_FORWARD);
motor.setPosition(90.0);    // 相对校准零点的机械角
motor.setVq(1.0f);          // Vq 直控，单位 V
motor.stop();
```

`motor.update()` 必须约每 1 ms 调用一次。位置模式使用位置 P 生成速度目标，再由速度 PI 输出 Vq；因此应先整定速度环，再整定位置环。

## 自动整定

### 速度 PI 自动整定

在 `config/motors.h` 中设置：

```cpp
#define SPEED_AUTOTUNE_ENABLED 1
#define SPEED_AUTOTUNE_MOTOR_INDEX 0
```

速度整定入口只校准指定电机，不启动正常业务循环。轴应无负载、可以自由转动，现场应有人监看，电源应设置限流。常用限制参数包括 `SPEED_AUTOTUNE_MAX_VQ_V`、`SPEED_AUTOTUNE_MAX_SPEED_RPS`、`SPEED_AUTOTUNE_IDENTIFICATION_STEP_V` 和各阶段等待时间。

烧录并查看日志。日志会给出起转扫描、基准点、阶跃点、对象增益 `K`、延迟 `L`、时间常数 `tau`、候选 `kp/ki` 和闭环验证结果。整定结果不会自动写入 NVS；通过日志把建议值写回 `.speed.kp` 和 `.speed.ki`，然后将 `SPEED_AUTOTUNE_ENABLED` 改回 0。

### 位置 P 自动整定

先完成速度 PI 整定并写回配置，再设置：

```cpp
#define POSITION_AUTOTUNE_ENABLED 1
#define POSITION_AUTOTUNE_MOTOR_INDEX 0
```

程序在 0° 和 `POSITION_AUTOTUNE_STEP_DEGREES` 之间往返，逐步提高位置 P，记录收敛时间和超调，给出建议的 `position.kp`。轴必须保持运动范围畅通。完成后将宏改回 0，并把日志建议值写回配置。

### 位置调试序列

`MOTOR1_POSITION_DEBUG_ENABLED` 设为 1 后，程序按 `MOTOR1_POSITION_DEBUG_TARGETS_DEG` 定时切换位置目标，同时继续执行 1 ms 控制更新。它适合观察回绕、响应速度和位置日志，不是机械限位保护。调试结束后应设回 0。

## 反馈日志

默认 UART0 为 115200 baud，MT6701 遥测每 20 ms 输出一次：

```text
MT6701_ABS: motor1,count=...,raw_deg=...,pos_deg=...,target_deg=...,resolved_deg=...,speed_rps=...,ref_rps=...,vq_v=...
```

`raw_deg` 是单圈原始角度；`pos_deg` 是连续累计机械角；`target_deg` 是用户目标；`resolved_deg` 是位置环选定的连续目标；`speed_rps`、`ref_rps` 和 `vq_v` 分别是反馈速度、斜坡参考速度和控制器输出。

## 故障处理与排查

- 校准位移超出容差：检查极对数、`encoder_angle_scale`、MT6701 接线和磁钢位置。
- 初始化资源冲突：检查 MCPWM group、SPI host 和 GPIO 是否与其他电机重复。
- 速度采样超时：确保控制循环没有被打印、延时或其他任务阻塞。
- 零点附近出现异常跳变：保留 `MT6701_DIAG` 日志，检查 DO/CLK/CSN 信号和供电；跨零保护会拒绝异常采样并清理本周期扭矩。
- 任何故障后先确认驱动已停机，修复原因后重新校准，再启动。

更多 MT6701 SSI 排查证据见 [`docs/mt6701_ssi_d13_postmortem.md`](docs/mt6701_ssi_d13_postmortem.md)。

## 测试

```bash
python3 tests/test_motor.py
```

该测试使用主机桩验证控制内核和配置逻辑，不能替代实机的电流、温升、控制周期和机械运动测试。
