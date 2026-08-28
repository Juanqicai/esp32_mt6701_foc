# ESP32-S3 + MT6701 电机控制工程

通过 C++ `Motor` 类管理电机，每个对象独立保存硬件资源、校准、位置、测速和 PI 状态。支持 **Vq 电压直控、速度 PI、位置 P + 速度 PI**，没有 MIT 模式和相电流采样，也不提供过流保护。

**第一台保持原接线，位置调试序列当前关闭；校准后按 `startup.position_deg` 保持固定目标。** 角度相对校准零点，默认允许回绕，270° 到 0° 选正向 90°。位置环目标速度上限为 1 转/秒，速度环输出上限 5 V。参数尚未完成实机整定；先确认供电、接线和电源限流，校准时保持转轴可以自由运动。

## 分层与修改位置

| 文件 | 职责 |
| --- | --- |
| `config/motors.h` | 全部电机的初始化与初始运行参数，日常配置只改这里 |
| `main/main.cpp` | 按配置创建、校准、启动电机，每 1 ms 依次更新；运行中的业务指令也放在这个任务 |
| `usr/motor/Motor.hpp / Motor.cpp` | 应用使用的 C++ 类，复制配置、管理生命周期，提供速度、方向等接口 |
| `usr/motor/motor.h / motor.c` | C 控制内核：校准、累计位置、测速、PI、启停与故障处理 |
| `usr/foc/` | Ud/Uq → 逆 Park → SVPWM → MCPWM，保留原有调制算法 |
| `usr/mt6701/` | SSI 单圈角度读取，每实例独占 SPI2 或 SPI3；原有帧解析不变 |
| `sdkconfig.defaults` | 新工程的 FreeRTOS tick 默认值，1000 Hz；不会覆盖已有 sdkconfig |

旧的 `usr/usr_config` 两份配置头文件已移除。**电机参数统一在 `config/motors.h`，不再有另一份全局 FOC 默认值**。每台的 `foc.dc_bus_voltage` 必须填写实际供电电压，0 是无效配置。

## config 中怎么填

`MOTOR_CONFIGS[]` 每项对应一个电机，构造 `Motor` 时复制。已有对象不会随原结构体修改而改变；运行中的指令通过类函数设置。

| 配置项 | 用途 |
| --- | --- |
| `name` | 电机日志名称，使用长期有效的字符串，建议字面量 |
| `configured` | 是否创建实例；false 完全不访问它的 GPIO/外设 |
| `foc.group` / `gpio_u/v/w` | MCPWM 组号和三相 PWM 引脚 |
| `foc.dc_bus_voltage` | 实际直流母线电压，V |
| `foc.pwm_freq_hz` / `pwm_resolution_bits` | 请求的 PWM 频率 / 计数位数 |
| `encoder` | SPI host、DO/CLK/CSN 引脚、SSI 时钟 |
| `enable_gpio` / `pole_pairs` | 高电平使能引脚 / 电机极对数 |
| `align_voltage_v` / `align_hold_ms` | 校准吸合电压 / 等待时间 |
| `direction_scan_steps` / `direction_scan_step_ms` | 每个电周期的校准扫描步数 / 每步等待时间 |
| `calibration_tolerance` | 校准位移相对误差容许值 |
| `speed_window_ms` | 统计用平均速度的窗口，不是速度闭环周期 |
| `speed` | 本实例的 PI、限幅、斜坡、滤波和采样超时参数，见后文 |
| `position` | 回绕开关、位置 P 增益、目标速度上限和到位容差 |
| `startup` | start() 使用的运行开关、模式、方向、速度/Vq 幅值或绝对位置 |
| `MOTOR_CONTROL_PERIOD_MS` | 全部电机共用的控制任务调度周期，默认 1 ms |

`startup.mode` 可选 `MOTOR_MODE_POSITION`、`MOTOR_MODE_SPEED` 或 `MOTOR_MODE_VQ`。位置模式使用 `startup.position_deg`，遵循 `position.wrap_enabled` 的范围与路径规则。速度/Vq 模式的初始值填非负幅值，方向单独设置。位置模式的运动方向由位置误差决定，`setDirection()` 只保存以后速度模式使用的方向偏好。

**`startup.run=false` 只表示校准后不运行，校准本身仍会通电转动。完全不用的电机应设 `configured=false`。**

PWM 请求值保持原来的 20 kHz / 10 位。ESP-IDF 可能调整定时器分辨率（已有 `adjust timer resolution` 日志），实际载波频率取决于调整后的时钟和计数周期，不等同于请求值。

## 第一台接线（未改动）

| 功能 | GPIO |
| --- | ---: |
| 驱动使能，高电平有效 | 1 |
| U / V / W PWM | 2 / 42 / 41 |
| MT6701 DO | 38 |
| MT6701 CLK | 39 |
| MT6701 CSN | 47 |

第一台使用 MCPWM group 0 和 SPI2。编码器保持 SPI mode 1、1 MHz、24 位 SSI 帧，CSN 由 SPI 外设控制。软件 CSN 前后各保持 1 us 的复测会导致校准位移超限，已撤回；采用轮询事务、`SPI_TRANS_USE_RXDATA`、显式 `rxlength=24` 与 `cs_ena_pretrans=4` 的完整事务格式也会导致校准失败，已撤回。

## 增加第二台

当前实现每台使用 1 个 MCPWM timer、3 个 operator 和独立 SPI host；在 ESP32-S3 上**最多两台**。这里不采用 SSI 共用总线，也不允许电机之间共用任何 GPIO。硬件资源见乐鑫 [MCPWM 文档](https://docs.espressif.com/projects/esp-idf/en/v5.4.4/esp32s3/api-reference/peripherals/mcpwm.html)和 [SPI Master 文档](https://docs.espressif.com/projects/esp-idf/en/v5.4.4/esp32s3/api-reference/peripherals/spi_master.html)。

`MOTOR_CONFIGS[1]` 已放第二台模板：MCPWM group 1、SPI3、`configured=false`，引脚全部为 -1，不会影响第一台。

1. 根据实际硬件填第二台引脚、供电、极对数及校准/速度参数。引脚不能与第一台重叠，还需避开板载器件、Flash/PSRAM 等占用。
2. 填好 `startup` 的模式、方向、幅值；需要校准后运行时将 `startup.run` 设为 true。
3. 最后将第二台的 `configured` 设为 true，重新编译。

main 会自动创建全部已配置对象，**全部校准完成后，再依次启动**。重复的 MCPWM group、SPI host 或 GPIO 会在写入 GPIO 前被拒绝。初始化失败只回滚本次申请的资源。

校准是阻塞操作，不能边运行一台边校准另一台。其他电机仍使能时，`calibrate()` 返回 `ESP_ERR_INVALID_STATE`；重新校准前先将全部电机停机。

## 位置环与调试程序

控制关系为 **位置 P → 速度 PI → Vq → FOC**，复用现有速度环、加减速斜坡和电压限幅。控制结构可参考 [SimpleFOC 位置环说明](https://docs.simplefoc.com/angle_loop)。

`motor.setPosition(90.0)` 设置相对校准零点的机械角度，单位为度。正方向与正 Vq 一致，反馈已补偿编码器安装方向。每台电机在 `config/motors.h` 的 `.position.wrap_enabled` 中选择路径规则：

- `true`（默认）：目标归一化到 `[0, 360)`，从最新采样位置选择较短方向。负数和超过一圈的数值也按单圈角度解释，例如 -90 等价于 270，720 等价于 0，不表示转两圈。
- `false`：只接受 `[0, 359.9]` 内的目标，不跨越零点抄近路。越界返回 `ESP_ERR_INVALID_ARG`，保留原指令；启动位置同样检查范围。

| 起点 → 目标 | 允许回绕 | 不允许回绕 |
| --- | --- | --- |
| 270° → 0° | 正向 90° | 反向 270° |
| 10° → 350° | 反向 20° | 正向 340° |
| 350° → 10° | 正向 20° | 反向 340° |

两方向恰好都是 180° 时固定选正方向。收到新目标时选定对应的累计位置，执行中不反复重新选圈；重复发送相同或等价目标也不改变已选路径。实际位置仍连续累计，不截断反馈。

范围限制是目标的软件约束，不是机械限位保护；惯性、超调或外力仍可能让实际位置超出范围。

| position 参数 | 初值 | 用途 |
| --- | ---: | --- |
| `wrap_enabled` | true | 允许单圈最短路径；false 时目标限定为 0～359.9° |
| `kp` | 3.0 /s | 目标速度 = 增益 × 位置误差 / 360 |
| `max_speed_rps` | 1.0 转/秒 | 位置环目标速度限幅，不保证实际转速不超调 |
| `tolerance_deg` | 0.5° | 此误差范围内给零速目标，仍闭环保持 |

到位后不撤销驱动使能。外力使轴偏离目标时会再次纠偏。位置模式仍使用 `speed.acceleration_rps2` 和 `speed.voltage_limit_v`，没有电流环；先整定速度环，再调整位置增益。

主循环的调试配置在 `config/motors.h`：

- `MOTOR1_POSITION_DEBUG_ENABLED`：当前为 0；设为 1 才开启调试。
- `MOTOR1_POSITION_DEBUG_INTERVAL_MS`：默认 1000 ms。
- `MOTOR1_POSITION_DEBUG_TARGETS_DEG`：默认 `{0, 90, 180, 270}`。

启用后首次循环给 0°，随后每秒给 90°、180°、270°、0°，重复执行。通过时间戳判断，**没有插入一秒延时**，全部电机仍约每 1 ms 更新。只修改 1 号电机，且仅在其已配置、`startup.run=true` 时生效。

这是定时切换目标，不是等待到位后再计时；下一秒可能在未到位时切换。调试开启时会持续重新下发指令，业务接管速度、位置或停机前应先关闭调试，避免被下一条调试指令覆盖。关闭调试后仍按 startup 运行，当前默认保持 0°。

此次没有更改 FreeRTOS 调度架构；1 ms 周期的实际耗时、抖动和双电机实机效果仍需测量。

## Motor 类接口

应用包含 `Motor.hpp` 和 `motors.h`。构造函数只复制配置，不操作硬件：

```text
Motor(config) → init() → calibrate() → start() → 周期 update()
                                                 ↓
                                   stop() / deinit() / 析构
```

| 接口 | 行为 |
| --- | --- |
| `motor.init()` | 初始化本实例外设，驱动保持禁用；重复初始化报错 |
| `motor.calibrate()` | 默认阻塞约 3.4 秒，校准方向和零点；成功后停机并将位置归零 |
| `motor.start()` | 应用本实例 startup 设置；不会自动校准，启动前刷新停机状态的采样时刻 |
| `motor.setSpeed(rps)` | 非负转速幅值，单位转/秒；切换到速度闭环 |
| `motor.setPosition(degrees)` | 机械角度目标，校准位置为 0°；按回绕配置选路径并切换到位置闭环 |
| `motor.setDirection(direction)` | 设置正转/反转，不自行启动已停止的电机 |
| `motor.setVq(volts)` | 带符号 Vq 电压指令；切换到电压直控，退出速度闭环 |
| `motor.update()` | 采样、计算位置/速度和 FOC；约每 1 ms 调用 |
| `motor.getState(state)` | 复制最近状态，不采样、不打印 |
| `motor.stop()` | 立即拉低本实例使能，清零指令和 PI，保留正常校准结果 |
| `motor.deinit()` / 析构 | 停机并释放本实例；deinit 后可重新 init，但需重新校准 |

`stop()` 和 `deinit()` 无返回值；其余表中接口返回 `esp_err_t`，必须检查结果。对象禁止复制和移动，避免重复释放外设。`config()` 可读取构造配置，不能用来修改实时指令。

单台使用示意，完整的多台调度见 main：

```cpp
Motor motor(MOTOR_CONFIGS[0]);
esp_err_t error = motor.init();
if (error == ESP_OK) error = motor.calibrate();
if (error == ESP_OK) error = motor.start();
if (error != ESP_OK) return; // 局部对象析构，清理本实例。
// 此后须约每 1 ms 调用 motor.update()，并保持 motor 对象存活。
```

校准后，设置速度和方向：

```cpp
error = motor.setDirection(MOTOR_DIRECTION_FORWARD);
if (error == ESP_OK) {
    error = motor.setSpeed(2.0f); // 2 转/秒 = 120 rpm
}
```

当前 main 使用数组持有对象，第一台是 `motors[0]->setSpeed(2.0f)`，第二台配置并创建后是 `motors[1]->setSpeed(...)`。未配置的条目为空，不能调用。

速度模式反转只需 `setDirection(MOTOR_DIRECTION_REVERSE)`，不用重设速度幅值。正转定义为正 Vq 驱动方向，不保证任意观察端看来都是顺时针。`sensor_direction` 是校准出的编码器安装方向，与用户命令方向分开。

速度模式的目标按斜坡加减速，换向目标经过零。重复相同指令不会清空积分。负速度、非有限值、超出配置上限或非法方向都会被拒绝，原指令不变。

`setVq(-1.0f)` 切换到电压直控，其非零符号同时覆盖命令方向。Vq 模式中的 `setDirection()` 直接翻转电压符号，没有速度斜坡；需要平滑调速和换向时用速度模式。

所有实例和接口都由同一个任务串行调用，不支持 ISR 或多任务并发操作，不创建后台任务。其他任务的指令应交给控制任务执行。

## 停机、零速与电压限制

- `setSpeed(0)`：闭环调到零速，仍使能，可能输出制动力。
- `setVq(0)`：Ud/Uq 为 0，功率桥仍使能，可能对外力转动产生制动。
- `stop()`：撤销驱动使能，功率级最终状态由实际驱动器决定。

正常 stop 后可用 setPosition/setSpeed/setVq 恢复。停机期间仍应调用 update 跟踪位置。若长时间没有更新，先在停机状态 update，或调用 start 按初始配置恢复，避免旧时间戳触发速度环超时。

Vq 单位是 V，不是 A，也不是实测电压。允许范围是 ±母线电压/√3；12 V 对应约 ±6.93 V。超范围、NaN 或无穷大返回 `ESP_ERR_INVALID_ARG`，不静默截断。**电压范围不保证电流和温升安全。**

## 每台独立的速度参数

控制关系：带方向目标 → 加减速斜坡 → 与快速滤波速度比较 → PI → Vq → FOC。反馈乘校准方向，正速度与正 Vq 一致；改变用户方向不改变反馈定义。

| speed 参数 | 第一台初值 | 作用 |
| --- | ---: | --- |
| `kp` | 1.0 | 比例增益，V/(转/秒) |
| `ki` | 2.0 | 积分增益，V/转；0 关闭积分 |
| `voltage_limit_v` | 5.0 V | PI 输出上限，同时受母线电压/√3 约束 |
| `max_speed_rps` | 20.0 转/秒 | 指令上限，不代表实测可达速度 |
| `acceleration_rps2` | 2.0 转/秒² | 内部目标最大变化率 |
| `filter_time_s` | 0.01 s | 快速测速低通时间常数 |
| `max_sample_interval_ms` | 20 ms | 速度/位置模式运行时允许的最大采样间隔 |

输出饱和时，禁止继续增加同方向的积分；模式切换、停机和换向清理积分。**限幅和抗饱和不是堵转保护**，堵转仍可能持续输出电压，需要电源限流及温升监控。

首次实机调试从低速开始，先减小/关闭积分、调整比例，确认无振荡后再增加积分。减速和换向可能回馈制动，需确认驱动器和电源能承受回灌。

## 读取反馈

`position_deg` 是沿正 Vq 方向累计的实际多圈机械角度；`target_position_deg` 是用户目标，允许回绕时已归一化到 `[0, 360)`；`resolved_target_deg` 是位置环实际追踪的累计目标。例如当前位置为 270°，允许回绕时下发 0°，两个目标字段分别为 0° 和 360°。

旧的 `position_rad` 保留原始编码器方向，反向安装时其符号与 `position_deg` 不同。位置模式下 `target_speed_rps` 为 0，位置环生成的速度经斜坡后可从 `reference_speed_rps` 读取。

串口命令保持删除；MT6701 单圈绝对位置遥测默认启用。它复用 ESP-IDF
控制台 **UART0（115200 baud）**，每 20 ms 输出一次每台已配置电机的最新采样值。
UART 输出由低优先级任务处理，控制任务只作非阻塞入队，UART 拥塞时丢弃遥测而不会延迟 FOC：

```text
I (...) MT6701_ABS: motor1,count=1234,raw_deg=27.114,pos_deg=89.995,target_deg=0.000,resolved_deg=360.000,speed_rps=0.010,ref_rps=0.001,vq_v=0.025
```

`count` 是 MT6701 原始 14 位单圈计数（0～16383），`raw_deg` 是同一原始单圈角度
（0～360°）；两者不受校准零点、传感器安装方向和多圈累计影响。`pos_deg` 为连续
累计位置，`target_deg` 为用户单圈目标，`resolved_deg` 为位置环使用的连续目标；其余
字段为速度环反馈、参考速度和 Vq 指令，便于排查跨 0° 回绕。输出频率可在
`config/motors.h` 中通过 `MT6701_ABSOLUTE_POSITION_UART_INTERVAL_MS` 修改，或以
`MT6701_ABSOLUTE_POSITION_UART_ENABLED=0` 关闭。遥测使用 `motor.update()` 已读取的
缓存值，不会额外发起 SPI 读取。

应用也可以读取缓存状态：

```cpp
Motor::State state{};
if (motor.getState(state) == ESP_OK && state.calibrated) {
    double position_deg = state.position_deg; // 与位置目标同单位、同方向
    float speed_rps = state.speed_rps; // rpm = speed_rps * 60
}
```

`encoder_angle_rad` 为单圈原始角度；`position_rad` 为校准后多圈累计位置，沿用原始编码器方向，double 累加并处理 0°/360° 回绕。`electrical_angle_rad` 为换相电角度。

`speed_rps` 是每次更新计算、滤波的速度，正方向与正 Vq 一致，供 PI 使用。`velocity_rad_s` 保留原始方向的平均速度（默认 1000 ms 窗口），仅供统计。`target_speed_rps` 为非负幅值，`reference_speed_rps` 为带方向的斜坡目标，`vq_v` 为指令或 PI 输出。

测速使用实际采样时间。绝对编码器不能识别两次采样之间遗漏的整圈；相邻采样超过半圈、长时间不调用更新，会使累计位置失真。不要在控制循环阻塞打印或长延时。

## 校准与故障策略

第一台为 14 对极，一电周期应移动约 0.449 rad。校准依次执行静止吸合、正扫、反扫、270° 输入角吸合记录零点，位移误差超过配置的 25% 时拒绝运行。

校准失败或编码器异常，会禁用本实例驱动、清零指令和 PI，并锁存故障。读数恢复后不自动旋转；修复后先停其他电机，再显式校准和启动。`calibrated=false` 时不要将缓存位置当作有效新采样。

类的 stop/deinit/故障处理只操作本实例。**示例 main 采用任一电机运行故障则全部停机并退出的策略**：先关断全部使能，再打印日志；这是应用策略，和类的资源隔离分开。

采样间隔超过 `speed.max_sample_interval_ms` 时，在下一次 update 检测并停机。这不是硬件看门狗：完全停止更新时，不能靠此检查主动关断驱动。

MT6701 保留原磁场状态检查，未启用 CRC；接口全低等异常仍可能伪装成有效角度。软件检测不能代替硬件保护。

跨 0°/360° 时，若 MT6701 新旧原始角中有一端位于零点附近、但最短角度差超过 45°，控制器会忽略该采样：保持上次有效累计位置、清零该周期扭矩和速度环积分。这样异常跨零值不会被位置环解析成反向目标并产生大电流；下一次正常采样会继续控制。

### MT6701 跨零问题排查记录（实机）

完整的技术证据、协议引用、算法与速度约束见 [MT6701 SSI D13 复盘](docs/mt6701_ssi_d13_postmortem.md)；按时间推进的完整排查过程见 [MT6701 SSI 异常排查全过程记录](docs/mt6701_ssi_d13_investigation_log.md)。

以下记录的是一次尚未完全闭环的实机问题，不能将其中的临时保护误认为已证明的根因修复。

#### 已确认的现象与错误链路

正常的原始单圈角从 `359° → 0°` 会在累计器中被换算为一个很小的正增量，`pos_deg` 不应归零，也不会改变 `resolved_deg`。实机日志却稳定出现零点附近约 `359.846°` 后被读成约 `179.846°`；保护日志中的 `zero-cross jump -180.0 deg` 正是这一含义，**不是正常的 360°→0°**。

在未加保护的日志中，这个约 `-158°` 的错误增量先把 `pos_deg` 从 `48.999°` 改为 `-109.094°`。随后位置调试下发 90° 时，最短路径解析基于这个已经错误的位置得到 `resolved_deg=-270°`；`ref_rps` 饱和为 `-1.000`，`vq_v` 继续累加至数伏负值，导致电机被大电流反向推动。位置目标解析公式在该错误输入下的计算是一致的，错误入口是原始角跨零异常被累计器接受。

#### 当前保留的安全处理

- UART 会输出 `raw_deg`、`pos_deg`、`target_deg`、`resolved_deg`、`speed_rps`、`ref_rps` 和 `vq_v`，并且发送在低优先级任务中进行，不阻塞 1 ms FOC 更新。
- 每段连续跨零保护拒绝采样仅在首帧冻结最近 8 帧 SSI 数据并投递给低优先级 `MT6701_DIAG` 任务，日志同时保留实际捕获时间；这样快照包含异常前的正常帧，不会因 UART 输出滞后而只剩连续错误帧。日志包含 `rx`、14 位 `raw`、Mg、接收 CRC 及按 `x^6+x+1`、MSB first、零初值/零收尾异或计算的诊断 CRC；该 CRC 仅用于比对，**不参与接受或拒绝控制采样**。
- 当新旧原始角任一端处于零点 ±30° 内、而最短增量超过 45° 时，累计器不更新位置；本周期 Vq、PI 积分和速度状态清零，并刷新采样时间基准。驱动仍保持已校准状态，待下一次正常采样恢复。
- 连续触发时只打印第一条告警，避免日志本身破坏控制周期。

这是针对“大电流”的兜底，不是对传感器输出异常的根因判断；保护触发时，遥测显示的是最后一次有效采样，因此会保持在跨零前的角度。

#### 已撤回的无效试验

1. 曾将 SSI 改为半双工 `rxlength=24`，并使用 SPI 的 CS 前后周期。实机校准位移从期望的约 `0.449 rad` 变为 `0.881 rad`，表明接收位对齐已改变；该改动已完全撤回。
2. 曾保留 24 位全双工传输，改为软件控制 CSN 并在帧前后保持 1 µs。实机仍报告校准位移超限；该改动也已完全撤回。

`use_software_ssi=false` 时，`usr/mt6701/mt6701.c` 使用原有的 SPI Mode 1、硬件 CSN、24 位全双工传输；当前 `motor1` 已恢复为 `false`；仅在需要短时复测时才显式设为 `true`。手动 CSN 前后各保持 1 us、单独加入 `cs_ena_pretrans=4`、以及采用轮询事务 + `SPI_TRANS_USE_RXDATA` + `rxlength=24` + `cs_ena_pretrans=4` 的完整事务格式，都会导致校准失败，均已撤回。

#### 后续必须采集的证据

当前驱动已在跨零保护触发时输出最近 8 帧完整 `rx`、解析出的 D13～D0、Mg 状态和 CRC 字段；应分别采集正转异常、反转正常以及静止零点附近的日志。随后用逻辑分析仪同时观察 CSN、CLK、DO，对比异常帧与相邻正常帧。MT6701 帧包含 14 位角度、4 位状态和 6 位 CRC；当前 CRC 计算仍仅作诊断，不能仅凭角度推断是芯片输出、接线电平、采样时序还是磁场问题。

针对已观察到的 D13 异常，驱动会比较原始 `raw` 与 `raw ^ 0x2000`：仅当原始值相对上一帧突跳至少 90°、而翻转 D13 后环绕增量不超过约 11°时，才把翻转后的值交给控制器。正常跨 0° 或跨 180°时原始读数本来连续，不会被改写；诊断缓存仍保留原始帧。

在没有逻辑分析仪时，`motor1.encoder.use_software_ssi=true` 会临时改用 GPIO 产生 100 kHz 的 SSI：CSN 拉低后保持 5 us，每位上升沿推出、下降沿读取。它不占用 SPI 外设，目的是验证硬件 SPI 读取的首位（D13）是否错位；控制周期可能变长，因此只用于短时校准和跨零复测。若不能校准或试验完成，将该项改为 `false` 即恢复已验证的硬件 SPI Mode 1 基线。

## 编译与验证

在已激活的 ESP-IDF v5.4.4 终端执行：

```powershell
idf.py build
idf.py -p COM6 flash monitor
```

固件名为 `foc_speed.bin`，串口按实际设备修改。全新配置才需 `idf.py set-target esp32s3`。已有 sdkconfig 若不是 1000 Hz tick，在 menuconfig 将 `CONFIG_FREERTOS_HZ` 设为 1000，否则 1 ms 会被换算成 0 tick，程序拒绝启动。

在有 Python 和宿主机 GCC/G++ 的终端运行：

```powershell
python tests/test_motor.py
```

测试编译实际 C 控制内核、C++ Motor 类及 MT6701 驱动，外设由桩替代。覆盖原有 Vq/速度回归、配置复制、析构、双 PI 环不同参数/方向、资源冲突、初始化失败回滚、全部校准后启动、单台故障隔离、SPI host 独立释放。产物位于忽略提交的 `build/motor_host_tests/`，不进入固件。

闭环测试使用一阶模拟电机，不能代替实机。双电机接线、控制周期余量、电流、温升及 PI 整定仍需实测。

位置测试覆盖最短路径回绕、180° 等距选择、等价目标保持路径、连续跨圈累计、非回绕目标范围、每台独立配置、正反传感器方向、外力纠偏、到位保持、模式切换和故障。主循环测试使用实际 main 和虚拟时钟，检查每秒切换目标、每毫秒更新；不代表实机周期或定位精度已经验证。
