# ESP32-S3 + MT6701 FOC 电机控制

本工程提供基于 ESP32-S3、MT6701 磁编码器和三相驱动器的无刷电机 FOC 控制。控制链路为：

`位置 P 外环 → 速度 PI 内环 → Vq 电压 → FOC/SVPWM`

工程支持 Vq 直控、速度闭环和位置闭环。控制任务默认每 1 ms 更新一次。

当前已恢复常规闭环调试（`OPEN_LOOP_TEST_ENABLED=0`）：上电校准后执行位置序列，
开启 INFO 日志、角度遥测和跨零诊断。临时开环测试保留为可选入口，不会自动运行。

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

Windows 将串口替换为实际的 `COM` 端口。控制周期要求 `CONFIG_FREERTOS_HZ=1000`。
当前已恢复 UART0（115200 baud）与 USB Serial/JTAG 辅助日志；请完整烧录（包含 bootloader），以恢复引导日志。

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

自动整定和常规闭环均需要先将 `OPEN_LOOP_TEST_ENABLED` 改回 0。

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

### 开环隔离测试（当前关闭，按需启用）

用于比较电脑连接/断开时，在**完全不读取 MT6701、不校准、不运行位置 P/速度 PI**的情况下，
电机是否仍出现明显不同的噪声或运动。不是原来的 `MOTOR_MODE_VQ`（该模式仍依赖编码器换相）。
本入口直接复用原有 MCPWM/SVPWM 后端，保持 12 V 母线配置和 PWM 配置不变，用时间生成电角度。
仅操作 motor1 的 PWM/使能及 GPIO48；不创建 Motor 对象、SSI 外设、日志任务或异常指示定时器。

`config/motors.h` 当前测试参数：

```cpp
#define OPEN_LOOP_TEST_ENABLED 0  // 需要重新做隔离测试时改为 1
#define OPEN_LOOP_TEST_VOLTAGE_V 0.6f
#define OPEN_LOOP_TEST_SPEED_RPS 0.5f
#define OPEN_LOOP_TEST_ROTATE_MS 8000
```

仅在开关设为 1 时，每次上电/复位运行一次，不循环：

1. 先禁用驱动，等待约 3 秒，GPIO48 为低电平。
2. 使能驱动，GPIO48 拉高；用 0.5 秒将电压指令从 0 增至 0.6 V，再保持固定电角度 0.5 秒。此时转子可能有轻微对齐动作。
3. 旋转阶段由 `OPEN_LOOP_TEST_ROTATE_MS` 指定（当前 8 秒），其中前 1 秒逐渐加速到目标约 30 rpm，其余时间匀速生成电角度。
4. 总通电时间为 1 秒加旋转时长（当前约 9 秒），随后先拉低使能，再停止并释放 PWM，GPIO48 拉低；不会保持力矩，也不会进入闭环。复位将重新开始测试。

30 rpm 只是依据极对数生成的同步目标，**不是测得或保证的实际转速**。没有电流采样、失步检测、
位置限制或闭环故障保护。本模式 GPIO48 仅表示测试已使能，不再用于判断编码器是否正常。
若初始化/配置检查失败，不会回退到闭环或自动重试。检测到通电期间更新间隔超过 20 ms、时间倒退时，
任务恢复执行后关断驱动；软件时限不能保护任务完全卡死的情况，不能替代电源限流或硬件急停。

**必须使用外部电源限流、轴可自由转动并有人监看。** 0.6 V 是输出电压指令，不是把母线改成 0.6 V，
也不是电流上限；低阻电机仍可能产生较大电流。起始测试电压不足时可能不转或失步，不要据此认定 SSI 有问题，
也不要自动加大电压。实现对测试指令另设 1 V、1 rps、旋转 10 秒的上限，这些边界不是硬件安全额定值。
如果只是抖动、不转、明显发热或声音异常，请立即切断电机电源并反馈，不要反复复位让它持续通电。

比较方法：保持相同 12 V 电源、负载、固件，分别在“电脑已连接”和“电脑已断开”两种状态下复位运行，
观察加速结束后的匀速阶段。优先比较声音和转动是否均匀，不把两次起始对齐动作当作异常差异。
两种状态都稳定只能缩小范围到反馈/校准/闭环及其负载相关问题；两种状态都转不起来则本次对照不足以下结论。

恢复原来的闭环与 GPIO48 异常指示：将 `OPEN_LOOP_TEST_ENABLED` 改为 **0** 后重新编译烧录。
原有 SSI 参数、PID、位置目标和校准配置均保留；测试不写 NVS。

### GPIO48 编码器疑似异常指示

以下仅在 `OPEN_LOOP_TEST_ENABLED=0` 的原闭环模式生效。GPIO48 已由原来的每 2 秒翻转改为异常指示，初始/无事件时保持低电平。
`app_main()` 在电机初始化和校准前注册观察者，以下任一事件会触发高电平：

- 当前 SSI 原始角度与上次驱动采纳的角度，环绕最短差超过 45°（在 D13 修正之前检查，覆盖被修正的跳变）。首次有效采样不比较，正常 359°/0° 跨越不触发。
- SSI 传输返回失败，或现有驱动判定磁场状态无效。

事件由 `esp_timer` 任务每 10 ms 检查，高电平保持约 500 ms；期间再次触发会延长到最后一次
被观察到的事件之后约 500 ms，密集事件表现为持续高电平。采样路径仅设置原子标志，
不新增 SSI 读取、串口输出或延时。电机因读取错误停机/校准退出后，这次脉冲仍会显示并结束；
芯片重启会清除指示。其他原因的初始化/校准失败不会专门点亮该引脚。

这只是疑似异常指示，不是已确认的 SSI 通信损坏，也不是错误计数器：长采样间隔或真实大位移
也可能超过固定角度阈值；持续 D13 修正也会持续触发。未确认的 CRC 比较不参与指示。
灯不亮不能排除更小的角度误差、控制循环抖动或供电问题。定时任务调度受阻时，显示也可能延后。

用同一固件、供电和负载，分别观察连接电脑/断开电脑时的运行阶段，记录是否不亮、偶发闪亮或持续亮。
可在 GPIO48 与板上 GND 之间测量电平，或按 GPIO48 → 限流电阻 → LED → GND 外接指示灯。
如果 GPIO48 接的是板载可寻址 RGB 灯，普通高低电平不能替代该灯的数据协议，不能靠它是否点亮判断节拍。
此引脚已用于异常诊断，不应同时连接其他需要驱动它的设备。PID、SSI 时序及原有故障保护均未改变。

### 日志与遥测（已恢复）

- 应用、ESP-IDF 与二级引导程序恢复 INFO 日志；校准信息、警告与错误正常输出。
- UART0 使用默认引脚、115200 baud；同时开启 USB Serial/JTAG 辅助控制台日志。
- panic 恢复打印错误与回溯后重启，不再静默重启。
- `MT6701_ABSOLUTE_POSITION_UART_ENABLED=1`、`MT6701_ZERO_CROSS_DIAGNOSTIC_UART_ENABLED=1`：开启独立低优先级遥测/诊断任务，均保留 4096 字节任务栈。
- 主循环只投递已有缓存，队列满时丢弃、不等待打印；1 ms 控制周期与现有 PI 参数不变。当前位置序列每 1 秒切换目标。
- 速度/位置自动整定仍关闭；开启调试输出不会自动启动整定或覆盖 PID。

日志配置同时写入当前 `sdkconfig` 与 `sdkconfig.defaults`；defaults 用于新配置，不能单独覆盖现有 sdkconfig。
如果以后需要静默对照，将两个遥测/诊断开关设为 0，并在 menuconfig 中关闭应用/引导日志和所需控制台，
同步更新 defaults。本项目不修改 eFuse 或硬件启动绑带。

角度遥测每 20 ms 尝试投递一次，输出示例：

```text
MT6701_ABS: motor1,count=...,raw_deg=...,pos_deg=...,target_deg=...,resolved_deg=...,speed_rps=...,ref_rps=...,vq_v=...
```

`raw_deg` 是单圈原始角度；`pos_deg` 是连续累计机械角；`target_deg` 是用户目标；`resolved_deg` 是位置环选定的连续目标；`speed_rps`、`ref_rps` 和 `vq_v` 分别是反馈速度、斜坡参考速度和控制器输出。

遥测与跨零诊断任务的栈均为 4096 字节，为浮点日志格式化预留空间；实机运行时仍需检查栈余量。

## 故障处理与排查

- 校准位移超出容差：检查极对数、`encoder_angle_scale`、MT6701 接线和磁钢位置。
- 初始化资源冲突：检查 MCPWM group、SPI host 和 GPIO 是否与其他电机重复。
- 速度采样超时：确保控制循环没有被打印、延时或其他任务阻塞。
- 零点附近出现异常跳变：需要日志排查时按上节恢复 `MT6701_DIAG` 输出，检查 DO/CLK/CSN 信号和供电；静默模式下跨零保护仍会拒绝异常采样并清理本周期扭矩。
- 任何故障后先确认驱动已停机，修复原因后重新校准，再启动。

更多 MT6701 SSI 排查证据见 [`docs/mt6701_ssi_d13_postmortem.md`](docs/mt6701_ssi_d13_postmortem.md)。

## 测试

```bash
python3 tests/test_motor.py
```

仅验证应用调度与 GPIO48 异常指示（主机模拟，不驱动硬件）：

```bash
python3 tests/test_motor.py --app-only
```

同时验证真实 SSI 驱动的异常观察、D13 修正前触发、正常跨零、阈值边界、故障返回值和开环隔离测试：

```bash
python3 tests/test_motor.py --diagnostic-only
```

仅验证开环入口、输出斜坡、无 SSI/闭环依赖、GPIO48 含义、时限和故障清理：

```bash
python3 tests/test_motor.py --open-loop-only
```

应用调度测试会显式用 `OPEN_LOOP_TEST_ENABLED=0` 编译原闭环；开环测试用 `=1`，无需修改工程配置来切换测试。

该测试使用主机桩验证控制内核和配置逻辑，不能替代实机的电流、温升、控制周期和机械运动测试。
