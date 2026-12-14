# Nano V1 微型四轴飞控

**0.2.0** 开始以 [Zephyr R1 传感器台架](Docs/zephyr.md)作为实板移植入口。STM32G474CEU6 目标使用 R1 引脚与独立构建目录，采集 IMU、气压和可选串口光流测距，电机和图传保持关闭。保留原 FreeRTOS 临时目标、同源 PC 测试和轻量闭环 SIL。控制器闭环仅在软件模型上验证。

硬件资料包括 [C36_G2 飞控板、地平面与布线复核](Hardware/NanoV1_C36/README.md)、[R1 四层板与接线](Hardware/NanoV1_R1/README.md)、[X82 / X72 整机与打印件](Hardware/Airframe/README.md)、[电机和图传选型](Docs/micro_platform.md)以及[光流与测距](Docs/flow.md)。整机尚未试装或通电，PH2.0 载流及分流器取样仍须复核。

## 构建与测试

Zephyr 用单独的 [west 构建和板级检查命令](Docs/zephyr.md)。以下为 PC 和 FreeRTOS 回归命令，在仓库根目录的 PowerShell 执行。

```powershell
cmake -S . -B build/host -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build/host
ctest --test-dir build/host --output-on-failure
cmake -S . -B build/arm -G Ninja --toolchain cmake/arm-gcc.cmake -DCMAKE_BUILD_TYPE=MinSizeRel
cmake --build build/arm
```

目标产物位于 `build/arm/nano_v1.elf`、`nano_v1.bin` 和 `nano_v1.map`。PC 端复用相同的 C 控制器、姿态估计、测量质量判断和电机算法。两个 Python 工具只依赖标准库。

| 开发入口 | 内容 |
|---|---|
| [架构、模式及安全](Docs/architecture.md) | 数据通路、软件权限、故障行为、HIL 接入点 |
| [硬件接口需求](Docs/hardware.md) | 外设资源、十路 ADC、PWM 同步、安装与适配 |
| [环境与阶段状态](Docs/development.md) | 工具链、SilverStar 评估、已实现与待办 |
| [目标启动与调度](Docs/platform.md) | 编译与人工烧录说明、任务优先级、DWT、看门狗、复位诊断 |
| [传感器](Docs/sensors.md) | ICM 初始化、FIFO、DRDY/DMA、六轴激励与扩展观测 |
| [飞控核心](Docs/flight_core.md) | 坐标系、数学、姿态、校准、PID、X 混控 |
| [电机 PWM](Docs/motor_pwm.md) | 四通道更新、硬件关断接口、测试模式 |
| [纹波测速](Docs/ripple.md) · [电机模型与融合](Docs/motor_model.md) | BEMF、RIPPLE、FUSION、MODEL、闭环及标定 |
| [原始 ADC 与离线 FFT](Docs/motor_fft.md) | 采样片段、CSV、频谱候选、每转纹波数标定 |
| [通信、参数与日志](Docs/services.md) | 版本化协议、FLRC、配置权限、NOR 事务与日志格式 |
| [验证记录](Docs/validation.md) | 工程测试、SIL 误差、时延、Flash/RAM 和未验证指标 |

外部工程中的可复用代码由来源清单追溯。构建不会烧录、解锁或启动电机。未开发遥控器或地面站。
