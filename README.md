# Nano V1 微型四轴飞控

本仓库提供 STM32G474CE 飞控目标、同源 PC 算法测试和轻量闭环 SIL。当前版本为 **0.1.0**。默认目标为引脚未分配的临时板，上电进入锁定流程。可运行的飞行和电机闭环均使用软件模型。

## 构建与测试

在仓库根目录的 PowerShell 执行。两个构建目录使用不同编译器。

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

外部工程中的可复用代码由来源清单追溯。本仓库没有烧录动作、遥控器、地面站或 PCB 工程。
