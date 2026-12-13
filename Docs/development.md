# 开发环境、来源和阶段状态

2026-12-13 更新。实板开发转入 [Zephyr 4.5.0 测试目标](zephyr.md)，使用本机现有 west 工作区与 SDK。PC 与 FreeRTOS 构建保留，当前 ARM GCC 位置为 `D:/Tools/Environment/ArmGNU/14.3-rel1/bin/arm-none-eabi-gcc.exe`。机械源和环境见 [X 系列整机](../Hardware/Airframe/README.md)。下面保留 0.1.0 建仓记录。

2026-12-03 在 Windows / PowerShell 的空工作区 `D:/stm32_project/quadcopter_0` 初始化独立 Git 仓库。第三方依赖复制进本仓库，源码构建仅依赖 PATH 中的工具。无需访问相邻工程。

| 本机工具 | 实际位置或版本 |
|---|---|
| ARM GCC 14.3.1 | D:/Arm GNU Toolchain/14.3 rel1/bin/arm-none-eabi-gcc.exe |
| 宿主 GCC 16.1.0 | D:/msys64/ucrt64/bin/gcc.exe |
| CMake 4.3.3、CTest、Ninja 1.13.2 | D:/msys64/ucrt64/bin |
| Python 3.14.0 | C:/Users/chdxm/AppData/Local/Programs/Python/Python314/python.exe |
| Git 2.51.0 | D:/Git/cmd/git.exe |

### 复用评估

检查了相邻的 SilverStar 工程 `SS_0_5_TEST_FINAL/Flight_Controller` 及同级工程的相关文件清单。

- FreeRTOS V11.3.0 和 CMSIS Cortex-M4 头文件有适用许可，保留许可与出处并复用；G474 启动和设备定义使用 ST 对应器件包。配置独立于 SilverStar F407。[平台及来源明细](platform.md)
- `Algorithm/Common` 有姿态坐标转换，`Algorithm/Calibration` 有六面校准，`Algorithm/INS/Coning2Sculling2` 和 `Algorithm/Estimator/KF6` 有惯导、回放及滤波实现。`Tests/Host/test_eskf_backend.c` 的完整路径依赖该工程的估计器总线、日志、系统时钟和源选择。本版复核坐标约定后实现小型单精度姿态核。后续迁移 INS/ESKF 前要先在同一 ENU/FLU 数据集比对状态、创新门限、协方差、内存和最坏耗时。
- SX1281 总线和协议实现含工程专属断言、收发队列、平台 GPIO 和 BUSY 轮询。核对原有命令和返回字节后，为 FLRC 编写了带时间限制的传输接口。SilverStar 的 SDIO/FatFs 记录任务可参考生产/消费分工，当前目标采用 SPI NOR。未发现可直接匹配本版 ICM-42688-P 的本地源文件。[通信及存储复用审查](services.md)

### 功能状态

| 范围 | 软件已验证 | 目标状态与下一步 |
|---|---|---|
| Phase 0 工程基础 | ARM ELF/BIN、主机 CTest、ENU/FLU 数学、临时 BSP、回绕/截止时间诊断、静态内核框架 | 静态任务和 Cortex-M 寄存器路径已交叉编译；CPU、栈高水位、IWDG 和故障记录待实物验证 |
| Phase 1 基础飞控 | 寄存器/FIFO/DMA Mock、自检流程、六面校准、陀螺对准、Mahony、ACRO/ANGLE、串级 PID、PWM 模型、状态机和姿态 SIL | 需确定 ICM 和电机接线、安装方向、控制频率、传感器自检门限、真实 PWM/BREAK，以及实际机体的控制增益 |
| Phase 2 通信/记录 | FLRC 芯片命令、整帧与流式协议、门控命令、参数双槽、NOR、日志 v1/v2 回放、下载与 CSV、失联停机 | GFSK/LoRa、板级 USB CDC/UART、射频绑定/校时、实际收发与日志吞吐待开发或验证 |
| 双无传感器测速 | 四路 BEMF/纹波/融合/限时模型、采样块与过载处理、速度/实验电流 PI、平滑回退、持续堵转/负载检测、稳态 R/Ke 辨识、ADC 导出和 FFT | 触发/DMA 绑定、电流环带宽、每转纹波数和谐波、噪声置信度、保护门限与实物测速误差待标定 |
| 可选观测 | 带时间、坐标、方差、有效位的外部观测接口 | BMP390、MMC5983MA、PMW3901、VL53L1X、外部视觉、GNSS 的实物驱动与融合待开发 |
| Phase 3 其余与 Phase 4/5 | 电压/电流输入、基本欠压判断、动力系统台架模型 | OSD/图传控制、容量/内阻和下陷模型、完整 INS/ESKF、定高/位置、轨迹与高级控制待开发 |

### 已知限制与后续顺序

1. 未分配的板型保持 HSI16 和输出锁定。尚无目标板、示波器记录或带参考转速的实测数据。硬件确定后先核实电源、采样、关断、IRQ 优先级与 DMA 内存可达性。
2. 目前安全系统在严重欠压或失联时选择停机。需要独立有效高度和可信姿态后，才可开发并验证受控降落。严重欠压阈值、堵转阈值和 RC 时限均需实际系统确认。
3. 电机的每圈纹波数默认未知。当前软件用保守融合及有锚点的短时机械预测。尚无电机 EKF、运行中自动辨识或强制插入测量窗口。每个电机的模型、PLL/滤波与 ADC 标定可通过配置结构更换；当前远程参数表只覆盖 RC 超时和日志设置。
4. 先用拆桨台架建立每台电机的量程、续流衰减、Ke 与纹波基频数据集，再比较识别延迟和失锁行为。高速数据由短片段工具处理。测量 G474 控制和测速双负载后，决定继续使用 C 代码还是替换个别滤波核。
5. 真实飞行、ESKF、气压/光流/ToF/视觉定位与高级控制按传感器可用性分阶段验收。仅靠 IMU 和气压计不能维持长期水平定位。
