# Nano V1 R1 · Zephyr 传感器测试平台

**状态**　2026-12-13，已交叉编译并检查生成的设备树和 ELF，尚未烧录或在实板运行。测试目标保留同仓库的 FreeRTOS 与 PC 路径。Zephyr 端目前提供锁定输出的传感器台架、姿态实验与串口诊断。两套内核分别生成固件，不在一颗 MCU 上同时运行。

## 复现

本机现有工作区 `D:\stm32_zephyr_project` 提供 Zephyr v4.5.0、west 1.5.0、Zephyr SDK 1.0.1、arm-zephyr-eabi GCC 14.3.0 和 Python 3.12.16。工作区包含 hal_stm32、cmsis 和 cmsis_6。工程通过 [BOARD_ROOT](https://docs.zephyrproject.org/latest/hardware/porting/board_porting.html) 引入自定义板，未向外部工作区复制文件或修改 SDK。若在其他主机上构建，先激活对应 west 环境并进入其工作区，再将命令中的仓库路径改为实际路径。

在仓库根目录的新 PowerShell 会话中运行。工作区的激活脚本会切换当前目录，故先保存仓库路径。以下命令只构建和读取文件。

```powershell
$repo = (Get-Location).Path
$env:PYTHONDONTWRITEBYTECODE = '1'
. D:/stm32_zephyr_project/activate.ps1
west build --cmake -b nano_v1_r1 -d "$repo/build/zephyr-r1" "$repo/Zephyr" -- -DUSER_CACHE_DIR="$repo/build/zephyr-cache"
if ($LASTEXITCODE -ne 0) { throw 'Zephyr build failed' }
python -B "$repo/Zephyr/tests/check_board.py" "$repo/build/zephyr-r1"
if ($LASTEXITCODE -ne 0) { throw 'R1 checks failed' }
```

仅修改已有 C 源文件时可用 `cmake --build "$repo/build/zephyr-r1"` 增量构建。配置、依赖或文件清单变化后重跑上述 west 命令。实际结果在 `build/zephyr-r1/zephyr/` 下，包括 `zephyr.elf`、`zephyr.bin`、`zephyr.hex`、`zephyr.map`、`zephyr.dts` 和 `.config`。

| 实际检查 | 本次结果 |
|---|---|
| nano_v1_r1/stm32g474xx | GCC 交叉编译和链接通过，应用层启用 `-Werror -Wdouble-promotion` |
| FLASH | 41,168 B / 512 KiB，7.85% |
| RAM | 19,416 B / 128 KiB，14.81%。链接器的 SRAM0 为同址区域，不可重复计算 |
| [离线检查](../Zephyr/tests/check_board.py) | PASS。将设备树 20 个 GPIO 或复用引脚逐项比对 [U1 网表](../Hardware/NanoV1_R1/mcu.json)，检查时钟、控制台、TIM4、堆配置及 ELF 中的传感器和控制路径符号。将测试副本中的 PWM1 改为 PB5 后，脚本如期报错，指出预期 PB6 |
| 启动检查 | 从 ELF 的 `soc_early_init_hook` 反汇编确认开启 PWR 时钟并对 0x40007008 置 0x4000。仍需上板确认时序和引脚实测电平 |

上述占用仅覆盖本测试镜像。没有测量 CPU 利用率、最坏调度时延、栈余量或 ADC 吞吐量。

## 板级连接

[设备树](../Zephyr/boards/others/nano_v1_r1/nano_v1_r1.dts) 使用 G474xE 资源和 CU 封装引脚文件。板上 Y1 按 8 MHz 配置，PLL 使用 M=2、N=85、R=2，目标 170 MHz。实际晶体负载、起振和时钟裕量待确认。

| 通道 | R1 连接 | 运行方式 |
|---|---|---|
| J2 | USART3，PC10 TX / PC11 RX | 115200 8N1，3.3 V。接收日志时用 J2 的 GND、DBG_TX 接 USB 串口地和 RX，无串口解锁入口 |
| ICM-42688-P | SPI1 PB3/4/5，PA15 片选，PC14 上升沿 | 片选低有效，时钟上限 8 MHz，1 kHz 数据就绪，量程 ±16 g、±2000 °/s |
| BMP390 | SPI2 PB13/14/15，PB11 片选，PC4 中断仅声明 | 时钟上限 4 MHz，25 Hz，气压 4 倍过采样。PB10 Flash、PB12 无线片选均保持未选中 |
| 可选 J4 | USART1 仅 PA10 接收，PA9 保留 | 115200 8N1。详见[光流与测距](flow.md)。MTF-02 用独立稳压 5 V，共地，严禁把 5 V 送到 J4 的 3V3 引脚 |
| 四路电机与 J100 | PB6/7/8/9 和 PA8 | 进入 main 首先逐个设为物理低电平，任何一路配置失败则终止测试。TIM4、PWM 和图传输出路径关闭 |

复位到 GPIO 配置前仍依赖板上硬件下拉。PB8 与 BOOT0 共脚，PA15、PB3、PB4 与调试复用，保留 SWD 并关闭 SWO。当前 Zephyr STM32G4 启动代码在关闭 USB 设备驱动时调用 `LL_PWR_DisableUCPDDeadBattery()`，早于 USART1、SPI1 初始化。变更内核、USB 配置或板型时复核 [R1 主控说明](../Hardware/NanoV1_R1/mcu.md)。电机和图传无需接入本镜像。未授权烧录、驱动实体电机或上电试飞。

## 数据路径

- [测试程序](../Zephyr/src/main.c) 使用静态队列、主线程与一个静态分配的采集线程，各自栈预算 3072 B。主线程优先级 8，采集线程 2。系统堆池为 0。使用 [Zephyr 周期计数](https://docs.zephyrproject.org/latest/kernel/services/timing/clocks.html)换算单调微秒，调度节拍仅用于超时和低频等待。
- PC14 中断记录进入回调时的时间和序号。单槽队列满则记丢失，读前或读后出现更新序号则拒绝该次数据。采集线程经 [Zephyr SPI](https://docs.zephyrproject.org/latest/hardware/peripherals/spi.html) 中断完成的同步传输调用仓库的 [ICM 驱动](../Drivers/ICM42688/icm42688.c)和[姿态算法](../Modules/Navigation/attitude.c)。SPI 等待容差设为 2 ms，单次读数超过一个采样周期即失效。总线报错后停止重用本总线缓冲，需检查故障后人工复位。尚未使用 DMA 或硬件捕获，软件时间戳含中断响应延迟。
- 器件轴暂用 +X、+Y、+Z，尚未依据 PCB 角度和六面静态数据标定至 FLU。静止对准要求连续 256 个合格样本，姿态为相对航向。结果仅供台架观察，不得作为可飞姿态。时间跳变或连续 10 ms 无中断时使姿态失效并重新对准。
- 主线程通过[可独立测试的 BMP390 驱动](../Drivers/BMP390/bmp390.c)核对芯片 ID、读取 21 字节校准数据，按 [Bosch 数据手册第 5.3 和第 8 节](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bmp390-ds002.pdf)及[厂商标定系数说明](https://github.com/boschsensortec/BMP3_SensorAPI/blob/master/bmp3.c)做单精度补偿。SPI 读含一个空字节。每次配置写后暂等 5 ms，约每 15–25 ms 尝试一次读取，只查一次就绪状态。Zephyr v4.5.0 本机 `drivers/sensor/bosch/bmp388/bmp388_spi.c` 将单次读限制到 6 字节，公共初始化却一次读 21 字节，故本目标独立处理 SPI。传感器子系统关闭以避免重复配置。配置间隔、长期漂移、气流干扰、基准高度和异常恢复均待测。
- 串口 ISR 只接收带时间戳的字节，主线程解码。溢出、驱动报告错误或已有有效帧后连续 500 ms 无新合格帧时清队列并重新绑定来源。停更超过 150 ms 不显示旧观测。未建立模块时钟映射、相机姿态或杆臂补偿，不向飞行模式发布光流速度。

## 日志与下一步

J2 约每秒输出一组整数诊断。IMU 的 `n` 为成功突发读取次数，`reject` 是无效样本次数，`drop_total` 是累计边沿队列溢出次数。三者不能直接推断物理漏采率。核对 `imu` 的 [IcmResult 枚举](../Drivers/ICM42688/icm42688.h)和 `aligned`。仅在对准有效时显示放大 10000 倍的 wxyz 四元数。`worst_us` 是本统计窗成功样本从中断回调到姿态处理结束的最大耗时。它不包含外设中断入口前延迟。

`baro_n` 表示新鲜压力读取次数，`pa` 为帕，`temp_c100` 为百分之一摄氏度，过期或失败时压力置 0。光流的 `aux_n` 是完整协议帧数，`bad` 记录解析错误，`loss_total` 为累计串口错误与队列丢字节事件。看 `tof`、`flow` 状态和 `quality` 再判断距离 cm 和角运动 mrad/s。数值仅用于辨识，仍在模块坐标系。

后续先在拆桨、独立限流的台架验证供电和波形，再比较 1 kHz 中断读取与 2 kHz DMA 的抖动和最坏耗时。双测速 ADC、无线、NOR、看门狗、飞行状态机、PID 与混控尚未接入 Zephyr。建议先用同源 SIL 验证控制器，再做只记录输出的闭环回放，保持真实执行器关断。
