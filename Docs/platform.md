# G474 临时目标与实时调度

本文记录 FreeRTOS 回归目标。使用 R1 板级定义的 Zephyr 应用见 [Zephyr 传感器台架](zephyr.md)，两者的时钟、内存布局与线程配置不同。

## 启动、时钟与存储

目标为 STM32G474CE 裸机 ELF。ST 启动表设置 MSP，执行 SystemInit、复制 .data、清零 .bss，随后进入 main。启动使用复位后的内部 HSI16，运行时检查 HCLK。工程没有晶振及稳压档位假设。170 MHz 是后续板级时钟树的设计目标。Flash 容量为 512 KiB，普通 SRAM 为 96 KiB，单列的 CCM SRAM 为 32 KiB。链接器在普通 SRAM 预算中预留 2048 B 的中断栈并检查段溢出。当前 CCM 占用为零。DMA 缓冲的地址可达性、对齐和总线竞争应在实际 DMA 配置下复核。[ST 器件资料](https://www.st.com/resource/en/datasheet/stm32g474ce.pdf)

```powershell
cmake -S . -B build/arm -G Ninja --toolchain cmake/arm-gcc.cmake -DCMAKE_BUILD_TYPE=MinSizeRel
cmake --build build/arm
arm-none-eabi-size build/arm/nano_v1.elf
arm-none-eabi-readelf -lW build/arm/nano_v1.elf
```

链接输出包括 nano_v1.elf、nano_v1.bin、nano_v1.map 和各内存区用量。Flash 的分区用量含 .data 的装载副本，普通 SRAM 的分区用量含 .data、.bss、.noinit、任务栈及中断栈预留。基于映像的数字无法推出运行时 CPU 或栈余量。默认构建没有下载或复位调试器的动作。确认实板型号、供电、时钟和引脚后，可以人工通过 SWD 在 0x08000000 加载对应的 .bin 或直接指定 ELF 进行烧录和回读核验。

## 可复用代码

| 依赖 | 实际来源 | 本项目使用范围 |
|---|---|---|
| FreeRTOS-Kernel V11.3.0 | 本机 D:/stm32_project/SS_0_5_TEST_FINAL/Flight_Controller/ThirdParty/FreeRTOS-Kernel | MIT，保留 LICENSE.md。使用 tasks、list、queue、公共头文件及 GCC/ARM_CM4F 端口。应用静态分配，编译关闭动态分配和软件定时器 |
| CMSIS Core(M) 5.6 头文件 | 同一 Flight_Controller/Drivers/CMSIS | Apache-2.0，保留 LICENSE.txt。使用 Cortex-M4 核心、GCC 内建函数和 MPU 头文件 |
| STM32G4 Device v1.2.5 | STMicroelectronics 官方组件，同版本固定标签 | Apache-2.0，保留 License.md。使用 G474 设备定义、system 文件和 GCC 启动向量表。[官方源代码](https://github.com/STMicroelectronics/cmsis-device-g4/tree/v1.2.5) |

这些文件均已复制入库，后续构建无需访问相邻工程或网络。原工程的 F4 时钟、引脚、中断和任务配置不适用于当前无引脚板，因此本工程提供 G474 专用配置和链接脚本。

## 任务、队列与时间

| 执行上下文 | 优先级、触发 | 行为 |
|---|---|---|
| 板级采样完成中断 | 将来使用 NVIC 数字优先级 5～15；本板未分配 | 校验具体中断源，确认一份完整控制样本已发布，再调用 Platform_NotifyControlFromIsr，传入采样时刻。长度 1 的静态覆盖队列保存最新事件。直接任务通知唤醒控制线程 |
| control | 任务优先级 4，样本通知 | 记录处理开始时刻、调用应用控制周期，统计执行时长、排队时延、样本间隔抖动、采样至完成的超期、被覆盖事件数。目标 1 kHz，控制链不以 RTOS Tick 定时 |
| health | 任务优先级 3，默认 100 Hz | 按板级频率运行独立输出禁能检查和看门狗心跳判断。每秒查询任务栈高水位、累计任务周期以及区间 CPU 忙碌率 |
| adc | 任务优先级 2，已封存的 ADC 数据块就绪 | 板级 ADC 标定有效时创建。处理四电机数据、发布测量快照；控制线程只尝试读取最新值，无阻塞等待 |
| log | 任务优先级 1，已打开写会话时创建 | 独占后端、消费日志环；每轮最多 4 次 DrainOne。环空时睡眠 4 ms，写满本轮预算后至少让出 1 Tick |
| idle | 优先级 0 | 内核静态创建，暂时不开启 tickless 和低功耗睡眠 |

频率与安全超时读取 BSP/Board 板级配置。区分 2 kHz IMU、1 kHz 控制样本和 250 Hz 姿态外环；将来由实际采集驱动提供稳定、已降采样的控制样本。RTOS Tick 为 1 kHz，用于低频周期、内核计时。异常紧急停机 IRQ 如需使用比 5 更高的硬件优先级，必须独立关断输出；该优先级范围内不调用 FreeRTOS API。不可在 DMA 缓冲仍可能覆盖时唤醒控制任务读取原指针。

DWT CYCCNT 经短 PRIMASK 临界区扩展为 64 位周期计数，应用取同一单调时基的微秒值。每次采样间隔必须短于一个 32 位回绕周期（HSI16 下约 268.4 秒）。正常健康调度和任务切换都会推进计数。调试暂停、深睡眠、切换主频均需重新评估时基；当前临时目标不进行这些操作。Deadline 统计包括调度等待。任务耗时包含抢占，FreeRTOS 运行时间统计将中断时间归入被打断的任务，区间忙碌率是估算。

## 电机 ADC 数据块的所有权和预算

实板启动代码将板级 BoardConfig 及经过校验的实测 MotorProfile 传给 Platform_StartScheduler(board, calibration, log_backend)。电机 worker 在调度器启动前把标定复制进私有存储，检查板级标定位、各路电流转换增益、采样频率和每块点数，运行中保持该快照固定。数据可来自该板型的只读配置或启动时校验过的持久化存储。临时启动入口显式传 BOARD_UNASSIGNED、NULL、NULL；既无 ADC 任务或队列，也无触发源、有效快照及模拟唤醒。控制入口得到 NULL，静态 RAM 仍在链接期计入预算。实板还需适配定时器同步与实际 DMA。

1. 单一板级生产者用 MotorWorker_Acquire 获取带代号的独占槽，最多 100 个触发序列。槽满则返回 BUSY 并累计丢块。板级驱动把 ADC 码和同一时序的元数据整理到 lease.frames；具体 DMA 原始交错缓冲、通道顺序与归一化步骤取决于 ADC 序列。高频 IRQ 不做逐点估计或整块复制。
2. DMA 完成并停止对该槽的写入后，由核验过中断源的 FreeRTOS 安全优先级中断调用 MotorWorker_SubmitFromIsr。提供首点微秒时刻、PWM 周期号、相位和块内保持的四路 duty；占空比变化时拆块。队列只传 1 字节槽编号，提交后生产者放弃写权。DMA 出错时停止传输并调用 MotorWorker_AbortFromIsr，计错并释放写入槽。
3. worker 独占读取该槽并调用 MotorSampler_ProcessBlock。计算期间允许控制与健康任务抢占。完成时在短临界区发布完整快照、释放槽。槽代号和状态拦截重复提交、过时租约及读写冲突。队列拥堵不覆盖消费者正在读的原始码。采样序列间断由估计器清除历史，输出带原始测量时刻；消费端根据自己的反馈有效期判断。
4. 健康快照包含池满次数、DMA 错误、无效块、序列间断、排队延迟峰值、处理 DWT 周期峰值、工作任务栈高水位/累计周期，以及从入队到计算结束超过该块采样时长的次数。100 kS/s、100 帧的期限为 1 ms。HSI16 每毫秒仅有 16,000 个周期；将来 170 MHz 档为 170,000 个周期。这是总周期预算，需扣除控制、IRQ 和其它任务。接板后应实测连续数据下的最大时延、丢块率以及 CPU 余量，再决定启用的估计器和运行频率。

GCC Cortex-M4F hard-float 的当前 ELF 符号表中，三槽池占 8,568 B（含每槽 100 个 28 B 的 MotorCaptureSample、描述符、状态及填充），工作任务栈 2,560 B，MotorSampler 状态 1,176 B，MotorProfile 1,156 B，发布快照 192 B。控制任务和健康任务栈分别为 3,072 与 1,536 B。这些分项已包含在总 RAM 占用里。板级额外 ADC 原始 DMA 中转缓冲应单独预算。主机所有权测试覆盖池满、错误长度、读者完成前禁止重用、重复发布、取消及过时代号。

## 日志写会话

板级初始化完成 W25Q 探测并成功执行 NorStorage_OpenLogWrite 后，将 `LogWorkerBackend backend = {NorStorage_WriteLog, &store}` 传给启动入口的第三个参数。也可传入其他支持固定偏移、幂等重试的已打开后端。上下文须在整个会话内有效，并由低优先级 I/O 层独占。控制线程只向单生产者环提交记录。板级绑定应让采样使用独立总线，或通过异步事务仲裁，避免控制任务等待日志 SPI 锁；日志写回调在所有临界区之外执行。

工作任务预留 384 个栈字（1536 B）。写入失败时保留同一尾记录与偏移，50 ms 后重试。存满或无效会话会挂起消费，等待下次启动打开新会话。环满时生产者直接计数丢弃。健康快照发布成功写次数（含文件头）、I/O 失败数、生产者累计丢弃数、最近结果、停写状态、任务栈水位及运行周期。未传后端时直接跳过任务创建。台架仍需验证单次写入时长和其它外设同时传输时的总线仲裁。

## 复位与健康信息

启动读取并清除 RCC CSR 复位标志。HardFault、栈溢出和断言失败会尝试把原因、异常向量、CFSR/HFSR、MMFAR/BFAR 及 MSP/PSP 保存在 .noinit，然后请求复位。地址寄存器须结合 CFSR 对应有效位解释。记录在暖复位后可被健康任务读取，掉电或欠压复位会清除有效标记。因严重总线或栈故障而无法完成记录时，依靠 IWDG 复位。每次启动均重新走锁定入口。

IWDG 以 LSI 和 32 分频、RLR=499 工作，32 kHz 标称时钟下约 0.5 s。启动轮询寄存器更新有 DWT 超时保护。初始化后只有 health 喂狗。板级未提供 IMU 时系统维持锁定且允许监护运行；收到首个采样后若控制心跳失效则停止喂狗。控制线程若占满 CPU，低优先级监护同样无法喂狗。在电机活动期间，应用层监护可独立锁存过期输出，实际硬件关断仍需板级 break 或相应使能电路。

Platform_ReadHealth 可由任务读取时戳、复位信息、历史故障和运行统计；当前也可根据 ELF 的 latest_health 符号在调试器查看。没有实际传感器中断、实时 PWM 或 DMA 绑定。本机已验证交叉编译及时间戳回绕、时延、抖动与超期统计的软件单元测试。上板仍需验证复位源、独立看门狗超时、HardFault 保留、栈和 CPU 最坏余量、DMA 丢失/错误回调及中断优先级。
