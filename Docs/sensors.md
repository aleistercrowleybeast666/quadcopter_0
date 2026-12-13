# 传感器与采集接口

采集端将已标记本机采样时刻的直接读数传给 FlightApp_ConvertImu，再可用 ImuFilter_Update 将完整均匀采样窗口取均值。例如 2 kHz 输入以两点合并到 1 kHz，发布窗口中心时刻，保存约 250 µs 的已知延迟。超出采样间隔容差或无效读数会丢弃未完成窗口。芯片数字低通带宽需与降采样后的带宽匹配。

ICM-42688-P 驱动依赖一个限时 SPI 事务接口。启动顺序为读取 WHO_AM_I、软复位、等待复位、设置 ODR/量程/数字滤波与 DRDY、进入低噪声模式、等待稳定。支持 1/2 kHz，陀螺仪和加速度计使用相同 ODR；全量程编码与低通带宽通过 IcmConfig 选择。安装轴重排必须是行列式为 +1 的有符号置换，额外的细安装校准可在 ImuCalibration 中提供。两个配置的合成旋转应与实物一致。[TDK ICM-42688-P，DS-000347](https://product.tdk.com/system/files/dam/doc/product/sensor/mortion-inertial/imu/data_sheet/ds-000347-icm-42688-p-v1.6.pdf)

DRDY 时记录统一系统时钟下的边沿。Icm_BeginAcquisition 交给 DMA 单次读取 14 字节大端突发数据，Icm_FinishAcquisition 轮询非阻塞完成状态，过期或错误中止传输并记数。并发边沿不复用正在传输的缓冲。按量程换算 rad/s、m/s² 和温度。直接寄存器样本的采样与处理时刻分别保留。

可选 FIFO 读取识别 16 字节、加速度与陀螺双通道、包含 ODR 时间戳的包。标志变化、未准备好、无效原始码均返回可区分的结果。FIFO 时标保持在芯片时钟域；进入姿态计算前需建立实际设备时基到统一时间的映射。FlightApp_ConvertImu 拒绝未映射数据。总线故障后由采集所有者静止 DMA、做板级恢复，再重新初始化。上板还需核对 FIFO 溢出/丢包计数、突发背压和时钟漂移。

Icm_StartSelfTest 与 Icm_StepSelfTest 执行静止基线、六轴激励、稳定等待、响应测量、逐轴限值检查与退出。自检期间禁用正常采样，结束后要求重新软复位。每个轴的响应上下限及稳定时间必须从适用的器件测试流程和量程取得；仓库的 Mock 数值只用于覆盖软件分支。实物出厂修调数据、执行条件与最终合格判据待核验。

基础姿态对准和六面校准已在 PC 验证。[Zephyr R1](zephyr.md) 通过中断通知和 SPI 突发读取 ICM，另用 [BMP390 驱动](../Drivers/BMP390/bmp390.c)读取温压，并接收可选 [MTF-02 光流测距](flow.md)。温度补偿、压力补偿和光流帧已做合成测试，未在硬件测量。气压高度与飞行融合尚未接入。

板上另有四路电流、四路开关节点、电池电压和总电流。尚未在 Zephyr 绑定这些 ADC。MMC5983MA、单独的 PMW3901、VL53L1X、外部视觉及 GNSS 均未装入 R1，现有 `Modules/Sensors/observation.h` 仅提供统一量测接口。电机和线束可能干扰磁航向，先保留相对航向。水平位置长期保持需要独立水平观测。
