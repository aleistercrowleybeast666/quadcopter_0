# C36 的 IMU 和射频选择

本版保留 ICM-42688-P 和 E28-2G4M12SX。以下比较用于下一版决策，未替换器件。标称数据取自 [TDK 数据手册](https://invensense.tdk.com/wp-content/uploads/2020/04/ds-000347_icm-42688-p-datasheet.pdf)、[TDK 封装信息](https://product.tdk.com/en/search/sensor/mortion-inertial/imu/info?part_no=ICM-42688-P)、[Bosch 产品页](https://www.bosch-sensortec.com/en/products/motion-sensors/imus/bmi088)及 [BMI088 数据手册](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bmi088-ds001.pdf)。

| 项目 | [ICM-42688-P · C1850418](https://www.lcsc.com/product-detail/C1850418.html) | [BMI088 · C194919](https://www.lcsc.com/product-detail/C194919.html) |
|---|---|---|
| 封装平面 | 2.5 × 3 mm | 3 × 4.5 mm |
| 标称陀螺噪声密度 | 2.8 mdps/√Hz | 14 mdps/√Hz |
| 标称加速度噪声密度 | 70 μg/√Hz | 175 μg/√Hz |
| 最大量程 | ±16 g、±2000 °/s | ±24 g、±2000 °/s |
| 六轴工作电流参考 | 低噪声模式 0.88 mA | 全功能工作 5.15 mA |
| 2 kHz 数据 | 加速度和陀螺均有原生 2 kHz 档 | 陀螺可到 2 kHz，加速度原生最高 1.6 kHz |
| SPI | 一个片选，可连续读取两组数据 | 加速度和陀螺各有片选，需要协调时间和同步 |

各家测量条件不同，噪声密度不能直接换算为上机姿态误差。[当前 Zephyr 台架](zephyr.md)采用 PA15 片选、PC14 数据就绪和仓库内驱动，配置为 1 kHz。ICM 能沿用这条采集链路。2 kHz DMA 尚待验证。若换 BMI088，需改板、重新分配片选和中断、核对加速度与陀螺的有效采样时间。Zephyr 的 [BMI08x 陀螺绑定](https://docs.zephyrproject.org/latest/build/dts/api/bindings/sensor/bosch%2Cbmi08x-gyro-spi.html)和[加速度绑定](https://docs.zephyrproject.org/latest/build/dts/api/bindings/sensor/bosch%2Cbmi08x-accel-spi.html)分别定义同步配置。

BMI088 的价值在强振动环境和较大的加速度量程。先记录 ICM 在静置和受控振动下的原始数据、饱和样本比例、零偏变化、共振峰和读取延迟。如果 ±16 g 经常削顶，或隔振与滤波后仍有明显偏移，再用相同安装位置、温度、带宽和振动条件比较 BMI088。尚无本机振动实测。

## 直接用 SX1281

[亿佰特 E28-2G4M12SX](https://www.cdebyte.com/products/E28-2G4M12SX/2)已采用 SX1281，含 52 MHz 时钟，支持 FLRC、GFSK 和 LoRa。模组[规格书](https://www.ebyte.com/Uploadfiles/Files/2023-7-12/20237121022567349.pdf#page=5)列出的 SX 版外形为 17.8 × 15 mm，使用 IPEX。C36 包含焊盘的包络为 17.8 × 16.4 mm。

- [Semtech SX1281](https://www.semtech.com/products/wireless-rf/lora-connect/sx1281) 的[立创候选 C2151551](https://www.lcsc.com/product-detail/C2151551.html)为 4 × 4 mm QFN。直接布芯片能把外围件分散到可用空间，调整天线出口，有减重和批量降本潜力。模组本体面积 267 mm² 与芯片 16 mm² 的差值不能当作主板可缩面积。
- 需要自己完成时钟、供电去耦、射频匹配、滤波和天线连接，结合实际四层叠板计算 50 Ω 馈线，检查回流与电机噪声。还要验证天线匹配、发射频谱、接收灵敏度和不同电源负载下的丢包率。小批量调试、测试仪器和改板成本可能高于节约的料钱。
- 两种方案的基带相同，换成芯片本身不会降低空口时延。SPI、BUSY、DIO1、复位和上层协议设计可复用，时钟启动、电源模式和射频前端需重新验证。当前优先用模组测 FLRC 时延与稳定性。要明显突破 36 mm 板宽，还需重新规划孔距、连接器和机架。
