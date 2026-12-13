# Nano V1 R1 的动力、尺寸与模拟 FPV

R1 首先用于 Zephyr 传感器、时序和有刷电机测量实验。建议先装 **X82、0716、45 mm 桨对应的机架**，在拆桨状态完成称重和台架检查。需要更小外形时再试 X72。当前没有本机推力、电流曲线或续航数据，未验证能否悬停。两种模型的尺寸参数见 [FreeCAD 生成脚本](../Hardware/Airframe/frame.py)。

## 同类机使用的动力

下表将整机实例和可买到或曾销售的具体电机分开标注。型号相似时，绕组、轴径、线束及负载电流仍可能不同。

| 方向 | 参考组合 | 对 R1 的影响 |
|---|---|---|
| 0615 有刷 | 已停产的 [Beta65](https://betafpv.com/products/beta65-bnf-micro-whoop-quadcopter) 用 65 mm 对角轴距、17 500 KV、三叶桨和 230 mAh 1S，裸机 20.5 g。另有 [Bitcraze 316030003](https://www.bitcraze.io/documentation/hardware/motor_6mm/motor_6mm-datasheet.pdf)，Ø6 × 15 mm、Ø0.8 轴、1.7 g、12 000 KV、额定 4.2 V / 810 mA。 | 后一款与 R1 的 0716 按资料重量相减，四台约省 4 g，尚未统一线束。要换 Ø6 电机座，调整轴向支撑和桨高，重新选桨、标定。四台额定电流之和仍为 3.24 A。 |
| X82 的 0716 有刷 | [Bitcraze 316030060](https://www.bitcraze.io/documentation/hardware/motor_7mm/motor_7mm-datasheet.pdf) Ø7 × 16 mm、轴 Ø0.8 伸出 3.5 mm、2.7 g、额定 4.2 V / 1 A，配 [110990162 双向桨组](https://www.bitcraze.io/documentation/hardware/propellers/propellers-datasheet.pdf) Ø45 / 孔 Ø0.8。 | 保留四路低侧开关及电流、反电动势采样。32 mm 原线要核对实际走线路径，包含插头转弯和固定余量。 |
| X72 的 0716 有刷 | [Beta65S](https://betafpv.com/products/beta65s-bnf-micro-whoop-quadcopter) 用 [19 000 KV 0716](https://betafpv.com/products/7x16mm-19000kv-brushed-motors-2cw-2ccw)，带线每只 2.95 g，配 [HQ 31 mm 三叶桨](https://betafpv.com/products/hq-31mm-3-blade-propellers-0-8mm-shaft-4pcs)，孔 Ø0.8、总高 7.2 mm、四只 1.16 g。 | 可保留 Ø7 筒座。核对轮毂压入长度、真实扫掠高度、CW/CCW、接头匹配和各负载点推力。厂商未在上述页面给出 R1 所需电流曲线。 |
| 0720 有刷 | [BETAFPV 0720](https://betafpv.com/products/7x20mm-coreless-brushed-motors-for-beta75) 用于 75 mm 级，Ø1 轴、约 3.5 g。[Bitcraze 0720 套装](https://store.bitcraze.io/collections/spare-parts/products/4-x-7x20-mm-dc-motor-pack-for-crazyflie-2-x-thrust-upgrade) 搭配 51 mm 桨，单机 3.6 g，厂家列电流上限 2.6 A。 | 同为 Ø7，机身多 4 mm，轴径、护圈和供电要求都发生变化。两套机架都未按 51 mm 桨设计。 |
| 0702 / 0802 无刷 | [Air65 II](https://betafpv.com/products/air65-ii-brushless-whoop-quadcopter) 为 65 mm、0702、1S 四合一电调。[Mobula6](https://www.happymodel.cn/wp-content/uploads/2024/01/Mobula6-2024-1S-65mm-micro-fpv-whoop-manual.pdf) 用 0702、31 mm 三叶桨。[0802](https://betafpv.com/products/0802-brushless-motors-4pcs) 有 1S、2S 版本。 | 需四路三相电调及匹配的信号和电源接口。以 [0702SE II](https://betafpv.com/products/0702-ii-brushless-motors) 为例，用三颗 M1.4、Ø6.6 孔圆。R1 的两针有刷输出及筒座无法直接使用这套动力。 |

## 能缩到多小

正方形 X 构型，对角轴距为 D，桨径为 d。相邻电机距为 D/√2。下表只算静态桨盘，单位 mm，不含桨圈、天线、挠度和制造公差。

| 方案 | D | d | 桨尖间隙 D/√2 − d | 四桨外接正方形边长 D/√2 + d | 电机轴距 R1 板角 |
|---|---:|---:|---:|---:|---:|
| X82 | 82 | 45 | 12.98 | 102.98 | 14.96 |
| X72 | 72 | 31 | 19.91 | 81.91 | 9.96 |
| 65 mm 概念版 | 65 | 31 | 14.96 | 76.96 | 6.46 |

最后一列按 38 mm、R2、居中且边平行的 PCB 计算，距离为 D/2 − (17√2 + 2)，还要减去电机座半径。X72 比 X82 的桨盘外宽缩小约 20%，四桨总盘面积只剩约 47%。同一质量下盘载约为原来的 2.11 倍。这个面积比不能预测推力。进一步缩至 65 mm 仅再缩约 5 mm 外宽，却会挤占支架、排针、插头和桨圈空间。若以 65 mm 为目标，建议另行缩板，先评估低矮调试触点及轻量化线束。

## 先核对重量和供电

四只 X82 电机和 [350 mAh 带保护板电池](https://store.bitcraze.io/products/350mah-lipo-battery) 合计 19.9 g。电池 33 × 20 × 8 mm，9.1 g，35 mm 线含接头，原配 Molex 51005-2P 与 J10 不兼容。加 2.8 g 图传约为 22.7 g，尚缺桨、板、机架、紧固件、额外线束和光流组件。称齐整机后，用实际电压和限制电流下的四机可持续总推力除以整机重力，评估悬停及姿态调节余量。例如整机若为 40 g，水平悬停平均每台就要约 0.098 N，即 10 gf，未计调姿余量。

[Bitcraze 2015 年整机台架数据](https://www.bitcraze.io/documentation/repository/crazyflie-firmware/master/functional-areas/pwm-to-thrust/) 在 28.6 gf 时已测到 2.11 A，在 57.9 gf 时为 4.44 A。该组数据使用外部供电，不能移植成 R1 的动力曲线。R1 选用的 [J10 PH2.0](https://www.lcsc.com/product-detail/C155876.html) 额定 2 A，[J11 至 J14](https://www.molex.com/en-us/products/part-detail/0530470210) 每触点上限 1 A。即使保留 0615 也要复核全程电流。电池持续能力和保护板切断值均不能提高端子额定值。现阶段 PH2.0 只适合已经核定电流的工况。高负载测试前须重新核算供电链、保护板裕量、压降、温升和 [Kelvin 取样](../Hardware/NanoV1_R1/power.md)。带桨试验另需人工确认和防护台架。

## 用 J100 增加模拟 FPV

1. **先做独立图像链路。** [R1 电路](../Hardware/NanoV1_R1/sensors.md) 将 VBAT 经 U104 [TPS22919](https://www.ti.com/lit/ds/symlink/tps22919.pdf) 送到 J100 两个焊盘。1 脚接一体式摄像图传电源正，2 脚接地。PA8 高有效，R107 下拉。J100 电压随电池和负载变化。模拟画面从摄像头经 5.8 GHz 发射机到同频道、同制式接收机或眼镜，G474 不采集视频，SX1281 继续传遥控和遥测。
2. **按实物选电压范围。** [Eachine TX06](https://www.eachine.com/Eachine-TX06-700TVL-FOV-130-Degree-5_8Ghz-40CH-Smart-Audio-Mini-FPV-Camera-AIO-Transmitter-For-RC-Dr-p-1418.html) 支持 3.3–5.5 V、25 mW、PAL/NTSC。官网同时列有工作电流 280 mA 与输入电流 40 mA，先按至少 280 mA 预留并实测峰值。[经销商规格](https://ph.banggood.com/Eachine-TX06-5_8GHz-48CH-AIO-FPV-Camera-VTX,700TVL,120-FOV,25mW,SmartAudio,Pit-Mode,OSD,3_3-5_5V,2_8g,NTSC-or-PAL-for-Tiny-Whoop-Toothpick-Drone-p-1413572.html) 给出板面 14 × 13.8 mm、天线长 35 mm、直径 4.2 mm、模块 2.8 g。不同版本通道数有出入，镜头深度、板间距和天线位置需按实物复测。若 J100 低于 3.3 V，图像可能中断。另一候选 [BETAFPV T01](https://betafpv.com/products/t01-aio-camera-25mw-5-8g) 标称 2.5–5.5 V，在 3–5 V 下 220–400 mA，需重核安装。仅支持 [5 V 的 M01 V2.1](https://betafpv.com/products/m01-aio-camera-5-8g-vtx) 需要独立稳压。
3. **Zephyr 只负责任务控制。** 建议 PA8 初始化保持低，拆桨、人工确认、[先接好天线](https://betafpv.com/collections/components/products/matrix-1s-5in1-ii-brushless-flight-controller) 后单独验证上电和关断。记录接通前后总电流、J100 最低电压、3V3 纹波、IMU 丢帧、遥控丢包及图像条纹。供电异常告警和控制任务分离，避免短时压降导致反复复位或飞行中意外黑屏。当前未做实物接电及射频验证。
4. **后续再接 OSD。** R1 没有视频进出和 OSD 芯片。首版用图传本机按钮设置频道，J4 USART1 留给光流测距。[SmartAudio](https://www.team-blacksheep.com/media/files/tbs_smartaudio_rev09.pdf) 通过单线半双工 UART 设置发射参数，不能直接生成飞控字幕。叠加电压、模式或告警时，选有独立视频引出的摄像头与发射机，或可断开视频回路的 AIO。链路为摄像头 CVBS → 模拟 OSD → VTX。下一版可评估 AT7456E 类器件，预留独立片选、SPI、时钟及视频走线，按所选芯片复核电源、逻辑电平和终端匹配。[MAX7456](https://www.analog.com/en/products/MAX7456.html) 已停产，仅供了解该架构。以上属于扩展方案。

**另验视场。** TX06 标称水平画角 110°，宽角镜头可能拍到左右前护圈。装配后先在拆桨状态用方格板核对画面遮挡、前方视线和俯仰角。镜头前移时同步复查排针插拔、天线和桨盘间隙。摄像机和下视光流的视场应分别检查。
