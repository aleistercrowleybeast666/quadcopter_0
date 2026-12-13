# R1 电机、电池与线束选型

**结论**　0716 配 45 mm 桨有尺寸相符的候选。J10 的 2 A 额定值低于四路电机各取额定电流时的合计 4 A，J11–J14 每触点额定值也恰等于单机额定电流。现有插座和电池组合不能确认为可全功率飞行。以下为资料核对和估算，未采购、通电或试飞。

## 电机与桨

| 候选 | 数量 | 已核对的规格 | 待确认 |
|---|---:|---|---|
| [Bitcraze 316030060](https://www.bitcraze.io/documentation/hardware/motor_7mm/motor_7mm-datasheet.pdf) | 4 | 7 × 16 mm 有刷空心杯，轴径 0.8 mm，轴伸 3.5 mm，线长 32 mm。每只 2.7 g，额定 4.2 V、1 A，14 000 rpm/V。[原厂连接器说明](https://store.bitcraze.io/collections/spare-parts-crazyflie-2-0/products/7-mm-dc-motor)列有 PicoBlade 两针。 | 端子极性、两种旋向下的电刷寿命、启动和堵转电流、实际线长及安装干涉。 |
| [Bitcraze 110990162](https://www.bitcraze.io/documentation/hardware/propellers/propellers-datasheet.pdf) | 2 CW + 2 CCW | 直径 45 mm，适配 0.8 mm 轴。 | 压配保持力、桨盘间隙、实际负载电流和推力。 |
| J11–J14 [Molex 53047-0210](https://www.molex.com/en-us/products/part-detail/0530470210) | 4 | 直插 1.25 mm PicoBlade，单触点最大 1 A。按[原厂机械图](https://www.molex.com/content/dam/molex/molex-dot-com/products/automated/en-us/salesdrawingpdf/530/53047/530470810_sd.pdf)，推荐板厚 0.8 mm，成品孔径 0.50 ± 0.05 mm。 | 两针为串联去回路径，端子容量不可相加。复核板厚、针脚突出长度、绝缘、线束载流与温升。 |

与 [电源说明](power.md) 对照，电机正端来自单机高侧分流，回线接开关节点，不能接固定 GND。若四个插座均按 1 脚正、2 脚开关连接，同一线序的四个相同电机不会自动形成相邻反转。订线前逐路核对最终网表，配合厂家允许的转向和线序，使对角同向、相邻反向。通过拆桨检查后再确认混控符号与桨型。

## 1S 输入

J10 采用 [Ckmtw W-2001R02P-W000，C155876](https://www.lcsc.com/product-detail/C155876.html) 弯插 PH 2.0 mm，1 脚 BAT_RAW，2 脚 GND，额定 2 A。线序和尺寸参考同机只读工程 `SwiftThrust-Controller-2026-12-02.epro2` 的 PWR_IN1。电池线成品可能同壳反极性，接入前核对配对面和正负端电压。本板没有电池反接保护与充电器。

| 成品电池包 | 供电能力与接头 | 对 R1 的判断 |
|---|---|---|
| [LiPol LP403040，430 mAh](https://www.lipolbattery.com/LiPo-Battery-Datahseet/LiPo_Battery_LP403040_3.7V_430mAh.pdf) | 3.7 V 1S，带 PCM，JST PHR-2，最大连续 430 mA，过流检测范围 2～4.5 A，延迟 8～16 ms。 | 仅作带保护板 PH 电池的规格对照。持续能力不满足动力需求，且过流切断可能导致飞控同时掉电。 |
| [Bitcraze 114993131，350 mAh](https://store.bitcraze.io/products/350mah-lipo-battery) | 3.7 V 1S，带 PCM，9.1 g，连续 15C 即 5.25 A，短时 30C 即 10.5 A。原配 Molex 51005-2P。 | 可作为高倍率保护电池的电气候选。原插头与 J10 不配，换接头仍受 J10 限制。短时持续时间及保护板动作曲线需厂家确认。 |

**放行条件**　按四机均为 1 A 且接近全占空比估算，电机支路合计约 4 A，尚未计图传和稳压器输入。实际母线电流随占空比、续流和负载变化。若保留 PH2.0，应在整机实测和降额后将其限定在可承受的工况。要覆盖四机额定负载，需同步重新选定更高载流的电池端子、线束和带保护的高倍率 1S 包，并核实单机端子在峰值与连续工况下的余量。不得用保护板的过流触发值代替持续放电额定值。

接入动力前应复核满电、低电量、温度和同时启动时的压降、限流、连接器温升、稳压器复位余量及保护板动作。先在限流条件下拆桨验证，带桨测量需另行人工确认并使用有防护的测试台。当前没有确认满足全部要求的带保护板 PH2.0 直插飞行电池。
