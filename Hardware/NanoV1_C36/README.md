# Nano V1 C36 四层缩板

2026-12-13。嘉立创 EDA 专业版本地工程选 **NanoV1_C36_TD2**。旧的 4L 为 250 个泪滴版，TD 为 657 个泪滴的中间版。无后缀的本地 NanoV1_C36 是首轮检查副本，存在 RF_RST 间距及通道 ID 问题。仓库中的[可移植工程](NanoV1_C36.epro2)已包含修正，与本地导入的 TD2 归档一致。用“导入专业版 → 导入文档”打开，保留自建符号和封装，取消自动关联封装及 3D 模型。

**工程样板，尚未放行打样或满功率飞行。** 首要限制是整机 PH2.0 的 2 A 额定电流。实心针要求仍需供应商确认。板上没有另设大电流电池焊盘，也未加入 XT30。

![C36 器件与四层走线预览](NanoV1_C36.png)

## 与 R1 的差异

- 板框从 38 × 38 mm 缩到 36 × 36 mm，按矩形面积减少 148 mm²，约 10.25%。圆角 R2、目标板厚 0.8 mm、30.5 × 30.5 mm 孔距、4 个 Ø2.2 mm 非金属化孔不变。每个孔中心到直板边 2.75 mm，半径 2.45 mm 禁铜区外仅余 0.30 mm。保持该孔距和禁铜区时，35.4 mm 是两者相切的理论边长，还没计入加工余量。
- 移动电池座、电机座、两排调试针、辅助串口及图传焊盘，重布铜线及过孔。顶层信号、功率和地，L2 地，L3 电池及部分信号，底层信号及地。背面保留 E28 模组。实际层叠、介质和铜厚须按板厂复核。
- 对比 [R1 位号表](../NanoV1_R1/BOM.csv)，111 个位号中仅 J10 的编号顺序发生改变。主控网络、IMU 位置和安装角度保留。沿用 [R1 引脚表](../NanoV1_R1/mcu.md)和 [Zephyr 台架](../../Docs/zephyr.md)。本次未改固件或新增板级驱动，C36 尚未上电。

## 插头和采购

原点为板中心，顶视机头向上，+X 向右、+Y 向前。按下表的脚号接线。

| 接口 | 顺序 | 候选和限制 |
|---|---|---|
| J10 外接保护板 1S | **1 GND，2 BAT_RAW** | [JST S2B-PH-K-S(LF)(SN) · C173752](https://www.lcsc.com/product-detail/C173752.html)，卧式 PH2.0，开口朝板后，顶视左负右正。与 SwiftThrust 的 PWR_IN1 实物方向一致，不能沿用 R1 的脚号 |
| J11–J14 | 1 电机正端，2 低侧开关节点 | [Molex 53047-0210 · C114130](https://www.lcsc.com/product-detail/C114130.html)，1.25 mm 直插，依次左前、右前、右后、左后。配套锁扣、端子额定值和实物极性须单独核对 |
| J1 SWD | 3V3、SWDIO、GND、SWCLK、NRST | [C124379](https://www.lcsc.com/product-detail/C124379.html)，2.54 mm 直排，3V3 仅给调试器作参考 |
| J2 USART3 | GND、TX、RX | [C124376](https://www.lcsc.com/product-detail/C124376.html)，2.54 mm 直排，3.3 V 逻辑 |
| J3 / J4 / J100 | GND、D−、D+ / GND、3V3、TX、RX / FPV_1S、GND | USB FS 无供电、USART1 扩展、受控图传电源。三组均为板上焊盘，不计作外购件 |

按 [JST PH 图纸](https://www.jst-mfg.com/product/pdf/eng/ePH.pdf)核对侧插座，两个孔中心坐标为 (−1, −12.4) 和 (+1, −12.4) mm。目标成品孔 Ø0.75 mm，核对 0.70～0.80 mm 成品孔范围。外壳名义伸出板边 0.65 mm。电池侧参考 [PHR-2](https://www.lcsc.com/product-detail/C157955.html) 和 [SPH-002T-P0.5S](https://www.lcsc.com/product-detail/C111515.html)。实物上电前须独立确认极性，电池线束可能反序。

**只接受实心针，拒绝卷针或折叠针。** 当前公开资料可确认镀锡铜合金插针和 2 A 额定值，未明确写出实心截面。C173752 待供应商书面确认或样件截面核实。实心针不提升整套插接件的额定值。[0716 候选](../NanoV1_R1/propulsion.md)按每台 1 A 估算，四台合计 4 A，另有飞控和图传。不得据此批准四机满载。需在连接器、线束和保护板共同允许的范围内验证压降、温升和保护动作。

[逐位 BOM](BOM.csv)供核对网络和装配方向。[立创汇总 BOM](LCSC_BOM.csv)按 40 种外购件归组，含 108 个位号。38 种、106 个位号有立创候选编号。链接用于查料，不代表大陆现货、可贴片或完成封装认证。U13 仍为 INA4181A2IPWR，U103 仍为 E28-2G4M12SX，均未核实相应立创编号。A1、A4 的增益和 E28 的 S 版尺寸均不适合直接替换。R20、R30、R40、R50 选用 [WSLP1206 20 mΩ 候选](https://www.vishay.com/docs/30122/wslp.pdf#page=2)，推荐焊盘 1.65 × 1.93 mm、间隔 1.80 mm 与板图一致。其 1 W 额定值仍受散热条件限制。

## TD2 复核 · 2026-12-13

原版只按中心点匹配部分出线。TD2 按焊盘和过孔边缘检查，保留 250 个原泪滴，另加 407 个双侧过渡和 59 个单侧过渡。顶层 416 个、L3 56 个、底层 244 个。与原归档比较，原理图、PCB 元件、走线、过孔、板框、网络、禁布与铺铜轮廓未变。铜区缓存已重建。原生重铺可能与归档缓存存在细微差异。

[逐点表](junctions.csv)按图层、网络、端点、中心坐标、走线 ID 记录处理结果。bilateral 和 one_side 表示带双侧、单侧泪滴。MaxExitDistance_mm 为线段两端至该铜面的最大外部距离。147 个没有单独泪滴的宽度候选中，134 个在铜内或仅外露约 0.05 mm 以内，标为 short_or_internal。其余 13 个标为 restricted，保留原铜。

- 8 个 VBAT 孔为 Ø0.50 mm 配 0.48 mm 线，居中时每边仅约 0.01 mm 余量。
- D11.2、D13.2 的 0.14 mm 采样线在 0.66 mm 的同网主线中。C109.2、C105.1 附近仅外露约 0.065 和 0.075 mm。
- U101.6 的 BARO_CS 从焊盘角部斜出，当前形状没有合适的扩展边。下次重布优先改正向出线。
- 复查发现 USB_DM、USB_DP 平面中心线长度分别约 7.425、10.008 mm，相差约 2.583 mm。该数值不计跨层孔、焊盘和封装，尚未做阻抗和信号完整性验证。

回读对 716 对端点、网络及层号做版本指纹检查。修改布局后应先审核逐点增减再更新基准。PCB DRC 正常仍须核对下列制造与载流条件。

## 检查结果和限制

1. [归档回读](verification.json)检查 5 张图纸、111 个位号、358 个焊盘、11 个明确空脚和 71 个命名网络。947 段线、211 个过孔、4 个铜区、716 个泪滴。异网间距检查按 0.1524 mm，最小焊盘到走线间距 0.155 mm。归档铜区缓存与原生重铺分别检查，几何细节可能不同。
2. 在嘉立创 EDA 专业版 3.2.149.88089769 中打开 TD2，重铺、保存并运行 PCB DRC，报告 0 项。原理图未变，沿用上版检查结果， 0 致命、0 错误、4 条器件属性与供应商编号不匹配警告。仍须逐项核对自建库、厂商料号、焊盘方向和钢网。未用自动标准化替换封装。
3. 最小走线宽度 0.14 mm，过孔最小外径 0.45 mm、孔径 0.20 mm。U1.49 裸焊盘下有 4 个接地孔，需确认填孔盖镀、整平与钢网分窗。J10 至总分流主线 1.38 mm，单机正端 0.78 mm、开关主线 0.66 mm。以上仅为几何值。五个分流器均未实现完整独立 Kelvin 取样，须验证串扰、铜阻误差、放大器及 ADC 时序。USB 未按受控阻抗差分对验收。
4. [FreeCAD 静态检查](fit_results.json)以 [X82、X72](../Airframe/README.md) 现有机架实体、C36 板和器件包络进行，每款 995 组检查均未发现体积重叠。调试时按拆下护圈、USB 取下图传盖的条件检查。未替换原机架文件中的 R1 展示模型。未覆盖线束动态弯折、插拔过程、桨挠度、打印公差或实物装配。

在仓库根目录运行下列命令。本次使用 Python 3.14、Shapely 2.2 及 FreeCADCmd 1.1.3。机械检查需要本机已有的 FCStd，换目录时修改传入路径。

```powershell
python -B Hardware/NanoV1_C36/Checks/roundtrip.py
Push-Location Hardware/Airframe
try {
    [void][IO.Directory]::CreateDirectory("$PWD\build")
    "exec(compile(open('../NanoV1_C36/Checks/fit.py',encoding='utf-8-sig').read(),'fit.py','exec'));run('D:/3D_model/NanoV1_X');quit()" |
        & FreeCADCmd -c -u "$PWD\build\userC36.cfg" -s "$PWD\build\sysC36.cfg" *> build/fitC36.log
    if ($LASTEXITCODE -ne 0 -or !(Select-String -LiteralPath build/fitC36.log -SimpleMatch 'C36_FIT_OK' -Quiet)) {
        throw 'See build/fitC36.log'
    }
} finally { Pop-Location }
```
