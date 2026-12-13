# 传感器、通信与外接图传

[器件与引脚](sensors.json) 按封装顶视图编号，坐标单位 mm，向右为 +X，向上为 +Y。背面安装需在放置时镜像一次。下列内容取自厂商资料及本版设计选择，尚未做样板验证。

| 器件 | 接口与供电 | 复核重点 |
|---|---|---|
| U100 [TDK ICM-42688-P](https://product.tdk.com.cn/system/files/dam/doc/product/sensor/mortion-inertial/imu/data_sheet/ds-000347-icm-42688-p-v1.6.pdf#page=20) | 专用 SPI1，INT1 为 IMU_DRDY，R100 上拉 CS。5 脚 VDDIO 用 C100 10 nF，8 脚 VDD 用 C101 100 nF 和 C102 2.2 µF，均采用 3V3 与 X7R。 | 7 脚必须接地，2、3、10、11 悬空。R101 将未用的 9 脚拉低，固件不启用 INT2 输出或外部时钟。根据装配角度校验三轴符号及 FLU 映射。 |
| U101 [Bosch BMP390](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bmp390-ds002.pdf#page=47) | SPI2 四线，BARO_INT 接 MCU，R102 上拉 CSB。C103、C104 各 100 nF，分别靠近 1、10 脚，均为 3V3。 | 1 脚在顶边右侧。按图 24 和图 26 将底视几何转为板面顶视图。保留压力孔通气，防止助焊剂、覆盖胶或桨流直接作用于孔口。 |
| U102 [Winbond W25Q128JVSIQ](https://www.mouser.com/datasheet/2/949/Winbond_Electronics_Corporation_09_06_2024_W25Q128-3501276.pdf#page=6) | SPI2，3V3，C105 100 nF。R103、R104、R105 分别将 CS、IO2、IO3 拉高。 | 使用 SOIC-8 208 mil，单线 SPI 指令。复核实际到料的 QE 设置及引脚复用。 |
| U103 [亿佰特 E28-2G4M12SX](https://www.cdebyte.com/products/E28-2G4M12SX/2) | SX1281 模组，SPI2，DIO1、BUSY 和低有效 NRESET。3V3 由 C106 100 nF 与 C107 10 µF 旁路，R106 上拉 NSS。 | DIO2、DIO3 悬空。必须为 SX 后缀版本，核对[机械图](https://www.cdebyte.com/Uploadfiles/Picture/2024-7-19/2024719163446790.png)及外接天线座的插拔和弯线净空。 |
| U104 [TI TPS22919DCKR](https://www.ti.com/lit/ds/symlink/tps22919.pdf#page=3) | FPV_EN 高有效，R107 下拉。C108 输入 10 µF，C109 输出 1 µF。J100 的 1 脚为开关后的 1S，2 脚为 GND。 | DCK 六脚，4 脚 NC，5 脚 QOD 悬空关闭主动放电。输出随电池变化，图传需接受整个 1S 工作范围。核对外部输入电容、浪涌、压降与散热，1.5 A 是芯片上限。 |

## 布局和联调约束

- U100 的 LGA 取数据表第 55–56 页及[封装机械图](https://media.digikey.com/pdf/Data%20Sheets/TDK%20PDFs/ICM-42688-P_DS_Rev1.2.pdf#page=54)标称焊端尺寸 0.475 × 0.25，间距 0.50。1 脚在左上时本体宽 E = 3.0、高 D = 2.5。左右两列焊端中心 X = ±1.1625，上下两行中心 Y = ±0.9125，角部间距 0.30。制板前根据 [TDK AN-000393](https://invensense.tdk.com/wp-content/uploads/2023/05/an-000393_imu-pcb-design-and-mems-assembly-guidelines.pdf#page=5) 和组装工艺复核焊端覆盖、公差、阻焊及钢网。避免在 MEMS 下方跨过开关电流、走线和过孔，检查背面器件产生的温升与应力。
- U103 本体 15 × 17.8，半孔节距 1.27。以厂商图纸中 1.0 × 0.8 底部焊端为基础，主板焊盘暂取 1.8 × 0.8，模块外侧伸出 0.7。需复核焊锡量、钢网和实际外形，勿按裸 SX1281 下单。
- SPI2 的三个片选在上电和总线切换期间保持高电平。按器件分别配置时钟，确认前一传输和 DMA 已完成再切换。轮询 Flash 写忙时释放总线，控制单次传输长度，保留无线接收时隙。实测 MISO 释放、总线串扰和峰值供电纹波。
- J100 只提供开关电源，模拟视频不经过 MCU。本版不含视频编码、OSD 插入电路或图传电压转换。
