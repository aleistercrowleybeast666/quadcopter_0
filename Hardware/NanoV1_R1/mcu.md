# Nano V1 R1 主控引脚与封装核对

U1 采用 STM32G474CEU6 的 UFQFPN48 封装。此表用于 R1 布局和后续 BSP 适配。芯片引脚、复用号和焊盘几何已对照资料，未验证实际时序、上电行为或焊接工艺。当前固件的临时板配置不会因本表自动改变。

## 依据与绘图约定

- [ST DS12288 Rev 6](https://www.st.com/resource/en/datasheet/stm32g474ce.pdf) 图 5 为顶视脚位，表 12 和表 13 给出复用与启动限制，图 16 给出去耦要求，表 113 和图 57 给出封装及推荐焊盘。
- 本机 STM32CubeMX DB.6.0.92 的 `db/mcu/STM32G474C(B-C-E)Ux.xml` 与 `db/mcu/IP/GPIO-STM32G47x_gpio_v1_0_Modes.xml` 用于逐脚检查 ADC、定时器、SPI、UART 和 AF。数字 GPIO、模拟 ADC 与专用功能按各自的模式配置。
- `mcu.json` 中数组索引从 0 开始，图纸脚号从 1 开始。机身 7 × 7 mm，顶视原点居中，X 向右、Y 向上。第 1 脚在左上侧，沿左边向下递增。每边 12 脚，间距 0.50 mm，焊盘沿径向 0.55 mm、切向 0.30 mm，外跨距 7.30 mm、内跨距 6.20 mm。中心露铜 5.60 × 5.60 mm，工具内编号 49，对应芯片全部 VSS。需可靠焊接到地平面，投板前按贴片厂工艺复核钢网分窗与接地过孔。

## 上电和固件约束

1. 1 脚为备份域供电，接 3V3。23、35、48 脚各就近 100 nF，共用 4.7 µF。21 脚 VDDA 用 10 nF 与 1 µF，20 脚 VREF+ 用 100 nF 与 1 µF。两脚同网时禁止启用 VREFBUF 输出驱动。保留 PG10 的 NRST 功能。
2. 采用 SWD 双线调试。PA15、PB3、PB4 与 JTAG/SWO 重合。所有 SPI 片选应有上电上拉，先设置为未选中再启动时钟，禁用 SWO。PC13 和 PC14 做输入，关闭 LSE 并检查 RTC 备份域是否占用。IMU、无线、气压中断分属 EXTI14、EXTI6、EXTI4。
3. **在配置 SPI1、PWM 和 USART1 之前设置 `PWR_CR3.UCPD1_DBDIS=1`。** 表 12 注 6 说明 PA9/PA10 高电平可让 PB6/PB4 接入约 5.1 kΩ 下拉，影响 PWM1 与 IMU 的 MISO。扩展串口闲置高电平也可能触发。串口 TX/RX 均从 MCU 视角命名，使用 3.3 V 逻辑并共地。
4. PWM3 复用 PB8/BOOT0。四路驱动必须在复位和掉电时有硬件下拉，确认 BOOT0 采样为低和选项字节设置。TIM4 四路共用周期，可预装载同步更新，但没有专用 BKIN。若要求无软件参与的硬件关断，需额外门控或重新分配带刹车输入的定时器。
5. 电流四路由 ADC1 顺序扫描，每路目标 100 kS/s 合计 400 kS/s。ADC2 按通道序号 17、13、3、4 取电机开关点，ADC3 扫描电池与总电流。顺序扫描各通道采样相位不同，应逐路记录触发偏移。25 kHz PWM 下每路每周期 目标为四次电流采样。反电动势采样仍需依据各路 PWM 关断时刻、续流和消隐逐样判定，不能把电流采样时刻直接当作有效反电动势窗口。ADC 源阻抗、采样保持时间、触发分配、DMA 竞争与掉样率待实测。

## R1 分配

| 脚号 | MCU | 网络 | 功能 |
|---:|---|---|---|
| 1 | VBAT | 3V3 | 供电或参考 |
| 2 | PC13 | RF_BUSY | GPIO 输入 |
| 3 | PC14-OSC32_IN | IMU_DRDY | EXTI14 |
| 4 | PC15-OSC32_OUT | NC | 未连接 |
| 5 | PF0-OSC_IN | HSE_IN | RCC_OSC_IN |
| 6 | PF1-OSC_OUT | HSE_OUT | RCC_OSC_OUT |
| 7 | PG10-NRST | NRST | 复位 |
| 8 | PA0 | IM1_ADC | ADC1_IN1 |
| 9 | PA1 | IM2_ADC | ADC1_IN2 |
| 10 | PA2 | IM3_ADC | ADC1_IN3 |
| 11 | PA3 | IM4_ADC | ADC1_IN4 |
| 12 | PA4 | VSW1_ADC | ADC2_IN17 |
| 13 | PA5 | VSW2_ADC | ADC2_IN13 |
| 14 | PA6 | VSW3_ADC | ADC2_IN3 |
| 15 | PA7 | VSW4_ADC | ADC2_IN4 |
| 16 | PC4 | BARO_INT | EXTI4 |
| 17 | PB0 | VBAT_ADC | ADC3_IN12 |
| 18 | PB1 | ITOTAL_ADC | ADC3_IN1 |
| 19 | PB2 | RF_RST | GPIO 输出 |
| 20 | VREF+ | VDDA | 供电或参考 |
| 21 | VDDA | VDDA | 供电或参考 |
| 22 | PB10 | FLASH_CS | GPIO 输出 |
| 23 | VDD | 3V3 | 供电或参考 |
| 24 | PB11 | BARO_CS | GPIO 输出 |
| 25 | PB12 | RF_CS | GPIO 输出 |
| 26 | PB13 | SPI2_SCK | SPI2_SCK AF5 |
| 27 | PB14 | SPI2_MISO | SPI2_MISO AF5 |
| 28 | PB15 | SPI2_MOSI | SPI2_MOSI AF5 |
| 29 | PC6 | RF_DIO1 | EXTI6 |
| 30 | PA8 | FPV_EN | GPIO 输出 |
| 31 | PA9 | AUX_TX | USART1_TX AF7 |
| 32 | PA10 | AUX_RX | USART1_RX AF7 |
| 33 | PA11 | USB_DM | USB_DM |
| 34 | PA12 | USB_DP | USB_DP |
| 35 | VDD | 3V3 | 供电或参考 |
| 36 | PA13 | SWDIO | SYS_JTMS-SWDIO |
| 37 | PA14 | SWCLK | SYS_JTCK-SWCLK |
| 38 | PA15 | IMU_CS | GPIO 输出 |
| 39 | PC10 | DBG_TX | USART3_TX AF7 |
| 40 | PC11 | DBG_RX | USART3_RX AF7 |
| 41 | PB3 | SPI1_SCK | SPI1_SCK AF5 |
| 42 | PB4 | SPI1_MISO | SPI1_MISO AF5 |
| 43 | PB5 | SPI1_MOSI | SPI1_MOSI AF5 |
| 44 | PB6 | PWM1 | TIM4_CH1 AF2 |
| 45 | PB7 | PWM2 | TIM4_CH2 AF2 |
| 46 | PB8-BOOT0 | PWM3 | TIM4_CH3 AF2 |
| 47 | PB9 | PWM4 | TIM4_CH4 AF2 |
| 48 | VDD | 3V3 | 供电或参考 |
| 49 | VSS_EP | GND | 地 |
