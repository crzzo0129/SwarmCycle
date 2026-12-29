# MAG4 Rev E · 树莓派 5 四路电磁铁直插板

**90 × 56 × 1.0 mm，双层 FR-4，每片顶面 16 种物料、42 颗贴片。** 当前下单工程为 `SwarmCycle MAG4 Rev E 42605`。在嘉立创 EDA 专业版中打开 PCB 页 `MAG4-E-42605`，选择 **导出 → 嘉立创PCB下单**。下单时按[五片核对单](ordering.md)选择顶面 SMT。板上丝印与旧 Rev E 相同，请按工程名和物料编号确认版本。

| 位号 | 本次选定型号 | 嘉立创元件编号 | 单片 / 五片净用量 |
|---|---|---|---|
| U5 | ICM-42605 | [C2655099](https://www.lcsc.com/product-detail/C2655099.html) | 1 / 5 |
| U1–U4 | VOS618A-3T | [C17494890](https://www.lcsc.com/product-detail/C17494890.html) | 4 / 20 |

在已调整 R18 的 Rev E 上，只更新这两种贴片料。其余 37 个贴片位号沿用原选型，包括 Q1–Q4 的 IRLML0060TRPBF 和 D5–D8 的 BZT52C12S-7-F。没有移动器件或改动板框、散热开口、接头、焊盘、走线和过孔。U5 保持 SPI0、CE0 和 GPIO17 上的 INT1。首次读 `WHO_AM_I` 应为 `0x42`。

## R18 与排母的手焊间距

J1 排母仍在底面插入、顶面手焊。顶视时，把 J1 排孔放在上方、凤凰端子放在左边。33 Ω 时钟电阻 R18 移到 R5 正上方，靠近排母第 13 脚，电气连接仍为第 23 脚。其余 41 颗贴片和全部接头位置不变。

![R18 与排母的手焊空间](Mag4-E-R18.png)

- J1 与 R18 最近的顶面阻焊开窗边缘标称相距 2.005 mm，原先为 0.395 mm。R18 与 R5 的开窗间隙为 0.65 mm。两颗电阻均由 SMT 贴装。
- 手焊 J1 前断开树莓派和所有电源。先点焊对角两针，确认排母贴平，再交替焊其余引脚。烙铁从远离 R18 的一侧接触引脚和焊盘，焊锡润湿后移开。若需返修，先等焊点冷却。通电前检查焊桥、锡珠和 R18 有无移位。空间检查不代表完成了实物热测试。
- 本目录备用 CPL 中 R18 位于 (47.850, 47.900) mm，顶面，180°。嘉立创客户端原生坐标的原点不同，对应 (22.850, −8.100) mm。请用同一来源的 Gerber 和坐标表。
- 排母第 23 脚到 R18 的走线从 1.72 mm 变为 14.29 mm，R18 到 IMU 的一段为 57.40 mm。时钟线合计 71.70 mm，长度按铜线中心线计算，不含焊盘、过孔和电阻本体。串阻离驱动端更远，首板仍需实测 SPI 波形。

## 与 Rev D 的差别

- 保留 0603、33 Ω 的 R18。排针附近的时钟与片选信号错开走线，前路 PWM 改为直接沿顶层布线，减少一个过孔。
- D9、D10、C1、C2 移到 J6 旁，正极输入到 D9 的走线从 26.23 mm 缩到 5.44 mm。四路线圈的开关走线由 0.46 mm 加宽到 0.54 mm，调整了电源铺铜和回流。保留每路光耦、MOSFET、栅极保护和续流二极管。
- 相对 Rev D 移位的五个位号为 R18、D9、D10、C1、C2。所有贴片角度沿用原版。当前版另更新 U1–U5 的选型。
- 电磁铁支路仍要求外置保险和独立的断电手段。板上没有逐路电流测量、电子保险或看门狗。软件卡住时不能保证自动释放，断电时也不能保证保持吸力。涉及承载时需要独立机械保护。

![顶视图，J1 在上方，R18 位于 R5 上方，IMU 和 R17 位于散热开口下方](Mag4-E-top.png)

## 工程和制造文件

| 用途 | 文件 |
|---|---|
| 嘉立创 EDA 专业版 V3 | 首选 [Mag4-E.epro2](Mag4-E.epro2)，含原理图、PCB、项目封装和七个铺铜区的计算结果。当前电脑已保存同名本地工程，无需重复导入 |
| 旧版格式 | [Mag4-E.epro](Mag4-E.epro) 适用于需要 V2 格式的情况。导入后按[核对单](ordering.md)重建全部铺铜并检查 DRC |
| 看图 | [电路原理图](Mag4-E-schematic.pdf) · [顶面](Mag4-E-top.png) · [底面插件孔位](Mag4-E-bottom.png) · [IMU 局部](Mag4-E-IMU.png) |
| 备用网页下单 | [Gerber](Mag4-E-Gerber.zip)、[SMT BOM](Mag4-E-SMT-BOM.csv)、[CPL](Mag4-E-CPL.csv) 三件配套使用。不要将整包上传到 PCB 制板入口 |
| 手焊及备料 | [每机完整采购表](BOM.csv)，含插件、配套插头和固定件 |
| 机械复核 | [控制板 STEP](Mag4-E-PCBA.step) · [斜视图](Mag4-E-assembly.png) · [Pi 5 与控制板直装 STEP](Mag4-E-Pi5.step) · [带旧式转接件的板组件 STEP](Mag4-E.step)，两种装配方式任选其一 |
| 首板自检 | [树莓派 SPI 和中断测试程序](bringup/imu_spi.py)，独立运行，不接管平衡控制程序 |

嘉立创 EDA 专业版 3.2.91 中已重建全部铺铜并检查 PCB，DRC 列表为 0。已核对原生导出的 BOM、贴片坐标、铜层、阻焊、锡膏与钻孔，见[原生检查记录](checks/jlceda.json)。备用制板文件沿用原 Rev E 的几何和坐标原点。若重新导入或修改工程，请重铺铜、检查 DRC 并用同一次导出的生产资料。旧版设计源归档和此前的降本试算表不用于本次下单。

## 直插排母 J1

针号按排母 1 脚标记计数。表中 GPIO 使用 BCM 编号。SPI0 接法对应[树莓派官方引脚表](https://www.raspberrypi.com/documentation/computers/raspberry-pi.html#spi-hardware)，U5 引脚见 [TDK DS-000292 第 19 页](https://invensense.tdk.com/wp-content/uploads/2022/09/DS-000292-ICM-42605-v1.7.pdf#page=19)。如原厂链接无法打开，可在[立创 C2655099 资料页](https://www.lcsc.com/product-detail/C2655099.html)查看数据手册。

| 功能 | J1 物理针 | BCM GPIO | 连接 |
|---|---|---|---|
| 逻辑电源 | 1 | — | 3.3 V 至 U5.5、U5.8、C3–C5 和 R17 |
| 逻辑地 | 6、9、20、39 | — | PI_GND，独立于线圈侧 PGND |
| 数据就绪 | 11 | 17 | U5.4 INT1 → Pi 输入，推荐推挽、高有效、上升沿 |
| MOSI | 19 | 10 | Pi → U5.14 AP_SDI |
| MISO | 21 | 9 | U5.1 AP_SDO → Pi |
| SCLK | 23 | 11 | Pi 经 R18 串联 33 Ω → U5.13 AP_SCLK |
| CE0 | 24 | 8 | Pi → U5.12 AP_CS，低有效。R17 为 10 kΩ 上拉 |
| 前 J2 | 35 | 19 | PWM_F |
| 后 J3 | 36 | 16 | PWM_B |
| 左 J4 | 37 | 26 | PWM_L |
| 右 J5 | 38 | 20 | PWM_R |

J1 的 3、5 脚在本板悬空，GPIO2、3 留给其他 I²C 外设。不要给 GPIO17 分配 SPI1 片选或其他输出功能。U5.9 已接地，设置为 FSYNC 输入，保持 INT2 禁用。U5.7 按手册接地。C3、C4 并联在 VDD，C5 接 VDDIO。R17 使片选在主机尚未驱动时保持高电平。R18 用于减小 SCLK 振铃，阻值需结合实测波形评估。

## 安装和散热

- J1–J6 的壳体全部位于底面，从顶面手焊。树莓派排针直接插入 J1。排母为 2×20、2.54 mm 间距，参考塑壳高度 13.5 mm。按实际插合后的 **16 mm 板间净距** 选配固定件，避免螺钉强行压弯板子。焊尾连焊锡相对顶面露高控制在 2.4 mm 内。
- 使用 [Pi 5 官方 Active Cooler](https://www.raspberrypi.com/products/active-cooler/)，接专用 FAN 座，保留进排风通道。直装模型中散热器与 PCB 净距 1.0 mm。原铝壳散热器未验证。更换散热器或排母后需断电试装。
- R1B 直装沿用右叉 RB-R02 的支承台、两根 RB-RA 边梁、四套 M2.5 × 30 圆柱头螺钉和螺母。边梁开口朝板中心。模型里四个 R02 截面属于车架。独立台架可使用四根 M2.5 × 16 等高支柱。
- 以 R1B-direct 和 R1B-xIMU3 两套车架模型检查全部 42 颗贴片件。R18 距 J1 焊锡包络约 2.005 mm，装配模型中距 R5 约 0.705 mm。C1 避开后压板，D10 距独立台架后压板约 0.805 mm。STEP 为标称装配和简化包络，未计板弯、焊接公差和线束。详见[车架检查](checks/vehicle.json)和[板组件检查](checks/pcba.json)。

## 首次上电与中断测试

1. 固定车辆和可能掉落的负载。断开电池、J6、电机电源和线圈。先断电目检 U5 的 1 脚、R17/R18、J1 插合方向和焊桥。测量 3.3 V 对地是否短路，确认 PI_GND 与 PGND 在裸板上分离。外部降压模块、USB 或测量设备可能使两地相连。
2. 仅给 Pi 供电。通过 Raspberry Pi OS 的 `raspi-config` 启用 SPI，确认 `/dev/spidev0.0` 可用。测试程序要求该片选独占，未被内核传感器驱动或其他进程使用。GPIO17 必须是闲置的输入。若板上已有任务占用传感器，先停止任务再冷启动。
3. 在树莓派上进入解压后的 Rev E 目录。建议使用独立的 Python 3.10 或更高版本环境。默认命令以 SPI 模式 0、1 MHz 仅读三次 WHO_AM_I，预期均为 `0x42`。

   ```sh
   python3 -m venv .venv
   .venv/bin/python -m pip install spidev 'gpiod>=2.2,<3'
   .venv/bin/python bringup/imu_spi.py
   ```

4. 确认身份后，以空闲芯片测试中断。以下命令会软复位 U5，再设置四线 SPI、双传感器低噪声模式、1 kHz、±4 g、±500 °/s、二阶 UI 滤波带宽档 1。先测 1 MHz，再测 8 MHz。退出时关闭数据就绪输出和两组传感器。程序未操作电磁铁控制脚。

   ```sh
   .venv/bin/python bringup/imu_spi.py --samples 1000 --mhz 1
   .venv/bin/python bringup/imu_spi.py --samples 2000 --mhz 8
   ```

5. 正常情况下 INT1 上升沿间隔接近 1 ms。程序通过 RP1 控制器和 GPIO17 线名定位输入。出现权限问题时检查设备权限，可用 `gpioinfo` 核对并用 `--chip /dev/gpiochipN` 指定实际 RP1 设备。检查丢边沿、积压和无效数据。积压时只读最新一帧，需连续记录时应使用传感器 FIFO 与时间戳。出现丢样、积压、超时、饱和或速率异常时，脚本会给出错误。
6. 程序输出从最近一次内核记录的上升沿到 Python 读完六轴的中位数和 P99。这个时间包含系统调度与 SPI 读取，未包含芯片内部滤波、控制周期等待和电机响应。8 MHz 下，1 字节地址加 12 字节数据的纯时钟时间为 13 µs，实际速度和端到端延迟须实测。
7. 静置检查重力与零偏，再逐轴翻转。按当前 R1B 装配，传感器 `(x, y, z)` 映射为车体 `(x, z, -y)`。脚本打印传感器原始坐标系的物理量，未做车体轴变换或姿态融合。

INT1 采用高有效推挽脉冲，清除 INT_CONFIG1 的 INT_ASYNC_RESET，INT_SOURCE0 仅打开 UI_DRDY_INT1_EN。参见 [TDK 初始化要求](https://invensense.tdk.com/wp-content/uploads/2022/09/DS-000292-ICM-42605-v1.7.pdf#page=55)、[中断寄存器](https://invensense.tdk.com/wp-content/uploads/2022/09/DS-000292-ICM-42605-v1.7.pdf#page=81)、[器件识别](https://invensense.tdk.com/wp-content/uploads/2022/09/DS-000292-ICM-42605-v1.7.pdf#page=84)、[引脚 9 功能](https://invensense.tdk.com/wp-content/uploads/2022/09/DS-000292-ICM-42605-v1.7.pdf#page=90)、[spidev](https://pypi.org/project/spidev/) 和 [libgpiod](https://libgpiod.readthedocs.io/en/v2.3/python_line_request.html)。

## 电磁铁接线及验证边界

- J6 为 XT30UPB-M 板端公头，线端 XT30U-F。1 脚 PGND，2 脚为经外部支路保险和断电开关的正极。Pi 另经 USB-C 供电。严禁把电池电压接入 J1。
- J2–J5 沿用 Phoenix Contact 1844210 弯针座和 1840366 螺钉插头，每路 2P、3.50 mm。1 脚 VMAG，2 脚接该路线圈独立回线，不得把回线并在一起或接地。四路高电平吸合，D1–D4 分别提供续流通路。
- 断电接线，用限流台源从假负载逐步过渡到单路线圈和四路负载。LSD-P34/18 标称 24 V、0.15 A/只。6S 满电 25.2 V 高于线圈额定电压，须核对占空比、通电时间、温升、尖峰与释放时间。板上无逐路限流，500 Hz 仅供 PWM 调试起步。 本次采用的 [VOS618A-3T](https://www.vishay.com/docs/83465/vos618a.pdf) 电流传输比分档与旧版不同，限流和栅极电阻保持原值。先用假负载检查四路 MOSFET 的栅源电压、开关沿和关断状态，再接线圈。
- 对比风扇、驱动器和四路 PWM 不同状态下的六轴噪声、偏置、信号波形及丢样。尤其检查 8 MHz 下 U5.13 时钟边沿、U5.1 数据回读和 U5.4 中断脉冲。未做实物上电、波形、热测、厂方 DFM 或闭环试车。

当前结果见[嘉立创 EDA 及生产文件检查](checks/jlceda.json)、[工程说明](checks/epro.txt)、[脚本离线测试](checks/bringup.json)和[版本差异](checks/revision.json)。原 Rev E 布局的[ERC](checks/erc.txt)、[DRC](checks/drc.txt)、[备用 Gerber 连通性](checks/gerber.json)、[装配间隙](checks/mechanical.json)和[Pi 直装](checks/direct.json)记录保留作几何参考。
