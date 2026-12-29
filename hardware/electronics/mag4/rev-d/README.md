# MAG4 Rev D · 树莓派 5 四路电磁铁直插板

Rev D 将板载 **ICM-42688-P** 改为 **四线 SPI0 / CE0**，并将数据就绪中断 **INT1 接至 GPIO17**。板框仍为 90 × 56 mm，双层，厚 1.0 mm。Rev C 的 40 颗贴片、六个接头和四个安装孔均保留原位。新增 R17、R18 两颗电阻，更新了信号走线、逻辑地回流、局部铺铜和丝印。

板面标有 `MAG4 REV D`、`SPI0 CE0` 和 `INT1 GP17`。Rev C 的 CS 和 SDO 分别固定接电源和地，不能通过更换软件或 BOM 升级。打样时请整套使用带 **Mag4-D** 前缀的文件。

![顶视图，J1 在上方，R18 位于排母旁，IMU 和 R17 位于散热开口下方](Mag4-D-top.png)

## 工程和制造文件

| 用途 | 文件 |
|---|---|
| 嘉立创 EDA 专业版 | 将 [Mag4-D.epro](Mag4-D.epro) 作为独立工程导入。工程名为 SwarmCycle MAG4 Rev D，含原理图、PCB 和项目封装 |
| 原生 KiCad 10 | 解压 [KiCad 源工程](source/Mag4-D-KiCad.zip)，在新目录打开 Mag4.kicad_pro，勿覆盖其他版本 |
| 看图 | [电路原理图](Mag4-D-schematic.pdf) · [顶面](Mag4-D-top.png) · [底面插件孔位](Mag4-D-bottom.png) · [IMU 局部](Mag4-D-IMU.png) |
| 嘉立创打样 | 先看[打样与贴片核对单](ordering.md)。分别使用 [Gerber](Mag4-D-Gerber.zip)、[SMT BOM](Mag4-D-SMT-BOM.csv) 和 [CPL](Mag4-D-CPL.csv) |
| 手焊及备料 | [每机完整采购表](BOM.csv)，含插件、配套插头和固定件 |
| 机械复核 | [Pi 5 与控制板直装 STEP](Mag4-D-Pi5.step) · [带旧式转接件的板组件 STEP](Mag4-D.step)，两种装配方式任选其一 |
| 首板自检 | [树莓派 SPI 和中断测试程序](bringup/imu_spi.py)，独立运行，不接管平衡控制程序 |

制造请使用随附的 **Mag4-D-Gerber.zip**。本版已核对 EPRO 与原生工程的引脚、坐标、走线、过孔和铺铜轮廓，尚未在嘉立创 EDA 客户端执行重铺铜和原生 DRC。EPRO 反导回 KiCad 时会丢失安装孔的非金属化属性及部分阻焊设置。修改设计后需用对应编辑器重铺铜、重新检查并重新导出全套制造资料。

## 直插排母 J1

针号按排母 1 脚标记计数。表中 GPIO 使用 BCM 编号。SPI0 接法对应[树莓派官方引脚表](https://www.raspberrypi.com/documentation/computers/raspberry-pi.html#spi-hardware)，U5 引脚以 [TDK DS-000347 第 20 页](https://www.invensense.tdk.com/documents/inertial-sensors/datasheet-product-brief/ds-000347-icm-42688-p-datasheet.pdf#page=20)为准。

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
- 使用 [Pi 5 官方 Active Cooler](https://www.raspberrypi.com/products/active-cooler/)，接专用 FAN 座，保留进排风通道。直装模型中散热器与 PCB 净距 1.0 mm。原双风扇铝壳未验证。更换散热器或排母后需断电试装。
- R1B 直装沿用右叉 RB-R02 的支承台、两根 RB-RA 边梁、四套 M2.5 × 30 圆柱头螺钉和螺母。边梁开口朝板中心。模型里四个 R02 截面属于车架。独立台架可使用四根 M2.5 × 16 等高支柱。
- U5、C3–C5 和 R17 按 10 × 10 × 1.2 mm 包络检查，距右叉 R02 为 2.00 mm。R18 按 3.2 × 1.6 × 1.2 mm 包络检查，距 J1 焊锡包络 1.06 mm，距 R5 为 1.00 mm。两处均做了 R1B-direct 和 R1B-xIMU3 静态干涉检查。STEP 简化了风扇、排母和端子，未计板弯、焊接公差和线束。

## 首次上电与中断测试

1. 固定车辆和可能掉落的负载。断开电池、J6、电机电源和线圈。先断电目检 U5 的 1 脚、R17/R18、J1 插合方向和焊桥。测量 3.3 V 对地是否短路，确认 PI_GND 与 PGND 在裸板上分离。外部降压模块、USB 或测量设备可能使两地相连。
2. 仅给 Pi 供电。通过 Raspberry Pi OS 的 `raspi-config` 启用 SPI，确认 `/dev/spidev0.0` 可用。测试程序要求该片选独占，未被内核传感器驱动或其他进程使用。GPIO17 必须是闲置的输入。若板上已有任务占用传感器，先停止任务再冷启动。
3. 在树莓派上进入解压后的 Rev D 目录。建议使用独立 Python 环境。默认命令以 SPI 模式 0、1 MHz 仅读三次 WHO_AM_I，预期均为 `0x47`。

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

5. 正常情况下 INT1 上升沿间隔接近 1 ms。程序通过 RP1 控制器和 GPIO17 线名定位输入。出现权限问题时检查设备权限，可用 `gpioinfo` 核对并用 `--chip /dev/gpiochipN` 指定实际 RP1 设备。检查丢边沿、积压和无效数据。积压时只读最新一帧，需连续记录时应使用传感器 FIFO 与时间戳。
6. 程序输出从最近一次内核记录的上升沿到 Python 读完六轴的中位数和 P99。这个时间包含系统调度与 SPI 读取，未包含芯片内部滤波、控制周期等待和电机响应。8 MHz 下，1 字节地址加 12 字节数据的纯时钟时间为 13 µs，实际速度和端到端延迟须实测。
7. 静置检查重力与零偏，再逐轴翻转。按当前 R1B 装配，传感器 `(x, y, z)` 映射为车体 `(x, z, -y)`。脚本打印传感器原始坐标系的物理量，未做车体轴变换或姿态融合。

INT1 采用高有效推挽脉冲，清除 INT_CONFIG1 的 INT_ASYNC_RESET，INT_SOURCE0 仅打开 UI_DRDY_INT1_EN。详见 [TDK 初始化要求](https://www.invensense.tdk.com/documents/inertial-sensors/datasheet-product-brief/ds-000347-icm-42688-p-datasheet.pdf#page=59)、[中断寄存器](https://www.invensense.tdk.com/documents/inertial-sensors/datasheet-product-brief/ds-000347-icm-42688-p-datasheet.pdf#page=86)、[引脚 9 功能](https://www.invensense.tdk.com/documents/inertial-sensors/datasheet-product-brief/ds-000347-icm-42688-p-datasheet.pdf#page=95)、[spidev](https://pypi.org/project/spidev/) 和 [libgpiod](https://libgpiod.readthedocs.io/en/v2.3/python_line_request.html)。

## 电磁铁接线及验证边界

- J6 为 XT30UPB-M 板端公头，线端 XT30U-F。1 脚 PGND，2 脚为经外部支路保险和断电开关的正极。Pi 另经 USB-C 供电。严禁把电池电压接入 J1。
- J2–J5 沿用 Phoenix Contact 1844210 弯针座和 1840366 螺钉插头，每路 2P、3.50 mm。1 脚 VMAG，2 脚接该路线圈独立回线，不得把回线并在一起或接地。四路高电平吸合，D1–D4 分别提供续流通路。
- 断电接线，用限流台源从假负载逐步过渡到单路线圈和四路负载。LSD-P34/18 标称 24 V、0.15 A/只。6S 满电 25.2 V 高于线圈额定电压，须核对占空比、通电时间、温升、尖峰与释放时间。板上无逐路限流，500 Hz 仅供 PWM 调试起步。
- 对比风扇、驱动器和四路 PWM 不同状态下的六轴噪声、偏置、信号波形及丢样。尤其检查 8 MHz 下 U5.13 时钟边沿、U5.1 数据回读和 U5.4 中断脉冲。未做实物上电、波形、热测、厂方 DFM 或闭环试车。

复核记录包括 [ERC](checks/erc.txt)、[DRC 与原理图一致性](checks/drc.txt)、[Gerber 铜箔连通性](checks/gerber.json)、[EPRO](checks/epro.txt)、[装配间隙](checks/mechanical.json)、[Pi 直装](checks/direct.json)、[脚本模拟测试](checks/bringup.json) 和 [Rev C 保留及源文件重导出核对](checks/revision.json)。
