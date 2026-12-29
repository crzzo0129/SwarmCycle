# SwarmCycle 电子舱历史方案

当前工程请看 [SwarmCycle 电子总装](../../../../hardware/electronics/assembly/index.html) 和 [装配说明](../../../../hardware/solidworks/整车/README.md)。这里保留各次试排时的型号、校核数据和源文件，部分几何仍供重建调用。

| 试排内容 | 记录与演示 |
|---|---|
| 板卡位置 | [紧凑布置](compact/README.md) · [顶板下方](underdeck/README.md) · [环框内置](inboard/README.md) |
| 电池与环框 | [实测电池](measured/README.md) · [加高环框与孔位复核](ring15/README.md) |
| 电池挡板与主控 | [装配说明](secured/README.md) · [换电演示](secured/index.html) · [转接片与螺母试排](secured/assembly.html) · [局部装配 STEP](secured/R1B-secured.step) · [单件包](secured/R1B-parts.zip) |
| 惯导安装 | [x-IMU3 带壳试配](secured/ximu3/README.md) |

## 早期顶板上置方案

[俯视位置与开窗](plan.html) · [三维分层和点选](index.html) · [分组装配 STEP](R1B-electronics.step) · [仅五窗底板 STEP](MF-047-trial.step) · [几何实算](checks.json) · [STEP 回读](roundtrip.json)

**建议保留右叉内侧的 Pi 组合体，三块外围板固定在上舱底板，独立 IMU 留在中部。** 这样不必移动四组凤凰插头，换电时也不用把分电板和六路输出线一起抽出。上舱将占用原储物空间，接头和风扇上方不能堆货。当前是断电空间试排，支承、螺纹和线束尚未定版。

计算采用 2026-12-20 [SolidWorks 209 实例总装](../../solidworks/README.md) 的零件 STEP 快照和装配姿态，逐实例核对名称、件号和位移。飞轮驱动保留在 A05 尾部。未读入当前会话中未保存的编辑，未改写原总装、Rev B、采购表或控制参数。交付 STEP 只带电子舱附近的参考件，打开后可按组隐藏量规与车架。

## 位置和接口

采用整车 CAD 坐标，单位 mm，+X 向车头、+Y 指向项目标记的右叉、+Z 向上。板位给出平面中心和底面，尺寸按车体 X × Y × Z 排列。顶视画面朝右是车头。

| 部件 | 平面中心 · 底面 Z | 尺寸依据及方向 |
|---|---|---|
| Pi 5、主动散热、MAG4 Rev B | Pi PCB 中心 (0, 27.9, 275)，平行 XZ | 延用 [Rev B](../../../../hardware/electronics/mag4/rev-b/README.md) 90 × 56 × 1 板和 16 mm 支柱。主动散热器按 15 mm 高包络。J2–J5 向车尾，J6 沿 −Y 拔出，树莓派 USB 端向前 |
| mjbots mjpower-ss r2 | (1, −27) · 317 | 照片丝印对应[官方模型](https://mjbots.com/products/mjpower-ss)，70 × 50 × 12.1。不含对插头。XT90 向车头，六个 XT30 朝上，板载开关和外接开关座留空 |
| 树莓派 24 V 版降压板 | (−61, −8.5) · 317 | 按所发商品图 59 × 44 × 22，转向后占 44 × 59 × 22。风扇向上，输入向 −Y，USB-C 输出向 +Y 靠近 Pi 电源开窗。24 V 款的接线端子、底托及风扇实高仍需核实 |
| CANable 一只 | (5, 54) · 317 | 临时预留 70 × 20 × 16，含图示绿色插头。按照片横排孔间距假设 2.54 推算，图片外形约 65 × 16，高度未知。USB-C 朝前，CAN 端向后，接线螺钉朝上。尚未按缺口打孔 |
| 独立 IMU | (0, 12) · 312 | 暂留 22 × 12 × 9，避开原后舱 J3 线束。新安装面和原竖装方向不同，需重新确认轴向、实际偏置、接口与振动 |

上舱沿用原底板轮廓和原有孔系。分电板四孔中心距 [64 × 44，M2.5](https://github.com/mjbots/power_dist/blob/master/docs/reference.md#mechanical)，四角落在 X = −31、33 与 Y = −49、−5 的交点。5 mm 绝缘支柱、降压和 CANable 垫条均为独立示意件。单独的底板文件没有新增安装孔，待确认螺钉、绝缘、过孔和工具空间后再定。模型中橙红色块为插头或局部通道预留，不能送去打印。分电板输入处还要实量 XT90S 线端外露长度、粗线应力释放和弯折半径。

## 电源和通信

- 用户确认分电板与降压板均买了 24 V 版。分电板照片标为 mjpower-ss r2，[原厂规格](https://mjbots.com/products/mjpower-ss) 为 10–54 V 输入、一路 XT90 和六路 XT30。六路为[并联分配](https://blog.mjbots.com/tags/power_dist/)，不能把输出作为稳压 24 V。还需核对所购板的实际输入上限和保护配置。原厂说明中 [mjpower-ss 与 power_dist 的功能有差异](https://github.com/mjbots/power_dist/blob/master/docs/reference.md)，请保留独立主保护和相应分支保护。
- **先不要把这块 Pi 降压板接上 6S。** 商品配图写 9–15 VDC，订单按 24 V 版处理。[同系列资料](https://wiki.geekworm.com/Pi5-5V5APD)有 9–24 V 版本。按[电池说明](https://genstattu.com/content/instock/Lipo-Manual.pdf)每节 4.2 V，6S 满电 25.2 V，超过 24 V 上限，制动回灌还要另核。若实物确为 9–24 V，优先更换能覆盖满电和制动峰值、支持 [Pi 5 的 5 V / 5 A PD](https://www.raspberrypi.com/products/raspberry-pi-5/) 的模块。保留现板则需另配兼容的稳压前级并重新核对空间。此处未为前级建模。
- 拟将四路用于 DD9015-1、尾部 MKS、MAG4 J6、合规的 Pi 电源，另外两路备用。MAG4 支路按 [Rev B 极性及保护](../../../../hardware/electronics/mag4/rev-b/README.md) 独立处理。旧[电池清单](../../r1b_fit/electrical/README.md)记 XT60，分电输入为 XT90；照片已有对插线，需确认电池端是否已适配、能否在抽出前断开。电池线和转接线未作整段建模。
- Pi USB 数据口接一只 CANable，同一条 CAN 干线连接 DD 内置驱动和尾部 MKS。核对波特率、帧格式和两台驱动的命令、反馈、广播 ID 范围，保留 MKS 调试通道。若两台驱动在物理两端并已各装 120 Ω，CANable 接中间短支线并关闭自身终端。若 CANable 在端点，则按实际端点分配终端。[CANable 说明](https://canable.io/getting-started.html) · [总线拓扑参考](https://docs.odriverobotics.com/v/latest/guides/can-guide.html)。未验证实物固件共线运行。

## 装车前先核对

1. **电池和 USB 弯头。** 原 20 × 16 × 13 量规与 MF-040 电池相交 19.6 mm³。改用中排靠右叉的单个 USB-A 口，弯头允许占用 X 45.5–65.5、Y 38.25–46.25、Z 266.4–281.4，线在横筋下先向内转再上行。与原电池相距 1.25。另版 [80 × 40 × 40 宽抽屉](../../r1b_fit/battery/README.md) 的绑带单独试算仅余 0.40，不能套用原抽屉结果。先用断电实物插头验证，若外壳超限，换薄弯头或重排线口。
2. **先接线再装 Pi。** 保留原风扇通道，R02 上的风扇圆投影开口约 39.2%，不能由此推断风量。散热器到排母 0.46，垫圈到环框 0.65，板边到环框 1.00。J6 沿 −Y 退出 12 的量规距 R01 最小 1.05；四个凤凰头向后退出 6 的量规距环框最小 1.70。以上未包含手指、工具或线弯。封舱需再按[散热验收](../../../../hardware/electronics/mag4/rev-b/README.md)验证。
3. **前磁铁线。** 在 [J2 既有路径](../../r1b_fit/dock_wiring/split/harness.py) 的 X 51、Y 23.45 处，将两线转折点各下移 1.75，圆角不变。J2.1 到 M01 的最小距离从 0.30 增至 1.73，两线到 R01 至少 1.48。J2.2 名义长度只缩短 0.03，沿用原 20 mm 检修预算时约需 299.14。先留足原线。本次采用中位标准走线，未复核额外存线弯和后座摆动全过程。
4. **先穿线，再落底板，最后上支承和各板。** 五处 R2 过线窗分别用于 Pi 电源、USB 数据、电池上行、CAN 下行和动力分支，具体 XY 与尺寸见 [windows_xywh](checks.json)。线束通道按线身留空，不能假定能通过整只插头，尤其是 XT90。先确认穿线顺序、护边、线夹以及拔线后换电的可达性。

## 检查范围与复建

[数字检查](layout.py)排除旧 MF-041、042、045、046、047 后，保留原 MF-040、M7、后底托、尾部驱动和外壳。新增实体与保留件、局部量规之间、风扇下部通道以及原抽屉沿 +X 连续抽出 135 的保守扫掠均未发现超过 0.00001 mm³ 的重叠。Rev B 内部原有焊接与插合关系不作拆解检查。未核整条线束、电气额定、装配公差、底板强度、振动和热性能。接插件细节仅作识别，碰撞计算使用完整尺寸包络。STEP 回读结果见 [roundtrip.json](roundtrip.json)。

读取 STEP 或离线网页不需要开发环境。在当前工作区根目录用项目 Python 运行以下命令可重建。输入为本机的 `tmp/kp08_install/whole.json`、同目录 `step/` 和 `whole_check.py`、[官方 STEP](https://drive.google.com/file/d/1V1J_tOhBpUy2jI6rSyHsk0odec5sRXWO/view) 放在 `tmp/electronics_fit/mjpower.step`，以及仓库 Rev B 和分体磁座脚本。[分电板安装图](https://drive.google.com/file/d/1NkLIdkkLcSVKZz4VfDFo7r2XbtILG04S/view)可与实物核对。

```powershell
.venv/Scripts/python.exe -B -m archive.hardware.electronics.r1b_layout.layout
.venv/Scripts/python.exe -B -m archive.hardware.electronics.r1b_layout.deliver
```

