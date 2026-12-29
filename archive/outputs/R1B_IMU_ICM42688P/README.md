# MAG4 Rev C 的 IMU 能否用于独轮车平衡

**建议保留 ICM-42688-P。** 对当前 R1B 的 100 Hz 单车控制器，优先试用 1 kHz 的陀螺仪、加速度计和姿态更新。树莓派无法稳定读取时，可改为 500 Hz 并复查延迟。两种速率都能在低延迟配置下通过这里的短时运动测试。结论限于原型选型，实际可用性取决于延迟、零偏、车架振动和电机反馈。

## Pupper V3 用什么

[Pupper V3 官方技术规格](https://pupper-v3-documentation.readthedocs.io/en/latest/learn_more/tech_specs.html)和[采购说明](https://pupper-v3-documentation.readthedocs.io/en/latest/guide/sourcing_parts.html)都指定 **BNO086**。规格页写的 6DOF 不能直接当作芯片的物理轴数。[CEVA 的器件说明](https://www.ceva-ip.com/product/bno-9-axis-imu/)列出加速度计、陀螺仪、磁力计和片上融合，支持六轴与九轴融合。

公开仓库 `Nate711/pupperv3-monorepo` 的[硬件接口](<https://github.com/Nate711/pupperv3-monorepo/blob/6f96c5e79faa05492992c19918f8cd90b9243281/ros2_ws/src/control_board_hardware_interface/src/control_board_hardware_interface.cpp#L97-L115>)在启用 IMU 时指定 10,000 µs 的报告间隔。[驱动](<https://github.com/Nate711/pupperv3-monorepo/blob/6f96c5e79faa05492992c19918f8cd90b9243281/ros2_ws/src/control_board_hardware_interface/src/rt/rt_bno055.cpp#L48-L53>)向旋转向量及陀螺仪分别请求 **100 Hz**。[ROS 配置](<https://github.com/Nate711/pupperv3-monorepo/blob/6f96c5e79faa05492992c19918f8cd90b9243281/ros2_ws/src/neural_controller/launch/config.yaml#L1-L33>)中控制管理器是 520 Hz，IMU 广播器配置为 260 Hz。后两者不能证明每秒有 260 或 520 个独立测量。驱动文件名沿用 bno055，板上料号按官方硬件文档判断。这些是公开版本的配置，未在 Pupper 真机测频。四足机器人的控制时序也不能直接代表独轮车的稳定裕量。

## 精度要看哪些量

- [TDK DS-000347 第 11–12 页](https://www.invensense.tdk.com/documents/inertial-sensors/datasheet-product-brief/ds-000347-icm-42688-p-datasheet.pdf#page=11)给出的陀螺仪噪声密度为 0.0028 °/s/√Hz，加速度计 X、Y 轴为 65 µg/√Hz，Z 轴为 70 µg/√Hz。以 100 Hz **噪声带宽**计算，均方根噪声分别为 0.028 °/s 和 0.65–0.70 mg。带宽与每秒输出多少组数据是两个参数。
- 近水平静止时，每个水平轴的白噪声换算成倾角约为 0.037°–0.040° RMS。约 20 mg 的单轴零偏可对应约 1.15° 的倾角误差。动态加速度、安装偏差、温漂和低通延迟都可能使实际姿态误差更大。六轴 IMU 不提供绝对磁航向。
- [Rev C](../../../hardware/electronics/mag4/rev-c/README.md)没有引出数据就绪中断。采用带时间信息的 FIFO 或检查新数据后轮询，及时处理每个新样本，向控制器提供最新估计。仅把 ROS 消息发布得更快不会提高测量频率。
- [TDK 数据手册第 32–36 页](https://www.invensense.tdk.com/documents/inertial-sensors/datasheet-product-brief/ds-000347-icm-42688-p-datasheet.pdf#page=32)给出多种输出速率和滤波延迟。32 kHz 是芯片输出速率上限。当前通过 I²C 工作，建议首先验证 400 kHz 总线。以从 0x1F 开始连续读取六轴 12 字节为例，计入地址、起始寄存器和应答约需 135 个时钟，400 kHz 下约 0.34 ms，100 kHz 下约 1.35 ms。这里未计软件调度、FIFO 头、时间戳和其他总线开销。[接口及寄存器](https://www.invensense.tdk.com/documents/inertial-sensors/datasheet-product-brief/ds-000347-icm-42688-p-datasheet.pdf#page=49)

## 如何做闭环对照

沿用 [R1B Ø152 单车仿真](../../../simulation/r1b_fit/README.md) 与 [CrownBalance 控制器](../../../control/fit_balance.py#L70)。车体惯量和质心采用现有 Rev B 四磁铁估计模型，没有为 Rev C 重新称重。只在本次进程内把传感器移到 [U5 安装位置](../../../hardware/electronics/mag4/rev-c/checks/mechanical.json)，相对仿真地面坐标为 (−0.50, 46.355, 281.0) mm。坐标变换按车体 (x, y, z) = 芯片 (x, z, −y)。MuJoCo 虚拟传感器直接输出车体系读数，噪声轴也相应换算。

1. 模型物理步长 1 ms，[控制周期 10 ms](../../../simulation/r1b_fit/run.py#L43)。对照组直接读取仿真状态。其余工况将姿态和角速度替换为六轴传感器输出的估计值。平动速度和飞轮速度继续使用理想反馈，未验证整车状态观测器。
2. 陀螺仪和加速度计按 ±500 °/s、±4 g、16 位模拟。传感器端的二阶滤波器按数据手册的 −3 dB 带宽与直流群延迟近似，白噪声按等效噪声带宽缩放。它不复现芯片内部所有滤波级、时钟误差或高于 500 Hz 的机架振动。
3. 释放前模拟 1 s 静止重力读数以初始化倾角。姿态采用陀螺仪积分和时间常数 3 s 的互补滤波，在加速度模长偏离 1 g 超过 15% 时暂停加速度修正。它是验证用算法，未安装到树莓派。
4. 从横滚 +1°、俯仰 −2° 开始原地回正 6 s，另从直立开始进行 0.4 m/s 直行 6 s、0.7 m/s 与 ±0.4 rad/s 双向转弯各 12 s。沿用[项目末秒均值的部分判据](../../../simulation/r1b_fit/verify.py#L301)。横滚或俯仰超过 45° 记作倾倒。回正和直行要求末秒平均速度误差 <0.025 m/s、偏航角速度绝对值 <0.05 rad/s、平均横滚和俯仰绝对值均 <1.5°。转弯要求平均偏航角速度误差 <0.05 rad/s 且前进速度 >0.25 m/s。平均值符合条件也可能伴随持续抖动。

## 主要结果

下表来自 [520 组短时测试](sweep.csv) 中的基础组 `sample`。每档 4 个随机种子，枚举 1 ms 网格上的采样相位。固定 1 ms 读取延迟，电机指令立即生效。每行的通过数包含回正、直行及双向转弯。最后一列仅取回正工况各次试验末秒车体俯仰角的标准差，再取中位数，表示车身抖动。

| 采样率 | 二阶 UI 滤波档 | −3 dB 带宽 | 滤波群延迟 | 达到目标 | 末秒俯仰抖动 |
|---:|---|---:|---:|---:|---:|
| 200 Hz | normal / 1 | 92.3 Hz | 5.1 ms | 52/80 | 1.389° |
| 500 Hz | normal / 2 | 95.8 Hz | 4.7 ms | 27/32 | 0.913° |
| 500 Hz | medium / 1 | 115.3 Hz | 4.1 ms | 28/32 | 0.455° |
| 500 Hz | fast / 0 | 246.7 Hz | 1.3 ms | 32/32 | 0.003° |
| 1 kHz | normal / 4 | 97.1 Hz | 3.7 ms | 16/16 | 0.010° |
| 1 kHz | medium / 3 | 117.5 Hz | 3.2 ms | 16/16 | 0.005° |
| 1 kHz | fast / 1 | 230.7 Hz | 2.1 ms | 16/16 | 0.003° |

低延迟基础组的 48 次测试均达到末段目标。动态转弯中，单次全程姿态估计的横滚、俯仰 RMS 误差最大分别约 **0.59°、0.90°**，包含数据滞后的影响。不能用静态噪声值代替实车动态精度。低延迟档会放进更多振动，尤其要注意 100 Hz 控制降采样时的混叠。

- **时延与抖动**　`transport` 将新样本可用时间设为 1–2 ms，并增加 2 ms 电机命令延迟。低延迟滤波下 500 Hz 和 1 kHz 分别为 32/32 和 16/16。较窄带的 normal 档分别为 19/32 和 13/16。
- **噪声与校准**　`residual` 在上述时延条件下，将白噪声放大三倍，并添加车体 Y 轴加速度 ±1 mg 和横滚角速度 ±0.02 °/s 同号残差。低延迟档分别为 64/64 和 32/32。残差是假设值。另设 `uncalibrated` 单轴偏置组，达到目标 13/16。
- **单独改变读取延迟**　`age` 固定 1 kHz、fast、无额外电机命令延迟，改变读取时间。按直流群延迟加上距最新可用样本的时间来估计数据延迟。5.1 ms 与 6.1 ms 两个测试点，回正末秒俯仰抖动中位数分别为 0.018° 和 0.881°。延迟 13.1 ms 时双向转弯合计 6 次均倾倒。此处的跳变依赖当前增益、滤波模型和理想电机，不能据此给实车划定安全阈值。[回正时序](recovery.csv)
- **原地保持**　另做 [18 次 60 s 测试](hold.csv)。固定 1 kHz、fast、1–2 ms 读取、2 ms 命令延迟，单独施加不同零偏。全部保持直立。无额外偏置时终点飞轮电机转速绝对值约 1.3–1.5 rad/s。横滚陀螺仪有 ±0.5 °/s 残差时为 223–226 rad/s，约为模型转速上限 296.4 rad/s 的 75%–76%。这是电机轴转速，并非飞轮本体转速。实车须监控飞轮动量与剩余调节能力。

## 上车优先级

1. 电机禁用时校验坐标方向、六面加速度校准和静止陀螺仪零偏，在工作温度下复查。上电先拿到稳定的重力方向。车体配平角与传感器零偏应分别处理。
2. 先按 1 kHz 低噪声模式尝试，实测 500 Hz 备选。记录采样时间、读取完成时间、控制器取数时间和电机命令发出时间，检查丢帧、队列积压、最大间隔和延迟分布。不要把读到同一帧多次计为新数据。
3. 有防倒支撑、限幅和独立停机措施时，再分阶段验证风扇、电磁铁 PWM、单电机和双电机。测频谱与振动混叠，必要时重选低通、陷波和控制增益。仿真暂未覆盖真实 I²C 调度、驱动器电流环、总线负载、结构柔性、温漂和电磁干扰。

## 复现

从项目根目录使用已有的 Python 环境和 [R1B 运行依赖](../../../simulation/r1b_fit/requirements.txt) 执行。结果默认写入本目录的 rerun 子目录，仿真不访问实车。

```powershell
.\.venv\Scripts\python.exe -B outputs/R1B_IMU_ICM42688P/check_balance.py --workers 4
.\.venv\Scripts\python.exe -B outputs/R1B_IMU_ICM42688P/check_hold.py --workers 4
```

[主脚本](check_balance.py)运行时先核对理想反馈轨迹、姿态轴映射、传感器时序和滤波响应。[保持测试](check_hold.py)复用同一模型。[运行环境和输入校验值](conditions.json)记录软件版本、U5 位置和滤波配置。两次完整运行的 CSV 按字节比对一致。没有改动 PCB、原有控制器或 ROS 节点。

