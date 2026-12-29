# SwarmCycle 训练模型的质量预算

[单车清单](../../hardware/solidworks/整车/整车零件清单.csv)有 136 种零件。[装配索引](../../hardware/solidworks/整车/整车装配索引.csv)的 310 个实例中，307 个计重，3 个只保留几何。按单电池、独立 IMU 已安装、无外载计算，整车约 **5.038 kg**。按 STEP 零件体积中心分配各件质量，合拢姿态的重心约为 **(−1.94, −1.53, 204.62) mm**，同一坐标系的主轮轴心为 (0, 0, 90) mm。上述结果是估算，尚缺整车称重和悬挂测量。

## 按总成分摊

以下数值按单件或单侧列出。[质量规则](mass.py)直接保留校准值，构建时无需读取历史装配。

| 对象 | 训练模型的计重范围 | 依据与待核项 |
|---|---|---|
| 主轮 | W01 胎体和 W02 轮辋共 760.4 g，按 57% 和 43% 分摊。W03 联轴器 69.6 g，三者合计 830 g | 沿用[采购估重](https://github.com/crzzo0129/SwarmCycle/blob/hardware-history/archive/hardware/r1b_fit/wheel/README.md)和落地支座计算的分配比例。分开称重会改善主轮惯量估计。轴、键、带轮另计。 |
| 左右飞轮 | 每侧 MF-028 三辐条盘 202.56 g，MF-029 轮毂含锁紧件 17.44 g | [单侧采购预算](https://github.com/crzzo0129/SwarmCycle/blob/hardware-history/archive/hardware/bom/flywheel-sourcing.md)为 220 g。按实际减重开孔计算盘体的质量分布，钢轴、夹紧轴环和带轮另计。 |
| 两台电机 | D23 为 534 g，含驱控。M2C 为 277 g，飞轮驱动板另计 | D23 按[采购记录](https://github.com/crzzo0129/SwarmCycle/blob/hardware-history/archive/hardware/bom/electrical-bom-r1b.csv)，M2C 对应清单中的 IPE 150KV，暂用 [MAD IPE V3 厂商标称值](https://mad-motor.com/products/mad-components-m6c12-ipe-v3-waterproof-drone-brushless-motor)，具体代次待核。两者都已包含转子。 |
| 电池和线材 | MF-040 单块含原配出线 208 g。另给车内线束含线端插头共 65 g | 采用[首台预算](../../hardware/solidworks/落地支座/README.md)。按三组走线的 STEP 体积占比取整，RB-WHB 占 28%，RB-WHP 占 61%，WHM 占 11%。M7L、RB-CON 不另计重。 |
| 电磁铁 | 每只 P34-A、B、C 分别为 75、7.5、0.5 g，四只共 332 g | 沿用[零件预算](https://github.com/crzzo0129/SwarmCycle/blob/hardware-history/archive/hardware/r1b_fit/mass.json)的杯体、磁极和隔磁环分项，磁座及背锁螺钉另计。 |
| 主控和板卡 | MF-042 为 70 g，含 Pi 5、接口和主动散热器，FAN 为进风净空。MF-046 为 16.97 g | [电子装配件号](../../hardware/electronics/assembly/reference.csv)中 MAG4 Rev B 板体和板载器件 B0–B39 约 12.06 g，板端连接器 B96–B102 约 4.91 g。线端接头归入线束。边梁、贯穿螺钉和螺母单独计重。 |
| 其余电子件 | 驱动板 75 g、降压模块 26 g、CAN 模块 12 g、分电板 20 g、独立 IMU 9 g | 前四项沿用模块预算，IMU 取试装估值。未装 IMU 时应同时核对支座、隔离垫及紧固件的保留情况。 |

## 按净体积估重

每个实例用 STEP 实体净体积（mm³）乘以等效密度（g/cm³）再除以 1000。[打印清单](../../hardware/solidworks/整车/整车打印清单.csv)给出了试配与装车用途。主要打印件取 0.83，MF-047 储物底板暂取 0.91。D37、MF-034 和金属座 RB-M2D 暂按铝合金 2.70，后磁座销轴 MF-059B 及四根传动轴按钢 7.85。保留当前轴系的键槽和不等长实心轴，W04、MF-026、MF-027、MF-035 分别约为 113.62、44.19、52.87、85.70 g。

[轴承清单](../../hardware/bom/轴承与轴系清单.md)中的 6001 和 6900 各按内外圈与密封件合计估重，分别为 20.05 和 11.45 g。四套 KP08 采用 5.70 的等效密度，每套约 34.02 g，包含座体、轴承和内圈紧定件。M2O、M2R、M4-FL、MF-060R 按量规或包络代表的钢件近似。热熔螺套按有孔黄铜包络估算。M6DB 已含 16 个螺套，M2W 已含 12 个垫片，直接使用各自的整体净体积。

## 实测校准

优先分别称量主轮三件、每侧飞轮和轮毂、电机、两块叉板、环框及顶板。将总成实重和对应分配比例写入 [mass.py](mass.py) 的常量或 `_FIXED`，材料已确定的同类件可用切片净耗材质量除以 CAD 体积调整 `_MATERIALS`。每个件号只保留一条规则。变更后重新生成惯量及训练模型，核对总质量与空车重心。
