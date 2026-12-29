# SwarmCycle 训练模型

[单车场景](scene.xml) · [机器人 MJCF](SwarmCycle.xml) · [训练与回放场景](swarms/) · [质量预算](mass.md) · [分件惯量](inertia_summary.json) · [动力学与增益](dynamics_results.json) · [验证报告](verification_report.json)

模型来自 SwarmCycle 整车 STEP，含 9 个功能组、136 种零件和 310 个装配实例。训练默认使用轻量场景。查看整车和回放轨迹时可以加载相同动力学的完整网格场景。

## 运行

使用 Python 3.12，在项目根目录或独立训练包的解压目录执行。训练无需安装 CAD 工具。

```sh
python -m pip install -r simulation/swarmcycle/requirements.txt
python -m control.rl.smoke_train
python -m control.rl.train_ppo --topology single --steps 600000 --n-envs 8
```

第二条命令用两个进程跑 64 步，检查 PPO 更新、六组指令评估、权重和归一化器的保存与重载，最后用完整模型回放。临时文件会自动清理。第三条命令才会启动正式训练，内存有限时可减小 `--n-envs`。

每次训练会写入 `experiments/rl_energy/swarmcycle/<topology>/`。保留 `ppo_policy.zip`、`vec_normalize.pkl` 和 `eval_metrics.json` 三个文件。训练另一组同构型实验时用 `--out-dir` 指定新目录，避免覆盖。策略和评估记录带有构型、板卡和模型摘要的 SHA-256。换模型后应重新训练并重新计算归一化统计量。

```python
from control.rl.swarmcycle_env import SwarmCycleEnv

env = SwarmCycleEnv(topology="side_1x2", fast_xml=True)
obs, info = env.reset(seed=29)
obs, reward, terminated, truncated, info = env.step(env.action_space.sample())
env.close()
```

| 构型 | `--topology` | 观测维数 | 动作维数 |
|---|---|---:|---:|
| 单车 | `single` | 17 | 2 |
| 双车横联或纵列 | `side_1x2`、`snake_2x1` | 32 | 4 |
| 三车横联或纵列 | `side_1x3`、`snake_3x1` | 47 | 6 |
| 四车纵列、T 形或方阵 | `snake_4x1`、`t_shape_3p1`、`grid_2x2` | 62 | 8 |

物理步长 1 ms。策略每 20 ms 给出一次动作，每车按主轮、飞轮的顺序输入两个 −1 至 +1 的归一化电机力矩。动作不含磁铁开关。观测由前进与偏航指令、各车的重力方向、车轴速度、车体角速度、电机速度、后铰链状态和上次动作组成。线速度使用车体坐标。功率只估计电机正机械功和铜耗。

## 模型依据

- 采用一块 6S 电池、MAG4 Rev B、四向磁铁和独立 IMU，无外载。按 [分件规则](mass.py) 估算整车 5.03758 kg，307 个实例计重，其余 3 个用于表示净空或已计入总成的部分。IMU 位置取预留体中心，假定已安装。整车重量、重心、转子惯量和接触参数仍需实物标定。
- +X 向前，Y 沿主轮轴，+Z 向上。STEP 的 Z = 14 mm 为仿真地面。下表均以仿真地面为基准。左侧沿用装配定义的 −Y。
- 七个刚体分别为车架、主轮总成、主轮电机转动件、左右飞轮总成、飞轮电机转动件和后磁座摆头。各零件的体积中心与完整惯量张量来自装配姿态下的实体。转子惯量从车架划给相应转动件，避免重复计重。同步带质量按静止带路计入车架，传动比用关节约束表达，主轮为 3∶1，飞轮为 2∶1。
- Ø152 × 46 mm 轮胎由 STEP 的 R50 胎冠和 R7 胎肩生成，每圈 1080 段。轮胎接触采用凸支撑面，车架和磁座采用包围盒，飞轮盘采用圆柱。四向磁面位置取实际磁极端面，车距 320 mm，后摆头可被动偏航 ±30°。已连接的磁面用焊接约束模拟，未模拟磁吸过程、脱开载荷和结构柔性。

| 基准 | X / mm | Y / mm | Z / mm |
|---|---:|---:|---:|
| 整车估算重心 | −1.94 | −1.53 | 190.62 |
| 主轮轴心 | 0 | 0 | 76 |
| 左、右飞轮轴 | 0 | −90、90 | 172.557 |
| IMU 预留中心 | 52.5 | 0 | 281.5 |
| 后摆头轴线与磁面中心等高处 | −128 | 0 | 281 |
| 载荷底板上表面中心 | 0 | 0 | 313 |

## 回归结果与限制

```sh
python -m simulation.swarmcycle.verify
python -m simulation.swarmcycle.run --topology single --seconds 6 --vx 0.4 --view
```

演示使用 100 Hz 的模型控制器，去掉 `--view` 可无窗口运行。验证包含全部场景的哈希、七刚体惯量、传动、磁面对接、观测和快慢场景的短轨迹对比。八种构型的成对轨迹最大差为 0。363 个轮胎接触姿态的最大支撑高度误差约 0.00585 mm，64 组开环增益相对线性模型的最大误差约 2.50%。

**基准控制器存在直行偏航。** 给定前进 0.4 m/s、偏航 0 rad/s，八种构型均运行 6 秒未倒，末秒前进均速在 0.39998 至 0.40017 m/s 之间。下列四种构型的末秒平均偏航角速度超过 0.05 rad/s。横移和航向为 6 秒末各车的平均值。

| 构型 | 偏航角速度 / (rad/s) | 横移 / m | 航向偏差 |
|---|---:|---:|---:|
| 单车 | 0.0867 | 0.573 | 29.09° |
| 双车纵列 | 0.0810 | 0.330 | 19.87° |
| 三车纵列 | 0.0899 | 0.383 | 23.09° |
| 四车纵列 | 0.0783 | 0.279 | 17.89° |

横联、T 形和方阵满足该偏航标准。报告中的 `yaw_rate_over_limit` 单列超限构型。上述结果来自仿真基准控制器。PPO 短训练仅用于检查流程，训练包不含收敛策略。

## 在完整仓库重建

硬件导出后，在仓库根目录执行以下命令。生成器按装配分组、零件定义和放置原点匹配 STEP 与装配索引，并核对总装校核文件及清单。更换实测质量时先修改 `mass.py`。更新后重新验证并检查偏航结果，必要时同步上表。

```sh
python -m pip install -r requirements.txt
python -m simulation.swarmcycle.build
python -m simulation.swarmcycle.verify --write
python -m simulation.swarmcycle.package
python -m hardware.scripts.portal.build
```

独立包只含当前整车的运行数据和共用 Python 代码。CAD 源文件与历史实验另存于完整仓库。复现历史场景可显式选择 `--profile r1b_fit` 或 `--profile legacy`。直接调用控制器工厂时使用 `make_controller(topology, profile="swarmcycle")`。
