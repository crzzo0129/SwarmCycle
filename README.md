# SwarmCycle

**SwarmCycle: Reconfigurable Locomotion with Collectives of Balancing Unicycles**

SwarmCycle 是一套由自平衡独轮机器人组成的可重构集群平台。单车使用 Ø152 圆冠轮、双惯性飞轮和四向磁吸接口。侧向接口支持并排组合，后端铰链允许相邻车体相对偏转。

## SwarmCycle 训练模型

[整车 STEP](hardware/cad/SwarmCycle.step) · [装配索引](hardware/solidworks/整车/整车装配索引.csv) · [零件清单](hardware/solidworks/整车/整车零件清单.csv)

[SwarmCycle 训练模型](simulation/swarmcycle/README.md) · [独立训练包](outputs/SwarmCycle_training.zip) · [单车场景](simulation/swarmcycle/scene.xml) · [八种构型](simulation/swarmcycle/swarms/) · [验证记录](simulation/swarmcycle/verification_report.json)

Gymnasium 和 PPO 默认加载当前整车 STEP 生成的 MuJoCo 模型。单电池、安装独立 IMU、无外载时估重 5.038 kg。基准控制器下单车和纵列仍有直行偏航，详见训练说明。

在项目根目录运行以下命令。去掉 `--view` 可进行无窗口测试。

```sh
python -m pip install -r simulation/swarmcycle/requirements.txt
python -m simulation.swarmcycle.run --view --roll-deg 1 --pitch-deg -2
python -m control.rl.smoke_train
python -m control.rl.train_ppo --topology single
```

训练及验证所需的模型和脚本均已包含。重建模型可按训练说明执行到打包步骤，刷新硬件首页仅适用于另装完整硬件工程的工作区。复现下方论文实验时，训练脚本显式加上 `--profile legacy`。早期 Ø152 试装数据未随训练包或本次更新发布。

## 论文实验与历史硬件

![SwarmCycle 论文实验的 MuJoCo 三视图](simulation/mujoco/preview.png)

---

## 项目目录结构

项目按功能划分为六大顶层模块：

```text
SwarmCycle/
├── hardware/                    # 硬件工程：参数化 CAD、SolidWorks 原生工程、BOM 与离线 3D 演示
│   ├── cad/                     # 论文实验 STEP、1×2/2×2 跨桥、打印件 STL 与 3D 预览
│   ├── solidworks/              # SolidWorks 2025 原生特征树工程（64 零件 + 9 子装配体 + 爆炸视图）
│   ├── bom/                     # 机械与电控完整采购 BOM（Excel / CSV）及选型接线说明
│   ├── demos/                   # 离线 3D 交互拓扑演示（4 机十场景、货运全方案、16 机 Zipper 网络）
│   ├── scripts/                 # OpenCascade 参数化建模、SolidWorks COM 自动化与预览页生成脚本
│   └── legacy/                  # 早期硬件迭代归档（初版齐平机身、中央 H 车钩、Ø154 半球拱顶版）
├── simulation/                  # 动力学建模与高保真 MuJoCo 物理仿真
│   ├── swarmcycle/             # 当前训练模型、八种构型、重建脚本与验证记录
│   ├── dynamics/                # 基于 CAD 精确提取的 3×3 惯量张量与拉格朗日线性化动力学模型
│   ├── mujoco/                  # 单机 (swarmcycle_r1b.xml) 与多机编队 (swarms/*.xml) MJCF 及渲染图
│   └── scripts/                 # MJCF 自动生成、多机拓扑拼装、交叉校验与爆炸渲染脚本
├── control/                     # 统一构型感知模型控制与强化学习
│   ├── swarmcycle_controllers.py # 全构型共享 CARE LQR + 临界压弯速度调速 + 形态降维控制器
│   ├── eval_and_render_all_ctrl.py # 6 构型 8 指令标准评测与全真机 CAD 视频渲染
│   └── rl/                      # Gymnasium 多机环境 (SwarmCycleEnv)、PPO 训练与基线对比脚本
├── experiments/                 # 仿真评测基准数据 (.json)、训练轨迹 (.npz) 与高清评测视频 (.mp4)
├── paper/                       # 学术论文与实验绘图脚本
│   ├── swarmcycles/             # RSS 2027 论文 LaTeX 源码与图表（独立绑定 Overleaf Git 同步）
│   ├── scripts/                 # 论文基准测试、图表自动生成与 Overleaf 打包检查脚本
│   └── archive/                 # 历史版本论文归档
└── docs/                        # 技术报告与离线展示发布包
    ├── system_report.md         # 总体硬件收敛、拓扑机构学与四机黄金最小集场景报告
    ├── dynamics_modeling.md     # 精确刚体惯量提取与非线性/线性化动力学推导报告
    ├── control_and_turning.md   # 统一模型控制与多构型形态计算定量评估报告
    ├── pack_report.py           # 离线交互报告展示包一键构建脚本
    └── release/                 # 打包完成的离线交互 3D 展示与 STEP 压缩包
```

---

## 论文实验模块导航

### 1. 硬件 CAD、SolidWorks 与采购清单 (`hardware/`)

单机收敛构型采用 **SteadyWin DD9015-1**（3∶1 同步带驱动 Ø175×50 圆冠橡胶轮）与 **MAD M6C12 150KV**（2∶1 同步带同向驱动双 Ø100 惯性飞轮），顶部为 `Z = 400 mm` 齐平承力甲板（含 `144 × 118 × 2.5 mm` 载荷沉槽），腰部布置 `Z = 295 mm`、对接晶格距 `U = 320 mm` 的四向 24 V 电磁铁与公母同构抗剪止口，整机质量 **5.50 kg**。

| 资产 / 文档 | 路径 | 说明 |
|---|---|---|
| **单机离线三维拆解预览** | [`hardware/cad/index.html`](hardware/cad/index.html) | 浏览器离线查看 170 零件、传动、爆炸图与质心 |
| **单机总装 STEP** | [`hardware/cad/SwarmCycle_R1B_magnetic_flat.step`](hardware/cad/SwarmCycle_R1B_magnetic_flat.step) | 毫米制精确总装，带中文零件分层命名 |
| **1×2 / 2×2 跨桥与转盘** | [`bridge_1x2_viewer.html`](hardware/cad/bridge_1x2_viewer.html) · [`spmt_bridge_viewer.html`](hardware/cad/spmt_bridge_viewer.html) | 425 mm 超薄跨桥、平面推力转盘与 5 mm 弹性垫 |
| **SolidWorks 2025 原生工程** | [`hardware/solidworks/README.md`](hardware/solidworks/README.md) | 100% 原生草图特征树总装 [`SwarmCycle_R1B_MagneticFlat.SLDASM`](hardware/solidworks/SwarmCycle_R1B_MagneticFlat.SLDASM) |
| **机械采购 BOM** | [`SwarmCycle_机械采购BOM_R1B.xlsx`](hardware/bom/SwarmCycle_机械采购BOM_R1B.xlsx) · [`CSV`](hardware/bom/mechanical-bom-r1b.csv) | 含 [四向电磁铁选型](hardware/bom/electromagnet-sourcing.md) 与 [成品飞轮说明](hardware/bom/flywheel-sourcing.md) |
| **电控与配电采购 BOM** | [`SwarmCycle_电控采购BOM_R1B.xlsx`](hardware/bom/SwarmCycle_电控采购BOM_R1B.xlsx) · [`CSV`](hardware/bom/electrical-bom-r1b.csv) | 含 [供电配电、FOC 驱动选型与防烧检查清单](hardware/bom/electronics-sourcing.md) |

### 2. 离线 3D 拓扑与场景交互演示 (`hardware/demos/` & `docs/release/`)

- [`hardware/demos/four_robot_demo/index.html`](hardware/demos/four_robot_demo/index.html) — **4 机黄金最小集 10 场景全演示**（四幕性能剧本 + 连续任务动态重组）
- [`hardware/demos/swarm_demo/index.html`](hardware/demos/swarm_demo/index.html) — 基础拼接拓扑与大件货运全方案 3D 交互仿真（含 SPMT 3A/3B/3C/3D）
- [`hardware/demos/zipper_demo/index.html`](hardware/demos/zipper_demo/index.html) — 16 机 Zipper 拉链链条与双链动态网络非完整纯滚动仿真
- [`hardware/cad/cargo_support_verify/index.html`](hardware/cad/cargo_support_verify/index.html) — 地坪起伏偏载与 5 mm 弹性垫实时力学求解面板
- [`docs/release/SwarmCycle_R1B_Report_Package.zip`](docs/release/SwarmCycle_R1B_Report_Package.zip) — 完整离线汇报展示压缩包（解压双击 `index.html` 即可浏览）

### 3. 动力学建模、MuJoCo 仿真与多构型控制 (`simulation/` & `control/`)

- **解析动力学与惯量提取**：[`docs/dynamics_modeling.md`](docs/dynamics_modeling.md)（对应 [`simulation/dynamics/`](simulation/dynamics/)）
- **高保真 MuJoCo 物理模型**：[`simulation/mujoco/README.md`](simulation/mujoco/README.md)（单机 7 刚体 + 同步带约束 + 凸包圆冠胎碰撞网格，惯量误差 `< 1.4e-7 kg·m²`）
- **统一构型感知模型控制与评测**：[`docs/control_and_turning.md`](docs/control_and_turning.md)（基于同一套 CARE LQR 框架覆盖 `single`、`side_1x2/1x3`、`snake_3x1/4x1`、`t_shape_3p1`、`grid_2x2`，全真机 CAD 渲染视频位于 [`experiments/videos_ctrl/`](experiments/videos_ctrl/)）

### 4. 学术论文 (`paper/`)

- **RSS 2027 论文源码**：[`paper/swarmcycles/`](paper/swarmcycles/)（*SwarmCycle: Reconfigurable Locomotion with Collectives of Balancing Unicycles*）
- **仿真基准与图表生成脚本**：[`paper/scripts/`](paper/scripts/)

---

## 复现论文实验

环境要求：Python 3.12+，先安装依赖：

```bash
python -m pip install -r requirements.txt
```

### 1. 启动 MuJoCo 交互仿真与动力学复核

```bash
# 打开单机交互式 MuJoCo 仿真界面
python -m mujoco.viewer --mjcf=simulation/mujoco/scene.xml

# 从 CAD STEP 重新提取精确惯量、求解线性化动力学并校验 MuJoCo 模型
python simulation/dynamics/extract_inertia.py
python simulation/dynamics/dynamics_model.py
python simulation/scripts/build_mujoco.py
python simulation/scripts/compose_mjcf.py
python simulation/scripts/verify_mujoco.py
```

### 2. 运行多构型统一控制器评测

```bash
# 评估全部构型 8 指令跟踪性能并渲染全真机 CAD 视频至 experiments/videos_ctrl/
python control/eval_and_render_all_ctrl.py
```

### 3. 重建参数化 CAD、离线 3D 演示与汇报展示包

如需从零重建初始驱动几何，可从 [SteadyWin DD9015 官方页面](https://steadywin.cn/en/h-pd-172.html) 下载电机 STEP 置于 `hardware/scripts/DD9015_supplier.step`（若未放置，主线构建脚本会自动从现有总装 STEP 提取该电机实体）：

```bash
# 重建主线齐平顶四向磁吸单机 CAD 及 1×2 / 2×2 跨桥
python hardware/scripts/magnetic_flat/build_magnetic_flat.py
python hardware/scripts/magnetic_flat/build_1x2_bridge.py
python hardware/scripts/magnetic_flat/build_bridge_viewer.py

# 重建离线 3D 交互拓扑演示页并打包 docs/release/SwarmCycle_R1B_Report_Package.zip
python hardware/scripts/demos/four_robot_demo/build_demo.py
python hardware/scripts/demos/swarm_demo/build_demo.py
python hardware/scripts/demos/zipper_demo/build_demo.py
python docs/pack_report.py
```

---

## 开源许可与第三方资料

详见 [`THIRD_PARTY.md`](THIRD_PARTY.md)。
