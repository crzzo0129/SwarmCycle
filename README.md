# SwarmCycle

[工程首页](index.html) · [整车三维拆解](hardware/cad/index.html) · [SolidWorks 总装](hardware/solidworks/整车/SwarmCycle.SLDASM) · [整车 STEP](hardware/cad/SwarmCycle.step) · [离线工程包](outputs/SwarmCycle_SW2025.zip)

SwarmCycle 是一套由自平衡独轮机器人组成的可重构集群平台。单车使用 Ø152 圆冠轮、双惯性飞轮和四向磁吸接口。侧向接口支持并排组合，后端铰链允许相邻车体相对偏转。

在 GitHub 上请先[下载整车工程包](https://github.com/crzzo0129/SwarmCycle/raw/main/outputs/SwarmCycle_SW2025.zip)并完整解压，或克隆主分支。双击根目录的 **index.html**，可按件号、名称或路径查找文件。整车、电子舱和多机演示均可离线打开。换电脑时请完整解压工程包，保留文件夹层级，再打开包内的首页。

## 硬件工程

| 任务 | 入口 | 使用说明 |
|---|---|---|
| 查看整车 | [三维拆解](hardware/cad/index.html) · [装配结构](hardware/solidworks/README.md) | 9 个功能组，136 种零件，310 个实例。选中零件后可单独查看，底部可逐步播放 45 步爆炸视图。 |
| 修改模型 | [总装](hardware/solidworks/整车/SwarmCycle.SLDASM) · [装配索引](hardware/solidworks/整车/整车装配索引.csv) | 用 SolidWorks 2025 打开总装。子装配和共享零件保留在同一工程树中。 |
| 核对用量 | [整车零件清单](hardware/solidworks/整车/整车零件清单.csv) · [轴承与轴系](hardware/bom/轴承与轴系清单.md) | 按件号核对装车实例数。几何包络、试片和线束示意需单独识别。 |
| 准备打印 | [打印说明](hardware/solidworks/整车/打印/打印说明.md) · [打印清单](hardware/solidworks/整车/整车打印清单.csv) · [打印目录](hardware/solidworks/整车/打印/) | 37 个 STL 中包含 4 个仅供几何试配的模型和 1 个底孔试片。使用 3MF 排盘时避免重复打印。 |
| 装配电子舱 | [装配说明](hardware/solidworks/整车/README.md) · [主控](hardware/electronics/assembly/index.html#primary) · [配电](hardware/electronics/assembly/index.html#power) · [换电](hardware/electronics/assembly/index.html#battery) | [电子舱 STEP](hardware/electronics/assembly/SwarmCycle_Electronics.step) 含周边定位参考。整车交换模型请用上方整车 STEP。 |
| 立放检查 | [支座预览](hardware/solidworks/落地支座/PS01_立放预览.html) · [支座说明](hardware/solidworks/落地支座/README.md) · [轻量支座 PS02](hardware/solidworks/落地支座/轻量版/README.md) | 支座是单独的停放附件。 |
| 查阅电路板 | [MAG4 Rev E 工程](hardware/electronics/mag4/rev-e/README.md) · [生产核对单](hardware/electronics/mag4/rev-e/ordering.md) · [MAG4 Rev B](hardware/electronics/mag4/rev-b/README.md) | 电路板按自身版本管理。整车与电子舱采用 Rev B 的安装几何，Rev E 的装配兼容性需另行确认。 |

## 多机交互

- [四机协同](hardware/demos/four_robot_demo/index.html)展示拼接、拆分和连续任务。
- [集群编队与货运](hardware/demos/swarm_demo/index.html)比较不同拓扑及承载方式。
- [拉链网络](hardware/demos/zipper_demo/index.html)展示链式连接与重组。

三套场景与整车拆解共用 [SwarmCycle.js](hardware/cad/SwarmCycle.js) 中的装配几何。多机页使用简化网格，运动和对接为演示用途，未验证实物承载或动态稳定性。

## 仿真、控制与论文

[SwarmCycle 训练模型](simulation/swarmcycle/README.md) · [独立训练包](outputs/SwarmCycle_training.zip) · [单车场景](simulation/swarmcycle/scene.xml) · [八种构型](simulation/swarmcycle/swarms/) · [验证记录](simulation/swarmcycle/verification_report.json)

Gymnasium 和 PPO 默认加载当前整车 STEP 生成的 MuJoCo 模型。单电池、安装独立 IMU、无外载时估重 5.038 kg。基准控制器下单车和纵列仍有直行偏航，详见训练说明。

在项目根目录运行以下命令。去掉 `--view` 可进行无窗口测试。

```sh
python -m pip install -r simulation/swarmcycle/requirements.txt
python -m simulation.swarmcycle.run --view --roll-deg 1 --pitch-deg -2
python -m control.rl.smoke_train
python -m control.rl.train_ppo --topology single
```

复现 [Ø175 论文仿真](simulation/mujoco/README.md) 请加 `--profile legacy`。早期 Ø152 试装的独立仿真包保存在[历史交付记录](https://github.com/crzzo0129/SwarmCycle/tree/hardware-history/archive/outputs/首台试装与仿真)。

[控制器](control/swarmcycle_controllers.py) · [论文动力学](docs/dynamics_modeling.md) · [构型控制与评测](docs/control_and_turning.md) · [实验结果](experiments/) · [论文](paper/swarmcycles/) · [作图与评测脚本](paper/scripts/)

## 刷新和交付

[硬件维护说明](hardware/README.md)列出模型、打印件和各展示页的生成方式。改动几何后请先更新装配校核和对应展示。仅刷新清单、工程包和首页时，在项目根目录依次执行以下命令。

```sh
python -B -m hardware.scripts.portal.print_index
python -B -m hardware.scripts.portal.package
python -B -m hardware.scripts.portal.build
```

[硬件历史分支](https://github.com/crzzo0129/SwarmCycle/tree/hardware-history) 单独保存早期模型、板卡、采购快照、验证记录和旧交付包。复现早期方案时，可[下载历史资料](https://github.com/crzzo0129/SwarmCycle/archive/refs/heads/hardware-history.zip)，只将解压后的 `archive/` 临时放到工程根目录。第三方资料及许可见 [THIRD_PARTY.md](THIRD_PARTY.md)。
