# SwarmCycle 硬件维护

[工程首页](../index.html) · [SolidWorks](solidworks/README.md) · [电子舱](electronics/assembly/README.md) · [电路板](electronics/mag4/rev-e/README.md) · [历史方案](https://github.com/crzzo0129/SwarmCycle/tree/hardware-history)

## 模型来源

- [SwarmCycle.SLDASM](solidworks/整车/SwarmCycle.SLDASM) 是整车设计源。子装配按功能保留件号，清单中的路径相对 `hardware/solidworks`。落地支座是单独附件。
- [SwarmCycle.step](cad/SwarmCycle.step) 是整车交换模型。STEP 内一个零件可以有多个实体，重复件会复用同一零件定义，实体数和装配实例数的含义不同。
- [电子舱 STEP](electronics/assembly/SwarmCycle_Electronics.step) 含板卡、线束、周边定位和检查包络。电路板工程按自身版本管理，整车里的 MF-046 使用 MAG4 Rev B 的几何。
- [三维拆解](cad/index.html)和多机页共用整车网格。单车页的主轮、飞轮和铰链按装配轴线运动。同步带与线束用静态装配形状表示。轻量网格用于多机展示，轮胎保留完整网格。
- [打印目录](solidworks/整车/打印/)保存装车件、试片与试配件。[轻量支座 PS02](solidworks/落地支座/轻量版/README.md)另提供两种排盘。

## 刷新交互展示

以下命令在仓库根目录执行。普通离线浏览不需要 Python、Node 或 SolidWorks。单独刷新页面样式时可直接用现有几何。

```sh
python -B -m hardware.scripts.viewer.build
python -B -m hardware.electronics.assembly.build --reuse --view
python hardware/scripts/demos/four_robot_demo/build_demo.py
python hardware/scripts/demos/swarm_demo/build_demo.py
python hardware/scripts/demos/zipper_demo/build_demo.py
node hardware/electronics/assembly/test.cjs
node hardware/scripts/demos/test.cjs
```

整车几何更新时，先在 SolidWorks 中检查引用、干涉、合拢状态和爆炸位移，再同步[装配索引](solidworks/整车/整车装配索引.csv)、[爆炸步骤](solidworks/整车/爆炸步骤.csv)与[分组](solidworks/整车/爆炸分组.json)。分组每行按顺序保存轴编号（X、Y、Z 分别为 0、1、2）、有向位移 mm 和实例下标。下标从 0 开始，不计 CSV 表头。

在已安装 SolidWorks 2025 的 Windows 环境，用 Python 3.12 运行以下命令。导出脚本在独立会话只读打开总装，写到新目录。下一次导出请另选一个空目录。

```powershell
python -m pip install -r hardware/scripts/viewer/requirements.txt
python -B -m hardware.scripts.viewer.extract tmp/sw_export
python -B -m hardware.scripts.viewer.build --cache tmp/sw_export
```

核对新导出的 `tmp/sw_export/SwarmCycle.step` 后，用它更新 [整车 STEP](cad/SwarmCycle.step)。装配几何有变化时，重新检查三维页面、电子舱和打印件，并更新 [整车校核](solidworks/整车/整车校核.json)中对应的校验值与实测结果。需要更新首页图片时，使用装有 Playwright 和 Chromium 的 Node 环境运行 `node hardware/scripts/portal/render_cover.cjs`，可用 `CHROME_PATH` 指定 Chrome。

## 复现早期输入

查看页面、从现行 STEP 刷新三维展示、生成工程包以及重建训练模型均可直接在主分支完成。重新生成电子舱参数化几何、部分试配件或论文实验的原始 CAD 时，请先[下载历史分支](https://github.com/crzzo0129/SwarmCycle/archive/refs/heads/hardware-history.zip)。只将其中的 `archive/` 解压到工程根目录，与 `hardware/` 同级。完成后可以移除这份临时目录。历史分支中的 `hardware/electronics/mag4/` 是旧版板卡，请保留主分支的装车与打样资料。

## 工程包

```sh
python -B -m hardware.scripts.portal.print_index
python -B -m hardware.scripts.portal.package
python -B -m hardware.scripts.portal.build
```

打印检查使用 NumPy。发布脚本逐一核对原生引用、导出文件、爆炸位移、打印件、排盘与离线链接，再写入[整车工程包](../outputs/SwarmCycle_SW2025.zip)。跨电脑时请完整解压。板卡生产文件通过仓库首页单独查阅。电路板工程、旧试装与历史交付包不随整车包分发。
