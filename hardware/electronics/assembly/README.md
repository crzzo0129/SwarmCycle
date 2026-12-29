# SwarmCycle 电子总装

[离线三维演示](index.html) · [主控分解](index.html#primary) · [换电](index.html#battery) · [四路配电](index.html#power) · [CAN 夹座](index.html#canable)

[电子总成 STEP](SwarmCycle_Electronics.step) 含 351 个对象，包括周边定位参考、插头和风道包络。尺寸单位为 mm。车头朝 +X，右叉朝 +Y，顶板朝 +Z。板卡安装几何按 MAG4 Rev B 建模。更换电路板时需复核安装孔、接插件与走线间隙。

零件数量与打印文件见 [整车装配说明](../../solidworks/整车/README.md)。[几何校核](check.json) 记录名义装配、部分工具通道、抽拉余量和 STEP 回读误差。制造公差、线束弯折和通电运行仍需实物验证。

## 刷新三维演示

在仓库根目录用 Python 3.12 和 Node.js 运行以下命令，从当前 STEP 生成离线页面并检查六个视图、抽拉全行程和软件渲染。刷新展示无需下载历史方案。

```powershell
.venv/Scripts/python.exe -m pip install -r requirements.txt
.venv/Scripts/python.exe -B -m hardware.electronics.assembly.build --reuse --view
node hardware/electronics/assembly/test.cjs
```

页面可直接离线打开。`reference.csv` 将 STEP 对象名称映射到件号、分组和颜色。

## 可选的参数化重建

重新生成几何、导出 SolidWorks 零件（`--sw`）或打印件（`--print`）时，需要从 [hardware-history 分支](https://github.com/crzzo0129/SwarmCycle/tree/hardware-history/archive) 取回完整的 `archive/`，临时放到仓库根目录，与 `hardware/` 同级。省略 `--reuse` 会重新生成 STEP 和校核记录，发布前还需复核整车及对应打印件。
