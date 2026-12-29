"""Build the offline hardware index from the approved assembly and print lists."""
import base64
import hashlib
import json
from collections import Counter
from pathlib import Path
from zipfile import ZipFile

from .print_index import PLATE, PRINT, QUAL, ROOT, SW, VEHICLE, check_plate, print_files, rows

HERE = Path(__file__).resolve().parent
CAD = ROOT / "hardware/cad"
BAY = ROOT / "hardware/electronics/assembly"
BOARD = ROOT / "hardware/electronics/mag4/rev-e"
DEMOS = ROOT / "hardware/demos"
STAND = SW / "落地支座"
LIGHT = STAND / "轻量版"
TOP = VEHICLE / "SwarmCycle.SLDASM"
REPORT = VEHICLE / "整车校核.json"
ELECTRONICS = BAY / "SwarmCycle_Electronics.step"
ZIP = ROOT / "outputs/SwarmCycle_SW2025.zip"
# Shared runtime files must travel with the pages, but aren't standalone search results.
ASSETS = (CAD / "SwarmCycle.js", DEMOS / "robot.js", HERE.parent / "viewer_lib/three-LICENSE.txt")
FOLDERS = {"models": VEHICLE / "建模", "prints": PRINT, "base": SW}


def relative(path):
    return path.relative_to(ROOT).as_posix()


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def record(path, kind, group, title=None, key=None, **meta):
    if not path.is_file() or not path.resolve().is_relative_to(ROOT):
        raise FileNotFoundError(path)
    item = dict(p=relative(path), e=path.suffix[1:].upper(), k=kind, g=group,
                t=title or path.stem.replace("_", " "), **meta)
    if key:
        item["id"] = key
    return item


def pages():
    yield record(CAD / "index.html", "page", "整车与装配", "整车三维拆解", "vehicle",
                 alias="SwarmCycle 3D 爆炸图 分组 零件")
    yield record(BAY / "index.html", "page", "整车与装配", "电子舱三维装配", "electronics",
                 alias="电子总装 电子系统 A06D MOS 3D 主控 树莓派 Pi 5 MAG4 四路供电 分电板 "
                       "降压模块 CANable IMU 开门 换电 电池 托盘 R02 边梁 螺母 热熔螺套")
    yield record(STAND / "PS01_立放预览.html", "page", "整车与装配", "落地支座与立放预览", "stand")
    yield record(LIGHT / "PS02_立放预览.html", "page", "整车与装配", "PS02 轻量支座立放预览", "lightStand")
    for folder, title, key in [
        ("four_robot_demo", "四机协同演示", "demo"),
        ("swarm_demo", "集群编队与货运", "swarm"),
        ("zipper_demo", "16 机拉链网络", "zipper"),
    ]:
        yield record(DEMOS / folder / "index.html", "page", "多机协同", title, key)


def models(result):
    yield record(TOP, "cad", "总装", "SwarmCycle 整车总装", "main", note="SolidWorks 2025")
    yield record(CAD / "SwarmCycle.step", "cad", "总装", "SwarmCycle 整车模型", "step")
    yield record(ELECTRONICS, "cad", "总装", "电子舱总成", "bayStep", alias="电子总装 A06D")
    # Select the exact dependencies of this assembly. A coincident part number
    # or another SLDASM in the same directory does not make a file current.
    refs = result["linked_sha256"]
    assemblies = sorted((Path(name) for name in refs if name.lower().endswith(".sldasm")),
                        key=lambda f: (not f.name.startswith("A"), f.name))
    for path in assemblies:
        yield record(SW / path, "cad", "子装配")
    bom = rows(VEHICLE / "整车零件清单.csv")
    if {r[4] for r in bom} != {name for name in refs if name.lower().endswith(".sldprt")}:
        raise ValueError("整车零件清单与总装引用不一致")
    for code, name, qty, group, path in bom:
        yield record(SW / path, "cad", "装配零件", f"{code}  {name}", code=code, note=f"{group} × {qty}")
    steps = {p.stem.split("_")[0]: p for p in FOLDERS["models"].glob("RB-*.step")}
    for group, code, title, qty, alias in rows(VEHICLE / "装配清单.csv"):
        yield record(steps[code], "cad", "零件 STEP", code=code, alias=f"{title} {alias}",
                     note=f"{group} × {qty}")
    for name in ("PS00_整车立放检视.SLDASM", "PS01_双叉落地支座.SLDPRT", "PS01_双叉落地支座.STEP"):
        yield record(STAND / name, "cad", "落地支座")
    for name in ("PS02_整车立放检视.SLDASM", "PS02_轻量双叉支座.SLDPRT", "PS02_轻量双叉支座.STEP"):
        yield record(LIGHT / name, "cad", "落地支座")


def prints():
    aliases = {
        "RB-M6": "分电板底座 分电板安装孔 mjpower 环框 MF-022",
        "RB-BUCL": "降压模块 长夹条 背壳 挡耳 58×44 USB 输出端 净距 58.4 mm",
        "RB-CANL": "CANable V1.0 转接器 夹座 54.5×15.5 含端子 63.5 USB-C",
        "RB-CANU": "CANable V1.0 转接器 夹座 54.5×15.5 含端子 63.5 USB-C",
    }
    meshes = print_files()
    check_plate(meshes)
    listing = rows(VEHICLE / "整车打印清单.csv")
    if len(listing) != len(meshes) or {r[0]: SW / r[1] for r in listing} != meshes:
        raise ValueError("请先更新整车打印清单")
    for code, name, use, qty, dims, model, _, digest in listing:
        if sha(SW / name) != digest:
            raise ValueError(f"打印清单需要复核 {name}")
        item = record(SW / name, "print", "整车打印件", code=code, dims=dims, state=use,
                      note=f"{use} × {qty}", alias=aliases.get(code, ""),
                      warn=use in {"几何试配", "试孔样片"})
        if model:
            item["pair"] = relative(SW / model)
        yield item
    yield record(PLATE, "print", "切片工程", "左右叉与四个夹座排盘", "plate", state="排盘",
                 note="已含 6 件", alias="RB-L02 RB-R02 RB-CANL RB-CANU RB-BUCL RB-BUCU")
    yield record(STAND / "PS01_双叉落地支座_平放打印.stl", "print", "落地支座", state="支座",
                 note="独立附件 × 1", pair=relative(STAND / "PS01_双叉落地支座.SLDPRT"))
    yield record(STAND / "PS01_H2D_单件平放.3mf", "print", "落地支座", state="支座", note="支座排盘")
    yield record(LIGHT / "PS02_轻量双叉支座_平放打印.stl", "print", "落地支座", state="支座",
                 note="轻量附件 × 1", pair=relative(LIGHT / "PS02_轻量双叉支座.SLDPRT"))
    for name in ("PS02_H2D_原参数_134g.3mf", "PS02_H2D_省料_122g.3mf"):
        yield record(LIGHT / name, "print", "落地支座", state="支座", note="轻量支座排盘，二选一")


def documents():
    for path, title, key in [
        (SW / "README.md", "SolidWorks 工程说明", "sw"),
        (SW.parent / "bom/轴承与轴系清单.md", "轴承与轴系清单", "bearings"),
        (VEHICLE / "README.md", "整车装配说明", "manual"),
        (BAY / "README.md", "电子舱装配与重建", "bayManual"),
        (PRINT / "打印说明.md", "打印说明", "guide"),
        (STAND / "README.md", "落地支座使用说明", "standManual"),
        (STAND / "PS01_打印前尺寸核对_A4.pdf", "支座尺寸核对图", "standDrawing"),
        (LIGHT / "README.md", "PS02 轻量支座使用说明", "lightManual"),
        (LIGHT / "PS02_打印前尺寸核对_A4.pdf", "PS02 轻量支座尺寸核对图", "lightDrawing"),
    ]:
        yield record(path, "doc", "装配与打印", title, key)
    for path, title, key in [
        (VEHICLE / "整车零件清单.csv", "整车零件清单", "currentBom"),
        (VEHICLE / "整车打印清单.csv", "整车打印清单", "currentPrint"),
        (VEHICLE / "整车装配索引.csv", "整车装配坐标与爆炸位移", "currentIndex"),
        (VEHICLE / "装配清单.csv", "零件与 STEP 对应表", "stepList"),
        (VEHICLE / "爆炸步骤.csv", "整车爆炸步骤", "explode"),
        (VEHICLE / "爆炸分组.json", "爆炸分组数据", "explodeGroups"),
        (REPORT, "SolidWorks 装配与引用校核", "verified"),
        (BAY / "check.json", "电子舱几何与抽拉校核", "bayCheck"),
        (QUAL / "打印网格复核.csv", "打印网格复核", "mesh"),
        (QUAL / "打印包清单.csv", "打印包清单", "manifest"),
    ]:
        yield record(path, "doc", "清单与校核", title, key)


def board():
    for filename, title in [("README.md", "MAG4 电路板版本与用途"),
                            ("rev-b/README.md", "MAG4 Rev B 整车装配说明"),
                            ("rev-b/Mag4-B.step", "MAG4 Rev B 装配模型")]:
        yield record(BOARD.parent / filename, "board", "整车装配", title)
    for filename, title, key in [
        ("Mag4-E.epro2", "MAG4 Rev E 电路工程", "pcb"),
        ("README.md", "电路板说明与装配", "rev"),
        ("Mag4-E-schematic.pdf", "电路原理图", "schematic"),
        ("Mag4-E-assembly.png", "控制板装配图", "boardImage"),
        ("Mag4-E-PCBA.step", "控制板模型", "pcba"),
        ("Mag4-E-Pi5.step", "树莓派与控制板", "pi5"),
        ("Mag4-E-top.png", "顶面布局", "pcbTop"),
        ("Mag4-E-bottom.png", "底面插件孔位", "pcbBottom"),
    ]:
        yield record(BOARD / filename, "board", "电路与装配", title, key, note="MAG4 Rev E",
                     alias="42605 PWM 树莓派 GPIO IMU 电磁铁")
    for filename, title, key in [
        ("ordering.md", "下单核对单", "ordering"),
        ("BOM.csv", "完整采购表", "ebom"),
        ("Mag4-E-Gerber.zip", "Gerber 制板文件", "gerber"),
        ("Mag4-E-SMT-BOM.csv", "SMT 贴片物料", "smt"),
        ("Mag4-E-CPL.csv", "CPL 贴片坐标", "cpl"),
    ]:
        yield record(BOARD / filename, "board", "采购与生产", title, key, note="MAG4 Rev E")


def package_files(items):
    paths = [ROOT / x["p"] for x in items] + list(ASSETS)
    for path in paths:
        if not path.is_file() or not path.resolve().is_relative_to(ROOT):
            raise FileNotFoundError(path)
    return {relative(path): path for path in sorted(paths)}


def differences(items):
    """Check deployed assets as well as model files against the local workspace."""
    current = package_files(items)
    with ZipFile(ZIP) as archive:
        existing = set(archive.namelist()) - {"index.html"}
        changed = existing ^ current.keys()
        for name in existing & current.keys():
            file = current[name]
            if archive.getinfo(name).file_size != file.stat().st_size or archive.read(name) != file.read_bytes():
                changed.add(name)
    return sorted(changed)


def data(portable=False):
    checked = json.loads(REPORT.read_bytes())
    items = [*pages(), *models(checked), *prints(), *documents()]
    by_path = {x["p"]: x for x in items}
    if len(by_path) != len(items):
        raise ValueError("Duplicate catalogue entry")
    for item in items:
        if item["k"] == "print" and "pair" in item:
            by_path[item["pair"]]["pair"] = item["p"]
    stls = {x["code"]: x["p"] for x in items if x["k"] == "print" and "code" in x}
    for item in items:
        if item["g"] == "零件 STEP" and item["code"] in stls:
            item["pair"] = stls[item["code"]]
    changed = []
    if not portable:
        if ZIP.exists():
            changed = differences(items)
            items.append(record(ZIP, "doc", "整车工程包", "SwarmCycle 整车工程包", "zip",
                                warn=bool(changed), note="与本地文件有差异" if changed else "完整解压后使用"))
        items.extend(board())
        items.append(record(ROOT / "hardware/README.md", "doc", "工程说明", "硬件维护与重建", "maintenance"))
        items.append(record(ROOT / "README.md", "doc", "工程说明", "SwarmCycle 项目说明", "read"))
        training = ROOT / "simulation/swarmcycle"
        for file, title in (
                (training / "README.md", "SwarmCycle 训练模型与 PPO 使用说明"),
                (ROOT / "outputs/SwarmCycle_training.zip", "SwarmCycle 独立训练包"),
                (training / "verification_report.json", "MuJoCo 训练模型验证记录")):
            if file.is_file():
                items.append(record(file, "doc", "仿真与训练", title))
    folders = {k: relative(path) + "/" for k, path in FOLDERS.items()}
    return dict(items=items, folders=folders, changed=changed, portable=portable,
                instances=checked["instances"], groups=len(checked["groups"]), steps=checked["explode_steps"])


def render(catalog):
    raw = json.dumps(catalog, ensure_ascii=False, separators=(",", ":")).replace("<", r"\u003c")
    template = (HERE / "portal.in").read_text(encoding="utf-8")
    image = base64.b64encode((HERE / "robot.png").read_bytes()).decode("ascii")
    archive = ""
    if not catalog["portable"]:
        archive = ('<a class="more" href="https://github.com/crzzo0129/SwarmCycle/tree/hardware-history" '
                   'target="_blank" rel="noopener">历史方案归档 · GitHub<span data-icon="external"></span></a>')
    return (template.replace("@@CATALOG@@", raw).replace("@@ROBOT@@", image)
            .replace("@@ARCHIVE@@", archive).replace("@@MAIN_PATH@@", relative(TOP))
            .replace("@@INSTANCES@@", str(catalog["instances"]))
            .replace("@@GROUPS@@", str(catalog["groups"])).replace("@@STEPS@@", str(catalog["steps"])))


def main():
    catalog = data()
    (ROOT / "index.html").write_text(render(catalog), encoding="utf-8", newline="\n")
    print("index.html", Counter(row["k"] for row in catalog["items"]))


if __name__ == "__main__":
    main()
