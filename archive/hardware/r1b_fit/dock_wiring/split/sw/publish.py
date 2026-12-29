"""Index, design notes and integrity reports for the standalone SOLIDWORKS kit."""
from __future__ import annotations

import argparse
import base64
from collections import Counter
import csv
import hashlib
import json
import math
from pathlib import Path
import re
from types import SimpleNamespace
import zipfile

from . import catalog, layout, wire
from .assemblies import TITLES, SUBS, contents
from .relations import design_links
from ..arm import POCKET_DIAMETER, POCKET_DEPTH, POCKET_OFFSET


DOCS = "08_清单与校验"
INDEX = "00_零件与修改索引.html"
SEATS = ("MF-054B", "MF-055B", "MF-057B")
POCKET_PARAM = "磁铁配合径@截面_磁铁安装腔"
ORIGINALS = {
    "MF-056B":["rear-fork.step"],
    "MF-057A":["rear-arm.step"], "MF-057B":["rear-seat.step"],
    "MF-055A":["front-arm.step"], "MF-055B":["front-seat.step"],
    "MF-054A":["left-arm.step","right-arm.step"],
    "MF-054B":["left-seat.step","right-seat.step"],
    "MF-059B":["rear-pin-D6.step","rear-pin-D6.stl","rear-pin-D6.3mf"],
    "MF-058A":["rear-bushing.step","rear-bushing-ID6.10.stl"],
    "MF-058B":["rear-bushing-ID6.30.stl"],
    "ASM-all":["split_docks.step"],"ASM-back":["rear_split.step"],
    "ASM-service":["reserve.step"],
}
SUBTITLE = {
    "back":"后叉、摆臂、磁座、销轴与衬套。装配默认使用内径 6.10 mm 的标准衬套。",
    "nose":"前向接收端。母锥、分体连接面和背锁件可分别查看。",
    "side":"一套零件共用两次。右侧安装绕局部 X 轴翻转 180°，公母轨位置对调。",
    "all":"含车架、四个对接端、MAG4 端子与线束。以零偏航位置核对安装和走线。",
    "service":"安装位置保持不变。八根舱内引线各增加 20 mm，后部活动 U 弯保持 78 mm。",
}


def read(file):
    return Path(file).read_text(encoding="utf-8")


def load(file):
    return json.loads(read(file))


def sha(file):
    return hashlib.sha256(file.read_bytes()).hexdigest()


def sheet(dest, header, data):
    with dest.open("w",newline="",encoding="utf-8-sig") as f:
        w = csv.writer(f)
        w.writerow(header)
        w.writerows(data)


def units(k,v):
    name = k.split("@")[0]
    if name in ("回转角","线道方位角","拔模角"):
        return round(math.degrees(v),6),"°"
    if name=="列数":
        return int(round(v)),"列"
    return round(v*1000,6),"mm"


def picture(folder,name):
    file = folder/"shots"/(name+".png")
    return "data:image/png;base64,"+base64.b64encode(file.read_bytes()).decode("ascii")


def equations(record):
    links = record.get("links")
    if links is None:
        p = SimpleNamespace(names=[n for n,_ in record["features"]])
        links = [f'"{k}" = {v}' for k,v in design_links(p)]
    values = {}
    for eq in links:
        left, right = eq.split("=",1)
        values[left.strip().strip('"')] = right.strip().replace('"','')
    if len(values)!=record["equations"] or set(values)-record["dims"].keys():
        raise RuntimeError((record["id"],"equations",values))
    return values


def check_reports(out,scratch):
    models = catalog.catalogue()
    records = []
    expected = {i.path.as_posix() for i in models}
    if expected!={k.relative_to(out).as_posix() for k in out.rglob("*.SLDPRT")}:
        raise ValueError("Part list does not match")
    for m in models:
        d = load(scratch/(m.key+".json"))
        assert d["id"]==m.key and d["warnings"]==0
        assert d["sha256"]==sha(out/m.path) and d["bodies"]==m.bodies
        assert d["edit"]["name"]==m.target
        if m.key in SEATS:
            assert units(POCKET_PARAM,d["dims"][POCKET_PARAM][0])==(POCKET_DIAMETER,"mm"), m.key
        if m.key=="P34-A":
            assert units(m.target,d["dims"][m.target][0])==(34.0,"mm"), m.key
        links = equations(d)
        assert all(t[1]==(1 if k in links else 2) for k,t in d["dims"].items()), m.key
        if set(d["surface_kinds"])-{"4001","4002","4005"}:
            raise ValueError((m.key,"check non-analytic face type",d["surface_kinds"]))
        assert not d.get("visible_references"), (m.key,d.get("visible_references"))
        assert all(x["status"]==3 or m.folder in (catalog.WIRES,catalog.LONG)
                   for x in d["sketches"].values())
        records.append((m,d))
    asm = load(scratch/"assemblies.json")
    assert {a["name"] for a in asm}==set(TITLES)
    for a in asm:
        assert (out/a["file"]).is_file()
        assert a["warnings"]==0 and a["transform_error"]<1.e-7
    geom = load(scratch/"sections.json")
    assert len(geom)==98
    for k,v in geom.items():
        part = k.split("/")[0]
        assert v["mtime"]==(scratch/(part+".step")).stat().st_mtime_ns
        assert not v["mismatches"] and v["through"]>0, (k,v["mismatches"][:1])
        assert v["rel"]<.00001 and v["centroid_mm"]<.001 and v["surface_bound_mm"]<.005,(k,v)
    return records,asm,geom


def describe(out,scratch,records,asm,geom):
    docs = out/DOCS
    docs.mkdir(exist_ok=True)
    sheets = []
    all_dims = []
    checks = []
    profiles = Counter()
    goods = []
    photos = []
    for s,d in records:
        dims = d["dims"]
        eq = equations(d)
        sources = {}
        for relation in d["links"]:
            name,*refs = re.findall(r'"([^"]+@[^"]+)"',relation)
            if not refs or set(refs)-dims.keys():
                raise ValueError((s.key,"unknown equation input",relation))
            sources[name] = list(dict.fromkeys(refs))
        sketches = d["sketches"]
        profiles.update(r["status"] for r in sketches.values())
        arcs = sum(r["arcs"] for r in sketches.values())
        tangencies = sum(r["tangencies"] for r in sketches.values())
        target_value, unit = units(s.target,dims[s.target][0])
        sheets.append([s.key,s.name,s.folder,s.qty,d["file"],s.detail,s.target,target_value,unit,
                       len(d["features"]),len(sketches),len(dims),len(eq),arcs,tangencies])
        edit = d["edit"]
        checks.append([s.key,d["warnings"],d["bodies"],sum(q["status"]==3 for q in sketches.values()),
                       len(sketches),edit["name"],edit["from_mm"],edit["to_mm"],d["volume"],edit["edited_mm3"],
                       "通过",d["sha256"]])
        tree = []
        for i,(full,(val,_)) in enumerate(dims.items()):
            key,feature = full.split("@")
            value,u = units(full,val)
            formula = eq.get(full,"")
            all_dims.append([s.key,s.name,feature,key,value,u,"方程联动" if formula else "直接驱动",formula,full])
            if not tree or tree[-1][0]!=feature:
                tree.append([feature,[]])
            tree[-1][1].append([key,value,u,formula,sources.get(full,[])])
        more = s.detail
        if s.key in SEATS:
            more += (f" 安装腔 Ø{POCKET_DIAMETER:g} mm，配 Ø34 mm 电磁铁。"
                     f"居中时单边间隙 {(POCKET_DIAMETER-34)/2:.2f} mm。")
            if s.key=="MF-054B":
                more += f" 注意 V 形母槽口中心处，至安装腔边缘仅余 {18.05-POCKET_DIAMETER/2:.2f} mm。"
        if s.key.startswith("J"):
            route,r = wire.path(s.key)
            more += f" 本文件的路径长 {route.length:.3f} mm，扫描直径 {2*r:.2f} mm。"
        goods.append(dict(id=s.key,label=s.name,group=s.folder,doc=d["file"],qty=s.qty,note=more,
                          target=s.target,value=target_value,unit=unit,tree=tree,
                          feat=[t[0] for t in d["features"]],arcs=arcs,links=len(eq),dims=len(dims),
                          free=sum(x["status"]==2 for x in sketches.values()),pic=picture(scratch,s.key)))
    for a in sorted(asm,key=lambda row:row["file"]):
        k = a["name"]
        child_counts = Counter(("ASM-" if i.key in SUBS else "")+i.key for i in contents(k))
        assert sum(child_counts.values())==a["top"]
        photos.append(dict(id="ASM-"+k,label=TITLES[k][3:].replace("_"," · "),group=catalog.ASSY,doc=a["file"],
                           children=list(child_counts.items()),
                           qty=a["parts"],note=SUBTITLE[k],pic=picture(scratch,"ASM-"+k),top=a["top"],
                           steps=a.get("explode_steps",0),
                           exploded=picture(scratch,"EXP-"+k) if a.get("explode_steps") else ""))
    for row in photos+goods:
        row["originals"] = ORIGINALS.get(row["id"],[])
    assert {key for a in photos for key,_ in a["children"]} <= {it["id"] for it in photos+goods}
    sheet(docs/"01_零件清单.csv",["图号","名称","目录","标准装配数量","文件","用途","常改参数","原值","单位",
                                      "特征数","草图数","尺寸数","联动数","圆弧数","相切数"],sheets)
    sheet(docs/"02_全部尺寸.csv",["图号","名称","特征或草图","尺寸","原值","单位","控制方式","联动表达式","完整参数名"],all_dims)
    sheet(docs/"03_修改与重建.csv",["图号","打开警告","实体数","完全定义草图","草图总数","试改参数","原值mm","试值mm",
                                     "原体积mm3","试值体积mm3","重建","原文件SHA256"],checks)
    sections = [[k,*[v[f] for f in ("ref_volume","sw_volume","delta_mm3","centroid_mm","rays",
                        "through","edge_mm","surface_bound_mm")],len(v["mismatches"])] for k,v in sorted(geom.items())]
    sheet(docs/"04_基准几何复核.csv",["零件及原首项","基准体积mm3","回读体积mm3","体积差mm3","质心距离mm","射线总数",
                                     "穿过实体","同射线最大交点差mm","采样点距对应面上界mm","交点数不符"],sections)
    actual = layout.all_items()
    alt = layout.leads(True)[:8]
    sheet(docs/"05_装配位置与原件.csv",["图号","对应STEP条目","装配","X_mm","Y_mm","Z_mm","绕Z角度","先绕局部X角度"],
          [[i.key," + ".join(i.refs),"留线替代" if i in alt else "标准",*i.transform()] for i in actual+alt])
    edited = load(scratch/"edited.json")
    sheet(docs/"06_接口联动试改.csv",["图号","修改入口","原值mm","试值mm","核验的跟随尺寸及实测值mm","试改体积mm3","试改后孔心X坐标mm"],
          [[r["key"],r["name"],r["from_mm"],r["to_mm"],
            " · ".join(f"{k} = {v:g}" for k,v in r["followers"].items()) or "单项驱动校核",r["edited_mm3"],
            " / ".join(str(x) for x in r.get("x_mm",[]))]
           for r in edited])
    kinds = sum((Counter(r["surface_kinds"]) for _,r in records),Counter())
    sheet(docs/"07_曲面与草图.csv",["图号","平面","圆柱面","圆环面","原生圆弧","相切约束","完整圆","完全定义草图","保留调形草图"],
          [[s.key,*[r["surface_kinds"].get(k,0) for k in ("4001","4002","4005")],
            *[sum(sk[tag] for sk in r["sketches"].values()) for tag in ("arcs","tangencies","circles")],
            *[sum(sk["status"]==state for sk in r["sketches"].values()) for state in (3,2)]]
           for s,r in records])
    sheet(docs/"08_装配复核.csv",["装配","一级组件数","零件实例数","爆炸步骤数","打开警告","最大变换元素偏差"],
          [[a["file"],a["top"],a["parts"],a["explode_steps"],a["warnings"],a["transform_error"]] for a in asm])
    facts = dict(tori=kinds["4005"],cylinders=kinds["4002"],planes=kinds["4001"],
                 edits=len(edited),parts=len(records),assemblies=len(asm),features=sum(len(r["features"]) for _,r in records),
                 dimensions=len(all_dims),defined=profiles[3],free=profiles[2],
                 links=sum(r["equations"] for _,r in records),arcs=sum(g["arcs"] for g in goods),
                 lines=sum(r["rays"] for r in geom.values()),maxgap=max(v["surface_bound_mm"] for v in geom.values()),
                 maxhit=max(v["edge_mm"] for v in geom.values()),maxvol=max(abs(v["delta_mm3"]) for v in geom.values()),
                 maxt=max(a["transform_error"] for a in asm))
    (scratch/"facts.json").write_text(json.dumps(facts,ensure_ascii=False,indent=1),encoding="utf-8")
    return photos+goods,facts


def notes(out,scratch,rows,facts,asm):
    def part(key):
        f = next(a for a in rows if a["id"]==key)
        return f'[{f["label"]}]({f["doc"]})'
    groups = [("后座",["MF-056B","MF-057A","MF-057B"]),
              ("铰链",["MF-059B","MF-058A","MF-058B","MF-060R"]),
              ("前座",["MF-055A","MF-055B"]),
              ("左、右侧",["MF-054A","MF-054B"])]
    links = "\n".join(f"| {g} | "+" · ".join(part(k) for k in keys)+" |" for g,keys in groups)
    source_table = "\n".join("| "+" · ".join(f"`{file}`" for file in files)+" | "+part(k)+" |"
                             for k,files in ORIGINALS.items())
    md = f"""# SwarmCycle R1B 分体磁座

[图形索引]({INDEX}) · {part('ASM-back')} · {part('ASM-all')} · {part('ASM-service')}

在 **SOLIDWORKS 2025** 中生成并重新打开。几何单位为 mm。先完整解压，再在 SOLIDWORKS 中打开 `07_装配参考` 里的装配，或者从前六个目录直接打开单件。所有 SLDPRT 都能独立编辑，不依赖脚本、外部方程文件或原 STEP。保留目录结构和文件名，便于装配找到引用件。

## 常用件

| 位置 | 源零件 |
|---|---|
{links}

左右共用 MF-054A 和 MF-054B 各一份源文件，每种使用两件。右侧是在装配里绕局部 X 轴翻转 180°，修改通用零件会同时影响左右两边。若只改一侧，先在 SOLIDWORKS 中为那一侧建立独立副本。{part('ASM-side')} 和 {part('ASM-nose')} 也能单独打开。

## 用原文件名查找

可把旧文件名直接粘贴进图形索引的搜索框。下表按零件功能对应，打印文件的摆放方向和原点可能不同。`reserve.step` 的八条舱内路径已合并到留线版的完整走线中。

| 原交换件或打印件 | 对应原生文件 |
|---|---|
{source_table}

## 查看拆分关系

打开后座、前座或侧座的机械子装配。切换到**配置管理器**，展开当前配置，右击爆炸视图并选择展开或折叠。后座有 10 步，前座和侧座各有 6 步。文件默认折叠。爆炸图展示零件层次和朝向，挡圈按包络分离，实物拆装仍要考虑卡簧开口和线束牵连。索引中的装配图也可以切换到爆炸状态。

## 从哪里改

1. 在特征树展开相应特征，编辑其“截面”或“路径”草图。双击对应尺寸，在数值框中输入新值。拉伸长度、起面偏距和扫描直径可直接编辑实体特征。
2. 如尺寸由方程式控制，到 **工具 → 方程式** 查看源尺寸。在图形索引里点击联动表达式中带下划线的尺寸名，可以逐级找到驱动尺寸。下表及[参数表]({DOCS}/02_全部尺寸.csv)列出了入口。局部方程仅在本文件内生效。
3. 用 **Ctrl + Q** 强制重建。检查切口、薄壁、轴向间隙和线束通道，再回到装配重建。改变两个独立零件的配合尺寸时，需要分别检查两边。

| 需要调整 | 零件及入口 | 初始尺寸与联动 |
|---|---|---|
| 销轴 | MF-059B → 销头与销杆、挡圈槽刀口 | 销杆 Ø6、头径 Ø9.4、头厚 1.4、头下 26.2。环槽单独回转切除，槽底 Ø4.8、宽 1.1、始于头下 24.5。 |
| 打印衬套 | MF-058A 或 MF-058B → 衬套同心环 | 外径 Ø7.90、长 13。A 内径 Ø6.10，B 内径 Ø6.30。装配只用 A，B 只放大内孔。 |
| 轴与座孔 | MF-056B → 上下耳共轴销孔，MF-057A → 可换衬套座孔 | 叉耳孔 Ø6.30，摆臂孔 Ø8。改轴径时复查两处及挡圈，改衬套外径时复查摆臂孔。 |
| 后叉和限位 | MF-056B → 连杆与圆头叉耳、叉口与限位肩。MF-057A → 转角限位齿 | 铰点距法兰 38，耳端 R10，叉口 13.6，摆臂腹板 13。孔心跟随铰点。修改限位后重核摆角。 |
| 前、侧连杆 | MF-055A、MF-054A → 路径_双圆弧相切过渡 | 分体端 R5.5，根部 R12。斜面上两段圆弧与直线相切。同一路径控制外壁和内孔，线孔初始 Ø4.6。 |
| 前、侧磁座 | MF-055B、MF-054B → 路径_磁铁出线圆弧、装线槽圆顶、装线槽阶梯底 | 弯曲半径 5.5。槽宽、槽顶位置及留唇随相关尺寸联动。前座母锥和侧座公母 V 轨各有独立特征。 |
| 后座出线 | MF-057B → 路径_磁座转向与下引 | 真实三维草图。磁铁线根处两点定位，转弯 R6.5、下引 R7、中间直段 0.5、出口直段 2。护管 Ø8.4 与内孔共用路径。 |
| 下引与活动段 | MF-056B → 路径_后叉下引弯道。J3-U → 路径_活动U弯 | 后叉 R9。活动 U 弯为独立半圆和两条相切直线，原路径长 78。调整后需重新核对总长与运动。 |
| 电磁铁安装腔 | MF-054B、MF-055B、MF-057B → {POCKET_PARAM} | 四个方向均为 Ø{POCKET_DIAMETER:g}，配 Ø34 电磁铁，居中时单边间隙 {(POCKET_DIAMETER-34)/2:.2f}。切除特征起面偏距 {POCKET_OFFSET:g}、切除深度 {POCKET_DEPTH:g}，槽底轴向间隙 0.05。 |
| 分体连接 | 各磁座 → 热熔嵌件双盲孔，各连杆 → 分体螺钉双通孔 | 每座两颗 M3×10，通孔 Ø3.5，嵌件孔 Ø4.5，横纵中心距均 32。 |

**侧座试打前请检查薄边。** 左右共用磁座的 V 形母槽口中心到安装腔边缘仅余 {18.05-POCKET_DIAMETER/2:.2f} mm。在切片预览中检查这段边缘能否连续成形。后座公锥端面中心截面对应的边宽为 {19.-POCKET_DIAMETER/2:.2f} mm。

## 目录与坐标

- **01、02** 是试装结构和后座铰链。打印的销轴、衬套只作无载配合检查。挡圈为简化包络。关节承载、磨损、打印收缩和实际线根还需要实物确认。
- **03** 是外购件的几何参考。磁铁分杯体、磁极和隔磁环。P34-B 保留内外两个不相连的磁极实体。紧固件、嵌件和磁铁只描述安装外形，未包含真实螺纹、滚花和内部电磁结构。装配数量不能当作已购数量。
- **04** 是基准走线。**05** 的八根引线分别替换同编号普通版，舱内各多留 20 mm。J2 前、J3 后、J4 左、J5 右。每条路径对应一根线，原始 STEP 的连续分段在此合并。后部穿过铰接区的 J3-OUT、J3-U、J3-IN 三件是双线共用的 Ø3.2 包络。其余单线绝缘外径按 Ø1.30 参考。几何路径长度不含另计的剥线和安装预算。
- **06** 是新版 M6 上框、MAG4 Rev B 板框与端子。上框原点在四路磁铁轴线交点。电路制造仍用原电子设计数据。
- **07** 是固定位置参考装配。三份机械子装配以各自车架法兰为原点，局部 X 指向吸附面，Z 指向车顶。四向装配用整车坐标，磁铁轴线高度为 295。后座处于零偏航，装配未设运动副或线束变形求解。
- **08** 包含[零件清单]({DOCS}/01_零件清单.csv)、[尺寸与方程]({DOCS}/02_全部尺寸.csv)、[逐件重建]({DOCS}/03_修改与重建.csv)、[几何复核]({DOCS}/04_基准几何复核.csv)及[原件映射与装配坐标]({DOCS}/05_装配位置与原件.csv)。变换按局部 X 旋转、全局 Z 旋转、平移的顺序执行。

## 核验范围

- {facts['parts']} 个独立 SLDPRT 和 {facts['assemblies']} 个 SLDASM 已在 SOLIDWORKS 中重新打开并重建。标准与留线装配各包含 89 个零件实例。两种位置表都核对了文件引用和变换矩阵。
- {facts['features']} 个实体或阵列特征，{facts['dimensions']} 个命名尺寸，{facts['links']} 条文件内方程。{facts['defined']} 张草图完全定义。{facts['free']} 张导线三维草图保留中间段的调形自由度，首尾定位，弯曲半径可改。
- 逐面读取原生实体，得到 {facts['planes']} 个平面、{facts['cylinders']} 个圆柱面、{facts['tori']} 个圆环面。草图中共 {facts['arcs']} 段真实圆弧，完整圆单独统计。详见[曲面与草图]({DOCS}/07_曲面与草图.csv)和[装配复核]({DOCS}/08_装配复核.csv)。
- 每个零件至少试改一个驱动尺寸，检查实体数、体积变化及重建错误，再关闭且不保存试改。CSV 单独记录测试时的改值，交付件保留基准尺寸。索引及表格记录交付时的状态，手工改件后不会自动刷新。
- 另做了 {facts['edits']} 组[关键接口试改]({DOCS}/06_接口联动试改.csv)，包括孔心联动、槽宽、弯曲半径和板端孔阵列。试改后恢复原值并再次重建。
- 用 SOLIDWORKS 重新导出的 STEP 与基准几何比对。包含分体装配 109 个源条目、8 条舱内备选路线和 Ø6.30 衬套。前后左右共 98 组比较，{facts['lines']:,} 条采样射线，交点数量不符为零。最大同射线交点差 {facts['maxhit']:.6g} mm，最大采样点到对应曲面距离上界 {facts['maxgap']:.6g} mm。几何抽样和体积核对不能证明所有公差或承载性能。
"""
    (out/"README.md").write_text(md,encoding="utf-8")
    templ = read(Path(__file__).with_name("index.in.html"))
    data = json.dumps(rows,ensure_ascii=False,separators=(",",":")).replace("<","\\u003c")
    (out/INDEX).write_text(templ.replace("__KIT__",data),encoding="utf-8")


def publish(out,scratch,archive):
    records,asm,geom = check_reports(out,scratch)
    rows,facts = describe(out,scratch,records,asm,geom)
    notes(out,scratch,rows,facts,asm)
    archive.parent.mkdir(exist_ok=True,parents=True)
    with zipfile.ZipFile(archive,"w",zipfile.ZIP_DEFLATED,compresslevel=6) as zipout:
        for f in sorted(out.rglob("*")):
            if f.is_file() and not f.name.startswith(("~",".")):
                zipout.write(f,Path(out.name)/f.relative_to(out))
    with zipfile.ZipFile(archive) as z:
        assert z.testzip() is None
        assert sum(k.endswith(".SLDPRT") for k in z.namelist())==len(records)
        assert sum(k.endswith(".SLDASM") for k in z.namelist())==len(asm)
    print(facts,archive,archive.stat().st_size,flush=True)


if __name__=="__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("out",type=Path)
    parser.add_argument("scratch",type=Path)
    parser.add_argument("archive",type=Path)
    args = parser.parse_args()
    publish(args.out,args.scratch,args.archive)

