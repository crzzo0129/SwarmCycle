"""Named, colour-coded, independent trial STEPs with solid-by-solid round trips."""
from __future__ import annotations

import numpy as np
from OCP.Quantity import Quantity_Color, Quantity_TOC_sRGB
from OCP.XCAFDoc import XCAFDoc_ColorGen

from .geometry import HERE, b, c, shape_ok, NAMES, BASES

COL = {
    "arm": "448DAD", "swing": "287977", "mag": "424D5C", "steel": "B0BFCE",
    "bush": "D8A25A", "plug": "287B58", "wire": "F39839", "loop": "F15B30",
    "plus": "E05050", "minus": "4263AF", "ref": "BCC7C8", "ring": "D6BA93"
}


def wire_items():
    from .routes import fixed, corner, rear_fork, loop, to_board, LEAD, JACKET
    # key -> (route, radius, appearance). The board sample is already in Rev B.
    return {
        **{side: (fixed(side), JACKET, "wire") for side in ("front","left","right")},
        "out": (corner("rear"), JACKET, "wire"),
        "loop": (loop(0), JACKET, "loop"),
        "in": (rear_fork(), JACKET, "wire"),
        "J3.1": (to_board(1), LEAD, "plus"),
        "J3.2": (to_board(2), LEAD, "minus")
    }


def style(k):
    if k in {"128","137","146","155"}:
        return "arm"
    if k == "156":
        return "swing"
    if k == "157":
        return "bush"
    if k in {"130","139","148","159"}:
        return "mag"
    if k in {"132","141","150","161"}:
        return "ring"
    if k in {"B97","B108"}:
        return "plug"
    if k.startswith("B"):
        return "plus" if int(k[1:]) < 79 else "minus"
    if k == "42":
        return "ref"
    return "steel"


def groups(p, labels, tubes):
    def row(k):
        key = str(k)
        return (f"{key} · {labels[key]}", p[key], style(key))

    def line(k, name):
        return (name, tubes[k], wire_items_style[k])

    wire_items_style = {k:v[2] for k,v in wire_items().items()}
    # Clip the neighbourhood only for visibility. Never use it as a production part.
    clip = b.BRepAlgoAPI_Common(p["42"], c.box(-93,-24,240,27,76,72))
    if not clip.IsDone():
        raise ValueError("M6 clipping failed")
    rear = {
        "试配 · 固定叉": [("155 · MF-056 下出线试配", p["155"], "arm"),
                        *[row(i) for i in range(162,168)]],
        "试配 · 摆头": [("156 · MF-057 斜出线及30度限位齿试配",p["156"],"swing"),
                       *[row(i) for i in range(157,162)]],
        "参考 · 局部机架与 MAG4 J3": [("42 · M6 局部剖取参考",clip.Shape(),"ref"),
                                 row("B97"), row("B108")],
        "量规 · 线束请勿制造": [
            line("out", "01 · 后磁铁侧出线"), line("loop","02 · 自由弯 78 mm"),
            line("in","03 · 固定叉回到中央"), line("J3.1","04 · J3.1 VMAG"),
            line("J3.2","05 · J3.2 SW_B"), *[row(f"B{i}") for i in range(76,82)]]
    }
    rigid = {}
    for side in ("front","left","right"):
        i = BASES[side]
        name = NAMES[side]
        rigid[f"试配 · {name}固定臂"] = [
            (f"{i} · {name}偏置槽试配",p[str(i)],"arm"),
            *[row(j) for j in range(i+1, i+9)],
            line(side, f"{name} · 至机架孔线束量规")]
    return rear, rigid


def bounds(shape):
    """Extrema from six outside planes.

    OCCT's AddOptimal can include the unused half of a trimmed torus before
    STEP export. Measure actual distances to planes when two boxes differ.
    """
    box = np.array(c.bb(shape)).reshape(2,3)
    low = box[0]-10
    size = box[1]-box[0]+20
    out = []
    for face in [0,1]:
        for axis in range(3):
            start = low.copy()
            if face:
                start[axis] += size[axis]-1
            span = size.copy()
            span[axis] = 1
            d = c.distance(shape, c.box(*start, *span))
            out.append(start[axis] - d if face else start[axis]+1+d)
    return np.array(out)


def write(file, groups, *, purpose="仅供走线评审"):
    doc = b.TDocStd_Document(b.TCollection_ExtendedString("MDTV-XCAF"))
    tool = b.XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    colors = b.XCAFDoc_DocumentTool.ColorTool_s(doc.Main())

    def named(label, name):
        b.TDataStd_Name.Set_s(label, b.TCollection_ExtendedString(name, True))
        return label

    ref = {}
    loc = b.TopLoc_Location()
    root = named(tool.NewShape(), file.stem+" · "+purpose)
    for group, records in groups.items():
        parent = named(tool.NewShape(), group)
        for name, part, kind in records:
            count = shape_ok(part, None)
            if name in ref or not count:
                raise ValueError(name)
            ref[name] = (part, count)
            item = named(tool.AddShape(part, False), name)
            rgb = [int(COL[kind][i:i+2],16)/255 for i in (0,2,4)]
            colors.SetColor(item, Quantity_Color(*rgb,Quantity_TOC_sRGB), XCAFDoc_ColorGen)
            named(tool.AddComponent(parent,item,loc), name)
        named(tool.AddComponent(root,parent,loc), group)
    tool.UpdateAssemblies()
    writer = b.STEPCAFControl_Writer()
    writer.SetNameMode(True)
    writer.SetColorMode(True)
    if not writer.Transfer(doc,b.STEPControl_AsIs) or writer.Write(str(file)) != b.IFSelect_RetDone:
        raise OSError(file)
    v_max = d_max = 0.
    count = 0
    for name, part in c.leaves(file):
        src, solids = ref.pop(name)
        shape_ok(part,solids)
        delta = np.max(np.abs(np.subtract(c.bb(part), c.bb(src))))
        if delta > .01:
            delta = np.max(np.abs(bounds(part)-bounds(src)))
        d_max = max(d_max, float(delta))
        v_max = max(v_max, abs(c.vol(part)-c.vol(src)))
        if d_max > .01 or v_max > .01:
            raise ValueError(f"STEP mismatch {name}: {d_max} mm, {v_max} mm3")
        count += 1
    if ref:
        raise ValueError(f"STEP lost components {list(ref)}")
    return dict(file=file.name, parts=count, max_extent_error_mm=round(d_max,7),
                max_volume_error_mm3=round(v_max,7))
