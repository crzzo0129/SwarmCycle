"""Build and inspect the M7 trial hardware against the checked-in R1B assembly."""
from __future__ import annotations

from collections import Counter
from hashlib import sha256
from pathlib import Path
import json
import math
import struct
import sys

if __name__ == "__main__":
    sys.dont_write_bytecode = True
HERE = Path(__file__).resolve().parent
HARDWARE = HERE.parents[1]
SOURCE = HARDWARE / "cad" / "SwarmCycle_R1B_magnetic_flat.step"
sys.path.insert(0, str(HARDWARE / "scripts"))
import build as b
if __package__:
    from . import design as d
else:
    import design as d
import OCP
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TDF import TDF_Label
try:
    from OCP.TDF import TDF_LabelSequence
except ImportError:  # OCCT 8 renamed the generated sequence type
    from OCP.collections import Sequence_TDF_Label as TDF_LabelSequence

EPS = 1e-5  # cubic mm


def leaves(path):
    """Read the same assembly occurrences as simulation/dynamics/extract_inertia.py."""
    doc = b.TDocStd_Document(b.TCollection_ExtendedString("MDTV-XCAF"))
    reader = STEPCAFControl_Reader()
    reader.SetNameMode(True)
    if reader.ReadFile(str(path)) != b.IFSelect_RetDone or not reader.Transfer(doc):
        raise ValueError(path)
    st = b.XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())

    def name(label):
        attr = b.TDataStd_Name()
        return attr.Get().ToExtString() if label.FindAttribute(b.TDataStd_Name.GetID_s(), attr) else ""

    def visit(label, parent):
        loc = parent.Multiplied(st.GetLocation_s(label))
        ref = TDF_Label()
        target = ref if st.GetReferredShape_s(label, ref) else label
        if st.IsAssembly_s(target):
            children = TDF_LabelSequence()
            st.GetComponents_s(target, children)
            for i in range(1, children.Length() + 1):
                yield from visit(children.Value(i), loc)
        else:
            shape = st.GetShape_s(target)
            yield name(label) or name(target), shape if loc.IsIdentity() else shape.Moved(loc)

    roots = TDF_LabelSequence()
    st.GetFreeShapes(roots)
    for i in range(1, roots.Length() + 1):
        yield from visit(roots.Value(i), b.TopLoc_Location())


def common(a, c):
    op = b.BRepAlgoAPI_Common(a, c)
    if not op.IsDone():
        raise RuntimeError("OCP common failed")
    return b.volume(op.Shape())


def distance(a, c):
    op = BRepExtrema_DistShapeShape(a, c)
    if not op.IsDone():
        raise RuntimeError("OCP distance failed")
    return round(op.Value(), 6)


def index(items):
    return [(key, s, b.shape_bounds(s)) for key, s in items]


def inspect(items, targets, internal=False):
    hits = []
    tests = 0
    for i, (n1, sh1, bb1) in enumerate(index(items)):
        for n2, sh2, bb2 in (targets[i+1:] if internal else targets):
            if any(bb1[j+3] <= bb2[j] + 1e-8 or bb2[j+3] <= bb1[j] + 1e-8 for j in range(3)):
                continue
            tests += 1
            vol = common(sh1, sh2)
            if vol > EPS:
                hits.append([n1, n2, round(vol, 6)])
    return {"ocp_common_count": tests, "overlap_mm3": hits}


def envelope(advance=d.TRAVEL, allowance=0.0):
    """Contain the complete continuous +X motion, with optional independent ±Y/Z mismatch."""
    a = allowance
    # The broad central prism includes both strap, pad and pack, including all
    # material above/below nominal gauge. The tongues use a separate Z band.
    pieces = [
        ("M7 body", b.box(51.2, -43.5-a, 219.6-a, 47+advance, 87+2*a, 47.4+2*a)),
        ("M7 tongues", b.box(51.5, -47.4-a, 219.7-a, 37.9+advance, 94.8+2*a, 2.6+2*a)),
    ]
    for y in (-68, 43.3):
        pieces.append((f"M7 stop {y}", b.box(90, y-a, 219.6-a, 7.2+advance, 24.7+2*a, 28.4+2*a)))
    return pieces


def lead_probes(thickness, travel=0):
    """Two optional straight side gauges. Excludes bent wires and connectors."""
    return [(f"side {sign:+d} test", b.box(85.2,
             40.3 if sign > 0 else -40.3-thickness, 250,
             25 + travel, thickness, 14)) for sign in (-1, 1)]


def validity(shape):
    if not b.BRepCheck_Analyzer(shape).IsValid():
        raise ValueError("Invalid BRep")
    ex = b.TopExp_Explorer(shape, b.TopAbs_SOLID)
    solids = 0
    while ex.More():
        solids += 1
        ex.Next()
    if not solids:
        raise ValueError("Empty component")
    return {"solids": solids, "volume_mm3": round(b.volume(shape), 6),
            "bbox_mm": [round(x, 6) for x in b.shape_bounds(shape)]}


def printable(path, shape, invert=False):
    if invert:
        rot = b.gp_Trsf()
        rot.SetRotation(b.gp_Ax1(b.gp_Pnt(), b.gp_Dir(1, 0, 0)), math.pi)
        shape = b.BRepBuilderAPI_Transform(shape, rot, True).Shape()
    move = b.gp_Trsf()
    move.SetTranslation(b.gp_Vec(*(-a for a in b.shape_bounds(shape)[:3])))
    shape = b.BRepBuilderAPI_Transform(shape, move, True).Shape()
    b.BRepMesh_IncrementalMesh(shape, 0.06, False, 0.25, True)
    stl = b.StlAPI_Writer()
    stl.ASCIIMode = False
    if not stl.Write(shape, str(path)):
        raise ValueError(path)
    # Check actual binary triangles after export, not only the BRep.
    buf = path.read_bytes()
    faces = struct.unpack_from("<I", buf, 80)[0]
    edges = Counter()
    for rec in struct.iter_unpack("<12fH", buf[84:]):
        v = [tuple(round(f, 5) for f in rec[j:j+3]) for j in (3, 6, 9)]
        if len(set(v)) != 3:
            raise ValueError(f"Degenerate triangle: {path}")
        edges.update(tuple(sorted((v[i], v[(i+1) % 3]))) for i in range(3))
    if len(buf) != 84 + 50 * faces or not faces or set(edges.values()) != {2}:
        raise ValueError(f"Open or non-manifold STL edge: {path}")
    return {"triangles": faces, "each_edge_twice": True}


def sample_parts(m6, gauge):
    # Retain both slide channels, the full entry aperture and both nut pockets,
    # stopping short of the dock plate. Clip only a COPY of the verified frame.
    crop = b.BRepAlgoAPI_Common(m6, b.box(61, -70, 214, 30, 140, 60))
    if not crop.IsDone():
        raise ValueError("M6 sample clipping failed")
    # Two open cells support the centre of the strap across the gauge.
    dummy = b.cut(gauge, *(b.box(56.2, y, 227, 36, 37, 40) for y in (-38, 1)))
    return [("M6_front_sample", crop.Shape()), ("pack_dummy_80x40x40", dummy)]


def main():
    all_parts = list(leaves(SOURCE))
    def pick(prefix):
        chosen, = [s for n, s in all_parts if n.startswith(prefix)]
        return chosen

    old_m7, old_m6, old_cell = pick("M7_"), pick("M6_"), pick("Tattu 6S")
    fixed = [(n, s) for n, s in all_parts if s is not old_m7 and s is not old_m6 and s is not old_cell]
    m7, gauge = d.make(b)
    m6 = d.add_retention_holes(b, old_m6)
    moving = [("M7", m7), ("Tattu 6S gauge", gauge), *d.trim_parts(b)]
    hardware = d.retention_parts(b)
    trial = [("M6", m6), *moving, *hardware]
    report = {
        "source": SOURCE.name,
        "source_sha256": sha256(SOURCE.read_bytes()).hexdigest(),
        "ocp": OCP.__version__, "source_occurrences": len(all_parts),
        "retained_occurrences": len(fixed), "volume_epsilon_mm3": EPS,
        "parts": {n: validity(s) for n, s in trial},
        "candidate_internal": inspect(trial, index(trial), internal=True),
        "candidate_vs_retained": inspect(trial, index(fixed)),
        "nominal_pack_tests": {},
        "sweep": {},
    }
    if report["parts"]["M7"]["solids"] != 1 or report["parts"]["M6"]["solids"] != 1:
        raise RuntimeError("A print part is disconnected")
    for source, lwh in d.SOURCES.items():
        old = d.pack(b, lwh, center_x=69.3, z=223)
        new = d.pack(b, lwh)
        report["nominal_pack_tests"][source] = {
            "lwh_mm": lwh, "old_tray_overlap_mm3": round(common(old_m7, old), 6),
            "old_tray_x_total_room_mm": round(35.8-lwh[1], 3),
            "new_tray_overlap_mm3": round(common(m7, new), 6),
            "new_tray_gap_mm": distance(m7, new),
            "gap_x_each_y_each_hatch_top_mm": [round((42-lwh[1])/2, 3), round((81.8-lwh[0])/2, 3),
                                      round(268.8-225-lwh[2], 3)],
        }
    # Verify containment by Boolean difference before relying on the swept proxy.
    shell = b.fuse(*(p for _, p in envelope(advance=0)))
    report["excess_outside_proxy_mm3"] = {n: round(b.volume(b.cut(s, shell)), 6) for n, s in moving}
    obstacles = index([*fixed, ("M6", m6)])
    for a in (0.0, 0.30, 0.50):
        report["sweep"][str(a)] = inspect(envelope(allowance=a), obstacles)
    report["sweep"]["original_m6"] = inspect(envelope(), index([("M6 original", old_m6)]))
    report["sweep"]["travel_mm"] = d.TRAVEL
    report["sweep"]["front_arm_gap_mm"] = distance(envelope()[0][1], pick("前电磁连接一体支臂"))
    report["sweep"]["m5_gap_mm"] = distance(envelope()[0][1], pick("M5_"))
    report["sweep"]["extract_end_x_clearance_mm"] = round(51.2+d.TRAVEL-max(bb[3] for _,_,bb in obstacles), 6)
    report["sweep"]["tool_access"] = inspect([
        (f"X access at {y}", b.cylinder((97.2, y, d.FASTENER_Z), b.X, 6, d.TRAVEL))
        for y in d.STATIONS], index([*fixed, ("M6", m6), *moving]))
    report["lead_probe"] = {
        "3.5x14_vs_moving": inspect(lead_probes(3.5), index(moving)),
        "3.5x14_sweep": inspect(lead_probes(3.5, d.TRAVEL), obstacles),
        "5x14_negative": inspect(lead_probes(5, d.TRAVEL), obstacles),
    }
    print(json.dumps(report, ensure_ascii=False, indent=2), flush=True)
    tests = [report["candidate_internal"], report["candidate_vs_retained"],
             report["lead_probe"]["3.5x14_vs_moving"], report["lead_probe"]["3.5x14_sweep"],
             *(report["sweep"][key] for key in ("0.0", "0.3", "original_m6", "tool_access"))]
    if any(test["overlap_mm3"] for test in tests) or max(report["excess_outside_proxy_mm3"].values()) > EPS:
        raise ValueError("Interference, see report above")
    if not report["sweep"]["0.5"]["overlap_mm3"] or not report["lead_probe"]["5x14_negative"]["overlap_mm3"]:
        raise ValueError("Negative clearance control did not collide")
    if report["sweep"]["extract_end_x_clearance_mm"] <= 0:
        raise ValueError("Tray has not cleared the front dock")
    report["stl"] = {}
    for name, shape in [("M7_drawer", m7), ("M6_nut_seats", m6)]:
        b.write_step(HERE / (name + ".step"), name, shape)
        report["stl"][name] = printable(HERE / (name + ".stl"), shape, name.startswith("M6"))
    report["trial_coupons"] = {}
    for name, shape in sample_parts(m6, gauge):
        report["trial_coupons"][name] = validity(shape)
        if report["trial_coupons"][name]["solids"] != 1:
            raise ValueError(f"Disconnected trial part: {name}")
        b.write_step(HERE / (name + ".step"), name, shape)
        report["stl"][name] = printable(HERE / (name + ".stl"), shape, name.startswith("M6"))
    # The shared writer creates every registered group, including unused ones.
    groups = b.GROUPS
    try:
        b.GROUPS = {"drawer": ("前抽屉试装", "#9592cc", (0, 0, 0))}
        path = HERE / "battery_fit.step"
        b.write_step(path, "M6 + M7 + upper limit gauge",
                     b.compound(s for _, s in trial), [("drawer", n, s, "") for n, s in trial])
        if sorted(n for n, _ in leaves(path)) != sorted(n for n, _ in trial):
            raise ValueError("Unexpected battery assembly entries")
    finally:
        b.GROUPS = groups
    (HERE / "fit_check.json").write_text(json.dumps(report, ensure_ascii=False, indent=2)+"\n", encoding="utf8")
    print("PASS: trial body and rigid path. Leads and physical samples are still unverified.")


if __name__ == "__main__":
    main()
