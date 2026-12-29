"""Regenerate the two replacement wheel assemblies and the dimensional audit.

Run with Python 3.12 and cadquery-ocp-novtk. Inputs are never modified.
"""

import argparse
from dataclasses import asdict
from functools import lru_cache
import json
import math
from pathlib import Path
import sys

if __package__:
    from .design import Fit, REPLACE, make
    from .crown import tire_and_rim, tire
else:
    from design import Fit, REPLACE, make
    from crown import tire_and_rim, tire

HERE = Path(__file__).resolve().parent
HW = HERE.parents[1]
sys.path.insert(0, str(HW / "scripts"))
import build as b
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.gp import gp_Ax1
try:
    from OCP.TDF import TDF_LabelSequence
except ImportError:
    from OCP.collections import Sequence_TDF_Label as TDF_LabelSequence

STEP = HW / "cad" / "SwarmCycle_R1B_magnetic_flat.step"
bb = lru_cache(None)(b.shape_bounds)


def load_original():
    # This particular R1B STEP stores definitions in vehicle coordinates.
    doc = b.TDocStd_Document(b.TCollection_ExtendedString("MDTV-XCAF"))
    reader = STEPCAFControl_Reader()
    reader.SetNameMode(True)
    if reader.ReadFile(str(STEP)) != b.IFSelect_RetDone or not reader.Transfer(doc):
        raise OSError(STEP)
    tool = b.XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    labels = TDF_LabelSequence()
    tool.GetShapes(labels)
    parts = []
    for i in range(1, labels.Length() + 1):
        label = labels.Value(i)
        if not tool.IsSimpleShape_s(label):
            continue
        name = b.TDataStd_Name()
        if not label.FindAttribute(b.TDataStd_Name.GetID_s(), name):
            raise ValueError("Unlabelled source solid")
        parts.append((name.Get().ToExtString(), tool.GetShape_s(label)))
    if len(parts) != 167 or sum(n in REPLACE for n, _ in parts) != 8:
        raise ValueError("Original R1B assembly changed. Recheck replacement set.")
    kept = [(n, s) for n, s in parts if n not in REPLACE]
    by_name = dict(kept)
    for name, y0, y1 in (("滚动轮 60T 从动轮", -40, -29), ("滚动轮 20T 主动轮", -40, -29),
                         ("滚动轮 459 mm 节线同步带", -39, -30), ("右6001轴承内圈", 41, 49),
                         ("左6001轴承内圈", -49, -41)):
        if max(abs(bb(by_name[name])[i] - v) for i, v in ((1, y0), (4, y1))) > .001:
            raise ValueError("Reference positions changed: " + name)
    return kept


def overlap(a, c):
    if any(min(bb(a)[i+3], bb(c)[i+3]) - max(bb(a)[i], bb(c)[i]) < 1e-6 for i in range(3)):
        return 0.0
    op = b.BRepAlgoAPI_Common(a, c)
    if not op.IsDone():
        raise ValueError("Common operation failed")
    return b.volume(op.Shape())


def distance(a, c):
    op = BRepExtrema_DistShapeShape(a, c)
    if not op.IsDone():
        raise ValueError("Distance operation failed")
    return round(op.Value(), 6)


def verify_tire(shape, profile, out):
    """Measure the actual STEP against a plane, independent of the arc formula.

    Rotated BRep bounding boxes can overestimate the trimmed crown extent.
    Use closest points, never the rotated bounding box, to check rolling height.
    """
    file = out / "tire_crowned.step"
    b.write_step(file, "WHEELTEC crowned tire - fit estimate", shape)
    solid = b.read_step(file)
    z = b.WHEEL_Z
    radius, half = profile.diameter/2, profile.width/2
    expected = (-radius, -half, z-radius, radius, half, z+radius)
    delta = max(abs(x-y) for x,y in zip(bb(solid), expected))
    if not b.BRepCheck_Analyzer(solid).IsValid() or delta > 1e-4:
        raise ValueError("Crown dimensions changed after export")
    axis = gp_Ax1(b.gp_Pnt(0,0,z), b.gp_Dir(1,0,0))
    # Keep a positive gap at every angle so the lowest point is well-defined.
    plane_z = z-radius-half-10
    size = profile.diameter + profile.width
    ground = b.box(-size,-size,plane_z-5,2*size,2*size,5)
    transition = math.degrees(profile.transition)
    poses = []
    for deg in sorted(set(range(-30,31)) | {-transition, transition}):
        tr = b.gp_Trsf()
        tr.SetRotation(axis,math.radians(deg))
        tilted = b.BRepBuilderAPI_Transform(solid,tr,False).Shape()
        op = BRepExtrema_DistShapeShape(tilted,ground)
        if not op.IsDone() or op.NbSolution()<1:
            raise ValueError("Missing ground witness")
        ref = profile.contact(deg)
        height = z-plane_z-op.Value()
        expected_pt = (0., ref["world_y_from_axle_mm"], z-ref["axle_height_mm"])
        error = min(math.dist(op.PointOnShape1(k).Coord(),expected_pt)
                    for k in range(1,op.NbSolution()+1))
        if error>.002 or abs(height-ref["axle_height_mm"])>.0001:
            raise ValueError(f"Contact mismatch at {deg} degrees, point error {error:g} mm")
        poses.append(dict(**ref, step_height_mm=height, point_error_mm=error))
    return dict(**profile.summary(), step=file.name, volume_mm3=b.volume(solid),
                bounds_mm=bb(solid), max_dimension_error_mm=delta,
                max_point_error_mm=max(r["point_error_mm"] for r in poses),
                max_height_error_mm=max(abs(r["step_height_mm"]-r["axle_height_mm"]) for r in poses),
                poses=poses)


def common_metrics(fit):
    """All heights are from the candidate ground plane. Stock CAD axes unchanged."""
    r_static = fit.loaded_radius or fit.diameter / 2
    r = fit.rollout_per_rev / math.tau if fit.rollout_per_rev else fit.diameter / 2
    ground = b.WHEEL_Z - r_static
    ratio = 60 / 20
    speed = 600 / ratio / 60 * math.tau * r / 1000
    dr = b.pitch_radius(60) - b.pitch_radius(20)
    step = b.belt_length(b.WHEEL_C, b.pitch_radius(60), b.pitch_radius(20))
    if not math.isclose(step, 459, abs_tol=1e-6):
        raise ValueError("Stock pulley pitch length changed")
    return {
        "nominal_or_input_dimensions": asdict(fit),
        "vertical_reference_mm": {
            "source_ground_z": 2.5, "free_ground_z": b.WHEEL_Z - fit.diameter / 2,
            "ground_z_used": ground, "height_change": 2.5 - ground,
            "axle_height": r_static, "dock_height": 295 - ground, "deck_height": 400 - ground,
            "bridge_height": 425 - ground, "fork_bottom_height": 68 - ground,
        },
        "ideal_kinematics_no_slip": {
            "effective_radius_mm": r,
            "distance_per_motor_rev_mm": math.tau * r / ratio,
            "at_600_motor_rpm_m_per_s": speed,
            "scale_vs_original": r / 87.5,
            "odometry_overestimate_if_radius_unchanged_pct": 100 * (87.5 / r - 1),
            "ideal_force_per_wheel_torque_N_per_Nm": 1000 / r,
        },
        "belt": {
            "pitch_mm": 3, "driver_teeth": 20, "driven_teeth": 60,
            "ratio": ratio, "centre_distance_mm": b.WHEEL_C, "pitch_length_mm": step,
            "belt_teeth": round(step / 3), "belt_centre_y_mm": -34.5,
            "belt_width_mm": 9, "nominal_flange_to_belt_edge_mm": (11 - 2 * .9 - 9) / 2,
            "driver_wrap_deg": 180 - 2 * math.degrees(math.asin(dr / b.WHEEL_C)),
            "driver_contact_teeth_geometric": 20 * (.5 - math.asin(dr / b.WHEEL_C) / math.pi),
        },
        "stock_plane_sensitivity_mm": [
            {"symmetric_pulley_total_width": w,
             "20T_inboard_gap_to_adapter": 5.5 - w / 2,
             "60T_outboard_gap_to_bearing_excluding_shim": 6.5 - w / 2,
             "60T_gap_after_1mm_shim": 5.5 - w / 2,
             "60T_gap_to_tire": 34.5 - w / 2 - fit.width / 2}
            for w in (11, 12, 13, 15)
        ],
        "reverse_mount_hub_to_60T_gap_mm": 29 - fit.width / 2 - fit.projection,
    }


def qualify(kept, fit, route, out):
    new = make(b, route, fit)
    tyre, rim = tire_and_rim(b, new[0][1])
    if overlap(tyre,rim) > 1e-5 or distance(tyre,rim) > 1e-5:
        raise ValueError("Tire/rim interface is inconsistent")
    for name, s, _ in new:
        if not b.BRepCheck_Analyzer(s).IsValid() or b.volume(s) <= 0:
            raise ValueError("Invalid new part: " + name)
    tests = 0
    hits = []
    others = list(kept)
    for name, s, _ in new:
        for other, t in others:
            tests += 1
            v = overlap(s, t)
            if v > 1e-4:
                hits.append([name, other, v])
        others.append((name, s))

    # Overbound any tire/rim detail at any angle by a full circular cylinder.
    # This is independent of the web, bolt holes, axial spacers and coupling.
    outer = b.cylinder((0, -fit.width / 2, b.WHEEL_Z), b.Y, fit.diameter / 2, fit.width)
    gaps, tire_gaps = {}, {}
    for name, s in kept:
        if name.startswith(("M1_", "M2_后跨桥", "M3_前跨桥", "滚动轮 60T", "滚动轮 459")):
            gaps[name] = distance(outer, s)
            tire_gaps[name] = distance(tyre, s)
            if tire_gaps[name] + 1e-4 < gaps[name]:
                raise ValueError("Tire outside conservative clearance")
    minus, plus = fit.seats(route)
    spacers = [1, 29 - minus, 41 - plus]
    stack = sum(spacers) + 11 + minus + plus
    if abs(stack - 82) > 1e-6:
        raise ValueError("Open axial stack")
    select = {"wheel": [], "drive": []}
    for name, s in kept:
        if name.startswith(("60T轮端", "左Ø12", "右Ø12", "左轮轴定位", "右轮轴定位", "左6001", "右6001")):
            select["wheel"].append((name, s))
        if name.startswith(("滚动轮 60T", "滚动轮 20T", "滚动轮 459")):
            select["drive"].append((name, s))
    if sum(map(len, select.values())) != 14:
        raise ValueError("Unexpected stock drive contents")
    select["wheel"].extend((name, s) for name, s, _ in new)
    records = [(g, name, s, "") for g, entries in select.items() for name, s in entries]
    filename = f"wheel_{route}.step"
    if not hits:
        # Restrict XCAF to the two groups present, then restore the base library.
        groups = b.GROUPS
        try:
            b.GROUPS = {k: groups[k] for k in select}
            b.write_step(out / filename, f"R1B wheel {route} - fit study",
                         b.compound(s for _, _, s, _ in records), records)
        finally:
            b.GROUPS = groups
    return {
        "route": route, "status": "geometric_candidate_only" if not hits else "interference",
        "spacer_lengths_mm": spacers, "stack_mm": stack,
        "seat_coordinates_y_mm": [-minus, plus],
        "between_tire_and_60T_mm": 29 - fit.width / 2,
        "hub_to_right_bearing_mm": 41 - plus,
        "closed_tire_envelope_distances_mm": gaps,
        "crowned_tire_distances_mm": tire_gaps,
        "parts_replaced": 8, "kept_original_parts": len(kept),
        "new_parts": [{"name": n, "mass_budget_g": m} for n, _, m in new],
        "tested_pairs_including_bbox_rejects": tests,
        "overlaps_above_0.0001_mm3": hits,
        "step_readback_bounds_and_volume": filename if not hits else None,
        "step_components": len(records) if not hits else None,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--fit", type=Path, help="Overrides for Fit in millimetres and grams")
    parser.add_argument("--out", default="reference", help="Subfolder under wheel/")
    args = parser.parse_args()
    out = (HERE / args.out).resolve()
    if out.parent != HERE or (args.fit and out == HERE / "reference"):
        parser.error("Use a separate direct child folder, e.g. --out trial_01 for measured data")
    out.mkdir(exist_ok=True)
    if args.fit and any(out.iterdir()):
        parser.error("Use a new or empty trial folder to avoid mixing different measurement runs")
    cfg = Fit(**(json.loads(args.fit.read_text(encoding="utf-8-sig")) if args.fit else {}))
    cfg.validate()
    results = common_metrics(cfg)
    tyre = tire(b,cfg.profile())
    results["tire"] = verify_tire(tyre, cfg.profile(), out)
    original = load_original()
    failed = False
    for route in ("A", "B"):
        try:
            results[route] = qualify(original, cfg, route, out)
        except ValueError as ex:
            results[route] = {"status": "blocked", "reason": str(ex)}
        failed |= results[route]["status"] != "geometric_candidate_only"
        print(route, results[route]["status"])
    (out / "audit.json").write_text(json.dumps(results, ensure_ascii=False, allow_nan=False, indent=2)
                                    + "\n", encoding="utf-8")
    return int(failed)


if __name__ == "__main__":
    sys.exit(main())
