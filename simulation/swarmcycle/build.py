"""Rebuild the training robot and all swarm scenes from the released SwarmCycle STEP."""
from __future__ import annotations

from collections import Counter, defaultdict
import csv
import math
from pathlib import Path

import numpy as np
from OCP.Bnd import Bnd_Box
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepGProp import BRepGProp
from OCP.GeomAbs import GeomAbs_Torus
from OCP.GProp import GProp_GProps
from OCP.TopAbs import TopAbs_FACE
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS

from archive.hardware.r1b_fit.wheel.crown import Crown
from archive.hardware.r1b_fit.wheel.mesh import contact_arrays, save_stl_m
from simulation.dynamics.extract_inertia import load_step_shapes, shape_inertia_at_com
from simulation.r1b_fit import dynamics
from simulation.scripts.build_mujoco import tessellate_shapes_to_stl
from . import mass, mjcf
from .model import (BELL, CONFIGS, DEFAULT, HERE, NORMALS, ROOT, read_json,
                    rigid_bodies, sha256, write_json)

STEP = ROOT / "hardware/cad/SwarmCycle.step"
ASSEMBLY = ROOT / "hardware/solidworks/整车"
CHECK = ASSEMBLY / "整车校核.json"
INDEX = ASSEMBLY / "整车装配索引.csv"
BOM = ASSEMBLY / "整车零件清单.csv"
MESH = HERE / "meshes"
# One third of a degree. At 83 rings the closed STL stays under MuJoCo's 200k face limit.
SECTORS = 1080


def rows(path):
    with path.open(encoding="utf-8-sig", newline="") as f:
        return list(csv.reader(f))[1:]


def match():
    """Match repeated part definitions by subassembly and placed origin, never STEP order."""
    audit = read_json(CHECK)
    if sha256(STEP) != audit["exports"][STEP.name]:
        raise ValueError("SwarmCycle.step differs from the verified assembly export")
    index = rows(INDEX)
    counts = Counter(r[1] for r in index)
    if (len(index) != audit["instances"] or len(counts) != audit["unique_files"]
            or counts != {r[0]: int(r[2]) for r in rows(BOM)}):
        raise ValueError("STEP inventory, assembly verification and parts list disagree")
    pending = defaultdict(list)
    for group, code, file, key, *coords in index:
        pending[group, Path(file).stem].append((key, list(map(float, coords[:3]))))
    shapes = {}
    for path, xyz, shape in load_step_shapes(STEP, with_paths=True):
        pool = pending[path[1].split("_")[0], path[-1]]
        hits = [item for item in pool if math.dist(item[1], xyz) < 1e-5]
        if len(hits) != 1 or hits[0][0] in shapes:
            raise ValueError(f"Missing or ambiguous STEP occurrence {path} at {xyz}")
        key, _ = hits[0]
        pool.remove(hits[0])
        shapes[key] = shape
    if any(pending.values()) or len(shapes) != len(index):
        raise ValueError("Incomplete STEP assembly")
    return index, shapes


def bounds(shape):
    box = Bnd_Box()
    BRepBndLib.AddOptimal_s(shape, box, False, False)
    return np.round([box.CornerMin().Coord(), box.CornerMax().Coord()], 6)


def port(center):
    x, y = center[:2]
    if abs(x) > abs(y):
        return "front" if x > 0 else "rear"
    return "right" if y > 0 else "left"


def role(group, code, center):
    if (group == "A01" and code != "MF-007") or code == "D20":
        return "wheel", "wheel_tire_visual" if code == "W01" else "wheel_hub"
    if code in {"D21", "D37", "D38"}:
        return "wheel_motor_rotor", "wheel_motor_rotor"
    if group == "A04" or code == "MF-037":
        body = "flywheel_right" if center[1] > 0 else "flywheel_left"
        return body, body + ("_disc" if code == "MF-028" else "_shaft")
    if code in {"MF-034", "MF-035", "MF-036", "M2O", "M2P"}:
        return "flywheel_motor_rotor", "flywheel_motor_rotor"
    if code.startswith("P34-"):
        side = port(center)
        return ("rear_head" if side == "rear" else "chassis"), "magnet_" + side
    if group == "A09" and code in {"MF-057A", "MF-057B", "MF-058A", "M3-10", "M3-INS", "M4-08"}:
        return "rear_head", "rear_arm"
    if group in {"A08", "A09"}:
        return "chassis", "dock"
    meshes = {
        "D22": "belts", "MF-038b": "belts", "MF-038c": "belts", "D23": "motors",
        "M2C": "motors", "M2E": "odrive", "MF-040": "battery", "MF-042": "pi",
        "MF-045": "imu", "MF-046": "mag4_b", "MF-047": "roof", "RB-M7G": "door",
        "RB-M7": "drawer", "FAN": None, "RB-WHP": "wiring", "RB-WHB": "wiring", "WHM": "wiring",
    }
    return "chassis", meshes.get(code, "electronics" if group == "A06D" else "frame")


def profile_of(tire, rim):
    """Recover the two tangent radii, verify their centerlines against the W01 toroidal faces."""
    cast = TopoDS.Face_s if hasattr(TopoDS, "Face_s") else TopoDS.Face
    faces = TopExp_Explorer(tire, TopAbs_FACE)
    radii = set()
    while faces.More():
        f = BRepAdaptor_Surface(cast(faces.Current()))
        if f.GetType() == GeomAbs_Torus:
            t = f.Torus()
            radii.add((round(t.MinorRadius(), 6), round(t.MajorRadius(), 6),
                       round(abs(t.Location().Y()), 6)))
        faces.Next()
    (shoulder, sr, sy), (crown, cr, cy) = sorted(radii)
    dx, dy, dz = np.ptp(bounds(tire), axis=0).tolist()
    profile = Crown(dx, dy, crown, shoulder, float(np.ptp(bounds(rim)[:, 2]) / 2))
    np.testing.assert_allclose([dz, sr, sy, cr, cy],
                               [dx, profile.side_r, profile.side_y, profile.center_r, 0], atol=1e-5)
    return profile


def geometry(index, shapes):
    by_code = defaultdict(list)
    for _, code, _, key, *_ in index:
        by_code[code].append(shapes[key])
    tire, = by_code["W01"]
    rim, = by_code["W02"]
    profile = profile_of(tire, rim)
    ground = float(bounds(tire)[0, 2])
    limits = {code: [bounds(s) - [0, 0, ground] for s in values]
              for code, values in by_code.items()}

    def extent(*codes, side=None):
        boxes = [b for code in codes for b in limits[code]
                 if side is None or port(b.mean(axis=0)) == side]
        return np.array([np.min(boxes, axis=(0, 1)), np.max(boxes, axis=(0, 1))])

    def center(code):
        box, = limits[code]
        return box.mean(axis=0)

    sites = {"imu_site": center("MF-045"), "payload_deck": [0, 0, extent("MF-047")[1, 2]]}
    for side, (axis, sign) in NORMALS.items():
        face, = [b for b in limits["P34-B"] if port(b.mean(axis=0)) == side]
        site = face.mean(axis=0)
        site[axis] = face[int(sign > 0), axis]
        sites["dock_" + side] = site
    origins = {"chassis": [0, 0, 0], "wheel": center("W01"), "wheel_motor_rotor": center("D21"),
               "flywheel_motor_rotor": [0, *center("MF-035")[1:]],
               "flywheel_left": [0, *center("MF-026")[1:]], "flywheel_right": [0, *center("MF-027")[1:]],
               "rear_head": [*center("MF-059B")[:2], sites["dock_rear"][2]]}
    # Verify that both disc envelopes agree with the cylindrical collision primitives.
    for side in ("left", "right"):
        disc = extent("MF-028", side=side) - origins["flywheel_" + side]
        np.testing.assert_allclose(disc, [[5, -50, -50], [10, 50, 50]], atol=1e-5)
    boxes = dict(upper_cabin=extent("MF-047"), lower_cabin=extent("RB-M6"),
                 fork_left=extent("RB-L02"), fork_right=extent("RB-R02"),
                 drive_guard=extent("M2B"), door=extent("RB-M7G"),
                 dock_front=extent("MF-055A", "MF-055B"),
                 dock_left=extent("MF-054A", "MF-054B", side="left"),
                 dock_right=extent("MF-054A", "MF-054B", side="right"),
                 rear_fork=extent("MF-056B"), rear_head=extent("MF-057A", "MF-057B", "P34-B", side="rear"))
    for i, screw in enumerate(limits["E32"]):
        boxes[f"deck_screw_{i}"] = screw

    def meters(table):
        return {key: (np.asarray(v) / 1000).round(10).tolist() for key, v in table.items()}

    tread = {k: v for k, v in profile.summary().items() if "pocket" not in k and k != "notes"}
    return dict(origins=meters(origins), sites=meters(sites), boxes=meters(boxes),
                ground_z_mm=ground, tire=tread, sectors=SECTORS), profile


def extract():
    index, shapes = match()
    geom, profile = geometry(index, shapes)
    print(f"SwarmCycle: {len(index)} STEP instances matched", flush=True)
    parts, visuals, owners = [], defaultdict(list), {}
    for group, code, _, key, *coords in index:
        shape = shapes[key]
        props = GProp_GProps()
        BRepGProp.VolumeProperties_s(shape, props)
        volume = props.Mass()
        grams, basis = mass.estimate(code, volume)
        kg = grams * .001
        com, tensor = shape_inertia_at_com(shape, kg, ground_z_mm=geom["ground_z_mm"], props=props)
        body, mesh = role(group, code, com)
        parts.append(dict(id=key, group=group, code=code, xyz_mm=list(map(float, coords[:3])),
                          body=body, mesh=mesh, volume_mm3=volume, mass_kg=kg, basis=basis,
                          com_m=com.tolist(), I_com=tensor.tolist()))
        if mesh:
            if owners.setdefault(mesh, body) != body:
                raise ValueError(f"Visual mesh spans multiple bodies: {mesh}")
            visuals[mesh].append(shape)
    variant = rigid_bodies(parts, geom["origins"])
    board, ports = CONFIGS[DEFAULT]
    variant.update(board=board, ports=ports,
                   board_mass_g=sum(p["mass_kg"] * 1000 for p in parts if p["code"] == "MF-046"))
    print("Total kg, COM m:", variant["total_locked"]["mass_kg"], variant["total_locked"]["com_m"], flush=True)
    MESH.mkdir(exist_ok=True)
    for name, group in visuals.items():
        tessellate_shapes_to_stl(group, np.array(geom["origins"][owners[name]]), MESH / (name + ".stl"),
                                 deflection_mm=.22, ground_z_mm=geom["ground_z_mm"])
    edge, t = math.radians(6), profile.transition
    angles = np.r_[np.linspace(0, edge, 16)[:-1], np.linspace(edge, t, 13)[:-1],
                   np.linspace(t, math.pi / 2, 15)]
    data = contact_arrays(profile, SECTORS, angles=np.r_[-angles[:0:-1], angles])
    geom["contact_mesh"] = save_stl_m(MESH / "wheel_tire_collision.stl", data)
    sources = [STEP, CHECK, INDEX, BOM, HERE / "mass.py"]
    return dict(
        units="kg, m, kg m^2. World axes at zero pose. I_com about COM.",
        hash_convention="SHA-256. JSON, CSV, XML and Python normalized to LF. STEP and STL byte-exact.",
        source_sha256={p.relative_to(ROOT).as_posix(): sha256(p) for p in sources},
        mesh_sha256={n: sha256(MESH / (n + ".stl")) for n in (*owners, "wheel_tire_collision")},
        cad_leaves=len(parts), parts=parts, mesh_owners=owners, geometry=geom,
        transferred_bell_spin=BELL, variants={DEFAULT: variant})


def main():
    summary = extract()
    mjcf.generate(HERE, CONFIGS, summary=summary)
    summary["scene_sha256"] = {name: sha256(HERE / name) for name in mjcf.scene_files()}
    write_json(HERE / "inertia_summary.json", summary)
    dynamics.main(HERE)


if __name__ == "__main__":
    main()
