"""Inspect the actual SwarmCycle STEP, in mm. Local +s points outwards."""
from __future__ import annotations

from collections import defaultdict
import hashlib
import json
import math
from pathlib import Path

import numpy as np
from OCP.IntCurvesFace import IntCurvesFace_ShapeIntersector
from OCP.gp import gp_Lin, gp_Dir, gp_Pnt
from OCP.TopAbs import TopAbs_SOLID

from archive.hardware.r1b_fit import core as c

b = c.b
HERE = Path(__file__).resolve().parent
STEP = c.D / "R1B_fit.step"
MASS = c.D / "mass.json"
BOARD = c.HW.parents[1] / 'hardware' / "electronics/mag4/rev-b/Mag4-B.step"
PIVOT = (-128., 0., 295.)
Z = 295.
BASES = dict(left=128, right=137, front=146, rear=155)
ROT = dict(left=-90, right=90, front=0, rear=180)
NAMES = dict(left="左", right="右", front="前", rear="后")
MOVING = {str(i) for i in range(156, 162)}
EPS = 1e-5  # mm³


def digest(path):
    data = path.read_bytes()
    if path.suffix == ".json":
        data = data.replace(b"\r\n", b"\n")
    return hashlib.sha256(data).hexdigest()


def sources():
    """Match repeated part names by centroid. Rev B replaces the Rev A group."""
    rows = json.loads(MASS.read_text(encoding="utf-8"))["after"]["rows"][:-1]
    entries = defaultdict(list)
    for row in rows:
        entries[row["part"]].append(row)
    parts, labels = {}, {}
    for name, shape in c.leaves(STEP):
        prop = b.GProp_GProps()
        b.static(b.BRepGProp, "VolumeProperties", shape, prop)
        center = prop.CentreOfMass().Coord()
        options = entries[name]
        row = min(options, key=lambda r: math.dist(center, r["center_mm"]))
        if math.dist(center, row["center_mm"]) > 1e-4:
            raise ValueError(f"Stale part {name}")
        options.remove(row)
        key = row["id"]
        if key.startswith("A") or key in ("C3", "C5", "C6"):
            continue
        labels[key], parts[key] = name, shape
    if any(entries.values()) or len(rows) != 259:
        raise ValueError("Recheck the fit STEP and BOM")
    for i, (name, shape) in enumerate(c.leaves(BOARD)):
        labels[f"B{i}"], parts[f"B{i}"] = name, shape
    if len(parts) != 287 or "J3.1" not in labels["B76"] or "J3.2" not in labels["B79"]:
        raise ValueError("Changed MAG4 Rev B geometry")
    return parts, labels


def world(side, point):
    """(s, lateral, height above the dock centre) to vehicle coordinates."""
    s, v, h = point
    x, y = {"left": (v, -s), "right": (-v, s), "front": (s, v), "rear": (-s, -v)}[side]
    return np.array((x, y, Z+h), dtype=float)


def yaw(shape, degrees):
    return c.move(shape, yaw=degrees, pivot=PIVOT) if degrees else shape


def cylinder(a, z, r):
    delta = np.subtract(z, a)
    return c.cyl(tuple(a), tuple(delta), r, float(np.linalg.norm(delta)))


def axis_probe(side, begin, end, r):
    return cylinder(world(side, (begin, 0, 0)), world(side, (end, 0, 0)), r)


def shape_ok(shape, count=1):
    if not b.BRepCheck_Analyzer(shape).IsValid() or c.vol(shape) <= EPS:
        raise ValueError("Invalid geometry")
    solids = b.TopExp_Explorer(shape, TopAbs_SOLID)
    n = 0
    while solids.More():
        n += 1
        solids.Next()
    if count is not None and n != count:
        raise ValueError(f"Expected {count} solid(s), got {n}")
    return n


def axis_hits(shape, side="rear", origin=(0, 0, 0), direction=(1, 0, 0), lo=0, hi=180):
    a = world(side, origin)
    v = world(side, np.add(origin, direction)) - a
    inter = IntCurvesFace_ShapeIntersector()
    inter.Load(shape, 1e-7)
    inter.Perform(gp_Lin(gp_Pnt(*a), gp_Dir(*v)), lo, hi)
    if not inter.IsDone():
        raise ValueError("Axis trace failed")
    return sorted({round(inter.WParameter(i), 6) for i in range(1, inter.NbPnt()+1)})


def interference(gauge, parts, tol=EPS):
    result = {}
    for k, part in parts.items():
        v = c.common(gauge, part)
        if v > tol:
            result[k] = round(v, 7)
    return result


def report(path, data):
    path.write_text(json.dumps(data, ensure_ascii=False, allow_nan=False, indent=2)+"\n",
                    encoding="utf-8", newline="\n")
