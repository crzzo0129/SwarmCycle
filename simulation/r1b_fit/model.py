"""Shared SI conventions and assembly configurations. No CAD or viewer dependency."""
from __future__ import annotations

import hashlib
import json
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
DEFAULT = "rev_b"
# Removing a magnet includes its fastener, face and insulating ring. Keep the
# structural arms and pivots. These are alternative builds of ONE robot.
PORTS = {"front": (147, 148, 149, 150), "rear": (158, 159, 160, 161),
         "left": (129, 130, 131, 132), "right": (138, 139, 140, 141)}
# Outward normal in each dock site's local frame (axis, sign).
NORMALS = {"front": (0, 1), "rear": (0, -1), "left": (1, -1), "right": (1, 1)}
CONFIGS = {
    "rev_b": ("B", tuple(PORTS)),
    "rev_a": ("A", tuple(PORTS)),
    "fore_aft": ("B", ("front", "rear")),
    "lateral": ("B", ("left", "right")),
}
# Insertion order defines the qpos, qvel and sensor order used by control/.
AXES = {"wheel": 1, "wheel_motor_rotor": 1, "flywheel_left": 0,
        "flywheel_right": 0, "flywheel_motor_rotor": 0, "rear_head": 2}
BODIES = ("chassis", *AXES)
# Estimated rotor bells already inside the supplier motor bodies. Transfer
# their rotational inertia, never add another motor mass or joint armature.
BELL = {"wheel_motor_rotor": 2.8e-4, "flywheel_motor_rotor": 1.0e-4}
RATIOS = {"wheel": 60 / 20, "flywheel": 40 / 20}
TORQUE_CAP = {"wheel": 1.8, "flywheel": 1.6}  # motor-side simulation bounds, N m
SPEED_CAP = {"wheel": 600 * np.pi / 30,
             "flywheel": 0.85 * 150 * 22.2 * np.pi / 30}  # motor rad/s, estimated


def read_json(path):
    return json.loads(Path(path).read_text(encoding="utf-8"))


def write_json(path, payload):
    Path(path).write_text(json.dumps(payload, ensure_ascii=False, indent=2, allow_nan=False) + "\n",
                          encoding="utf-8", newline="\n")


def sha256(path):
    path = Path(path)
    # Git text checkouts can change line endings. Hash JSON consistently,
    # while all STEP and mesh checks remain byte-exact.
    if path.suffix == ".json":
        return hashlib.sha256(path.read_bytes().replace(b"\r\n", b"\n")).hexdigest()
    with path.open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()


def shifted(inertia, mass, delta):
    d = np.asarray(delta)
    return np.asarray(inertia) + mass * (d @ d * np.eye(3) - np.outer(d, d))


def aggregate(parts):
    """Combine masses about their common COM, in parallel world axes."""
    parts = list(parts)
    mass = sum(p["mass_kg"] for p in parts)
    if mass <= 0:
        raise ValueError("Empty / massless rigid body")
    center = sum(p["mass_kg"] * np.asarray(p["com_m"]) for p in parts) / mass
    tensor = sum(shifted(p["I_com"], p["mass_kg"], p["com_m"] - center) for p in parts)
    return dict(mass_kg=mass, com_m=center.tolist(), I_com=tensor.tolist())


def spin(body, axis):
    d = np.asarray(body["com_m"]) - body["origin_m"]
    return float(shifted(body["I_com"], body["mass_kg"], d)[axis, axis])


def allowed(config, topology):
    if config not in CONFIGS:
        raise ValueError(f"Unknown assembly {config}")
    if config == "lateral":
        return topology == "single" or topology.startswith("side_")
    if config == "fore_aft":
        return topology == "single" or topology.startswith("snake_")
    return True


def rigid_bodies(parts, origins):
    groups = {}
    for name in BODIES:
        subset = [p for p in parts if p["body"] == name]
        group = aggregate(subset)
        group.update(origin_m=origins[name], ids=[p["id"] for p in subset])
        groups[name] = group
    for name, inertia in BELL.items():
        bell = np.eye(3) * 0.55 * inertia
        bell[AXES[name], AXES[name]] = inertia
        # The same axes are used for all bodies at zero joint angles.
        for body, sign in ((name, 1), ("chassis", -1)):
            g = groups[body]
            g["I_com"] = (np.asarray(g["I_com"]) + sign * bell).tolist()
    for name, g in groups.items():
        a, b, c = np.linalg.eigvalsh(g["I_com"])
        if a <= 0 or a + b <= c:
            raise ValueError(f"Unphysical inertia: {name}")
        if name in AXES:
            g["I_axis"] = spin(g, AXES[name])
    total = aggregate(groups.values())
    raw = aggregate(parts)
    for key in raw:
        np.testing.assert_allclose(total[key], raw[key], atol=1e-11, rtol=0)
    return dict(bodies=groups, total_locked=total)
