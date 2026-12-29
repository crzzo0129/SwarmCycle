"""Physics helpers for the balance demo, batch tests and Gymnasium integration."""
from __future__ import annotations

import math

import mujoco as mj
import numpy as np

from .model import HERE, SPEED_CAP, read_json


def support_height(tire, angle):
    """Axle support height in metres, including the R7 shoulders."""
    a = abs(angle)
    if a <= math.radians(tire["join_normal_deg"]):
        y, r = 0., tire["crown_center_r_mm"]
        rho = tire["crown_radius_mm"]
    else:
        y, r = tire["shoulder_center_y_r_mm"]
        rho = tire["shoulder_radius_mm"]
    return (rho + y * math.sin(a) + r * math.cos(a)) / 1000


def reset_pose(model, data, topology, roll=0., pitch=0., *, tire=None):
    """Set an admissible, coherent initial tilt. Radians, world yaw zero."""
    if not math.isfinite(roll + pitch) or max(abs(roll), abs(pitch)) > math.pi / 3:
        raise ValueError("Invalid ground pose")
    if roll and not (topology == "single" or topology.startswith("snake_")):
        raise ValueError("A side weld prevents a common roll with all tires grounded")
    if pitch and not (topology == "single" or topology.startswith("side_")):
        raise ValueError("A longitudinal weld prevents a common pitch with all tires grounded")
    if tire is None:
        tire = read_json(HERE / "inertia_summary.json")["geometry"]["tire"]
    mj.mj_resetData(model, data)
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    # Ry(pitch) Rx(roll): camber is the elevation of the transformed Y axle.
    camber = math.asin(math.cos(pitch) * math.sin(roll))
    h = support_height(tire, camber)
    z = h - tire["diameter_mm"] / 2000 * math.cos(roll) * math.cos(pitch)
    for j in range(0, model.nq, 13):
        data.qpos[j + 2] = z
        data.qpos[j + 3:j + 7] = [cp * cr, cp * sr, sp * cr, -sp * sr]
    mj.mj_forward(model, data)


def drive_limit(torque, speed, limit):
    """Simulation envelope only. Taper motoring torque over the last 10%.
    Opposing torque is available for braking. Never clip the state.
    """
    if torque * speed > 0 and abs(speed) > 0.9 * limit:
        return torque * max(0., (limit - abs(speed)) / (0.1 * limit))
    return torque


class Drives:
    """Map each motor to its joint by name, not to the follower's DOF."""
    def __init__(self, model):
        self.entries = []
        for a in range(model.nu):
            j = model.actuator_trnid[a, 0]
            name = model.actuator(a).name
            drive = name.removesuffix("_motor").split("_")[-1]
            self.entries.append((model.jnt_dofadr[j], SPEED_CAP[drive]))
        self.ranges = model.actuator_ctrlrange.copy()

    def command(self, torques):
        u = np.asarray(torques, dtype=float)
        if u.shape != (len(self.entries),) or not np.isfinite(u).all():
            raise ValueError("One finite shaft torque required for each actuator")
        return np.clip(u, self.ranges[:, 0], self.ranges[:, 1])

    def apply(self, data, command):
        for i, (dof, limit) in enumerate(self.entries):
            data.ctrl[i] = drive_limit(command[i], data.qvel[dof], limit)
