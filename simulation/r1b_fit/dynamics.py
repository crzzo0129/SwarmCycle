"""Small-angle, no-slip reduction of the seven bodies in the fit assembly.

This calculation is independent of MuJoCo. verify.py checks both 2x2 mass
matrices against projections of the compiled, unconstrained mass matrix.
"""
from __future__ import annotations

import math

import numpy as np

from .mjcf import DAMPING
from .model import (HERE, RATIOS, SPEED_CAP, TORQUE_CAP, read_json, sha256,
                    write_json)


def reduction(bodies, mode, radius):
    """Columns are tilt rate and follower rate relative to the chassis."""
    if mode == "pitch":
        axis = np.array([0., 1., 0.])
        translation = np.array([radius, 0., 0.])
        scale = {"wheel": 1, "wheel_motor_rotor": RATIOS["wheel"]}
    elif mode == "roll":
        axis = np.array([1., 0., 0.])
        translation = np.zeros(3)
        scale = {"flywheel_left": 1, "flywheel_right": 1,
                 "flywheel_motor_rotor": RATIOS["flywheel"]}
    else:
        raise ValueError(mode)
    mass = np.zeros((2, 2))
    damping = 0.
    for name, b in bodies.items():
        com = np.array(b["com_m"])
        s = scale.get(name, 0)
        omega = np.column_stack([axis, axis * s])
        vel = np.column_stack([np.cross(axis, com),
                               translation + s * np.cross(axis, com - b["origin_m"])])
        mass += b["mass_kg"] * vel.T @ vel + omega.T @ b["I_com"] @ omega
        damping += DAMPING.get(name, 0.0002) * s * s
    return mass, damping


def linear(bodies, mode, radius, grav):
    mass, damping = reduction(bodies, mode, radius)
    # Locally average the small rotor imbalance in the potential energy.
    # MJCF retains the actual off-axis tensors and eccentricities at all phases.
    a = np.zeros((4, 4))
    a[0, 1] = a[2, 3] = 1.
    b = np.zeros((4, 1))
    a[[1, 3], 0] = np.linalg.solve(mass, [grav, 0.])
    a[[1, 3], 3] = np.linalg.solve(mass, [0., -damping])
    b[[1, 3], 0] = np.linalg.solve(mass, [0., 1.])
    if mode == "pitch":
        # x_axle = R * (theta + relative wheel angle)
        transform = np.eye(4)
        transform[2:, :] = np.tile(radius * np.eye(2), 2)
        a = transform @ a @ np.linalg.inv(transform)
        b = transform @ b
        labels = ["pitch", "pitch_rate", "axle_x", "axle_vx"]
    else:
        retained = [0, 1, 3]
        a, b = a[np.ix_(retained, retained)], b[retained]
        labels = ["roll", "roll_rate", "mean_relative_flywheel_rate"]
    pole = float(np.max(np.linalg.eigvals(a).real))
    return dict(states=labels, M0=mass.tolist(), A=a.tolist(), B=b.tolist(),
                unstable_pole_per_s=pole, damping_Nms=damping, gravity_Nm_per_rad=grav)


def derive(variant, geometry):
    bodies = variant["bodies"]
    total = variant["total_locked"]
    mass = total["mass_kg"]
    x, y, z = total["com_m"]
    r = geometry["origins"]["wheel"][2]
    rc = geometry["tire"]["crown_radius_mm"] * 1e-3
    nw, nf = RATIOS["wheel"], RATIOS["flywheel"]
    iw = bodies["wheel"]["I_axis"]
    iwm = bodies["wheel_motor_rotor"]["I_axis"]
    ifly = sum(bodies[k]["I_axis"] for k in ("flywheel_left", "flywheel_right"))
    ifm = bodies["flywheel_motor_rotor"]["I_axis"]
    # Quasi-static trim; lateral and longitudinal force balance are decoupled
    # to first order. Discrete mesh contacts may slightly shift this estimate.
    # No-spin contact estimate at small lean, for scheduling only. It varies
    # with contact slip, longitudinal acceleration and lateral COM offset.
    critical = math.sqrt(9.81 * (z - rc) * r / (z + (iw + nw * iwm) / (mass * r)))
    return dict(mass_kg=mass, com_m=[x, y, z], radius_m=r, crown_radius_m=rc,
                control_period_s=0.01, nominal_carve_m_s=critical,
                major_radius_m=r - rc, wheel_perimeter_m=2 * math.pi * r,
                motor_rad_per_m=nw / r, ratios=RATIOS, torque_cap_Nm=TORQUE_CAP,
                speed_cap_rad_s=SPEED_CAP, trim_pitch_rad=-math.atan2(x, z - r),
                trim_roll_rad=math.atan2(y, z - rc),
                spin_kg_m2=dict(wheel=iw, wheel_motor=iwm, flywheel_pair=ifly,
                                flywheel_motor=ifm, reflected_wheel=iw + nw**2 * iwm,
                                reflected_flywheel_pair=ifly + nf**2 * ifm),
                pitch_linear=linear(bodies, "pitch", r, mass * 9.81 * (z - r)),
                roll_linear=linear(bodies, "roll", r, mass * 9.81 * (z - rc)))


def main(here=HERE):
    from control.swarmcycle_controllers import compute_exact_lqr_gains
    path = here / "inertia_summary.json"
    summary = read_json(path)
    results = dict(units="SI; B is per N m at follower. 100 Hz DARE gains are motor-side.",
                   inertia_sha256=sha256(path), variants={})
    for name, variant in summary["variants"].items():
        d = derive(variant, summary["geometry"])
        kp, kr = compute_exact_lqr_gains(d)
        d["motor_lqr_pitch"] = kp.tolist()
        d["motor_lqr_roll"] = kr.tolist()
        results["variants"][name] = d
        print(name, "pitch", kp.round(5), "roll", kr.round(5))
    write_json(here / "dynamics_results.json", results)


if __name__ == "__main__":
    main()
