"""Check SwarmCycle's CAD inventory, compiled physics and default training path."""
from __future__ import annotations

import argparse
import csv
from collections import Counter

import mujoco as mj
import numpy as np
from scipy.linalg import expm
from scipy.signal import cont2discrete

from control.rl.swarmcycle_env import SwarmCycleEnv
from control.swarmcycle_controllers import quat_to_rpy
from simulation.r1b_fit.runtime import reset_pose
from simulation.r1b_fit.verify import (collision_probe, dock_probe, drive_tests, locked,
                                       near, nominal_case, require, ride_case, support_sweep)
from simulation.scripts.compose_mjcf import TOPOLOGIES
from .mass import estimate
from .model import (DEFAULT, HERE, ROOT, SPEED_CAP, TORQUE_CAP, aggregate,
                    read_json, sha256, write_json)
from .run import Ride


def inventory(summary):
    """Reconcile by assembly occurrence, including repeated fasteners and route references."""
    parts = summary["parts"]
    by_id = {p["id"]: p for p in parts}
    codes = Counter(p["code"] for p in parts)
    groups = Counter(p["group"] for p in parts)
    require((len(parts), len(by_id), len(codes), len(groups)) == (310, 310, 136, 9),
            "SwarmCycle requires 310 distinct assembly instances, 136 part codes and 9 groups")
    sources = summary["source_sha256"]
    index = "hardware/solidworks/整车/整车装配索引.csv"
    required = {index, "hardware/cad/SwarmCycle.step", "hardware/solidworks/整车/整车校核.json",
                "hardware/solidworks/整车/整车零件清单.csv", "simulation/swarmcycle/mass.py"}
    require(required <= sources.keys(), "Missing assembly or mass provenance")
    checkout = (ROOT / "hardware").is_dir()
    for path, digest in sources.items():
        if checkout or not path.startswith("hardware/"):
            require(sha256(ROOT / path) == digest, f"Changed model input: {path}")
    if checkout:
        with (ROOT / index).open(encoding="utf-8-sig", newline="") as f:
            rows = list(csv.reader(f))[1:]
        require(Counter(row[3] for row in rows) == Counter(by_id.keys()), "Assembly ID mismatch")
        for group, code, _, key, x, y, z, *_ in rows:
            p = by_id[key]
            require((p["group"], p["code"]) == (group, code), key)
            near(p["xyz_mm"], [float(x), float(y), float(z)])

    owners = summary["mesh_owners"]
    require({p["mesh"] for p in parts if p["mesh"]} == set(owners), "Unassigned visual mesh")
    require(set(summary["mesh_sha256"]) == {*owners, "wheel_tire_collision"}, "Mesh manifest")
    for name, digest in summary["mesh_sha256"].items():
        require(sha256(HERE / "meshes" / (name + ".stl")) == digest, f"Changed mesh: {name}")
    scenes = {"scene.xml", "SwarmCycle.xml"}
    scenes.update(f"swarms/{name}{suffix}.xml" for name in TOPOLOGIES for suffix in ("", "_fast"))
    require(scenes == summary["scene_sha256"].keys(), "Incomplete scene manifest")
    for path, digest in summary["scene_sha256"].items():
        require(sha256(HERE / path) == digest, f"Changed scene: {path}")
    for p in parts:
        grams, basis = estimate(p["code"], p["volume_mm3"])
        require(p["volume_mm3"] > 0 and p["basis"] == basis, p["id"])
        near(p["mass_kg"], grams / 1000)
        if p["mesh"]:
            require(owners[p["mesh"]] == p["body"], p["id"])
    for code, bodies in {"W01": ["wheel"], "MF-028": ["flywheel_left", "flywheel_right"],
                         "MF-040": ["chassis"], "MF-045": ["chassis"], "MF-046": ["chassis"],
                         "MF-047": ["chassis"], "MF-035": ["flywheel_motor_rotor"]}.items():
        require(sorted(p["body"] for p in parts if p["code"] == code and p["mass_kg"] > 0)
                == bodies, f"Missing or misplaced {code}")
    return dict(instances=len(parts), part_codes=len(codes), groups=dict(groups),
                massless_references=sum(p["mass_kg"] == 0 for p in parts),
                source_files_checked=checkout, visual_meshes=len(owners), xml_files=len(scenes))


def geometry(m, d, owners):
    """Ground-referenced STEP dimensions, independent of the generated metadata."""
    for body, pos in {"wheel": [0, 0, 76], "flywheel_left": [0, -90, 172.556583],
                      "flywheel_right": [0, 90, 172.556583], "rear_head": [-128, 0, 281]}.items():
        near(1000 * d.body(body).xpos, pos, 1e-5)
    near(1000 * d.body("wheel_motor_rotor").xpos[[0, 2]], [0, 243.95], 1e-5)
    near(1000 * d.body("flywheel_motor_rotor").xpos[1:], [0, 186], 1e-5)
    for name, pos in {"imu_site": [52.5, 0, 281.5], "payload_deck": [0, 0, 313],
                      "dock_left": [0, -160, 281], "dock_right": [0, 160, 281],
                      "dock_front": [160, 0, 281], "dock_rear": [-160, 0, 281]}.items():
        near(1000 * d.site(name).xpos, pos, 1e-5)
    for name, z in (("lower_cabin", [201, 309]), ("upper_cabin", [309, 313])):
        geom = m.geom("col_" + name)
        near(1000 * (d.geom_xpos[geom.id, 2] + np.array([-1, 1]) * geom.size[2]), z, 1e-5)

    # MuJoCo may recenter and rotate STL vertices at compile time.
    require(m.nmesh == len(owners) + 1, "Unexpected mesh count")
    bounds = []
    for mesh, body in owners.items():
        g = m.geom("vis_" + mesh).id
        k = m.geom_dataid[g]
        require(m.geom_bodyid[g] == m.body(body).id and k == m.mesh("m_" + mesh).id, mesh)
        start = m.mesh_vertadr[k]
        v = m.mesh_vert[start:start + m.mesh_vertnum[k]]
        world = v @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g]
        bounds.extend((world.min(axis=0), world.max(axis=0)))
    envelope = 1000 * np.array([np.min(bounds, axis=0), np.max(bounds, axis=0)])
    near(envelope, [[-160, -163.8, 0], [175, 163.8, 318]], .25)
    near(m.joint("rear_head_joint").range, np.radians([-30., 30.]))
    for a in np.radians([-30., 30., 0.]):
        d.joint("rear_head_joint").qpos[0] = a
        mj.mj_forward(m, d)
        near(d.site("dock_rear").xpos, [-.128 - .032 * np.cos(a), -.032 * np.sin(a), .281])
    return envelope.tolist()


def dynamics(m, d, dyn):
    """Project the compiled generalized inertia and check the sampled feedback poles."""
    full = np.empty((m.nv, m.nv))
    mj.mj_fullM(m, d, full)
    results = {}
    for mode, tilt, driven, ratios, indices in (
        ("pitch", 4, [0, 6, 7], [.076, 1., 3.], [0, 1, 3]),
        ("roll", 3, [8, 9, 10], [1., 1., 2.], [0, 1, 2]),
    ):
        basis = np.zeros((m.nv, 2))
        basis[tilt, 0] = 1.
        basis[driven, 1] = ratios
        linear = dyn[mode + "_linear"]
        error = basis.T @ full @ basis - linear["M0"]
        near(error, 0, 2e-8)
        a = np.asarray(linear["A"])[np.ix_(indices, indices)]
        b = np.asarray(linear["B"])[indices] * ratios[-1]
        ad, bd, *_ = cont2discrete((a, b, np.eye(3), np.zeros((3, 1))), .01)
        poles = np.linalg.eigvals(ad - bd @ np.array([dyn["motor_lqr_" + mode]]))
        radius = float(max(abs(poles)))
        require(radius < 1, f"Unstable {mode} feedback at 100 Hz")
        results[mode] = dict(matrix_max_error=float(np.max(abs(error))), pole_radius=radius)
    return results


def assembly(summary, dyn):
    m = mj.MjModel.from_xml_path(str(HERE / "scene.xml"))
    d = mj.MjData(m)
    mj.mj_forward(m, d)
    v = summary["variants"][DEFAULT]
    require((m.nbody, m.nq, m.nv, m.nu, m.neq, m.nsensor) == (8, 13, 12, 2, 3, 15), "Scene layout")
    require(v["board"] == "B" and len(v["ports"]) == 4, "Expected Rev B and four docks")
    mass, center, tensor = locked(m, d)
    for props in (aggregate(summary["parts"]), v["total_locked"]):
        near(mass, props["mass_kg"])
        near(center, props["com_m"])
        near(tensor, props["I_com"], 2e-8)
    near(mass, dyn["mass_kg"])
    near(center, dyn["com_m"])
    for name, body in v["bodies"].items():
        items = [p for p in summary["parts"] if p["body"] == name]
        require(Counter(body["ids"]) == Counter(p["id"] for p in items), name)
        # Rotor inertia is apportioned separately, without moving any mass or COM.
        raw = aggregate(items)
        near(raw["mass_kg"], body["mass_kg"])
        near(raw["com_m"], body["com_m"])
        near(m.body(name).mass[0], body["mass_kg"])
        near(d.body(name).xipos, body["com_m"])
        rotation = d.body(name).ximat.reshape(3, 3)
        near(rotation @ np.diag(m.body(name).inertia) @ rotation.T, body["I_com"], 2e-8)
    near(d.sensor("imu_quat").data, [1., 0., 0., 0.])
    near(m.actuator_ctrlrange, [[-1.8, 1.8], [-1.6, 1.6]])
    envelope = geometry(m, d, summary["mesh_owners"])
    linear = dynamics(m, d, dyn)
    d.qvel[3:] = [.2, -.3, .4, .7, 2.1, 1.8, 1.8, 3.6, .1]
    mj.mj_forward(m, d)
    near(d.sensor("imu_gyro").data, d.qvel[3:6])
    for joint in range(1, m.njnt):
        sensor = m.joint(joint).name.removesuffix("_joint") + "_vel"
        near(d.sensor(sensor).data, d.joint(joint).qvel)
    return m, dict(mass_kg=mass, com_ground_mm=(center * 1000).tolist(),
                   bounds_mm=envelope, linear=linear)


def training_rollout(name, fast, scene):
    """Exercise the actual Gym defaults. Check layout before applying the reset perturbation."""
    env = SwarmCycleEnv(topology=name, fast_xml=fast, episode_seconds=.06)
    try:
        m, d = env.model, env.data
        poses, links = (TOPOLOGIES[name][k] for k in ("positions", "welds"))
        n = len(poses)
        require(env.profile == "swarmcycle" and env.config == DEFAULT and env.drives is not None,
                "Training must default to SwarmCycle")
        require((m.nq, m.nv, m.nu, m.nsensor, m.neq) == (13*n, 12*n, 2*n, 15*n, 3*n + len(links)), name)
        require(m.nmesh == (1 if fast else scene.nmesh), "Wrong mesh set")
        near(env.radius, .076)
        near(env.dt, .02)
        mj.mj_forward(m, d)
        for a, b in links:
            near(d.site(a).xpos, d.site(b).xpos)
            near(d.site(a).xmat, d.site(b).xmat)
        for i, offset in enumerate(poses):
            prefix = f"r{i}_"
            require(m.joint(prefix + "root").qposadr[0] == 13*i and
                    m.actuator(prefix + "wheel_motor").id == 2*i, "Robot indexing")
            near(d.body(prefix + "wheel").xpos, np.add(offset, [0, 0, .076]))
            near(d.site(prefix + "imu_site").xpos, np.add(offset, [.0525, 0, .2815]))
            for field in ("body_mass", "body_ipos", "body_inertia", "body_iquat"):
                near(getattr(m, field)[1+7*i:8+7*i], getattr(scene, field)[1:])
        obs, _ = env.reset(seed=29)
        require(env.observation_space.contains(obs) and obs.shape == (2 + 15*n,), name)
        trace = [obs]
        for i, scale in enumerate((0., 1., -1.)):
            action = np.tile([.03, -.01], n).astype(np.float32) * scale
            obs, reward, terminated, truncated, info = env.step(action)
            require(env.observation_space.contains(obs) and np.isfinite(reward), name)
            require(not terminated and truncated == (i == 2) and not np.any(d.warning.number), name)
            if scale == 0:
                near(info["p_total_W"], 0.)
            else:
                require(info["p_total_W"] > 0, "Training action did not reach the motors")
            trace.append(np.r_[d.qpos, d.qvel, obs, reward, info["p_total_W"]])
        # The observation uses wheel axle velocity, even for a nonzero COM offset.
        mj.mj_forward(m, d)
        jac = np.zeros((3, m.nv))
        mj.mj_jacBody(m, d, jac, None, m.body("r0_wheel").id)
        near(obs[5:8], d.body("r0_chassis").xmat.reshape(3, 3).T @ (jac @ d.qvel), 1e-6)
        return m, np.concatenate(trace)
    finally:
        env.close()


def open_loop_sweep(model, dyn, geom):
    """Isolate pitch/roll gain by differencing opposite tilts at the same tread phase."""
    data = mj.MjData(model)
    phases = np.arange(8) / 8
    limit = .05
    report = dict(relative_error_limit=limit, sectors=geom["sectors"], sector_fractions=phases.tolist())
    for axis, mode in enumerate(("roll", "pitch")):
        predicted = float(expm(.2 * np.asarray(dyn[mode + "_linear"]["A"]))[0, 0])
        trials = []
        for deg in (.5, 1., 2., 3.):
            gains = []
            for phase in phases:
                angles = []
                for sign in (-1., 1.):
                    tilt = np.zeros(2)
                    tilt[axis] = np.radians(deg * sign)
                    reset_pose(model, data, "single", *tilt, tire=geom["tire"])
                    data.qpos[7] = 2 * np.pi * phase / geom["sectors"]
                    data.qpos[8] = 3 * data.qpos[7]
                    mj.mj_step(model, data, nstep=200)
                    angles.append(quat_to_rpy(data.qpos[3:7])[axis])
                gain = float((angles[1] - angles[0]) / np.radians(2 * deg))
                require(np.isfinite(gain) and gain > 1, f"Invalid {mode} open-loop gain")
                gains.append(gain)
                error = abs(gain / predicted - 1)
                require(error < limit, f"Open-loop {mode} at {deg}°, sector {phase}: {error:.3%}")
            errors = np.abs(np.array(gains) / predicted - 1)
            trials.append(dict(initial_deg=deg, gains_at_200ms=gains, relative_errors=errors.tolist(),
                               max_relative_error=float(errors.max())))
        report[mode] = dict(linear_gain_at_200ms=predicted, trials=trials)
    return report


def straight(ride):
    """Check stability, loads and speed separately from the zero-yaw tracking target."""
    result = ride_case(ride, .4, 0., 6., monitor=True)
    peak, mean = result["peaks"], result["final_mean"]
    require(not result["fallen"] and result["time_s"] == 6., result)
    require(abs(mean["vx"] - .4) < .025 and max(abs(mean[k]) for k in ("roll_deg", "pitch_deg")) < 1.5,
            result)
    require(peak["max_head_deg"] < 30.5 and peak["max_weld_gap_mm"] < .5, result)
    require(result["intermodule_contact_samples"] == 0, result)
    require(all(r["active_welds"] == len(ride.links) for r in ride.rows), result)
    for label, drive in (("wheel", "wheel"), ("fly", "flywheel")):
        require(peak[f"max_{label}_motor_rad_s"] <= SPEED_CAP[drive] + 1, result)
        require(peak[f"max_{label}_Nm"] <= TORQUE_CAP[drive], result)
    normal = sum(result["normal_N"]["mean_final_s"])
    require(abs(normal / (mj.mj_getTotalmass(ride.m) * 9.81) - 1) < .02, result)
    last = ride.rows[-1]
    poses = TOPOLOGIES[ride.topology]["positions"]
    lateral = [last[f"r{i}_y_m"] - pos[1] for i, pos in enumerate(poses)]
    headings = [last[f"r{i}_yaw_rad"] for i in range(ride.n)]
    mean_heading = np.angle(np.mean(np.exp(1j * np.array(headings))))
    result["straight_tracking"] = dict(
        yaw_rate_limit_rad_s=.05, final_mean_yaw_rate_rad_s=mean["wz"],
        yaw_rate_passed=abs(mean["wz"]) < .05,
        mean_lateral_displacement_m=float(np.mean(lateral)),
        mean_heading_deg=float(np.degrees(mean_heading)))
    return result


def run():
    summary = read_json(HERE / "inertia_summary.json")
    results = read_json(HERE / "dynamics_results.json")
    require(results["inertia_sha256"] == sha256(HERE / "inertia_summary.json"), "Stale gains")
    dyn = results["variants"][DEFAULT]
    report = dict(mujoco=mj.__version__, inertia_sha256=results["inertia_sha256"],
                  inventory=inventory(summary), topologies={}, balance={}, yaw_rate_over_limit=[])
    scene, report["assembly"] = assembly(summary, dyn)
    require(len(TOPOLOGIES) == 8, "Expected eight topologies")
    for name, spec in TOPOLOGIES.items():
        model, fast = training_rollout(name, True, scene)
        _, visual = training_rollout(name, False, scene)
        near(fast, visual, 1e-7)
        checks = dict(robots=len(spec["positions"]), welds=len(spec["welds"]),
                      fast_vs_visual_max_delta=float(np.max(abs(fast - visual))))
        report["topologies"][name] = checks
        ride = Ride(name, model=model)
        if name == "single":
            report["contact"] = support_sweep(model, summary["geometry"])
            report["belts"] = drive_tests(model)
            report["open_loop"] = open_loop_sweep(model, dyn, summary["geometry"])
            report["balance"]["tilt_recovery"] = nominal_case(ride, 0., tilt=(1., -2.))
        if name in ("side_1x2", "snake_2x1"):
            checks["collision"] = collision_probe(name, model)
            checks["dock_load"] = dock_probe(name, model)
        report["balance"][name] = straight(ride)
        tracking = report["balance"][name]["straight_tracking"]
        if not tracking["yaw_rate_passed"]:
            report["yaw_rate_over_limit"].append(name)
        print(f"{name}: full/fast and balance OK, yaw rate {tracking['final_mean_yaw_rate_rad_s']} rad/s",
              flush=True)
    print("Zero-yaw tracking outside tolerance:", report["yaw_rate_over_limit"])
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--write", action="store_true", help="save verification_report.json")
    args = parser.parse_args()
    report = run()
    if args.write:
        write_json(HERE / "verification_report.json", report)
