"""Cross-check the released scenes and run finite-duration closed-loop regressions."""
from __future__ import annotations

import argparse
import math
from pathlib import Path
import platform

import mujoco as mj
import numpy as np
from scipy.linalg import expm

from .loads import dock_reading, weld_wrench
from .mjcf import TOPOLOGIES, load_model
from .model import (DEFAULT, HERE, PORTS, ROOT, SPEED_CAP, TORQUE_CAP,
                    read_json, sha256, shifted, write_json)
from .run import Ride, quat_to_rpy
from .runtime import drive_limit, reset_pose


def require(condition, why):
    if not condition:
        raise ValueError(why)


def near(a, b, tol=1e-9):
    np.testing.assert_allclose(a, b, atol=tol, rtol=0)


def locked(model, data):
    """Reconstruct the locked inertia from compiled principal frames."""
    mass = float(mj.mj_getTotalmass(model))
    center = data.subtree_com[0].copy()
    inertia = np.zeros((3, 3))
    for i in range(1, model.nbody):
        rot = data.ximat[i].reshape(3, 3)
        tensor = rot @ np.diag(model.body_inertia[i]) @ rot.T
        inertia += shifted(tensor, model.body_mass[i], data.xipos[i] - center)
    return mass, center, inertia


def check_assembly(config, variant, summary, dyn):
    path = HERE / ("scene.xml" if config == DEFAULT else f"scene_{config}.xml")
    m = mj.MjModel.from_xml_path(str(path))
    d = mj.MjData(m)
    mj.mj_forward(m, d)
    require((m.nbody, m.nq, m.nv, m.nu, m.neq, m.nsensor) == (8, 13, 12, 2, 3, 15), path)
    require(m.ncam == 3 and m.nmesh == 23 + len(variant["ports"]), "Mesh/camera count")
    require(mj.mj_name2id(m, mj.mjtObj.mjOBJ_MESH, "m_mag4_" + variant["board"].lower()) >= 0,
            "Board visual mismatch")
    mass, com, inertia = locked(m, d)
    expected = variant["total_locked"]
    near(mass, expected["mass_kg"])
    near(com, expected["com_m"])
    near(inertia, expected["I_com"], 2e-8)
    near(dyn["mass_kg"], mass)
    near(dyn["com_m"], com)
    for body, props in variant["bodies"].items():
        near(d.body(body).xpos, props["origin_m"])
        near(d.body(body).xipos, props["com_m"])
        near(m.body(body).mass[0], props["mass_kg"])
    near(d.body("wheel").xpos, [0, 0, .076])
    near(d.site("payload_deck").xpos, [0, 0, .386])
    near(d.site("imu_site").xpos, [-.025, .057, .3025])
    near(d.sensor("imu_quat").data, [1, 0, 0, 0])
    near(m.actuator_ctrlrange, [[-1.8, 1.8], [-1.6, 1.6]])
    for port in PORTS:
        site = "dock_" + port
        available = port in variant["ports"]
        for category, name in ((mj.mjtObj.mjOBJ_SITE, site),
                               (mj.mjtObj.mjOBJ_GEOM, "vis_magnet_" + port)):
            require((mj.mj_name2id(m, category, name) >= 0) == available, name)
        if available:
            near(d.site(site).xpos, summary["geometry"]["sites"][site])
            near(d.site(site).xpos[2], .281)
    near(m.joint("rear_head_joint").range, np.radians([-30., 30.]))
    if "rear" in variant["ports"]:
        for deg in (-30, 0, 30):
            a = math.radians(deg)
            d.qpos[-1] = a
            mj.mj_forward(m, d)
            near(d.site("dock_rear").xpos, [-.128 - .032 * math.cos(a), -.032 * math.sin(a), .281])
    # Independent, constrained projections. MuJoCo 4.x fullM uses MjData.
    mj.mj_resetData(m, d)
    mj.mj_forward(m, d)
    full = np.zeros((12, 12))
    mj.mj_fullM(m, d, full)
    residual = {}
    for mode in ("pitch", "roll"):
        mapping = np.zeros((12, 2))
        if mode == "pitch":
            mapping[4, 0] = 1.
            mapping[[0, 6, 7], 1] = [.076, 1., 3.]
        else:
            mapping[3, 0] = 1.
            mapping[8:11, 1] = [1., 1., 2.]
        reduced = mapping.T @ full @ mapping
        linear = dyn[mode + "_linear"]
        near(reduced, linear["M0"], 2e-8)
        residual[mode] = float(np.max(abs(reduced - linear["M0"])))
        idx = [0, 1, 3] if mode == "pitch" else [0, 1, 2]
        a = np.array(linear["A"])[np.ix_(idx, idx)]
        b = np.array(linear["B"])[idx] * (3 if mode == "pitch" else 2)
        z = expm(.01 * np.block([[a, b], [np.zeros((1, 4))]]))
        closed = z[:3, :3] - z[:3, 3:] @ np.array([dyn["motor_lqr_" + mode]])
        require(max(abs(np.linalg.eigvals(closed))) < 1, f"Unstable 100 Hz LQR: {config} {mode}")
    d.qvel[3:6] = [.2, -.3, .4]
    d.qvel[6:] = [.7, 2.1, 1.8, 1.8, 3.6, .1]
    mj.mj_forward(m, d)
    near(d.sensor("imu_gyro").data, d.qvel[3:6])
    for i, name in enumerate(("wheel", "wheel_motor", "flywheel_left",
                              "flywheel_right", "flywheel_motor", "rear_head")):
        near(d.sensor(name + "_vel").data[0], d.qvel[6 + i])
    return dict(mass_kg=mass, com_ground_mm=(com * 1000).tolist(),
                I_com_max_abs_error=float(np.max(abs(inertia - expected["I_com"]))),
                projected_matrix_max_abs_error=residual, ports=variant["ports"])


def support_sweep(m, geom):
    """Analytic section versus the actual collision hull, in the complete robot."""
    d = mj.MjData(m)
    wheel = m.geom("r0_col_wheel_tire").id
    floor = m.geom("floor").id
    worst = dict(error_mm=0.)
    count = 0
    # The analytic surface is offset 0.25 mm into the plane to make the
    # support distance observable even when a vertex is slightly inset.
    for deg in np.linspace(-30, 30, 121):
        for phase in (0., .25, .5):
            reset_pose(m, d, "single", math.radians(deg), tire=geom["tire"])
            d.qpos[2] -= .00025
            d.qpos[7] = math.tau * phase / geom["sectors"]
            d.qpos[8] = 3 * d.qpos[7]
            mj.mj_forward(m, d)
            require(d.ncon and all(set(c.geom) == {floor, wheel} for c in d.contact), "Non-tire contact")
            err = .25 + 1000 * min(c.dist for c in d.contact)
            require(-.00002 <= err <= .008, f"Support error {err:.6f} mm at {deg} deg")
            if abs(err) > abs(worst["error_mm"]):
                worst = dict(error_mm=float(err), roll_deg=float(deg), sector_phase=phase)
            count += 1
    return dict(poses=count, roll_deg=[-30, 30], worst=worst)


def drive_tests(m):
    d = mj.MjData(m)
    errors = {}
    for direction in (-1, 1):
        for i, drive in enumerate(("wheel", "flywheel")):
            mj.mj_resetData(m, d)
            d.qpos[2] = .05  # 60 ms in free fall, no ground reaction
            d.ctrl[i] = (.2 if i == 0 else .1) * direction
            mj.mj_step(m, d, nstep=60)
            require(d.ncon == 0, "Belt probe hit the floor")
            q, v = d.qpos[7:], d.qvel[6:]
            motor, driven, ratio = (1, [0], 3.) if not i else (4, [2, 3], 2.)
            require(v[motor] * direction > 0, f"Wrong drive direction on {drive}")
            near(v[motor] / v[driven], ratio, 2e-5)
            error = float(max(abs(q[motor] - ratio * q[driven])))
            require(error < 3e-5, "Excessive belt residual")
            errors[f"{drive}_{direction:+}"] = error
            cap = SPEED_CAP[drive]
            near(drive_limit(direction, direction * cap, cap), 0.)
            near(drive_limit(-direction, direction * cap, cap), -direction)
            near(drive_limit(direction, .95 * cap * direction, cap), direction * .5)
    return dict(max_position_residual_rad=errors)


def collision_probe(name, m):
    """Undock an airborne pair; verify face and bulk collision filtering."""
    d = mj.MjData(m)
    d.qpos[2::13] += .3
    d.eq_active[m.equality("mag_weld_0").id] = False
    axis = 0 if name == "snake_2x1" else 1
    counts = []
    for offset in (0., .004, .19):
        d.qpos[13+axis] = m.qpos0[13+axis] + (offset if axis == 0 else -offset)
        mj.mj_forward(m, d)
        pairs = [(m.geom(c.geom1).name, m.geom(c.geom2).name) for c in d.contact]
        counts.append(len(pairs))
        for a, b in pairs:
            require(a[:2] != b[:2] and "floor" not in (a, b), "Unexpected self-contact")
        if offset == 0.:
            require(not pairs, "Complementary docks must fit")
        elif offset == .004:
            require(pairs and all("_col_face_" in a and "_col_face_" in b for a, b in pairs),
                    "Opposing dock faces did not engage")
        else:
            require(any("upper_cabin" in a and "upper_cabin" in b for a, b in pairs),
                    "Housing collision missing")
    return dict(offsets_mm=[0, 4, 190], contact_counts=counts)


def dock_probe(name, m):
    """Suspend a pair, apply equal and opposite known loads, then release."""
    d = mj.MjData(m)
    eq = m.equality("mag_weld_0").id
    a, b = (m.site(n).id for n in TOPOLOGIES[name]["welds"][0])
    force = np.array([1., -2., 3.])
    moment = np.array([.18, -.08, .14])
    gravity = m.opt.gravity.copy()
    try:
        m.opt.gravity[:] = 0.
        d.qpos[2::13] += .3
        mj.mj_forward(m, d)
        for site, sign in ((a, -1), (b, 1)):
            mj.mj_applyFT(m, d, sign*force, sign*moment, d.site_xpos[site],
                          m.site_bodyid[site], d.qfrc_applied)
        mj.mj_step(m, d, nstep=350)
        mj.mj_forward(m, d)
        require(d.ncon == 0, "Dock probe touched the ground")
        f, t = weld_wrench(m, d, eq, a)
        near(f, force, .003)
        near(t, moment, .0006)
        fb, tb = weld_wrench(m, d, eq, b)
        near(fb, -f)
        near(tb, -t)
        sample = dock_reading(m, d, eq, a, b)
        axial = -2. if name == "side_1x2" else -1.
        near(sample["axial_N"], axial, .004)
        near(sample["shear_N"], math.sqrt(14 - axial**2), .004)
        d.eq_active[eq] = False
        mj.mj_forward(m, d)
        near(weld_wrench(m, d, eq, a), np.zeros((2, 3)))
        return dict(force_N=f.tolist(), target_N=force.tolist(),
                    moment_Nm=t.tolist(), target_Nm=moment.tolist(), released_zero=True)
    finally:
        m.opt.gravity[:] = gravity


def open_loop(m, dyn, tire):
    """Opposite tilts cancel most of the constant CAD trim torque."""
    d = mj.MjData(m)
    results = {}
    for mode, index in (("pitch", 1), ("roll", 0)):
        theoretical = expm(np.array(dyn[mode + "_linear"]["A"]) * .2)[0, 0]
        series = []
        for angle in (.5, 1., 2., 3.):
            final = []
            for sign in (-1, 1):
                tilt = math.radians(sign * angle)
                reset_pose(m, d, "single", tilt * (1 - index), tilt * index, tire=tire)
                mj.mj_step(m, d, nstep=200)
                final.append(quat_to_rpy(d.qpos[3:7])[index])
            measured = (final[1] - final[0]) / math.radians(2 * angle)
            diff = abs(measured / theoretical - 1)
            require(measured > 1 and diff < .05, f"Open-loop {mode} {angle}: {measured} vs {theoretical}")
            series.append(dict(initial_deg=angle, gain_at_200ms=measured, relative_error=diff))
        results[mode] = dict(linear_gain_at_200ms=float(theoretical), trials=series)
    return results


def model_pair(name, config, mass):
    n = len(TOPOLOGIES[name]["positions"])
    links = TOPOLOGIES[name]["welds"]
    models = [load_model(name, config=config, fast=fast) for fast in (True, False)]
    q = []
    for i, m in enumerate(models):
        require((m.nq, m.nv, m.nu, m.nsensor, m.neq) == (13*n, 12*n, 2*n, 15*n, 3*n + len(links)),
                "Topology layout changed")
        require((m.nmesh == 1) if i == 0 else (m.nmesh > 1), "Wrong visual profile")
        near(mj.mj_getTotalmass(m), mass*n)
        d = mj.MjData(m)
        mj.mj_forward(m, d)
        for a, b in links:
            near(d.site(a).xpos, d.site(b).xpos)
            near(d.site(a).xmat, d.site(b).xmat)
        for j in range(n):
            prefix = f"r{j}_"
            near(d.body(prefix + "wheel").xpos,
                 np.asarray(TOPOLOGIES[name]["positions"][j]) + [0., 0., .076])
            require(m.joint(prefix+"root").qposadr[0] == 13*j and
                    m.actuator(prefix+"wheel_motor").id == 2*j, "Controller indexing")
        d.ctrl[::2] = .04
        d.ctrl[1::2] = -.01
        mj.mj_step(m, d, nstep=60)
        require(not np.any(d.warning.number), f"Solver failed: {name}")
        q.append(np.r_[d.qpos, d.qvel])
    near(q[0], q[1], 1e-7)
    return models[0], dict(robots=n, welds=len(links), fast_vs_visual_max_delta=float(max(abs(q[0]-q[1]))))


def ride_case(ride, vx, wz, seconds, *, tilt=(0., 0.), log=None, monitor=False):
    ride.reset(*tilt)
    for _ in range(round(seconds / ride.dt)):
        ride.tick(vx, wz, forces=monitor)
        if ride.fallen:
            break
    report = ride.summary()
    if log is not None:
        ride.save_csv(log)
    if monitor:
        report["intermodule_contact_samples"] = sum(row.get("intermodule_contact_samples", 0)
                                                      for row in ride.rows)
        loads = np.array([[row[f"r{i}_normal_N"] for i in range(ride.n)] for row in ride.rows])
        report["normal_N"] = dict(mean_final_s=loads[-100:].mean(axis=0).tolist(),
                                  minimum_10ms=loads.min(axis=0).tolist(),
                                  samples_below_1N=(loads < 1).sum(axis=0).tolist())
    return report


def nominal_case(ride, vx=.4, wz=0., seconds=6., *, tilt=(0., 0.), log=None):
    r = ride_case(ride, vx, wz, seconds, tilt=tilt, log=log, monitor=True)
    p, avg = r["peaks"], r["final_mean"]
    require(not r["fallen"] and r["time_s"] == seconds, r)
    require(p["max_head_deg"] < 30.5 and p["max_weld_gap_mm"] < .5, r)
    require(r["intermodule_contact_samples"] == 0, r)
    require(p["max_wheel_motor_rad_s"] <= SPEED_CAP["wheel"] + 1 and
            p["max_fly_motor_rad_s"] <= SPEED_CAP["flywheel"] + 1, r)
    require(p["max_wheel_Nm"] <= TORQUE_CAP["wheel"] and p["max_fly_Nm"] <= TORQUE_CAP["flywheel"], r)
    if wz == 0:
        require(abs(avg["vx"] - vx) < .025 and abs(avg["wz"]) < .05, r)
        require(max(abs(avg["roll_deg"]), abs(avg["pitch_deg"])) < 1.5, r)
    else:
        require(abs(avg["wz"] - wz) < .05 and math.copysign(1., vx)*avg["vx"] > .25, r)
        if vx < 0 or ride.topology.startswith("side_") or ride.topology in ("t_shape_3p1", "grid_2x2"):
            require(abs(avg["vx"] - vx) < .025, r)
    mean_load = sum(r["normal_N"]["mean_final_s"])
    require(abs(mean_load / (mj.mj_getTotalmass(ride.m) * 9.81) - 1) < .02, r)
    return r


def grid_reversal(ride, sign, log):
    """Exercise direct left/right transitions, including the two staged closures."""
    ride.reset()
    events = []
    for w in (0., .2 * sign, -.2 * sign, 0.):
        for _ in range(400):
            old = ride.ctrl.open_dock
            if old is not None:
                _, a, b = ride.links[old]
                gap_mm = float(np.linalg.norm(ride.d.site_xpos[a] - ride.d.site_xpos[b]) * 1000)
                dot = ride.d.site_xmat[a] @ ride.d.site_xmat[b]
                angle = math.acos(float(np.clip((dot - 1) / 2, -1, 1)))
            row = ride.tick(.5, w, forces=True)
            require(not ride.fallen and row["active_welds"] in (3, 4), row)
            if old != ride.ctrl.open_dock:
                event = dict(time_s=round(row["time_s"], 3), open_dock=ride.ctrl.open_dock)
                if old is not None:
                    require(ride.ctrl.open_dock is None and gap_mm <= 1.5 and angle < math.radians(3), row)
                    event.update(capture_gap_mm=gap_mm, capture_angle_deg=math.degrees(angle))
                events.append(event)
        require(abs(row["wz"] - w) < .05, "Grid did not settle after changing direction")
    expect = [1, None, 2, None] if sign == 1 else [2, None, 1, None]
    require([event["open_dock"] for event in events] == expect, events)
    require(row["active_welds"] == 4 and row["max_weld_gap_mm"] < .01, row)
    near(ride.m.eq_solref, ride._eq_solref)
    report = ride.summary()
    require(report["peaks"]["max_weld_gap_mm"] < 1.55, report)
    require(not any(row["intermodule_contact_samples"] for row in ride.rows), report)
    report.update(switches=events, stage_seconds=4., yaw_sequence=[0., .2*sign, -.2*sign, 0.])
    if log is not None:
        ride.save_csv(log)
    return report


def gym_check():
    from control.rl.swarmcycle_env import SwarmCycleEnv
    out = {}
    for name in TOPOLOGIES:
        env = SwarmCycleEnv(topology=name, profile="r1b_fit", episode_seconds=.06)
        obs, _ = env.reset(seed=29)
        require(env.observation_space.contains(obs), name)
        for i in range(3):
            obs, reward, terminated, truncated, info = env.step(np.zeros(env.act_dim))
            require(env.observation_space.contains(obs) and math.isfinite(reward), name)
            require(not terminated and truncated == (i == 2), name)
            near(info["p_total_W"], 0)
        # Compare local axle speed to the velocity of the rotating wheel's
        # origin at a deliberately nonzero body angular speed.
        from control.swarmcycle_controllers import axle_velocity
        env.data.qvel[:6] = [.3, .07, .02, -.7, 1.5, .18]
        mj.mj_forward(env.model, env.data)

        # The wheel's COM is eccentric. Check the joint origin with a point Jacobian.
        jac = np.zeros((3, env.model.nv))
        mj.mj_jacBody(env.model, env.data, jac, None, env.model.body("r0_wheel").id)
        velocity = jac @ env.data.qvel
        rot = env.data.body("r0_chassis").xmat.reshape(3, 3)
        near(env._get_obs()[5:8], rot.T @ velocity, 1e-6)
        roll, pitch, yaw = quat_to_rpy(env.data.qpos[3:7])
        forward = velocity[0]*math.cos(yaw) + velocity[1]*math.sin(yaw)
        near(axle_velocity(env.data, 0, yaw, env.radius, roll, pitch)[0], forward)
        out[name] = dict(obs=env.obs_dim, actions=env.act_dim, axle_velocity_checked=True)
        env.close()
    return out


def sensitivity(summary, extended):
    """Keep assumptions distinct from measurements, including lateral trim."""
    from .measurements import calibrated
    measurements = dict(wheel_with_coupler_g=860, mks_g=74, battery_g=201,
                        pd_g=29, flywheel_right_g=224, tire_sliding_friction=.84)
    check = calibrated(DEFAULT, measurements)
    base = summary["variants"][DEFAULT]["total_locked"]
    variant = check["variants"][DEFAULT]["total_locked"]
    near(variant["mass_kg"], base["mass_kg"] + .029)
    r = Ride(measurements=measurements)
    m, center, tensor = locked(r.m, r.d)
    near(m, variant["mass_kg"])
    near(center, variant["com_m"])
    near(tensor, variant["I_com"], 2e-8)
    near(r.m.geom("r0_col_wheel_tire").friction[0], .84)
    for invalid in ({"battery_g": -1}, {"harness_y_mm": math.inf}, {"wheel_g": 100}):
        try:
            calibrated(DEFAULT, invalid)
        except ValueError:
            continue
        raise AssertionError(f"Accepted bad calibration: {invalid}")
    # A sensitivity study, not a claim that the harness can be placed here.
    y = -1000 * base["mass_kg"] * base["com_m"][1] / summary["measurement_groups"]["harness_g"]["mass_kg"]
    trim = dict(harness_y_mm=y)
    r = Ride(measurements=trim)
    near(locked(r.m, r.d)[1][1], 0.)
    result = dict(kind="hypothetical relocation of existing lump mass, not an installation instruction",
                  overrides=trim, straight=nominal_case(r))
    if extended:
        result["near_critical"] = ride_case(r, .72, 0., 12.)
        result["train_reverse"] = ride_case(Ride("snake_3x1", measurements=trim), -.4, 0., 12.)
    return result


def run(extended=False, logs=None):
    s = read_json(HERE / "inertia_summary.json")
    results = read_json(HERE / "dynamics_results.json")
    dy = results["variants"]
    require(results["inertia_sha256"] == sha256(HERE / "inertia_summary.json"), "Stale gains")
    # The historical input tree lives on the hardware-history branch.
    # Validate every archived source when that optional tree is present.
    check_sources = (ROOT / "archive/hardware").is_dir()
    for name, digest in s["source_sha256"].items():
        if check_sources or (not name.startswith("archive/") and (ROOT / "hardware").is_dir()):
            require(sha256(ROOT / name) == digest, f"Stale hardware source: {name}")
    if check_sources:
        source = read_json(ROOT / "archive/hardware/r1b_fit/mass.json")["after"]
        original = s["variants"]["rev_a"]["total_locked"]
        near(original["mass_kg"] * 1000, source["mass_g"], 1e-7)
        near(np.array(original["com_m"]) * 1000 + [0, 0, 14], source["center_mm"], 1e-7)
        near(original["I_com"], source["I_com_kg_m2"])
    for name, digest in s["mesh_sha256"].items():
        require(sha256(HERE / "meshes" / (name + ".stl")) == digest, f"Stale mesh: {name}")
    report = dict(mujoco=mj.__version__, python=platform.python_version(), numpy=np.__version__,
                  inertia_sha256=results["inertia_sha256"], assemblies={}, topologies={}, balance={},
                  source_files_checked=check_sources)
    for config, variant in s["variants"].items():
        ids = [key for b in variant["bodies"].values() for key in b["ids"]]
        require(len(ids) == len(set(ids)) and not set(ids).intersection(s["excluded_route_ids"]), config)
        require("96" in variant["bodies"]["flywheel_motor_rotor"]["ids"], "Encoder target must spin")
        require("98" in ids and "harness" in ids, "Missing battery or harness")
        report["assemblies"][config] = check_assembly(config, variant, s, dy[config])
    for c, name in (("lateral", "snake_2x1"), ("fore_aft", "side_1x2"), ("fore_aft", "grid_2x2")):
        try:
            load_model(name, config=c)
        except ValueError:
            continue
        raise ValueError(f"Docks missing: {c} / {name}")
    print("CAD consistency, assemblies, sites, sensors, reduced mass matrices and gains passed", flush=True)

    def logfile(stem):
        return logs / (stem + ".csv") if logs else None

    report["turns"] = {}
    report["dock_load_probes"] = {}
    report["collision_probes"] = {}
    for name in TOPOLOGIES:
        m, spec = model_pair(name, DEFAULT, dy[DEFAULT]["mass_kg"])
        report["topologies"][name] = spec
        if name in ("side_1x2", "snake_2x1"):
            report["collision_probes"][name] = collision_probe(name, m)
            report["dock_load_probes"][name] = dock_probe(name, m)
        ride = Ride(name, model=m)
        if name == "single":
            report["contact"] = support_sweep(m, s["geometry"])
            report["belts"] = drive_tests(m)
            report["open_loop"] = open_loop(m, dy[DEFAULT], ride.tire)
            report["balance"]["tilt_recovery"] = nominal_case(ride, 0., tilt=(1., -2.),
                                                               log=logfile("recovery"))
        report["balance"][name] = nominal_case(ride, log=logfile(name))
        print(f"{name:12} full/fast matching, forward tracking passed", flush=True)
        if extended:
            yaw = .16 if name in ("snake_3x1", "snake_4x1") else .4 if name in ("single", "snake_2x1") else .2
            speed = .7 if name == "single" or name.startswith("snake_") else .5
            for sign in (1, -1):
                key = f"{name}_{'left' if sign > 0 else 'right'}"
                report["turns"][key] = nominal_case(ride, speed, sign*yaw, 12., log=logfile(key))
            if name == "t_shape_3p1":
                report["t_reverse"] = {}
                for yaw, label in ((0., "straight"), (.2, "left"), (-.2, "right")):
                    trial = nominal_case(ride, -.4, yaw, 9., log=logfile("t_reverse_" + label))
                    require(trial["peaks"]["max_head_deg"] < 12., trial)
                    report["t_reverse"][label] = trial
            if name == "grid_2x2":
                report["grid_direction_changes"] = {
                    label: grid_reversal(ride, sign, logfile("grid_" + label))
                    for sign, label in ((1, "left_right"), (-1, "right_left"))}
                report["grid_extra"] = {}
                for label, vx, wz, closed in (("split_spin", 0., .3, 2),
                                               ("split_reverse", -.4, -.2, 2),
                                               ("locked_reverse", -.4, 0., 4)):
                    trial = ride_case(ride, vx, wz, 6., log=logfile("grid_"+label), monitor=True)
                    avg = trial["final_mean"]
                    require(not trial["fallen"] and trial["intermodule_contact_samples"] == 0, trial)
                    require(abs(avg["vx"]-vx) < .025 and abs(avg["wz"]-wz) < .05, trial)
                    require(all(r["active_welds"] == closed for r in ride.rows), label)
                    trial["closed_links"] = closed
                    report["grid_extra"][label] = trial
    report["pairs"] = {}
    for c, name in (("fore_aft", "snake_2x1"), ("lateral", "side_1x2"), ("rev_a", "single")):
        m, _ = model_pair(name, c, dy[c]["mass_kg"])
        report["pairs"][c] = nominal_case(Ride(name, config=c, model=m), log=logfile(c + "_" + name))
    # A single module with two magnets only (two-module trials need two pairs).
    report["two_magnet_single"] = {}
    for config in ("fore_aft", "lateral"):
        ride = Ride("single", config)
        checks = {"recovery": nominal_case(ride, 0., tilt=(1., -2.), log=logfile(config+"_recovery")),
                  "straight": nominal_case(ride, log=logfile(config+"_single"))}
        if extended:
            for sign, label in ((1, "left"), (-1, "right")):
                checks[label] = nominal_case(ride, .7, .4*sign, 12., log=logfile(config+"_single_"+label))
        report["two_magnet_single"][config] = checks
    report["gymnasium"] = gym_check()
    report["centering_study"] = sensitivity(s, extended)
    if extended:
        # Intentionally outside the nominal envelope. Preserve negative results,
        # independently of whether a future controller can recover.
        report["stress_tests"] = {}
        for name in ("single", "snake_2x1", "snake_3x1", "snake_4x1"):
            ride = Ride(name)
            ride.ctrl.turn_limit = math.inf
            cases = {"reverse": (-.4, 0.), "near_critical": (.72, 0.)}
            if ride.n >= 3:
                cases["uncapped_curve"] = (.7, .4)
            for label, cmd in cases.items():
                key = f"{name}_{label}"
                report["stress_tests"][key] = ride_case(ride, *cmd, 12., monitor=True, log=logfile(key))
    return report


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--extended", action="store_true", help="add bidirectional turns and stress probes")
    p.add_argument("--logs", type=Path, help="optional destination for 100 Hz CSVs")
    p.add_argument("--write", action="store_true", help="update verification_report.json (extended only)")
    args = p.parse_args()
    if args.write and not args.extended:
        p.error("--write requires --extended")
    report = run(args.extended, args.logs)
    if args.write:
        write_json(HERE / "verification_report.json", report)
    failed = [n for n, r in report.get("stress_tests", {}).items() if r["fallen"]]
    print("Nominal checks passed. Contact:", report["contact"])
    if failed:
        print("Falls in out-of-envelope tests:", ", ".join(failed))


if __name__ == "__main__":
    main()
