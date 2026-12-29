"""Offline Rev C inertial feedback test for the existing 152 mm R1B model.
No device I/O. Run this file from anywhere in a SwarmCycle checkout.
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
import os
import sys
from collections import deque
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from types import SimpleNamespace

os.environ["OMP_NUM_THREADS"] = "1"
os.environ["OPENBLAS_NUM_THREADS"] = "1"
os.environ["MKL_NUM_THREADS"] = "1"

import mujoco as mj
import numpy as np
import scipy
from scipy.signal import butter, group_delay, lfilter, lfilter_zi

# Resolve local imports when invoked by file path from outside the checkout.
sys.path.insert(0, str(Path(__file__).resolve().parents[3]))

from control.swarmcycle_controllers import quat_to_rpy
from simulation.r1b_fit.run import Ride

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]

DS = ROOT / "hardware/electronics/mag4/rev-c/checks/mechanical.json"
GEOM = ROOT / "simulation/r1b_fit/inertia_summary.json"
U = json.loads(DS.read_text(encoding="utf-8-sig"))["added_parts"]["U5"]
AXES = np.array(U["vehicle_from_sensor"], dtype=float)
GROUND = json.loads(GEOM.read_text(encoding="utf-8-sig"))["geometry"]["ground_z_mm"]
SITE = (np.array(U["vehicle_package_center_estimate_mm"]) - [0, 0, GROUND]) / 1000
DT = 0.001
RAD = math.pi / 180
# TDK DS-000347 rev 1.8 pp. 32-33. Low noise mode, second order UI filter.
# Hz: (BW field, -3 dB Hz, equivalent noise bandwidth Hz, DC group delay ms).
UI = {
    100: (0, 49.3, 52.0, 6.5),
    200: (1, 92.3, 89.5, 5.1),
    500: (2, 95.8, 95.0, 4.7),
    1000: (4, 97.1, 102.8, 3.7),
}
FAST = {500: (0, 246.7, 259.6, 1.3), 1000: (1, 230.7, 223.7, 2.1)}
MID = {500: (1, 115.3, 111.9, 4.1), 1000: (3, 117.5, 122.7, 3.2)}
FILTERS = {"normal": UI, "fast": FAST, "medium": MID}
# Vehicle frame, sensor Y maps to -Z, sensor Z maps to Y. Units rad/s, g.
NSD = np.r_[[0.0028 * RAD] * 3, np.abs(AXES) @ np.array([65, 65, 70]) * 1e-6]
# 16-bit output at +/- 500 deg/s, +/- 4g.
LSB = np.r_[[RAD * 500 / 32768] * 3, [4 / 32768] * 3]
SCENES = {
    "recover": (1.0, -2.0, 0.0, 0.0, 6),
    "straight": (0.0, 0.0, 0.4, 0.0, 6),
    "turn": (0.0, 0.0, 0.7, 0.4, 12),
    "turn_minus": (0.0, 0.0, 0.7, -0.4, 12),
}


def filters(rate, profile):
    _, fc, nbw, delay = FILTERS[profile][rate]
    b, a = butter(2, fc, fs=1000)
    # A causal all-pass plus a pure delay matches the listed low-frequency lag.
    rem = delay - float(group_delay((b, a), w=[0.0])[1][0])
    n = math.floor(rem)
    assert 0 <= n <= 20
    r = (1 - (rem - n)) / (1 + (rem - n))
    b = np.r_[np.zeros(n), np.convolve(b, [r, 1.0])]
    a = np.convolve(a, [1.0, r])
    h = lfilter(b, a, np.r_[1.0, np.zeros(4095)])
    assert abs(h.sum() - 1) < 1e-6 and abs(h @ np.arange(len(h)) - delay) < 1e-6
    return b, a, math.sqrt(nbw / np.dot(h, h))


def quat(r, p, y):
    sr, sp, sy = math.sin(0.5 * r), math.sin(0.5 * p), math.sin(0.5 * y)
    cr, cp, cy = math.cos(0.5 * r), math.cos(0.5 * p), math.cos(0.5 * y)
    return (
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    )


def angles(a):
    x, y, z = a
    return math.atan2(y, z), math.atan2(-x, math.hypot(y, z))


class Tilt:
    """Euler kinematics and complementary tilt correction at each output sample."""

    def __init__(self, mean, rate, tau):
        self.r, self.p = angles(mean[3:])
        self.y = 0.0
        self.w = mean[:3].copy()
        self.dt = 1 / rate
        self.alpha = -math.expm1(-self.dt / tau)

    def step(self, reading):
        r, p, y = self.r, self.p, self.y
        wx, wy, wz = 0.5 * (self.w + reading[:3])
        self.w = reading[:3].copy()
        sr, cr = math.sin(r), math.cos(r)
        projected = wy * sr + wz * cr
        r += (wx + math.tan(p) * projected) * self.dt
        y += projected / math.cos(p) * self.dt
        p += (wy * cr - wz * sr) * self.dt
        ax, ay, az = reading[3:]
        if 0.85**2 < ax * ax + ay * ay + az * az < 1.15**2:
            rr, pp = angles((ax, ay, az))
            r += self.alpha * (rr - r)
            p += self.alpha * (pp - p)
        self.r, self.p, self.y = r, p, y

    def output(self):
        return quat(self.r, self.p, self.y), self.w


class Stream:
    def __init__(self, rate, seed, duration, gravity, noise, abias, gbias, tau, phase, profile):
        self.rate = rate
        self.skip = 1000 // rate
        assert 1000 % rate == 0 and 0 <= phase < self.skip
        self.phase = phase
        b, a, s = filters(rate, profile)
        self.noise = np.random.default_rng(seed).normal(size=(duration * 1000 + 1000, 6)) * (
            NSD * s * noise
        )
        self.bias = np.array([gbias * RAD, 0.0, 0.0, 0.0, abias * 0.001, 0.0])
        self.clipped = 0
        raw = np.r_[np.zeros(3), gravity]
        # A 1 s stationary hold before release. Gyro bias is a residual input.
        hold, zf = lfilter(
            b, a, raw + self.noise[:1000] + self.bias, axis=0, zi=lfilter_zi(b, a)[:, None] * raw
        )
        hold = np.round(hold[phase :: self.skip] / LSB) * LSB
        self.est = Tilt(hold.mean(axis=0), rate, tau)
        # Direct form II transposed for the 6 synchronous filtered channels.
        self.b = b
        self.a = np.pad(a, (0, len(b) - len(a)))
        self.z = zf
        self.latest = self.est.output()
        self.hist = deque([(phase - self.skip, self.latest)], maxlen=80)

    def sample(self, k, gyro, acc):
        x = self.noise[1000 + k]
        x[:3] += gyro
        x[3:] += acc / 9.81
        x += self.bias
        out = self.z[0] + self.b[0] * x
        self.z[:-1] = self.z[1:]
        self.z[-1] = 0
        self.z += self.b[1:, None] * x - self.a[1:, None] * out
        if k % self.skip == self.phase:
            q = np.rint(out / LSB)
            if (q < -32768).any() or (q > 32767).any():
                self.clipped += 1
            self.est.step(q.clip(-32768, 32767) * LSB)
            self.latest = self.est.output()
            self.hist.append((k, self.latest))

    def read(self, k, delay):
        for stamp, s in reversed(self.hist):
            if stamp <= k - delay or stamp < 0:
                return stamp, s
        raise RuntimeError("Insufficient sample history")


def build():
    v = Ride("single", config="rev_b")
    assert v.m.opt.timestep == DT and v.steps == 10
    site = v.m.site("r0_imu_site")
    assert np.allclose(site.quat, [1, 0, 0, 0]) and np.isclose(np.linalg.det(AXES), 1.0)
    site.pos[:] = SITE
    mj.mj_forward(v.m, v.d)
    assert np.allclose(v.d.site("r0_imu_site").xpos, SITE)
    return v


_RIDE = None


def run(
    scene,
    rate=500,
    seed=0,
    noise=1.0,
    abias=0.0,
    gbias=0.0,
    delay=1,
    phase=0,
    tau=3.0,
    motor=0,
    duration=None,
    profile="normal",
    trace=None,
    jitter=0,
):
    global _RIDE
    if _RIDE is None:
        _RIDE = build()
    v = _RIDE
    r, p, vx, wz, seconds = SCENES[scene]
    if duration is not None:
        seconds = duration
    v.reset(r, p)
    m, d, ctrl = v.m, v.d, v.ctrl
    stream = None
    if rate:
        if delay < 1:
            raise ValueError("At least 1 ms from sample time to reading")
        # Simulated force during the stationary hold, in vehicle axes.
        gravity = d.site("r0_imu_site").xmat.reshape(3, 3)[2].copy()
        stream = Stream(rate, seed, seconds, gravity, noise, abias, gbias, tau, phase, profile)
    obs = SimpleNamespace(qpos=d.qpos.copy(), qvel=d.qvel.copy())
    w = d.sensor("r0_imu_gyro").data
    a = d.sensor("r0_imu_accel").data
    lag = deque([np.zeros(2) for _ in range(motor)])
    late = np.random.default_rng(seed + 2333).integers(0, jitter + 1, size=100 * seconds)
    log = []
    done = False
    for k in range(0, 1000 * seconds, 10):
        actual = quat_to_rpy(d.qpos[3:7])
        obs.qpos[:], obs.qvel[:] = d.qpos, d.qvel
        age = 0.0
        if stream:
            stamp, (q, gyro) = stream.read(k, delay + late[k // 10])
            obs.qpos[3:7] = q
            obs.qvel[3:6] = gyro
            age = k - stamp + FILTERS[profile][rate][3]
        r_est, p_est, _y_est = quat_to_rpy(obs.qpos[3:7])
        u = v.drives.command(ctrl.step(m, obs, d.time, vx, wz))
        vel = ctrl.velocity(d, 0, actual[2])
        log.append(
            [*actual[:2], r_est - actual[0], p_est - actual[1], *u, vel[0], vel[2], d.qvel[10], age]
        )
        if trace is not None:
            trace.append(
                [
                    k,
                    actual[0] / RAD,
                    actual[1] / RAD,
                    r_est / RAD,
                    p_est / RAD,
                    *u,
                    vel[0],
                    vel[2],
                    d.qvel[10],
                    age,
                ]
            )
        for j in range(10):
            if motor:
                lag.append(u)
                cmd = lag.popleft()
            else:
                cmd = u
            v.drives.apply(d, cmd)
            mj.mj_step(m, d)
            # MuJoCo sensor values here correspond to the start of the 1 ms physics step.
            if stream:
                stream.sample(k + j, w, a)
        if np.any(d.warning.number) or not np.isfinite(d.qpos).all():
            raise FloatingPointError("Physics failure")
        if max(map(abs, quat_to_rpy(d.qpos[3:7])[:2])) > math.pi / 4:
            done = True
            break
    arr = np.asarray(log)
    ss = arr[-100:]
    # Select the speed, tilt and turn mean criteria from verify.nominal_case.
    # Here end samples are taken just before, rather than after, the control tick.
    # A small mean can hide oscillation. Keep the standard deviations and torque RMS.
    mean = ss.mean(axis=0)
    ok = not done and (
        abs(mean[7] - wz) < 0.05 and mean[6] > 0.25
        if wz
        else abs(mean[6] - vx) < 0.025 and abs(mean[7]) < 0.05 and max(abs(mean[:2])) < 1.5 * RAD
    )
    return {
        "scene": scene,
        "rate": rate,
        "profile": profile if rate else "truth",
        "seed": seed,
        "phase_ms": phase,
        "noise_multiplier": noise,
        "bias_y_mg": abias,
        "bias_p_dps": gbias,
        "read_lag_ms": delay,
        "jitter_ms": jitter,
        "motor_lag_ms": motor,
        "tau_s": tau,
        "requested_s": seconds,
        "elapsed_s": round(d.time, 3),
        "fall": done,
        "meets_target": bool(ok),
        "age_ms": round(mean[-1], 2),
        "max_age_ms": round(arr[:, 9].max(), 2),
        "r_rmse_deg": np.sqrt(np.mean(arr[:, 2] ** 2)) / RAD,
        "p_rmse_deg": np.sqrt(np.mean(arr[:, 3] ** 2)) / RAD,
        "roll_peak_deg": abs(arr[:, 0]).max() / RAD,
        "pitch_peak_deg": abs(arr[:, 1]).max() / RAD,
        "roll_end_deg": mean[0] / RAD,
        "pitch_end_deg": mean[1] / RAD,
        "roll_std_deg": ss[:, 0].std() / RAD,
        "pitch_std_deg": ss[:, 1].std() / RAD,
        "vx_end": mean[6],
        "wz_end": mean[7],
        "fly_peak_rad_s": abs(arr[:, 8]).max(),
        "uwheel_rms_nm": np.sqrt(np.mean(ss[:, 4] ** 2)),
        "ufly_rms_nm": np.sqrt(np.mean(ss[:, 5] ** 2)),
        "clip_count": stream.clipped if stream else 0,
    }


def worker(item):
    series, kw = item
    return dict(series=series, **run(**kw))


def batches():
    # Pair cases by seed and phase within each data rate. Simulation step = 1 ms.
    for sc in SCENES:
        yield "truth", {"scene": sc, "rate": 0, "noise": 0.0, "delay": 0}
        for hz in (200, 500, 1000):
            for pf in ("normal",) if hz == 200 else ("normal", "medium", "fast"):
                for ph in range(1000 // hz):
                    for seed in range(4):
                        yield (
                            "sample",
                            {"scene": sc, "rate": hz, "profile": pf, "phase": ph, "seed": seed},
                        )
        for hz in (500, 1000):
            for ph in range(1000 // hz):
                for seed in range(4):
                    for pf in ("normal", "fast"):
                        yield (
                            "transport",
                            {
                                "scene": sc,
                                "rate": hz,
                                "phase": ph,
                                "seed": seed,
                                "profile": pf,
                                "motor": 2,
                                "jitter": 1,
                            },
                        )
                    # Illustrative calibrated residuals, either sign, plus a second noise stress.
                    for sign in (-1.0, 1.0):
                        yield (
                            "residual",
                            {
                                "scene": sc,
                                "rate": hz,
                                "phase": ph,
                                "seed": seed,
                                "profile": "fast",
                                "motor": 2,
                                "jitter": 1,
                                "abias": sign,
                                "gbias": sign * 0.02,
                                "noise": 3.0,
                            },
                        )
        for seed in range(3):
            for delay in (2, 3, 4, 5, 6, 8, 11):
                yield (
                    "age",
                    {"scene": sc, "rate": 1000, "profile": "fast", "seed": seed, "delay": delay},
                )
        for offset, drift in ((-20.0, 0.0), (20.0, 0.0), (0.0, -0.5), (0.0, 0.5)):
            yield (
                "uncalibrated",
                {"scene": sc, "rate": 1000, "profile": "fast", "abias": offset, "gbias": drift},
            )


def self_test():
    # The direct-state reference must match the project's normal path.
    z = build()
    z.reset(1.0, -2.0)
    x = []
    run("recover", rate=0, delay=0, noise=0.0, trace=x)
    for i, row in enumerate(x):
        rp = quat_to_rpy(z.d.qpos[3:7])
        if max(abs(rp[0] / RAD - row[1]), abs(rp[1] / RAD - row[2])) > 1e-6:
            raise AssertionError(f"Reference divergence at {i}")
        z.tick(0.0, 0.0)
    assert not z.fallen
    assert np.allclose(AXES @ AXES.T, np.eye(3))
    assert np.allclose(SITE, [-0.0005, 0.046355, 0.281])
    for r, p in ((1.0, -2.0), (-4.0, 17.0), (0.0, 0.0)):
        z.reset(r, p)
        g = z.d.site("r0_imu_site").xmat.reshape(3, 3)[2].copy()
        assert np.allclose(angles(g), np.radians([r, p]))
        assert np.allclose(quat(r * RAD, p * RAD, 0.0), z.d.qpos[3:7])
    # Verify plant sample alignment and shape. The first gyro reflects start-of-step.
    z.reset(1.0, -2.0)
    for _ in range(60):
        w = z.d.qvel[3:6].copy()
        mj.mj_step(z.m, z.d)
        np.testing.assert_allclose(z.d.sensor("r0_imu_gyro").data, w, atol=1e-8)
    for pf, d in FILTERS.items():
        for hz, (_, fc, nbw, gd) in d.items():
            b, a, q = filters(hz, pf)
            h = lfilter(b, a, np.r_[1.0, np.zeros(4095)])
            assert math.isclose((h @ h) * q * q, nbw)
            assert math.isclose(group_delay((b, a), w=[0])[1][0], gd, abs_tol=1e-7)
            assert math.isclose(
                abs(np.sum(h * np.exp(-2j * np.pi * fc * np.arange(4096) * DT))),
                2**-0.5,
                rel_tol=1e-6,
            )
    print("Reference, attitude axes, timing checks and all filter responses OK", flush=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", type=Path, default=HERE / "rerun")
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--check-only", action="store_true")
    args = ap.parse_args()
    self_test()
    if args.check_only:
        return
    tasks = list(batches())
    print(len(tasks), "tests", flush=True)
    args.out.mkdir(exist_ok=True, parents=True)
    with (
        ProcessPoolExecutor(max_workers=args.workers) as pool,
        (args.out / "sweep.csv").open("w", encoding="utf8", newline="") as f,
    ):
        for i, item in enumerate(pool.map(worker, tasks)):
            if not i:
                out = csv.DictWriter(f, list(item))
                out.writeheader()
            out.writerow(
                {
                    k: round(float(u), 7) if isinstance(u, (float, np.floating)) else u
                    for k, u in item.items()
                }
            )
            if i % 50 == 0:
                f.flush()
                print(i + 1, "complete", flush=True)
    with (args.out / "recovery.csv").open("w", encoding="utf8", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(
            [
                "rate",
                "profile",
                "read_lag_ms",
                "time_ms",
                "roll_deg",
                "pitch_deg",
                "estimated_roll_deg",
                "estimated_pitch_deg",
                "wheel_cmd_Nm",
                "fly_cmd_Nm",
                "vx_m_s",
                "yaw_rate_rad_s",
                "fly_motor_rad_s",
                "age_ms",
            ]
        )
        for hz, pf, delay in [
            (0, "normal", 0),
            (500, "normal", 1),
            (500, "fast", 1),
            (1000, "fast", 1),
            (1000, "fast", 6),
        ]:
            trace = []
            run("recover", hz, delay=delay, profile=pf, trace=trace)
            for line in trace:
                writer.writerow(
                    [hz, pf if hz else "truth", delay] + [round(float(v), 7) for v in line]
                )
    checksums = {}
    for name in (
        "control/swarmcycle_controllers.py",
        "control/fit_balance.py",
        "simulation/r1b_fit/run.py",
        "simulation/r1b_fit/runtime.py",
        "simulation/r1b_fit/dynamics_results.json",
        "simulation/r1b_fit/mjcf.py",
        "simulation/r1b_fit/model.py",
        "simulation/r1b_fit/SwarmCycle.xml",
        DS.relative_to(ROOT).as_posix(),
        GEOM.relative_to(ROOT).as_posix(),
    ):
        checksums[name] = hashlib.sha256((ROOT / name).read_bytes()).hexdigest()
    meta = {
        "versions": {
            "python": sys.version.split()[0],
            "numpy": np.__version__,
            "mujoco": mj.__version__,
            "scipy": scipy.__version__,
        },
        "motion_model": "R1B single, 152 mm, rev_b inertias, Rev C IMU site only",
        "imu_site_m": SITE.tolist(),
        "vehicle_from_sensor": AXES.tolist(),
        "control_hz": 100,
        "physics_hz": 1000,
        "case_count": len(tasks),
        "fields": ["UI_FILT_BW", "cutoff_hz", "noise_bw_hz", "DC_group_delay_ms"],
        "ui_filters": FILTERS,
        "plant_input_sha256": checksums,
        "self_tests": "pass",
    }
    (args.out / "conditions.json").write_text(json.dumps(meta, indent=2) + "\n", encoding="utf8")
    print("Saved", args.out)


if __name__ == "__main__":
    main()
