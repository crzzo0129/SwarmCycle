"""Balance and drive the Ø152 assembly in MuJoCo. No CAD dependency."""
from __future__ import annotations

import argparse
import contextlib
import csv
import json
import math
from pathlib import Path
import time

import mujoco as mj
import numpy as np

from control.swarmcycle_controllers import make_controller, quat_to_rpy
from .loads import record_docks
from .mjcf import TOPOLOGIES, load_model
from .model import CONFIGS, DEFAULT, HERE, read_json
from .runtime import Drives, reset_pose


class Ride:
    """One controller tick per 10 physics steps. Metrics use SI unless named."""
    profile = "r1b_fit"
    assets = HERE
    load = staticmethod(load_model)

    def __init__(self, topology="single", config=DEFAULT, *, fast=True, model=None, measurements=None):
        self.topology = topology
        self.config = config
        summary = dynamics = None
        if measurements is not None:
            if self.profile != "r1b_fit":
                raise ValueError("Measurement groups are specific to the historical assembly")
            if model is not None:
                raise ValueError("Cannot re-weigh a precompiled model")
            from .measurements import calibrated
            from .dynamics import derive
            summary = calibrated(config, measurements)
            dynamics = derive(summary["variants"][config], summary["geometry"])
        self.m = model if model is not None else self.load(topology, config=config, fast=fast, summary=summary)
        self.d = mj.MjData(self.m)
        self.drives = Drives(self.m)
        self._eq_solref = self.m.eq_solref.copy()
        self.ctrl = make_controller(topology, profile=self.profile, config=config, dynamics=dynamics)
        self.measurements = measurements
        self.n = self.m.nu // 2
        self.tire = read_json(self.assets / "inertia_summary.json")["geometry"]["tire"]
        self.dt = .01
        self.steps = round(self.dt / self.m.opt.timestep)
        if not math.isclose(self.steps * self.m.opt.timestep, self.dt):
            raise ValueError("The physics timestep must divide the control period")
        self.floor = self.m.geom("floor").id
        self.tires = {self.m.geom(f"r{i}_col_wheel_tire").id: i for i in range(self.n)}
        self.links = [(self.m.equality(f"mag_weld_{k}").id, self.m.site(a).id, self.m.site(b).id)
                      for k, (a, b) in enumerate(TOPOLOGIES[topology]["welds"])]
        self.reset()

    def reset(self, roll_deg=0., pitch_deg=0.):
        self.ctrl.reset()
        self.m.eq_solref[:] = self._eq_solref
        reset_pose(self.m, self.d, self.topology, math.radians(roll_deg),
                   math.radians(pitch_deg), tire=self.tire)
        self.rows = []
        self.fallen = False

    def tick(self, vx, wz, *, passive=False, forces=False):
        m, d = self.m, self.d
        u = np.zeros(m.nu) if passive else self.ctrl.step(m, d, d.time, vx, wz)
        u = self.drives.command(u)
        loads = np.zeros(self.n)
        cf = np.zeros(6)
        contact_depth = 0.
        contact_samples = 0
        for _ in range(self.steps):
            self.drives.apply(d, u)
            mj.mj_step(m, d)
            if forces:
                for j, c in enumerate(d.contact):
                    if c.geom1 != self.floor and c.geom2 != self.floor:
                        contact_samples += 1
                        contact_depth = max(contact_depth, -c.dist)
                        continue
                    i = self.tires.get(c.geom2, self.tires.get(c.geom1))
                    if i is not None:
                        mj.mj_contactForce(m, d, j, cf)
                        loads[i] += cf[0] / self.steps
        # Refresh transforms and sensors at the end of the tick, not one substep earlier.
        mj.mj_forward(m, d)
        if np.any(d.warning.number) or not np.isfinite(d.qpos).all() or not np.isfinite(d.qvel).all():
            raise FloatingPointError(f"MuJoCo warning at {d.time:.3f} s: {d.warning.number}")
        poses = np.array([quat_to_rpy(q[3:7]) for q in d.qpos.reshape(self.n, 13)])
        vel = np.array([self.ctrl.velocity(d, i, p[2]) for i, p in enumerate(poses)])
        gap = max((np.linalg.norm(d.site_xpos[a] - d.site_xpos[b]) for k, a, b in self.links
                   if d.eq_active[k]), default=0.)
        roll, pitch = np.degrees(poses[:, :2]).T
        self.fallen = bool(np.max(abs(poses[:, :2])) > math.pi / 4)
        row = dict(time_s=d.time, vx_cmd=vx, wz_cmd=wz,
                   vx_target=getattr(self.ctrl, "speed_target", vx) if not passive else 0.,
                   wz_target=getattr(self.ctrl, "yaw_target", wz) if not passive else 0.,
                   vx=float(vel[:, 0].mean()), wz=float(vel[:, 2].mean()),
                   roll_deg=float(roll.mean()), pitch_deg=float(pitch.mean()),
                   max_roll_deg=float(max(abs(roll))), max_pitch_deg=float(max(abs(pitch))),
                   active_welds=sum(int(d.eq_active[k]) for k, _, _ in self.links),
                   max_weld_gap_mm=float(gap * 1000),
                   max_head_deg=float(np.degrees(max(abs(d.qpos[12::13])))),
                   max_wheel_motor_rad_s=float(max(abs(d.qvel[7::12]))),
                   max_fly_motor_rad_s=float(max(abs(d.qvel[10::12]))),
                   max_wheel_Nm=float(max(abs(d.ctrl[::2]))),
                   max_fly_Nm=float(max(abs(d.ctrl[1::2]))))
        for i in range(self.n):
            p = f"r{i}_"
            row[p+"x_m"], row[p+"y_m"], row[p+"axle_z_m"] = map(float, d.body(p+"wheel").xpos)
            row[p+"yaw_rad"] = float(poses[i, 2])
            row[p+"roll_deg"], row[p+"pitch_deg"] = float(roll[i]), float(pitch[i])
            row[p+"wheel_rad_s"] = float(d.qvel[12*i+6])
            row[p+"fly_left_rad_s"] = float(d.qvel[12*i+8])
            row[p+"fly_right_rad_s"] = float(d.qvel[12*i+9])
            row[p+"wheel_Nm"], row[p+"fly_Nm"] = map(float, d.ctrl[2*i:2*i+2])
            if forces:
                row[p+"normal_N"] = float(loads[i])
        if forces and self.links:
            row["intermodule_contact_samples"] = contact_samples
            row["max_intermodule_depth_mm"] = 1000 * contact_depth
            record_docks(m, d, self.links, row)
        self.rows.append(row)
        return row

    def summary(self):
        if not self.rows:
            raise ValueError("No samples")
        tail = self.rows[-100:]
        last = self.rows[-1]
        return dict(topology=self.topology, config=self.config, measurements=self.measurements,
                    mass_per_module_kg=round(mj.mj_getTotalmass(self.m) / self.n, 7),
                    time_s=round(self.d.time, 5), fallen=self.fallen,
                    command=[last["vx_cmd"], last["wz_cmd"]],
                    final_target=[round(last["vx_target"], 5), round(last["wz_target"], 5)],
                    final_mean={k: round(float(np.mean([r[k] for r in tail])), 6)
                                for k in ("vx", "wz", "roll_deg", "pitch_deg")},
                    peaks={k: round(max(r[k] for r in self.rows), 6)
                           for k in last if k.startswith("max_")})

    def save_csv(self, path):
        path.parent.mkdir(exist_ok=True, parents=True)
        with path.open("w", encoding="utf-8-sig", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=self.rows[0].keys())
            writer.writeheader()
            writer.writerows(self.rows)


def camera(ride, cam):
    cam.type = mj.mjtCamera.mjCAMERA_FREE
    cam.azimuth, cam.elevation = 137, -17
    cam.distance = {"single": .80, "side_1x2": 1.14, "side_1x3": 1.40,
                    "snake_2x1": 1.12, "snake_3x1": 1.4, "snake_4x1": 1.7,
                    "t_shape_3p1": 1.55, "grid_2x2": 1.4}[ride.topology]
    follow(ride, cam)


def follow(ride, cam):
    cam.lookat[:] = ride.d.qpos.reshape(ride.n, 13)[:, :3].mean(axis=0) + [0., 0., .19]


def main(ride_type=Ride, configs=CONFIGS):
    p = argparse.ArgumentParser(description=ride_type.__doc__)
    p.add_argument("--topology", choices=TOPOLOGIES, default="single")
    p.add_argument("--config", choices=configs, default=DEFAULT)
    p.add_argument("--seconds", type=float, default=6.)
    p.add_argument("--vx", type=float, default=.4, help="forward request [m/s]")
    p.add_argument("--wz", type=float, default=0., help="turn request [rad/s]")
    p.add_argument("--roll-deg", type=float, default=0.)
    p.add_argument("--pitch-deg", type=float, default=0.)
    p.add_argument("--passive", action="store_true", help="no balance control")
    p.add_argument("--stress-turn", action="store_true", help="bypass the demo's camber yaw cap")
    p.set_defaults(measurements=None)
    if ride_type.profile == "r1b_fit":
        p.add_argument("--measurements", type=Path, help="optional measured weights/parameters JSON")
    p.add_argument("--csv", type=Path, help="100 Hz log including tire normal forces and dock reactions")
    out = p.add_mutually_exclusive_group()
    out.add_argument("--view", action="store_true", help="follow using the passive MuJoCo viewer")
    out.add_argument("--video", type=Path, help="record MP4 at 25 fps without opening a window")
    args = p.parse_args()
    if not all(map(math.isfinite, (args.seconds, args.vx, args.wz))) or args.seconds < .01:
        p.error("Expected finite inputs and at least one tick (0.01 s)")
    if args.csv and args.csv.suffix.lower() != ".csv":
        p.error("--csv requires a .csv path")
    if args.video and args.video.suffix.lower() != ".mp4":
        p.error("--video requires an .mp4 path")
    try:
        ride = ride_type(args.topology, args.config, fast=not (args.view or args.video),
                    measurements=read_json(args.measurements) if args.measurements else None)
        ride.reset(args.roll_deg, args.pitch_deg)
    except (ValueError, OSError) as e:
        p.error(str(e))
    if args.stress_turn:
        if not hasattr(ride.ctrl, "turn_limit"):
            p.error("--stress-turn is only available for a single module or a train")
        ride.ctrl.turn_limit = math.inf

    with contextlib.ExitStack() as resources:
        if args.view:
            import mujoco.viewer as viewer
            window = resources.enter_context(viewer.launch_passive(ride.m, ride.d))
            camera(ride, window.cam)
        if args.video:
            import imageio.v2 as imageio
            args.video.parent.mkdir(exist_ok=True, parents=True)
            renderer = resources.enter_context(mj.Renderer(ride.m, height=720, width=1280))
            cam = mj.MjvCamera()
            camera(ride, cam)
            video = resources.enter_context(imageio.get_writer(str(args.video), fps=25, quality=8))
        start = time.monotonic()
        for k in range(round(args.seconds / ride.dt)):
            ride.tick(args.vx, args.wz, passive=args.passive, forces=args.csv is not None)
            if args.video and k % 4 == 0:
                follow(ride, cam)
                renderer.update_scene(ride.d, camera=cam)
                video.append_data(renderer.render())
            if args.view:
                if not window.is_running():
                    break
                with window.lock():
                    follow(ride, window.cam)
                window.sync()
                time.sleep(max(0., start + ride.d.time - time.monotonic()))
            if ride.fallen:
                break
    if args.csv:
        ride.save_csv(args.csv)
    print(json.dumps(ride.summary(), ensure_ascii=False, indent=2))
    if ride.fallen and not args.passive:
        raise SystemExit(2)


if __name__ == "__main__":
    main()
