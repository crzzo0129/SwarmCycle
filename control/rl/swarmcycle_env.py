"""Gymnasium MuJoCo RL Environment for SwarmCycle Single & Multi-Robot Velocity Tracking.

The default SwarmCycle assembly supports all eight topologies. Select
profile="legacy" or "r1b_fit" explicitly to reproduce older experiments.
Power is an engineering estimate of the two motors per robot.

Electrical Power Model (SI Watts, from SteadyWin DD9015-1 & MAD M6C12 150KV):
  P_elec = sum_{i,j} [ max(0, tau_ij * qvel_ij) + c_cu_j * tau_ij^2 ]
    - wheel motor (DD9015-1, +-1.8 N*m): c_cu_w = 12.8 W / (N*m)^2
    - flywheel motor (M6C12, +-1.6 N*m): c_cu_f = 22.0 W / (N*m)^2
"""

from __future__ import annotations

import math
from pathlib import Path
import numpy as np
import mujoco

try:
    import gymnasium as gym
    from gymnasium import spaces
except ImportError:
    gym = None
    spaces = None

ROOT = Path(__file__).resolve().parents[2]
SWARM_DIR = ROOT / "simulation" / "mujoco" / "swarms"
DEFAULT_PROFILE = "swarmcycle"

# Motor limits & copper loss coefficients (R / Kt^2)
TAU_WHEEL_MAX = 1.8      # N*m at DD9015 motor shaft (3:1 -> 5.4 N*m at wheel)
TAU_FLY_MAX = 1.6        # N*m at M6C12 motor shaft  (2:1 -> 3.2 N*m at flywheels)
C_CU_WHEEL = 12.8        # W / (N*m)^2
C_CU_FLY = 22.0          # W / (N*m)^2
MAX_WHEEL_MOTOR_RADS = 62.8   # ~600 rpm at motor shaft
MAX_FLY_MOTOR_RADS = 300.0    # ~2860 rpm at motor shaft (below 3330 rpm no-load)

# Topologies with original legacy training environments.
TOPOLOGY_N = {"single": 1, "side_1x2": 2, "snake_2x1": 2, "snake_3x1": 3}


def _quat_to_euler_and_g(q: np.ndarray):
    """Return (roll, pitch, yaw, proj_g_body[3]) for MuJoCo [w, x, y, z] quaternion."""
    w, x, y, z = q
    # Rotation matrix body->world
    r00 = 1 - 2 * (y * y + z * z)
    r10 = 2 * (x * y + w * z)
    r20 = 2 * (x * z - w * y)
    r21 = 2 * (y * z + w * x)
    r22 = 1 - 2 * (x * x + y * y)
    roll = math.atan2(r21, r22)
    pitch = math.asin(max(-1.0, min(1.0, -r20)))
    yaw = math.atan2(r10, r00)
    # World gravity (0, 0, -1) expressed in body frame = -R^T * e_z = (-r20, -r21, -r22)
    proj_g = np.array([-r20, -r21, -r22], dtype=np.float32)
    return roll, pitch, yaw, proj_g


def _world_to_body_vec(q: np.ndarray, v: np.ndarray) -> np.ndarray:
    """Rotate world-frame vector v into body frame using conjugate of MuJoCo quat [w,x,y,z]."""
    w, x, y, z = q
    # R^T * v
    r00 = 1 - 2 * (y * y + z * z)
    r01 = 2 * (x * y - w * z)
    r02 = 2 * (x * z + w * y)
    r10 = 2 * (x * y + w * z)
    r11 = 1 - 2 * (x * x + z * z)
    r12 = 2 * (y * z - w * x)
    r20 = 2 * (x * z - w * y)
    r21 = 2 * (y * z + w * x)
    r22 = 1 - 2 * (x * x + y * y)
    return np.array([
        r00 * v[0] + r10 * v[1] + r20 * v[2],
        r01 * v[0] + r11 * v[1] + r21 * v[2],
        r02 * v[0] + r12 * v[1] + r22 * v[2],
    ], dtype=np.float32)


BaseEnv = gym.Env if gym is not None else object


class SwarmCycleEnv(BaseEnv):
    metadata = {"render_modes": ["rgb_array"], "render_fps": 50}

    def __init__(
        self,
        topology: str = "single",
        fast_xml: bool = True,
        energy_weight: float = 0.008,
        episode_seconds: float = 12.0,
        fixed_command: tuple[float, float] | None = None,
        seed: int | None = None,
        profile: str = DEFAULT_PROFILE,
        config: str = "rev_b",
    ):
        super().__init__()
        self.profile = profile
        self.config = config
        self.topology = topology
        self.drives = None
        if profile in ("swarmcycle", "r1b_fit"):
            from simulation.r1b_fit.runtime import Drives
            if profile == "swarmcycle":
                from simulation.swarmcycle.mjcf import load_model
                from simulation.swarmcycle.model import HERE, read_json
            else:
                from simulation.r1b_fit.mjcf import load_model
                from simulation.r1b_fit.model import HERE, read_json
            self.model = load_model(topology, config=config, fast=fast_xml)
            self.drives = Drives(self.model)
            summary = read_json(HERE / "inertia_summary.json")
            if profile == "swarmcycle":
                mass = summary["variants"][config]["total_locked"]["mass_kg"]
                for i in range(self.model.nu // 2):
                    chassis = self.model.body(f"r{i}_chassis")
                    if not math.isclose(self.model.body_subtreemass[chassis.id], mass, rel_tol=1e-8):
                        raise ValueError("SwarmCycle mass mismatch. Regenerate the MJCF before training.")
            self.tire = summary["geometry"]["tire"]
            self.radius = self.tire["diameter_mm"] / 2000
        elif profile == "legacy":
            if topology not in TOPOLOGY_N:
                raise ValueError(f"Unknown topology: {topology}")
            xml_name = f"{topology}_fast.xml" if fast_xml else f"{topology}.xml"
            xml_path = SWARM_DIR / xml_name
            if not xml_path.is_file():
                import sys
                if str(ROOT) not in sys.path:
                    sys.path.insert(0, str(ROOT))
                from simulation.scripts.compose_mjcf import build_topology_xml
                xml_path = build_topology_xml(topology, fast_headless=fast_xml)
            self.model = mujoco.MjModel.from_xml_path(str(xml_path))
        else:
            raise ValueError(f"Unknown profile: {profile}")
        self.n_robots = self.model.nu // 2
        self.energy_weight = float(energy_weight)
        self.fixed_command = fixed_command

        self.data = mujoco.MjData(self.model)
        self.substeps = 20  # 20 * 0.001s = 0.02s (50 Hz control)
        self.dt = self.model.opt.timestep * self.substeps
        self.max_steps = int(round(episode_seconds / self.dt))

        # Cache body / joint / actuator indices for each robot
        self.chassis_ids = [mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, f"r{i}_chassis") for i in range(self.n_robots)]
        self.root_jids = [mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, f"r{i}_root") for i in range(self.n_robots)]
        self.wheel_mjids = [mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, f"r{i}_wheel_motor_joint") for i in range(self.n_robots)]
        self.fly_mjids = [mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, f"r{i}_flywheel_motor_joint") for i in range(self.n_robots)]
        self.rear_jids = [mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, f"r{i}_rear_head_joint") for i in range(self.n_robots)]

        self.root_qpos_adr = [self.model.jnt_qposadr[j] for j in self.root_jids]
        self.root_qvel_adr = [self.model.jnt_dofadr[j] for j in self.root_jids]
        self.wheel_mdof = [self.model.jnt_dofadr[j] for j in self.wheel_mjids]
        self.fly_mdof = [self.model.jnt_dofadr[j] for j in self.fly_mjids]
        self.rear_qpos_adr = [self.model.jnt_qposadr[j] for j in self.rear_jids]
        self.rear_dof = [self.model.jnt_dofadr[j] for j in self.rear_jids]

        self.act_dim = 2 * self.n_robots
        # Per-robot obs (13): proj_g(3), v_body(3), w_body(3), wheel_mvel(1), fly_mvel(1), rear_pos(1), rear_vel(1)
        # Global obs: cmd(2) + prev_action(2N)
        self.obs_dim = 2 + 13 * self.n_robots + self.act_dim

        if spaces is not None:
            self.action_space = spaces.Box(-1.0, 1.0, shape=(self.act_dim,), dtype=np.float32)
            self.observation_space = spaces.Box(-np.inf, np.inf, shape=(self.obs_dim,), dtype=np.float32)

        self.rng = np.random.default_rng(seed)
        self.cmd = np.zeros(2, dtype=np.float32)
        self.prev_action = np.zeros(self.act_dim, dtype=np.float32)
        self.step_count = 0

    def _sample_command(self) -> np.ndarray:
        if self.fixed_command is not None:
            return np.array(self.fixed_command, dtype=np.float32)
        vx = float(self.rng.uniform(-0.6, 1.1))
        if abs(vx) < 0.12:
            vx = 0.0  # include pure balance / hover-in-place episodes!
        if self.topology == "single":
            wz = float(self.rng.uniform(-0.35, 0.35))
        elif self.topology == "side_1x2":
            wz = float(self.rng.uniform(-0.8, 0.8))
        else:
            wz = float(self.rng.uniform(-0.6, 0.6))
        return np.array([vx, wz], dtype=np.float32)

    def _body_velocity(self, quat, qvel):
        v = _world_to_body_vec(quat, qvel[:3])
        if self.drives is not None:
            # Relative to the axle, which sits +R above the free joint.
            v[0] += self.radius * qvel[4]
            v[1] -= self.radius * qvel[3]
        return v

    def _get_obs(self) -> np.ndarray:
        parts = [self.cmd]
        for i in range(self.n_robots):
            qpos = self.data.qpos[self.root_qpos_adr[i]:self.root_qpos_adr[i] + 7]
            qvel = self.data.qvel[self.root_qvel_adr[i]:self.root_qvel_adr[i] + 6]
            quat = qpos[3:7]
            _, _, _, proj_g = _quat_to_euler_and_g(quat)
            v_body = self._body_velocity(quat, qvel)
            w_body = qvel[3:6].astype(np.float32)  # MuJoCo freejoint angvel is already in body frame!
            wm_vel = float(self.data.qvel[self.wheel_mdof[i]]) / 30.0
            fm_vel = float(self.data.qvel[self.fly_mdof[i]]) / 150.0
            r_pos = float(self.data.qpos[self.rear_qpos_adr[i]])
            r_vel = float(self.data.qvel[self.rear_dof[i]]) / 5.0
            parts.append(np.concatenate([
                proj_g, v_body, w_body * 0.25,
                np.array([wm_vel, fm_vel, r_pos, r_vel], dtype=np.float32),
            ]))
        parts.append(self.prev_action)
        return np.concatenate(parts).astype(np.float32)

    def reset(self, *, seed: int | None = None, options: dict | None = None):
        if gym is not None:
            super().reset(seed=seed)
        if seed is not None:
            self.rng = np.random.default_rng(seed)
        # Small random initial tilt perturbation (coherent across welded robots to avoid initial constraint impulse)
        roll_free = self.topology == "single" or self.topology.startswith("snake_")
        pitch_free = self.topology == "single" or self.topology.startswith("side_")
        init_roll = float(self.rng.uniform(-0.04, 0.04)) if roll_free else 0.0
        init_pitch = float(self.rng.uniform(-0.04, 0.04)) if pitch_free else 0.0
        if self.drives is not None:
            from simulation.r1b_fit.runtime import reset_pose
            reset_pose(self.model, self.data, self.topology, init_roll, init_pitch, tire=self.tire)
        else:
            mujoco.mj_resetData(self.model, self.data)
            cr, sr = math.cos(init_roll / 2), math.sin(init_roll / 2)
            cp, sp = math.cos(init_pitch / 2), math.sin(init_pitch / 2)
            q_init = np.array([cr * cp, sr * cp, cr * sp, -sr * sp], dtype=np.float64)
            for adr in self.root_qpos_adr:
                self.data.qpos[adr + 3:adr + 7] = q_init
            mujoco.mj_forward(self.model, self.data)

        self.cmd = self._sample_command()
        self.prev_action[:] = 0.0
        self.step_count = 0
        return self._get_obs(), {}

    def step(self, action: np.ndarray):
        act = np.clip(np.asarray(action, dtype=np.float32), -1.0, 1.0)

        if self.drives is not None:
            # Re-evaluate the shaft envelope at every physics substep.
            ctrl = self.drives.command(act * self.model.actuator_ctrlrange[:, 1])
        else:
            # Reproduce the original once-per-action back-EMF cut-off.
            ctrl = np.zeros(self.act_dim, dtype=np.float64)
            for i in range(self.n_robots):
                w_vel = float(self.data.qvel[self.wheel_mdof[i]])
                f_vel = float(self.data.qvel[self.fly_mdof[i]])
                tau_w = float(act[2 * i]) * TAU_WHEEL_MAX
                tau_f = float(act[2 * i + 1]) * TAU_FLY_MAX
                if tau_w * w_vel > 0 and abs(w_vel) > MAX_WHEEL_MOTOR_RADS:
                    tau_w = 0.0
                if tau_f * f_vel > 0 and abs(f_vel) > MAX_FLY_MOTOR_RADS:
                    tau_f = 0.0
                ctrl[2 * i] = tau_w
                ctrl[2 * i + 1] = tau_f
        # Integrate substeps and estimate electrical power
        p_wheel_acc = 0.0
        p_fly_acc = 0.0
        self.data.ctrl[:] = ctrl
        for _ in range(self.substeps):
            if self.drives is not None:
                self.drives.apply(self.data, ctrl)
            mujoco.mj_step(self.model, self.data)
            for i in range(self.n_robots):
                tw = self.data.ctrl[2 * i]
                tf = self.data.ctrl[2 * i + 1]
                qw = float(self.data.qvel[self.wheel_mdof[i]])
                qf = float(self.data.qvel[self.fly_mdof[i]])
                p_wheel_acc += max(0.0, tw * qw) + C_CU_WHEEL * (tw * tw)
                p_fly_acc += max(0.0, tf * qf) + C_CU_FLY * (tf * tf)

        p_wheel_W = p_wheel_acc / self.substeps
        p_fly_W = p_fly_acc / self.substeps
        p_total_W = p_wheel_W + p_fly_W
        p_per_robot_W = p_total_W / self.n_robots

        # Evaluate aggregate kinematics & stability
        vxs, wzs, tilts_sq, fly_speeds_sq = [], [], [], []
        fallen = False
        for i in range(self.n_robots):
            qpos = self.data.qpos[self.root_qpos_adr[i]:self.root_qpos_adr[i] + 7]
            qvel = self.data.qvel[self.root_qvel_adr[i]:self.root_qvel_adr[i] + 6]
            if not np.all(np.isfinite(qpos)) or not np.all(np.isfinite(qvel)):
                fallen = True
                break
            roll, pitch, yaw, _ = _quat_to_euler_and_g(qpos[3:7])
            if self.drives is not None:
                # Use horizontal axle speed for the task, as in the Ø152 balance controller.
                from control.swarmcycle_controllers import axle_velocity
                vxs.append(axle_velocity(self.data, i, yaw, self.radius, roll, pitch)[0])
            else:
                vxs.append(float(_world_to_body_vec(qpos[3:7], qvel[0:3])[0]))
            wzs.append(float(qvel[5]))
            tilts_sq.append(roll * roll + pitch * pitch)
            qf = float(self.data.qvel[self.fly_mdof[i]])
            fly_speeds_sq.append(qf * qf)
            if abs(roll) > 0.85 or abs(pitch) > 0.85 or qpos[2] < -0.05:
                fallen = True

        self.step_count += 1
        truncated = self.step_count >= self.max_steps
        terminated = fallen

        if fallen:
            reward = -15.0
            vx_mean, wz_mean = 0.0, 0.0
        else:
            vx_mean = float(np.mean(vxs))
            wz_mean = float(np.mean(wzs))
            vx_err = vx_mean - float(self.cmd[0])
            wz_err = wz_mean - float(self.cmd[1])

            r_vx = 2.2 * math.exp(-((vx_err / 0.30) ** 2))
            wz_scale = 0.35 if self.topology == "single" else 1.1
            r_wz = wz_scale * math.exp(-((wz_err / 0.45) ** 2))
            r_alive = 1.0
            r_tilt = -2.2 * float(np.mean(tilts_sq))
            # Explicit electrical power penalty (W / robot) + mild flywheel speed reg
            r_energy = -self.energy_weight * p_per_robot_W
            r_fly_vel = -1.2e-4 * float(np.mean(fly_speeds_sq))
            r_smooth = -0.04 * float(np.mean((act - self.prev_action) ** 2))
            reward = r_vx + r_wz + r_alive + r_tilt + r_energy + r_fly_vel + r_smooth

        self.prev_action = act.copy()
        obs = self._get_obs() if not fallen else np.zeros(self.obs_dim, dtype=np.float32)
        info = {
            "vx": vx_mean,
            "vx_cmd": float(self.cmd[0]),
            "wz": wz_mean,
            "wz_cmd": float(self.cmd[1]),
            "p_total_W": p_total_W,
            "p_per_robot_W": p_per_robot_W,
            "p_wheel_W": p_wheel_W,
            "p_fly_W": p_fly_W,
            "fly_rpm": math.sqrt(float(np.mean(fly_speeds_sq))) * 60.0 / (2 * math.pi * 2.0) if fly_speeds_sq else 0.0,
        }
        return obs, float(reward), terminated, truncated, info

