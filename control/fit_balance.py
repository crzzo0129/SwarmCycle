"""Balance on one transverse contact, or a train of articulated Ø152 modules.

The modules have no yaw actuator. For sustained camber turning, yaw is the
tracking objective; wheel speed trades off against flywheel momentum.
"""
from __future__ import annotations

import math

import numpy as np

from control.swarmcycle_controllers import BaseController, quat_to_rpy


class CrownBalance(BaseController):
    def __init__(self, n, dynamics):
        super().__init__(dynamics)
        self.n = n
        self.dt = dynamics["control_period_s"]
        self.critical = dynamics["nominal_carve_m_s"]
        self.fly_ratio = dynamics["ratios"]["flywheel"]
        bounds = dynamics["torque_cap_Nm"]
        self.caps = np.tile([bounds["wheel"], bounds["flywheel"]], n)
        # Controller test envelope only, not a clamp on physics or a hardware rating.
        self.turn_limit = 0.16 if n >= 3 else 0.40
        self.reset()

    def reset(self):
        self.int_v = self.vx_slew = 0.
        self.yaw_target = self.yaw_slew = self.yaw_average = self.yaw_integral = 0.
        self.lean = self.roll_trim
        self.turn_time = 0.
        self.speed_target = 0.

    def balance_target(self, vx_cmd, wz_cmd, vx, wz, fly):
        dt, r, vc = self.dt, self.axle_offset, self.critical
        feedback = -self.K_roll[2]
        self.yaw_target = 0.
        self.speed_target = vx_cmd
        if vx_cmd >= 0.45 and abs(wz_cmd) >= 0.08:
            # At low slip, yaw rate ~= -lean * v / R.  Include the actual
            # lateral COM offset in the neutral-speed quadratic, with sign.
            w = float(np.clip(wz_cmd, -self.turn_limit, self.turn_limit))
            self.yaw_target = w
            c = self.roll_trim * vc**2 / (r * w)
            target = (c + math.hypot(c, 2 * vc)) * 0.5
            correction = -0.0018 * fly * math.copysign(1., w)
            self.speed_target = target + float(np.clip(correction, -0.23, 0.19))
            self.turn_time += dt
            if self.n == 1:
                blend = float(np.clip((vx - 0.36) / (0.91 * target - 0.36), 0, 1))
            else:
                blend = float(np.clip((self.turn_time - 0.32) / 0.50, 0, 1))
            self.yaw_average += 0.05 * (wz - self.yaw_average)
            self.yaw_slew += float(np.clip(w * blend - self.yaw_slew, -0.0028, 0.0028))
            err = self.yaw_slew - self.yaw_average
            self.yaw_integral = float(np.clip(self.yaw_integral + dt * blend * err, -0.3, 0.3))
            demand = self.yaw_slew + 0.08 * err + 0.4 * self.yaw_integral
            lean = self.roll_trim * (1 - blend) - r / target * demand
            self.lean += float(np.clip(lean - self.lean, -0.0005, 0.0005))
            feedback *= 1 - blend
        else:
            self.turn_time = self.yaw_slew = self.yaw_integral = self.yaw_average = 0.
            blend = float(np.clip((abs(vx) / vc - .78) / .27, 0, 1)) if abs(vx_cmd) > vc else 0.
            trim = -self.roll_trim / max(.25, (vx_cmd / vc)**2 - 1)
            self.lean = (1 - blend) * self.roll_trim + blend * trim
            feedback = (1 - blend) * feedback - blend * 0.009
        return feedback

    def step(self, model, data, t, vx_cmd, wz_cmd):
        n = self.n
        pose = [quat_to_rpy(data.qpos[13*i+3:13*i+7]) for i in range(n)]
        vx = sum(self.velocity(data, i, p[2])[0] for i, p in enumerate(pose)) / n
        wz = float(data.qvel[5::12].mean())
        roll = sum(p[0] for p in pose) / n
        dr = float(data.qvel[3::12].mean())
        fly = data.qvel[10::12] / self.fly_ratio
        mean_fly = float(fly.mean())
        k_f = self.balance_target(vx_cmd, wz_cmd, vx, wz, mean_fly)
        u = np.empty(2 * n)
        limit = .012 if n == 1 else .018
        self.vx_slew += float(np.clip(self.speed_target - self.vx_slew, -limit, limit))
        error = self.vx_slew - vx
        self.int_v = float(np.clip(self.int_v + self.dt * error, -.45, .45))
        if n == 1:
            u[0] = -self.K_pitch @ [pose[0][1] - self.pitch_trim, data.qvel[4],
                                     -error - 1.2 * self.int_v]
        else:
            # Distributed drive. Bias the leading end slightly to avoid
            # compressing the chain through a single saturated traction motor.
            speed = self.vx_slew + .2 * error + 1.3 * self.int_v
            bias = .005 if speed >= 0. else -.005
            reference = speed * np.linspace(1 + bias, 1 - bias, n)
            u[::2] = .055 * (reference * self.motor_per_mps - data.qvel[7::12])
        common = -self.K_roll[0] * (roll - self.lean) - self.K_roll[1] * dr + k_f * mean_fly
        u[1::2] = common - .002 * (fly - mean_fly)
        return np.clip(u, -self.caps, self.caps)
