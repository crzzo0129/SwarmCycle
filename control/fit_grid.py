"""Control the two rigid rows of a 2x2 fit without closing a distant dock."""
from __future__ import annotations

import math

import numpy as np

from control.swarmcycle_controllers import Grid2x2Controller, quat_to_rpy


class GridBalance(Grid2x2Controller):
    # Numerical capture window for the demo, not a measured magnetic range.
    CAPTURE_M = .0015
    CAPTURE_RAD = math.radians(3)
    SEAT_S = .45

    def __init__(self, dynamics):
        self.dt = dynamics["control_period_s"]
        self.limit = dynamics["torque_cap_Nm"]["wheel"]
        super().__init__(dynamics=dynamics)

    def reset(self):
        super().reset()
        self.open_dock = None
        self.seating = None
        self.yaw_target = self.yaw_slew = 0.

    def select(self, model, data, cmd):
        """Return a turn request after checking the currently released interface."""
        desired = 1 if cmd > .04 else 2 if cmd < -.04 else None
        self.gap_mm = 0.
        if self.open_dock is not None:
            i = self.open_dock - 1
            a = data.site(f"r{i}_dock_rear")
            b = data.site(f"r{i+2}_dock_front")
            self.gap_mm = np.linalg.norm(a.xpos - b.xpos) * 1000
            cos_angle = (np.dot(a.xmat, b.xmat) - 1) / 2
            if self.open_dock != desired:
                # Finish the current turn and trail straight until the free
                # faces actually meet. Never pull them together from a distance.
                if self.gap_mm < 1000*self.CAPTURE_M and cos_angle > math.cos(self.CAPTURE_RAD):
                    self.seating = self.open_dock
                    self.open_dock = None
                    self.latch_prog = 0.
                cmd = 0.
        elif self.seating is None:
            self.open_dock = desired

        if self.seating is not None:
            self.latch_prog = min(1., self.latch_prog + self.dt / self.SEAT_S)
            if self.latch_prog == 1.:
                self.seating = None
            cmd = 0.
        for k in range(4):
            idx = model.equality(f"mag_weld_{k}").id
            data.eq_active[idx] = k != self.open_dock
            model.eq_solref[idx, 0] = .004 * (12 ** (1 - self.latch_prog) if k == self.seating else 1)
        self.eq1_locked = self.open_dock != 1
        self.eq2_locked = self.open_dock != 2
        self.mode = {1: "BREAK_OUTER_R", 2: "BREAK_OUTER_L", None: "LOCKED"}[self.open_dock]
        return cmd if self.open_dock else 0.

    def step(self, model, data, t, vx_cmd, wz_cmd):
        if self.mode == "SPLIT_1X2" or (vx_cmd < .25 and abs(wz_cmd) > .04):
            # Once separated, the two rows stay independent until reset.
            u = super().step(model, data, t, vx_cmd, wz_cmd)
            self.yaw_target = wz_cmd if self.split_timer >= .90 else 0.
            return u

        front = [self.velocity(data, i, quat_to_rpy(data.qpos[13*i+3:13*i+7])[2]) for i in (0, 1)]
        vx, _, wz = np.mean(front, axis=0)
        # Accelerate with both rows driven. Avoid exciting the unloaded rear
        # pivot by starting from rest with only one longitudinal link.
        ready = self.open_dock is not None or vx >= min(.30, .8 * vx_cmd)
        self.yaw_target = self.select(model, data, wz_cmd if ready else 0.)
        self.vx_slew += float(np.clip(vx_cmd-self.vx_slew, -1.2*self.dt, 1.2*self.dt))
        self.yaw_slew += float(np.clip(self.yaw_target-self.yaw_slew, -.55*self.dt, .55*self.dt))
        ev, ew = self.vx_slew - vx, self.yaw_slew - wz
        self.int_v = float(np.clip(self.int_v + self.dt*ev, -.35, .35))
        self.int_w = float(np.clip(self.int_w + self.dt*ew, -.4, .4))
        speed = self.vx_slew + .28*ev + 1.8*self.int_v
        turn = self.yaw_slew + .48*ew + 2.0*self.int_w
        reference = (speed + np.array([.16, -.16, .16, -.16])*turn)*self.motor_per_mps
        gains = np.array([.075, .075, .055, .055])
        gains[2:] *= self.latch_prog if self.open_dock is None else 0.
        u = np.zeros(8)
        u[::2] = gains*(reference-data.qvel[7::12])
        return np.clip(u, -self.limit, self.limit)
