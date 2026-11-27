# Licensed under the Apache License, Version 2.0 (the "License"); see the repository's LICENSE.
"""XLeRobot Max: XLeRobot Lite's three buses, a mecanum base and two shoulder Z axes.

Action / observation keys: the arms as upstream XLeRobot, `x.vel`, `y.vel` (m/s), `theta.vel` (deg/s)
as upstream xlerobot_mecanum, and `left_z.pos`, `right_z.pos` (mm above the bottom of travel).

The Z servos run in velocity mode: their position is the unwrapped encoder count (read at the control
rate, far faster than half a turn) and each action runs a P loop towards the target height.
"""

import logging
import math
import time
from typing import Any

import numpy as np

from lerobot.motors import Motor, MotorNormMode

try:                                                   # installed plugins
    from lerobot_robot_xlerobot_lite.xlerobot_lite import STEPS, XLerobotLite
except ImportError:                                    # software/src/robots on the path
    from xlerobot_lite.xlerobot_lite import STEPS, XLerobotLite

from .config_xlerobot_max import XLerobotMaxConfig

logger = logging.getLogger(__name__)
Z_MOTORS = ("left_z", "right_z")


class XLerobotMax(XLerobotLite):
    config_class = XLerobotMaxConfig
    name = "xlerobot_max"

    def __init__(self, config: XLerobotMaxConfig):
        super().__init__(config)
        k = config.half_wheelbase_m + config.half_track_m
        # rows: FL, FR, RL, RR; columns: x, y, theta (rad/s); positive rolls the robot forward
        self._M = np.array([[1, -1, -k], [1, 1, k], [1, 1, -k], [1, -1, k]], dtype=np.float64)
        self._M_pinv = np.linalg.pinv(self._M)
        self._wheels = ["base_front_left_wheel", "base_front_right_wheel", "base_rear_left_wheel", "base_rear_right_wheel"]
        self._z_last = {}        # motor -> last raw position
        self._z_steps = {}       # motor -> unwrapped steps since Z = 0

    # ------------------------------------------------------------ variant hooks
    def _base_motors(self) -> dict[str, Motor]:
        return {n: Motor(i, "sts3215", MotorNormMode.RANGE_M100_100) for n, i in self.config.base_ids.items()}

    @property
    def _base_ft(self) -> tuple[str, ...]:
        return ("x.vel", "y.vel", "theta.vel", "left_z.pos", "right_z.pos")

    def _body_to_wheel_speeds(self, x, y, theta_rad):
        u = self._M @ np.array([x, y, theta_rad]) / self.config.wheel_radius
        return dict(zip(self._wheels, u.tolist()))

    def _wheel_speeds_to_body(self, w):
        x, y, th = self._M_pinv @ (np.array([w[n] for n in self._wheels]) * self.config.wheel_radius)
        return {"x.vel": float(x), "y.vel": float(y), "theta.vel": math.degrees(th)}

    # ------------------------------------------------------------ Z axes
    def configure(self) -> None:
        super().configure()
        self.zero_z()
        if self.config.z_home_on_connect:
            self.home_z()

    def _z_update(self) -> dict[str, float]:
        """read the Z encoders, unwrap, return heights (mm)"""
        raw = self.bus3.sync_read("Present_Position", list(Z_MOTORS), normalize=False)
        for n, p in raw.items():
            p = int(p) % STEPS
            if n in self._z_last:
                self._z_steps[n] = self._z_steps.get(n, 0) + (p - self._z_last[n] + STEPS // 2) % STEPS - STEPS // 2
            self._z_last[n] = p
        return {n: self.config.base_signs[n] * self._z_steps.get(n, 0) * self.config.z_mm_per_turn / STEPS for n in Z_MOTORS}

    def zero_z(self) -> None:
        """Z = 0 here: the carriages sit on their bottom caps."""
        self._z_last, self._z_steps = {}, {}
        self._z_update()

    def home_z(self, timeout_s: float = 45.0) -> None:
        """drive both carriages down slowly until they stall on their bottom caps, then Z = 0 there"""
        c = self.config
        down = {n: int(-c.base_signs[n] * c.z_home_speed_mm_s / c.z_mm_per_turn * STEPS) for n in Z_MOTORS}
        self.bus3.sync_write("Goal_Velocity", down)
        t0, stalled_since, done = time.monotonic(), {}, set()
        try:
            while time.monotonic() - t0 < timeout_s and len(done) < len(Z_MOTORS):
                time.sleep(0.05)
                now = time.monotonic()
                speed = self.bus3.sync_read("Present_Velocity", list(Z_MOTORS), normalize=False)
                for n in Z_MOTORS:
                    if n in done:
                        continue
                    if now - t0 > 0.5 and abs(speed[n]) < 30:          # stopped against the bottom cap
                        if now - stalled_since.setdefault(n, now) > 0.3:
                            done.add(n)
                            self.bus3.write("Goal_Velocity", n, 0)
                    else:
                        stalled_since.pop(n, None)
        finally:
            self.bus3.sync_write("Goal_Velocity", dict.fromkeys(Z_MOTORS, 0))
        if len(done) < len(Z_MOTORS):
            raise RuntimeError(f"Z homing found no end stop for {sorted(set(Z_MOTORS) - done)}")
        self.zero_z()

    def _read_extra(self) -> dict[str, float]:
        return {f"{n}.pos": v for n, v in self._z_update().items()}

    def _write_extra(self, action: dict[str, Any]) -> dict[str, Any]:
        c = self.config
        z = self._z_update()
        cmd, sent = {}, {}
        for n in Z_MOTORS:
            if f"{n}.pos" not in action:
                cmd[n] = 0
                continue
            goal = min(max(float(action[f"{n}.pos"]), 0.0), c.z_travel_mm)
            err = goal - z[n]
            v = 0.0 if abs(err) < 0.5 else max(-c.z_max_speed_mm_s, min(c.z_max_speed_mm_s, c.z_kp * err))
            cmd[n] = int(round(c.base_signs[n] * v / c.z_mm_per_turn * STEPS))
            sent[f"{n}.pos"] = goal
        self.bus3.sync_write("Goal_Velocity", cmd)
        return sent

    def _from_keyboard_to_base_action(self, pressed_keys) -> dict[str, float]:
        out = super()._from_keyboard_to_base_action(pressed_keys)
        k, step = self.teleop_keys, 2.0                       # mm per call
        d = step * ((k.get("z_up") in pressed_keys) - (k.get("z_down") in pressed_keys))
        if d:
            z = self._z_update()
            out.update({f"{n}.pos": z[n] + d for n in Z_MOTORS})
        return out
