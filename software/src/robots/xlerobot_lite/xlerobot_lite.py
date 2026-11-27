# Licensed under the Apache License, Version 2.0 (the "License"); see the repository's LICENSE.
"""XLeRobot Lite (and the base class of XLeRobot Max): one bus per arm plus a base bus.

Action / observation keys follow upstream XLeRobot (xlerobot_2wheels): `left_arm_<joint>.pos`,
`right_arm_<joint>.pos`, `x.vel` (m/s), `theta.vel` (deg/s). The Lite has no head.
"""

import logging
import math
import time
from functools import cached_property
from typing import Any

from lerobot.cameras.utils import make_cameras_from_configs
from lerobot.motors import Motor, MotorCalibration, MotorNormMode
from lerobot.motors.feetech import FeetechMotorsBus, OperatingMode
from lerobot.robots.robot import Robot
from lerobot.robots.utils import ensure_safe_goal_position
from lerobot.utils.errors import DeviceAlreadyConnectedError, DeviceNotConnectedError

from .config_xlerobot_lite import XLerobotLiteConfig

logger = logging.getLogger(__name__)

ARM_JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
STEPS = 4096


class XLerobotLite(Robot):
    """Two SO-101 arms on their own buses, and a two-wheel differential base on a third."""

    config_class = XLerobotLiteConfig
    name = "xlerobot_lite"

    def __init__(self, config: XLerobotLiteConfig):
        super().__init__(config)
        self.config = config
        self.teleop_keys = config.teleop_keys
        self.speed_levels = [{"linear": 0.1, "angular": 30}, {"linear": 0.2, "angular": 60}, {"linear": 0.3, "angular": 90}]
        self.speed_index = 0
        norm = MotorNormMode.DEGREES if config.use_degrees else MotorNormMode.RANGE_M100_100

        def arm(prefix):
            return {f"{prefix}_{j}": Motor(i + 1, "sts3215", MotorNormMode.RANGE_0_100 if j == "gripper" else norm)
                    for i, j in enumerate(ARM_JOINTS)}

        def cal(names):
            return {k: v for k, v in self.calibration.items() if k in names} or None

        left, right, base = arm("left_arm"), arm("right_arm"), self._base_motors()
        self.bus1 = FeetechMotorsBus(port=config.port1, motors=left, calibration=cal(left))
        self.bus2 = FeetechMotorsBus(port=config.port2, motors=right, calibration=cal(right))
        self.bus3 = FeetechMotorsBus(port=config.port3, motors=base, calibration=cal(base))
        self.buses = (self.bus1, self.bus2, self.bus3)
        self.left_arm_motors, self.right_arm_motors = list(left), list(right)
        self.base_motors = [n for n in base if "wheel" in n]
        self.cameras = make_cameras_from_configs(config.cameras)

    # ------------------------------------------------------------ variant hooks (Max overrides them)
    def _base_motors(self) -> dict[str, Motor]:
        return {n: Motor(i, "sts3215", MotorNormMode.RANGE_M100_100) for n, i in self.config.base_ids.items()}

    @property
    def _base_ft(self) -> tuple[str, ...]:
        return ("x.vel", "theta.vel")

    def _body_to_wheel_speeds(self, x: float, y: float, theta_rad: float) -> dict[str, float]:
        """body velocity -> wheel speeds (rad/s, positive rolls the robot forward)"""
        r, h = self.config.wheel_radius, self.config.wheelbase / 2
        return {"base_left_wheel": (x - theta_rad * h) / r, "base_right_wheel": (x + theta_rad * h) / r}

    def _wheel_speeds_to_body(self, w: dict[str, float]) -> dict[str, float]:
        r, L = self.config.wheel_radius, self.config.wheelbase
        vl, vr = w["base_left_wheel"] * r, w["base_right_wheel"] * r
        return {"x.vel": (vl + vr) / 2, "theta.vel": math.degrees((vr - vl) / L)}

    # ------------------------------------------------------------ features
    @property
    def _state_ft(self) -> dict[str, type]:
        arms = [f"{m}.pos" for m in (*self.left_arm_motors, *self.right_arm_motors)]
        return dict.fromkeys((*arms, *self._base_ft), float)

    @property
    def _cameras_ft(self) -> dict[str, tuple]:
        return {cam: (self.config.cameras[cam].height, self.config.cameras[cam].width, 3) for cam in self.cameras}

    @cached_property
    def observation_features(self) -> dict[str, type | tuple]:
        return {**self._state_ft, **self._cameras_ft}

    @cached_property
    def action_features(self) -> dict[str, type]:
        return self._state_ft

    # ------------------------------------------------------------ connection, calibration
    @property
    def is_connected(self) -> bool:
        return all(b.is_connected for b in self.buses) and all(c.is_connected for c in self.cameras.values())

    def connect(self, calibrate: bool = True) -> None:
        if self.is_connected:
            raise DeviceAlreadyConnectedError(f"{self} already connected")
        for b in self.buses:
            b.connect()
        if not self.is_calibrated and calibrate:
            logger.info("Mismatch between calibration values in the motors and the calibration file, or no calibration file found")
            self.calibrate()
        for cam in self.cameras.values():
            cam.connect()
        self.configure()
        logger.info(f"{self} connected.")

    @property
    def is_calibrated(self) -> bool:
        return all(b.is_calibrated for b in self.buses)

    def calibrate(self) -> None:
        if self.calibration:
            answer = input(f"Press ENTER to use the calibration file of id '{self.id}', or type 'c' and ENTER to calibrate again: ")
            if answer.strip().lower() != "c":
                for b in self.buses:
                    b.write_calibration({k: v for k, v in self.calibration.items() if k in b.motors})
                return
        logger.info(f"\nRunning calibration of {self}")
        self.calibration = {}
        for side, bus, motors in (("left", self.bus1, self.left_arm_motors), ("right", self.bus2, self.right_arm_motors)):
            bus.disable_torque()
            for name in motors:
                bus.write("Operating_Mode", name, OperatingMode.POSITION.value)
            input(f"Move the {side} arm to the middle of its range of motion and press ENTER....")
            homing = bus.set_half_turn_homings(motors)
            print(f"Move every {side} arm joint through its entire range of motion.\nRecording positions. Press ENTER to stop...")
            mins, maxes = bus.record_ranges_of_motion(motors)
            cal = {n: MotorCalibration(id=bus.motors[n].id, drive_mode=0, homing_offset=homing[n],
                                       range_min=mins[n], range_max=maxes[n]) for n in motors}
            bus.write_calibration(cal)
            self.calibration.update(cal)
        self.bus3.disable_torque()
        base = {n: MotorCalibration(id=m.id, drive_mode=0, homing_offset=0, range_min=0, range_max=STEPS - 1)
                for n, m in self.bus3.motors.items()}         # wheels and Z axes turn freely: full range
        self.bus3.write_calibration(base)
        self.calibration.update(base)
        self._save_calibration()
        print("Calibration saved to", self.calibration_fpath)

    def configure(self) -> None:
        for bus, motors in ((self.bus1, self.left_arm_motors), (self.bus2, self.right_arm_motors)):
            bus.disable_torque()
            bus.configure_motors()
            for name in motors:
                bus.write("Operating_Mode", name, OperatingMode.POSITION.value)
                bus.write("P_Coefficient", name, 16)   # lower than the default 32 to avoid shakiness (as SO-101)
                bus.write("I_Coefficient", name, 0)
                bus.write("D_Coefficient", name, 43)
            bus.enable_torque()
        self.bus3.disable_torque()
        self.bus3.configure_motors()
        for name in self.bus3.motors:
            self.bus3.write("Operating_Mode", name, OperatingMode.VELOCITY.value)
        self.bus3.enable_torque()

    def setup_motors(self) -> None:
        for bus, motors in ((self.bus1, self.left_arm_motors), (self.bus2, self.right_arm_motors), (self.bus3, list(self.bus3.motors))):
            for motor in reversed(motors):
                input(f"Connect the controller board to the '{motor}' motor only and press enter.")
                bus.setup_motor(motor)
                print(f"'{motor}' motor id set to {bus.motors[motor].id}")

    # ------------------------------------------------------------ base
    def _wheels_to_raw(self, speeds: dict[str, float]) -> dict[str, int]:
        raw = {n: self.config.base_signs[n] * w * STEPS / (2 * math.pi) for n, w in speeds.items()}
        peak = max((abs(v) for v in raw.values()), default=0.0)
        if peak > self.config.max_wheel_raw_command:            # keep the direction: scale all wheels together
            raw = {n: v * self.config.max_wheel_raw_command / peak for n, v in raw.items()}
        return {n: int(round(v)) for n, v in raw.items()}

    def _raw_to_wheels(self, raw: dict[str, float]) -> dict[str, float]:
        return {n: self.config.base_signs[n] * v * 2 * math.pi / STEPS for n, v in raw.items()}

    def _from_keyboard_to_base_action(self, pressed_keys) -> dict[str, float]:
        k = self.teleop_keys
        if k["speed_up"] in pressed_keys:
            self.speed_index = min(self.speed_index + 1, 2)
        if k["speed_down"] in pressed_keys:
            self.speed_index = max(self.speed_index - 1, 0)
        s = self.speed_levels[self.speed_index]
        out = {"x.vel": s["linear"] * ((k["forward"] in pressed_keys) - (k["backward"] in pressed_keys)),
               "theta.vel": s["angular"] * ((k["rotate_left"] in pressed_keys) - (k["rotate_right"] in pressed_keys))}
        if "y.vel" in self._base_ft:
            out["y.vel"] = s["linear"] * ((k.get("left") in pressed_keys) - (k.get("right") in pressed_keys))
        return out

    # ------------------------------------------------------------ observation / action
    def _read_extra(self) -> dict[str, float]:
        return {}

    def _write_extra(self, action: dict[str, Any]) -> dict[str, Any]:
        return {}

    def get_observation(self) -> dict[str, Any]:
        if not self.is_connected:
            raise DeviceNotConnectedError(f"{self} is not connected.")
        start = time.perf_counter()
        obs = {f"{k}.pos": v for k, v in self.bus1.sync_read("Present_Position", self.left_arm_motors).items()}
        obs.update({f"{k}.pos": v for k, v in self.bus2.sync_read("Present_Position", self.right_arm_motors).items()})
        vel = self.bus3.sync_read("Present_Velocity", self.base_motors, normalize=False)
        obs.update(self._wheel_speeds_to_body(self._raw_to_wheels(vel)))
        obs.update(self._read_extra())
        logger.debug(f"{self} read state: {(time.perf_counter() - start) * 1e3:.1f}ms")
        for cam_key, cam in self.cameras.items():
            obs[cam_key] = cam.async_read()
        return obs

    def send_action(self, action: dict[str, Any]) -> dict[str, Any]:
        if not self.is_connected:
            raise DeviceNotConnectedError(f"{self} is not connected.")
        sent = {}
        for bus, motors in ((self.bus1, self.left_arm_motors), (self.bus2, self.right_arm_motors)):
            goal = {m: action[f"{m}.pos"] for m in motors if f"{m}.pos" in action}
            if not goal:
                continue
            if self.config.max_relative_target is not None:
                present = bus.sync_read("Present_Position", list(goal))
                goal = ensure_safe_goal_position({k: (g, present[k]) for k, g in goal.items()}, self.config.max_relative_target)
            bus.sync_write("Goal_Position", goal)
            sent.update({f"{k}.pos": v for k, v in goal.items()})
        body = {k: float(action.get(k, 0.0)) for k in self._base_ft if k.endswith(".vel")}
        speeds = self._body_to_wheel_speeds(body.get("x.vel", 0.0), body.get("y.vel", 0.0), math.radians(body.get("theta.vel", 0.0)))
        self.bus3.sync_write("Goal_Velocity", self._wheels_to_raw(speeds))
        sent.update(body)
        sent.update(self._write_extra(action))
        return sent

    def stop_base(self) -> None:
        self.bus3.sync_write("Goal_Velocity", dict.fromkeys(self.bus3.motors, 0), num_retry=5)

    def disconnect(self) -> None:
        if not self.is_connected:
            raise DeviceNotConnectedError(f"{self} is not connected.")
        self.stop_base()
        for b in self.buses:
            b.disconnect(self.config.disable_torque_on_disconnect)
        for cam in self.cameras.values():
            cam.disconnect()
        logger.info(f"{self} disconnected.")


__all__ = ["XLerobotLite", "ARM_JOINTS", "STEPS"]
