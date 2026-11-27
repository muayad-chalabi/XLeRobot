# Licensed under the Apache License, Version 2.0 (the "License"); see the repository's LICENSE.

from dataclasses import dataclass, field

from lerobot.cameras.configs import CameraConfig
from lerobot.robots.config import RobotConfig


def xlerobot_max_cameras_config() -> dict[str, CameraConfig]:
    # The Max has no head; add the wrist cameras here, e.g.
    #   "left_wrist": OpenCVCameraConfig(index_or_path="/dev/video0", fps=30, width=640, height=480),
    return {}


@RobotConfig.register_subclass("xlerobot_max")
@dataclass
class XLerobotMaxConfig(RobotConfig):
    """XLeRobot Max: two 12 V SO-101 arms, each on its own bus and on its own rack-and-pinion shoulder Z
    axis, and four 100 mm mecanum wheels (X layout); wheels and Z servos are 7.4 V STS3215s on a third bus."""

    port1: str = "/dev/ttyACM0"  # left arm (12 V), IDs 1-6
    port2: str = "/dev/ttyACM1"  # right arm (12 V), IDs 1-6
    port3: str = "/dev/ttyACM2"  # base (7.4 V): mecanum 7-10 (FL, FR, RL, RR) + Z racks 3 (left), 1 (right)
    disable_torque_on_disconnect: bool = True
    max_relative_target: int | None = None
    cameras: dict[str, CameraConfig] = field(default_factory=xlerobot_max_cameras_config)
    use_degrees: bool = False

    # Mecanum X layout (variants/hardware/mecanum_module): wheel centres ±0.12 m front/rear, ±0.165 m left/right.
    wheel_radius: float = 0.05
    half_wheelbase_m: float = 0.12
    half_track_m: float = 0.165
    # upstream xlerobot_mecanum's IDs and order; the signs reproduce its kinematics matrix
    base_ids: dict[str, int] = field(default_factory=lambda: {
        "base_front_left_wheel": 7, "base_front_right_wheel": 8, "base_rear_left_wheel": 9, "base_rear_right_wheel": 10,
        "left_z": 3, "right_z": 1})
    base_signs: dict[str, int] = field(default_factory=lambda: {
        "base_front_left_wheel": -1, "base_front_right_wheel": 1, "base_rear_left_wheel": -1, "base_rear_right_wheel": 1,
        "left_z": 1, "right_z": -1})       # Z: servo direction that raises the carriage (the two ends are mirrored)
    max_wheel_raw_command: int = 3000

    # Z axes (variants/hardware/rack_z): module-2, 18-tooth pinion = 113.1 mm per turn, 478 mm travel.
    # Z = 0 is the carriage on its bottom cap: at connect, or after `home_z()`.
    z_mm_per_turn: float = 113.1
    z_travel_mm: float = 478.0
    z_kp: float = 4.0                  # (mm/s) per mm of error
    z_max_speed_mm_s: float = 60.0
    z_home_speed_mm_s: float = 15.0
    z_home_on_connect: bool = False    # drive both carriages down to their bottom caps when connecting

    teleop_keys: dict[str, str] = field(
        default_factory=lambda: {
            "forward": "i",
            "backward": "k",
            "left": "j",
            "right": "l",
            "rotate_left": "u",
            "rotate_right": "o",
            "z_up": "p",
            "z_down": ";",
            "speed_up": "n",
            "speed_down": "m",
            "quit": "b",
        }
    )
