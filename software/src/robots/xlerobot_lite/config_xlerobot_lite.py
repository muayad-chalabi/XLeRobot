# Licensed under the Apache License, Version 2.0 (the "License"); see the repository's LICENSE.

from dataclasses import dataclass, field

from lerobot.cameras.configs import CameraConfig
from lerobot.robots.config import RobotConfig


def xlerobot_lite_cameras_config() -> dict[str, CameraConfig]:
    # The Lite has no head; add the wrist cameras here, e.g.
    #   "left_wrist": OpenCVCameraConfig(index_or_path="/dev/video0", fps=30, width=640, height=480),
    return {}


@RobotConfig.register_subclass("xlerobot_lite")
@dataclass
class XLerobotLiteConfig(RobotConfig):
    """XLeRobot Lite: two 12 V SO-101 arms, each on its own bus, and two 200 mm spool wheels on 7.4 V
    STS3215s (differential drive) on a third bus. The laptop rides on top and talks to the buses directly."""

    port1: str = "/dev/ttyACM0"  # left arm (12 V), IDs 1-6
    port2: str = "/dev/ttyACM1"  # right arm (12 V), IDs 1-6
    port3: str = "/dev/ttyACM2"  # base (7.4 V): left wheel, right wheel
    disable_torque_on_disconnect: bool = True

    # Limits the magnitude of the relative positional target vector for safety purposes (see SO-101).
    max_relative_target: int | None = None

    cameras: dict[str, CameraConfig] = field(default_factory=xlerobot_lite_cameras_config)

    # Set to `True` for backward compatibility with previous policies/dataset
    use_degrees: bool = False

    # Spool-wheel drive (variants/hardware/wheel_module): 200 mm wheels, 330 mm track.
    wheel_radius: float = 0.10
    wheelbase: float = 0.33  # distance between the left and right wheel (track), m
    base_ids: dict[str, int] = field(default_factory=lambda: {"base_left_wheel": 6, "base_right_wheel": 5})
    # Servo direction that rolls the robot forward. The servos face inward, so the pair is mirrored.
    base_signs: dict[str, int] = field(default_factory=lambda: {"base_left_wheel": 1, "base_right_wheel": -1})
    max_wheel_raw_command: int = 3000

    teleop_keys: dict[str, str] = field(
        default_factory=lambda: {
            "forward": "i",
            "backward": "k",
            "rotate_left": "u",
            "rotate_right": "o",
            "speed_up": "n",
            "speed_down": "m",
            "quit": "b",
        }
    )
