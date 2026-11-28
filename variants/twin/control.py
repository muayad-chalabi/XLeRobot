"""Teleoperation for every variant: keyboard, gamepad and Joy-Cons -> base velocity, wheel speeds,
Z axes, arm and head joints.

All three inputs produce the same per-arm rates (x / y / z / pitch / roll / grip in [-1, 1]); the arm's
teleop turns them into a fingertip target and solves the IK (upright arms: joy_station's SO-101 IK;
shoulder-mounted arms on the Max: shoulder_ik). A Joy-Con's motion control, switched on and off by a
button, adds the gripper's orientation only: roll, pitch and heading follow the Joy-Con's rotation
since it was switched on, so switching it on never makes the arm jump.

Keyboard (XLeRobot's keys, plus strafe, head and Z):
  base       i / k forward / back, u / o turn, j / l strafe (holonomic bases), arrow keys too,
             n / m speed level up / down
  head       < / > pan, , / . tilt, ? centre (default variant)
  Z          PageUp / PageDown: both arms; Insert / Delete: left arm, Home / End: right arm (Max)
  left arm   w/s forward/back, a/d up/down, q/e pan (Max: left/right), z/x pitch, r/f roll, t/g gripper, c home
  right arm  8/2, 4/6, 7/9, 1/3, / *, + -, 0 (numpad)

Gamepad (browser Gamepad API, standard layout); Start switches DRIVE <-> ARMS:
  DRIVE  left stick: drive (up/down) and turn, or strafe on holonomic bases (left/right); right stick
         left/right: turn; right stick up/down: head tilt; D-pad left/right: head pan; D-pad up/down:
         speed level; LT / RT: Z down / up (hold LB or RB: that arm only)
  ARMS   left stick -> left arm, right stick -> right arm (up/down = forward/back, left/right = pan or
         sideways); hold LB / RB: that stick's up/down moves the arm up/down instead; D-pad up/down and
         left/right: left arm pitch and roll; Y/A and X/B: right arm pitch and roll; LT / RT: left / right
         gripper open-close; Back: both arms home

Joy-Cons (left -> left arm, right -> right arm). Each is in ARM or DRIVE mode; A (right) / D-pad right
(left) switches. Y (right) / D-pad left (left) switches motion control on and off.
  ARM    stick up/down forward/back, left/right pan (Max: sideways); R/L up, stick click down;
         X/B (D-pad up/down) pitch, SR/SL roll (motion off); ZR/ZL gripper; Home/Capture home;
         Plus/Minus re-calibrate the gyro (lay it flat)
  DRIVE  stick = drive (up/down) and turn (left/right); SR/SL strafe (holonomic); R/L Z up, stick
         click Z down (its own arm's Z on the Max); X/B (D-pad up/down) speed level; the arm holds
"""
import math
import os
import sys

import numpy as np
from scipy.spatial.transform import Rotation

HERE = os.path.dirname(os.path.abspath(__file__))
BRIDGE = os.path.join(os.path.dirname(HERE), "teleop", "joy_station", "bridge")
sys.path.insert(0, BRIDGE)

from kin import ArmMapping, Urdf  # noqa: E402
from teleop import ArmTeleop, GLIMIT_MAX, GLIMIT_MIN, IK_Y, REACH_MAX, REACH_MIN  # noqa: E402
from shoulder_ik import ArmIK, ShoulderTeleop, mount_from, solve_home  # noqa: E402

SO101_URDF = os.path.join(os.path.dirname(HERE), "teleop", "so101", "so101_robot_follower.urdf")
ARM_JOINTS = ["1", "2", "3", "4", "5", "6"]
ARM_LINKS = ["upper_arm", "lower_arm", "wrist", "gripper"]

KEYS = {
    "left": {"x+": "w", "x-": "s", "z+": "a", "z-": "d", "pan+": "q", "pan-": "e", "pitch+": "z", "pitch-": "x",
             "roll+": "r", "roll-": "f", "grip+": "t", "grip-": "g", "home": "c"},
    "right": {"x+": "8", "x-": "2", "z+": "4", "z-": "6", "pan+": "7", "pan-": "9", "pitch+": "1", "pitch-": "3",
              "roll+": "/", "roll-": "*", "grip+": "+", "grip-": "-", "home": "0"},
}
BASE_KEYS = {"fwd": ("i", "arrowup"), "back": ("k", "arrowdown"), "left": ("u", "arrowleft"),
             "right": ("o", "arrowright"), "strafe_left": ("j",), "strafe_right": ("l",),
             "faster": ("n",), "slower": ("m",), "lift_up": ("pageup",), "lift_down": ("pagedown",)}
Z_SIDE_KEYS = {"left": (("insert",), ("delete",)), "right": (("home",), ("end",))}   # (up, down)
HEAD_KEYS = {"pan+": "<", "pan-": ">", "tilt+": ",", "tilt-": ".", "home": "?"}

ARM_SPEED = 0.10     # m/s, as joy_station
ANG_SPEED = 1.2      # rad/s for pan / pitch / roll
GRIP_SPEED = 1.5     # gripper opening fraction per second
HEAD_SPEED = 1.0     # rad/s
DEAD = 0.15          # stick dead zone
HOME = dict(x=0.17, z=0.16, pitch=0.6, roll=0.0, pan=0.0, gripper=0.0)   # IK frame: x forward, z up


def make_mapping():
    return ArmMapping(Urdf(SO101_URDF), ARM_JOINTS, ARM_LINKS)


def _dz(v):
    return 0.0 if abs(v) < DEAD else (v - math.copysign(DEAD, v)) / (1 - DEAD)


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class _NoController:
    """Stands in for a Joy-Con: ArmTeleop is only used for its IK and state here."""
    side = None

    class attitude:
        @staticmethod
        def reset_heading():
            pass

    def anchor_yaw(self, heading):
        pass


class UprightTeleop(ArmTeleop):
    """Cartesian control of an upright SO-101 in joy_station's IK frame (x forward, z up in the arm plane)."""

    def __init__(self, mapping, urdf_q, keys=None):
        super().__init__(mapping, _NoController(), urdf_q)
        self.keys = keys
        roll, pitch, _ = Rotation.from_matrix(self.robot.fkine(self.q).R).as_euler("xyz")
        self.roll, self.pitch = float(roll), float(pitch)
        self.homing = False
        self.orient_ref = None
        self._failed = None

    def update(self, dt, down=frozenset()):
        k = {name: key in down for name, key in self.keys.items()}
        return self.drive(dt, {"x": k["x+"] - k["x-"], "y": k["pan+"] - k["pan-"], "z": k["z+"] - k["z-"],
                               "pitch": k["pitch+"] - k["pitch-"], "roll": k["roll+"] - k["roll-"],
                               "grip": k["grip+"] - k["grip-"], "home": k["home"]})

    def drive(self, dt, r, orient=None):
        """rates in [-1, 1]: x forward, y pan, z up, pitch, roll, grip; "home", "toggle_grip";
        orient = (d_roll, d_pitch, d_yaw) since motion control was switched on, or None"""
        step = ARM_SPEED * dt
        if r.get("home"):
            self.homing = True
        if any(abs(r.get(n, 0.0)) > 1e-6 for n in ("x", "y", "z", "pitch", "roll")) or orient is not None:
            self.homing = False
        if self.homing:
            done = True
            for attr, goal, rate in (("x", HOME["x"], 2 * step), ("z", HOME["z"], 2 * step),
                                     ("pitch", HOME["pitch"], 2 * ANG_SPEED * dt), ("roll", HOME["roll"], 2 * ANG_SPEED * dt),
                                     ("pan", HOME["pan"], 2 * ANG_SPEED * dt)):
                v = getattr(self, attr)
                setattr(self, attr, v + max(-rate, min(rate, goal - v)))
                done &= abs(goal - v) < 1e-3
            self.homing = not done
        if r.get("toggle_grip"):
            self.gripper = 0.0 if self.gripper > 0.5 else 1.0
        self.x += step * r.get("x", 0.0)
        self.z += step * r.get("z", 0.0)
        if orient is None:
            self.orient_ref = None
            self.pan += ANG_SPEED * dt * r.get("y", 0.0)
            self.pitch += ANG_SPEED * dt * r.get("pitch", 0.0)
            self.roll += ANG_SPEED * dt * r.get("roll", 0.0)
        else:                                     # motion control: orientation follows the controller
            if self.orient_ref is None:
                self.orient_ref = (self.roll, self.pitch, self.pan)
            ref = self.orient_ref = (self.orient_ref[0], self.orient_ref[1],
                                     self.orient_ref[2] + ANG_SPEED * dt * r.get("y", 0.0))   # the stick trims the heading
            self.roll, self.pitch, self.pan = ref[0] + orient[0], ref[1] + orient[1], ref[2] + orient[2]
        self.gripper = min(1.0, max(0.0, self.gripper + GRIP_SPEED * dt * r.get("grip", 0.0)))
        self.x = min(max(self.x, REACH_MIN), REACH_MAX)
        self.z = min(max(self.z, GLIMIT_MIN[2]), GLIMIT_MAX[2])
        self.pan = min(max(self.pan, GLIMIT_MIN[5]), GLIMIT_MAX[5])
        self.pitch = min(max(self.pitch, GLIMIT_MIN[4]), GLIMIT_MAX[4])
        self.roll = min(max(self.roll, GLIMIT_MIN[3]), GLIMIT_MAX[3])

        target = np.array([self.x, IK_Y, self.z, self.roll, self.pitch, 0.0])
        if self._failed is not None and np.allclose(target, self._failed, atol=1e-9):
            q, ok = self.q, False        # same unreachable target as last tick: don't re-solve
        else:
            q, ok = self._solve(target)
        self._failed = None if ok else target
        self.ik_ok = ok
        if ok:
            self.q = q
            self.last_good_xz = (self.x, self.z)
        else:
            self.x, self.z = self.last_good_xz
        rz = Rotation.from_euler("z", self.pan)
        self.target = (rz.apply([self.x, IK_Y, self.z]), rz * Rotation.from_euler("xyz", [self.roll, self.pitch, 0.0]))
        return True


def home_urdf_q(mapping):
    """Joint angles (URDF convention) of the home pose."""
    t = UprightTeleop(mapping, mapping.to_urdf(0, 0, 0, 0, 0, 0))
    t.x, t.z, t.pitch, t.roll, t.pan = HOME["x"], HOME["z"], HOME["pitch"], HOME["roll"], HOME["pan"]
    for _ in range(200):          # converge (each solve moves at most 0.1 rad per joint)
        t.drive(0.0, {})
    if not t.ik_ok:
        raise RuntimeError("home pose is out of reach")
    return mapping.to_urdf(t.pan, *t.q, HOME["gripper"])


class ArmChannel:
    """One arm: whoever controls it ("keyboard", "gamepad:<n>", "joycon:<id>") and its joint targets.
    shoulder = (ArmIK, mount) for an arm mounted on its side (Max)."""

    def __init__(self, side, mapping, q0, shoulder=None):
        self.side, self.map, self.shoulder = side, mapping, shoulder
        self.q = dict(q0)              # URDF joint name -> target angle
        self.owner = None
        self.teleop = None
        self.motion = False            # the owner's motion control is on

    def release(self):
        self.owner, self.teleop = None, None

    def _make(self):
        if self.shoulder:
            return ShoulderTeleop(*self.shoulder, self.q, keys=KEYS[self.side])
        return UprightTeleop(self.map, self.q, KEYS[self.side])

    def drive(self, dt, owner, rates, orient=None):
        if self.owner != owner or self.teleop is None:
            self.owner, self.teleop = owner, self._make()
        self.motion = orient is not None
        self.teleop.drive(dt, rates, orient)
        t = self.teleop
        self.q = t.urdf_q() if self.shoulder else self.map.to_urdf(t.pan, *t.q, t.gripper)

    def status(self):
        t = self.teleop
        return {"owner": self.owner or "–", "ik_ok": bool(t.ik_ok) if t else True,
                "gripper": round(float(t.gripper), 2) if t else 0.0, "motion": self.motion}


class BaseDrive:
    """(vx, vy, w) with acceleration limits (like XLeRobot's SmoothBaseController), then the variant's
    wheel kinematics. Wheel speeds in rad/s: for "diff" and "mecanum" positive rolls the robot forward;
    "omni3" uses upstream XLeRobot's matrix and signs."""

    def __init__(self, cfg, wheel_module):
        self.cfg, self.wm = cfg, wheel_module
        self.kind = wheel_module["kind"]
        self.holonomic = self.kind in ("mecanum", "omni3")
        self.level = cfg["speed_level"]
        self.v = self.vy = self.w = 0.0

    @property
    def scale(self):
        return self.cfg["speed_levels"][self.level]

    def shift(self, d):
        self.level = min(max(self.level + d, 0), len(self.cfg["speed_levels"]) - 1)

    def update(self, dt, v_frac, vy_frac, w_frac):
        c = self.cfg
        clip = lambda x: max(-1.0, min(1.0, x))     # noqa: E731
        v_t = clip(v_frac) * c["max_speed"] * self.scale
        vy_t = clip(vy_frac) * c.get("max_strafe", 0.0) * self.scale if self.holonomic else 0.0
        w_t = clip(w_frac) * c["max_turn"] * self.scale
        self.v += max(-c["accel"] * dt, min(c["accel"] * dt, v_t - self.v))
        self.vy += max(-c["accel"] * dt, min(c["accel"] * dt, vy_t - self.vy))
        self.w += max(-c["turn_accel"] * dt, min(c["turn_accel"] * dt, w_t - self.w))
        return self.wheels()

    def wheels(self):
        return self._wheels_for(self.v, self.vy, self.w)

    def _wheels_for(self, v, vy, w):
        R = self.wm["radius"]
        if self.kind == "diff":
            h = self.wm["track"] / 2
            return {"left_wheel": (v - w * h) / R, "right_wheel": (v + w * h) / R}
        if self.kind == "mecanum":                    # X layout
            k = self.wm["half_wheelbase"] + self.wm["half_track"]
            return {"front_left_wheel": (v - vy - k * w) / R, "front_right_wheel": (v + vy + k * w) / R,
                    "rear_left_wheel": (v + vy - k * w) / R, "rear_right_wheel": (v - vy + k * w) / R}
        out = {}                                      # omni3: upstream _body_to_wheel_raw
        for name, a in zip(self.wm["wheels"], (240.0, 0.0, 120.0)):
            t = math.radians(a - 90.0)
            out[name] = (math.cos(t) * v + math.sin(t) * vy + self.wm["base_radius"] * w) / R
        return out

    # calibration: wheel speeds for a fixed test pattern, independent of the accel ramp / held inputs
    PATTERNS = {"forward": (1.0, 0.0, 0.0), "backward": (-1.0, 0.0, 0.0),
                "rotate_left": (0.0, 0.0, 1.0), "rotate_right": (0.0, 0.0, -1.0),
                "strafe_left": (0.0, 1.0, 0.0), "strafe_right": (0.0, -1.0, 0.0)}

    def pattern_wheels(self, pattern, speed):
        """wheel speeds (rad/s) for a named calibration pattern, scaled so the fastest wheel runs at
        `speed` rad/s (so the dial means the same thing for every pattern and every base kind), or None."""
        body = self.PATTERNS.get(pattern)
        if body is None:
            return None
        unit = self._wheels_for(*body)
        peak = max((abs(v) for v in unit.values()), default=0.0) or 1.0
        scale = speed / peak
        return {n: v * scale for n, v in unit.items()}


class Teleop:
    """All inputs -> commands. Call update() at the control rate with the keys currently held and the
    browser gamepads ({id: {"axes": [...], "buttons": [...]}})."""

    def __init__(self, cfg, meta, joycons=None):
        self.cfg, self.meta = cfg, meta
        z = meta["z"]
        self.map = make_mapping()
        if z.get("arm_mount") == "shoulder":
            ik = ArmIK()
            mounts = {s: mount_from(f["pos"], f["quat"]) for s, f in z["arm_frames"].items()}
            self.home = {s: solve_home(ik, mounts[s]) for s in ("left", "right")}
            self.arms = {s: ArmChannel(s, self.map, self.home[s], (ik, mounts[s])) for s in ("left", "right")}
        else:
            q = home_urdf_q(self.map)
            self.home = {s: q for s in ("left", "right")}
            self.arms = {s: ArmChannel(s, self.map, self.home[s]) for s in ("left", "right")}
        self.base = BaseDrive(cfg["drive"], meta["wheel_module"])
        self.z_axes = [dict(a) for a in z["axes"]]
        self.z_travel = z["travel_mm"] / 1000
        self.z_start = z["start"] * self.z_travel
        self.z = {a["name"]: self.z_start for a in self.z_axes}       # target per axis (m)
        hc = cfg.get("head")
        self.head_range = {"head_pan": hc["pan_range"], "head_tilt": hc["tilt_range"]} if hc else {}
        self.head = {n: 0.0 for n in self.head_range}
        self.joycons = joycons            # joy_station JoyConManager or None
        self.jc_mode = {}                 # Joy-Con id -> "arm" | "drive"
        self.jc_motion = {}               # Joy-Con id -> rpy when its motion control was switched on, or None
        self.jc_prev = {}
        self.pads = {}                    # gamepad id -> latest state from the browser
        self.pad_mode = {}                # gamepad id -> "drive" | "arms"
        self.pad_prev = {}
        self.prev_keys = frozenset()
        self.wheels = self.base.wheels()

    def reset(self):
        for s, a in self.arms.items():
            a.q = dict(self.home[s])
            a.release()
        self.z = {a["name"]: self.z_start for a in self.z_axes}
        self.head = {n: 0.0 for n in self.head_range}
        self.base.v = self.base.vy = self.base.w = 0.0
        self.wheels = self.base.wheels()

    # ------------------------------------------------------------ modes
    def set_mode(self, jc_id, mode):
        if mode in ("arm", "drive"):
            self.jc_mode[jc_id] = mode

    def set_motion(self, jc_id, on):
        jc = self.joycons.get(jc_id) if self.joycons else None
        if jc is not None:
            self.jc_motion[jc_id] = list(jc.snapshot()["rpy"]) if on else None

    def set_pad_mode(self, pad_id, mode):
        if mode in ("drive", "arms"):
            self.pad_mode[pad_id] = mode

    def set_gamepads(self, pads):
        self.pads = dict(pads)

    # ------------------------------------------------------------ update
    def update(self, dt, down):
        down = frozenset(down)
        pressed = down - self.prev_keys
        self.prev_keys = down
        has = lambda names: any(k in down for k in names)  # noqa: E731

        v = (has(BASE_KEYS["fwd"]) - has(BASE_KEYS["back"])) * 1.0
        w = (has(BASE_KEYS["left"]) - has(BASE_KEYS["right"])) * 1.0
        vy = (has(BASE_KEYS["strafe_left"]) - has(BASE_KEYS["strafe_right"])) * 1.0
        z_all = (has(BASE_KEYS["lift_up"]) - has(BASE_KEYS["lift_down"])) * 1.0
        z_cmd = {a["name"]: z_all for a in self.z_axes}

        def z_side(side, d):            # a side's own axis, or every axis if the arms share one
            for a in self.z_axes:
                if a.get("side") in (side, None):
                    z_cmd[a["name"]] += d

        for side, (up_keys, down_keys) in Z_SIDE_KEYS.items():
            z_side(side, has(up_keys) - has(down_keys))
        if any(k in pressed for k in BASE_KEYS["faster"]):
            self.base.shift(+1)
        if any(k in pressed for k in BASE_KEYS["slower"]):
            self.base.shift(-1)
        head = {"head_pan": (HEAD_KEYS["pan+"] in down) - (HEAD_KEYS["pan-"] in down),
                "head_tilt": (HEAD_KEYS["tilt+"] in down) - (HEAD_KEYS["tilt-"] in down)}
        head_home = HEAD_KEYS["home"] in down

        arm_in = {"left": [], "right": []}      # (owner, rates, orient, active)
        for side in ("left", "right"):
            k = {n: key in down for n, key in KEYS[side].items()}
            r = {"x": k["x+"] - k["x-"], "y": k["pan+"] - k["pan-"], "z": k["z+"] - k["z-"],
                 "pitch": k["pitch+"] - k["pitch-"], "roll": k["roll+"] - k["roll-"], "grip": k["grip+"] - k["grip-"],
                 "home": k["home"]}
            arm_in[side].append(("keyboard", r, None, any(k.values())))

        # ---------------- gamepads (browser)
        for pid, pad in list(self.pads.items()):
            ax = [_dz(a) for a in (pad.get("axes") or [0, 0, 0, 0])[:4]] + [0.0] * 4
            b = [float(x) for x in (pad.get("buttons") or [])] + [0.0] * 17
            prev = self.pad_prev.get(pid, [0.0] * 17)
            edge = lambda i: b[i] > 0.5 and prev[i] <= 0.5     # noqa: E731
            self.pad_prev[pid] = b[:17]
            mode = self.pad_mode.setdefault(pid, "drive")
            if edge(9):
                mode = self.pad_mode[pid] = "arms" if mode == "drive" else "drive"
            if mode == "drive":
                v -= ax[1]
                if self.base.holonomic:
                    vy -= ax[0]
                else:
                    w -= ax[0]
                w -= ax[2]
                head["head_tilt"] -= ax[3]
                head["head_pan"] += b[14] - b[15]
                if edge(12):
                    self.base.shift(+1)
                if edge(13):
                    self.base.shift(-1)
                dz_ = b[7] - b[6]
                if b[4] > 0.5 or b[5] > 0.5:
                    if b[4] > 0.5:
                        z_side("left", dz_)
                    if b[5] > 0.5:
                        z_side("right", dz_)
                else:
                    for a in self.z_axes:
                        z_cmd[a["name"]] += dz_
            else:
                for side, (sx, sy, hold, pitch, roll, trig) in (
                        ("left", (ax[0], ax[1], b[4], b[12] - b[13], b[15] - b[14], 6)),
                        ("right", (ax[2], ax[3], b[5], b[3] - b[0], b[1] - b[2], 7))):
                    r = {"y": -sx, "pitch": pitch, "roll": roll, "home": b[8] > 0.5, "toggle_grip": edge(trig)}
                    if hold > 0.5:
                        r["z"] = -sy
                    else:
                        r["x"] = -sy
                    active = any(abs(r.get(n, 0)) > 0 for n in ("x", "y", "z", "pitch", "roll")) or r["home"] or r["toggle_grip"]
                    arm_in[side].append((f"gamepad:{pid}", r, None, active))

        # ---------------- Joy-Cons
        for jc in (self.joycons.all() if self.joycons else []):
            snap = jc.snapshot()
            mode = self.jc_mode.setdefault(jc.id, "arm")
            btn = snap["buttons"]
            prev = self.jc_prev.get(jc.id, {})
            edge = {n: on and not prev.get(n, False) for n, on in btn.items()}
            self.jc_prev[jc.id] = dict(btn)
            if edge.get("right_a"):
                mode = self.jc_mode[jc.id] = "drive" if mode == "arm" else "arm"
            if edge.get("left_y"):
                self.set_motion(jc.id, self.jc_motion.get(jc.id) is None)
            if edge.get("minus_plus"):
                jc.start_calibration()
                self.jc_motion[jc.id] = None
            if snap["calibrating"]:
                continue
            sx, sy = snap["stick"]
            sx, sy = _dz(sx), _dz(sy)
            if mode == "drive":
                v += sy
                w -= sx
                if self.base.holonomic:
                    vy += (1.0 if btn.get("sl") else 0.0) - (1.0 if btn.get("sr") else 0.0)
                z_side(jc.side, (1.0 if btn.get("shoulder") else 0.0) - (1.0 if btn.get("stick") else 0.0))
                if edge.get("up_x"):
                    self.base.shift(+1)
                if edge.get("down_b"):
                    self.base.shift(-1)
                continue
            ref = self.jc_motion.get(jc.id)
            orient = None
            if ref is not None:
                rpy = snap["rpy"]
                orient = (_wrap(rpy[0] - ref[0]), _wrap(rpy[1] - ref[1]), _wrap(rpy[2] - ref[2]))
            r = {"x": sy, "y": -sx,
                 "z": (1.0 if btn.get("shoulder") else 0.0) - (1.0 if btn.get("stick") else 0.0),
                 "pitch": (1.0 if btn.get("up_x") else 0.0) - (1.0 if btn.get("down_b") else 0.0),
                 "roll": (1.0 if btn.get("sr") else 0.0) - (1.0 if btn.get("sl") else 0.0),
                 "home": bool(btn.get("capture_home")), "toggle_grip": bool(edge.get("trigger"))}
            arm_in[jc.side].insert(0, (f"joycon:{jc.id}", r, orient, True))     # a Joy-Con in ARM mode always drives

        # ---------------- outputs
        self.wheels = self.base.update(dt, v, vy, w)
        step = self.cfg.get("lift", {}).get("speed", 0.0) * dt
        for name, d in z_cmd.items():
            self.z[name] = min(max(self.z[name] + max(-1.0, min(1.0, d)) * step, 0.0), self.z_travel)
        for name, (lo, hi) in self.head_range.items():
            self.head[name] = 0.0 if head_home else min(max(self.head[name] + HEAD_SPEED * dt * max(-1, min(1, head[name])), lo), hi)

        for side, arm in self.arms.items():
            srcs = arm_in[side]
            owners = [s[0] for s in srcs]
            mine = next((s for s in srcs if s[0] == arm.owner), None)
            pick = next((s for s in srcs if s[0].startswith("joycon:")), None) \
                or (mine if mine and mine[3] else None) \
                or next((s for s in srcs if s[3]), None) or mine
            if pick is None:
                if arm.owner is not None and arm.owner not in owners:
                    arm.release()       # its controller is gone (or switched to driving): hold
                continue
            arm.drive(dt, pick[0], pick[1], pick[2])

    # ------------------------------------------------------------ status
    def joycon_status(self):
        out = []
        for jc in (self.joycons.all() if self.joycons else []):
            s = jc.snapshot()
            out.append({"id": jc.id, "side": jc.side, "calibrating": s["calibrating"], "battery": s["battery"],
                        "mode": self.jc_mode.get(jc.id, "arm"), "motion": self.jc_motion.get(jc.id) is not None,
                        "rpy": [round(a, 3) for a in s["rpy"]], "imu_rate": s["imu_rate"],
                        "buttons": [b for b, on in s["buttons"].items() if on]})
        return out

    def gamepad_status(self):
        return [{"id": pid, "name": (p.get("name") or "")[:60], "mode": self.pad_mode.get(pid, "drive")}
                for pid, p in self.pads.items()]

    def recalibrate(self, jc_id):
        jc = self.joycons.get(jc_id) if self.joycons else None
        if jc is not None:
            jc.start_calibration()
            self.jc_motion[jc_id] = None
