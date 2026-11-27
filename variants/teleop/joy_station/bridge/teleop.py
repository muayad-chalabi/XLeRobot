"""Joy-Con -> SO101 target, "direct" orientation mode (as in so101_joycon_teleop):

  Joy-Con attitude maps 1:1 onto the gripper: yaw -> shoulder pan, pitch/roll -> IK target in
  the arm plane. Position moves with the stick (along the gripper's pointing direction) and
  buttons, as in lerobot-joycon2. IK: Levenberg-Marquardt (so101_ik); if the full pose is out of
  reach, position and roll are kept and only the pitch gives way.

Control starts from the arm's current pose (no jump to a home pose): position and pan are taken
from the arm at assignment and the Joy-Con's current heading becomes that pan.

Controls (left Joy-Con: mirrored buttons):
  tilt                gripper pitch, roll
  twist               shoulder pan (stick mode; in hand mode the pan follows the hand position)
  move hand           gripper position (hand mode, needs the camera to see the hand)
  stick up/down       move along the gripper's pointing direction
  stick left/right    trim the pan (stick mode)
  R / L, stick click  up / down along the gripper's up axis
  X / D-pad up, B / D-pad down   forward / back
  ZR / ZL             toggle gripper
  Home / Capture      stick mode: glide back to the start position, re-center heading
                      hand mode: re-anchor (current hand position <-> current gripper position)
  Plus / Minus        re-calibrate gyro (lay the Joy-Con flat and still)
"""
import math

import numpy as np
from scipy.spatial.transform import Rotation

from so101_ik import So101Arm, smooth_joint_motion

# lerobot-joycon2 limits on the IK target: x, y, z (m), roll, pitch, yaw (rad)
GLIMIT_MIN = [0.11, -0.4, -0.1, -2.7, -1.5, -1.9]
GLIMIT_MAX = [0.32, 0.4, 0.30, 2.7, 1.5, 1.9]
SPEED = 0.10          # m/s at full stick / button
PAN_TRIM_SPEED = 0.5  # rad/s
IK_Y = 0.0            # lerobot-joycon2 uses 0.01, which a planar arm can never reach (shows as a constant 1 cm error)


REACH_MIN, REACH_MAX = 0.08, 0.32   # m, horizontal distance of the target from the pan axis


class ArmTeleop:
    """Position modes:
      "stick": as in lerobot-joycon2 -- stick/buttons move the target, Joy-Con yaw drives the pan
               (yaw drift is corrected by hand tracking when the hand is visible).
      "hand":  the tracked hand position drives the gripper position in 3D, relative to an
               anchor (hand position <-> gripper position, set on assignment / Home / first
               sight); the pan follows the target position. Stick and buttons nudge the anchor.
    In both, Joy-Con pitch/roll drive the gripper pitch/roll.

    The controller can also be a HandController (camera only, no Joy-Con): it runs in "hand" mode,
    its hand pitch/roll replace the Joy-Con attitude and its pinch sets the gripper opening.
    In hand mode the anchor is re-taken whenever the hand comes back into view, so taking the
    hand out of view and back in works like a clutch.
    """

    def __init__(self, mapping, joycon, current_urdf_q, vision=None, mode="stick", scale=1.0):
        self.map = mapping
        self.jc = joycon
        self.vision = vision
        self.mode = mode
        self.scale = scale
        self.robot = So101Arm()
        pan, lift, elbow, wflex, wroll, grip = mapping.from_urdf(current_urdf_q)
        self.q = np.clip(np.array([lift, elbow, wflex, wroll]), self.robot.qlim[0], self.robot.qlim[1])
        T = self.robot.fkine(self.q)
        self.x, self.z = float(T.t[0]), float(T.t[2])
        self.start_xz = (self.x, self.z)
        self.last_good_xz = (self.x, self.z)
        self.pan = pan
        self.pan_offset = pan          # stick mode: Joy-Con heading 0 == arm's pan at assignment
        self.gripper = min(max(grip, 0.0), 1.0)  # keep the current opening until the first toggle
        self.prev_buttons = {}
        self.ik_ok = True
        self.hand_tracked = False
        self.anchor = None             # hand mode: (hand position, gripper target) in user/robot frame
        self.hand_lost = False
        self.target = None             # (pos, Rotation) in IK base frame, pan applied
        joycon.attitude.reset_heading()
        self._anchor_heading()

    # ---------------------------------------------------------------- anchors
    def _hand(self):
        if self.vision is None:
            return False, None, None
        return self.vision.hand(self.jc.side)

    def _anchor_heading(self):
        _, _, heading = self._hand()
        self.jc.anchor_yaw(heading)

    def _target_point(self):
        rz = Rotation.from_euler("z", self.pan)
        return rz.apply([self.x, 0.0, self.z])

    def set_mode(self, mode, scale=None):
        self.mode = mode
        if scale is not None:
            self.scale = scale
        self.anchor = None  # re-anchor on the next tracked frame: no jump when switching

    # ---------------------------------------------------------------- update
    def update(self, dt):
        snap = self.jc.snapshot()
        if snap["calibrating"]:
            return False
        roll, pitch, yaw = snap["rpy"]
        btn = snap["buttons"]
        pressed = {k: v and not self.prev_buttons.get(k, False) for k, v in btn.items()}
        self.prev_buttons = btn
        sx, sy = snap["stick"]
        step = SPEED * dt
        pitch = min(max(pitch, GLIMIT_MIN[4]), GLIMIT_MAX[4])
        roll = min(max(roll, GLIMIT_MIN[3]), GLIMIT_MAX[3])

        if pressed["trigger"]:
            self.gripper = 0.0 if self.gripper > 0.5 else 1.0
        if pressed["minus_plus"]:
            self.jc.start_calibration()
        if snap.get("grip") is not None:  # hand-only control: pinch -> gripper opening
            self.gripper = snap["grip"]

        # nudges from stick/buttons, as (forward, up) in the arm plane. Stick and up/down buttons
        # work in the gripper frame (its pointing and up directions, from the Joy-Con pitch);
        # X/B (D-pad up/down) move horizontally in the base frame.
        g_fwd = (math.cos(pitch), -math.sin(pitch))
        g_up = (math.sin(pitch), math.cos(pitch))
        d_fwd, d_up = 0.0, 0.0
        along, normal = 0.0, 0.0
        if abs(sy) > 0.5:
            along += math.copysign(step, sy)
        if btn["shoulder"]:
            normal += step
        if btn["stick"]:
            normal -= step
        d_fwd += along * g_fwd[0] + normal * g_up[0]
        d_up += along * g_fwd[1] + normal * g_up[1]
        if btn["up_x"]:
            d_fwd += step
        elif btn["down_b"]:
            d_fwd -= step

        tracked, hand_pos, _ = self._hand()
        self.hand_tracked = tracked
        if self.mode == "hand":
            pan = self._update_hand(tracked, hand_pos, d_fwd, d_up, pressed["capture_home"])
            if pan is None:  # hand not tracked: hold position, keep following the wrist
                pan = self.pan
        else:
            self.x += d_fwd
            self.z += d_up
            if abs(sx) > 0.5:
                self.pan_offset -= math.copysign(PAN_TRIM_SPEED * dt, sx)  # stick right -> pan right
            if btn["capture_home"]:
                for attr, goal in (("x", self.start_xz[0]), ("z", self.start_xz[1])):
                    v = getattr(self, attr)
                    setattr(self, attr, v + max(-2 * step, min(2 * step, goal - v)))
                if pressed["capture_home"]:
                    self.jc.attitude.reset_heading()
                    self._anchor_heading()
                    yaw = 0.0
            self.x = min(max(self.x, REACH_MIN), REACH_MAX)
            self.z = min(max(self.z, GLIMIT_MIN[2]), GLIMIT_MAX[2])
            pan = min(max(yaw + self.pan_offset, GLIMIT_MIN[5]), GLIMIT_MAX[5])

        target = np.array([self.x, IK_Y, self.z, roll, pitch, 0.0])
        q, ok = self._solve(target)
        self.ik_ok = ok
        if ok:
            self.q, self.pan = q, pan
            self.last_good_xz = (self.x, self.z)
        elif self.mode != "hand":
            self.x, self.z = self.last_good_xz
        rz = Rotation.from_euler("z", pan)
        self.target = (rz.apply([self.x, IK_Y, self.z]), rz * Rotation.from_euler("xyz", [roll, pitch, 0.0]))
        return True

    def _update_hand(self, tracked, hand_pos, d_fwd, d_up, home_pressed):
        """Returns the target pan, or None when the hand is not tracked."""
        if not tracked:
            self.hand_lost = True
            return None
        if self.hand_lost:  # back in view: re-anchor instead of jumping to the new hand position
            self.anchor, self.hand_lost = None, False
        if self.anchor is None or home_pressed:
            self.anchor = (hand_pos.copy(), self._target_point())
            if home_pressed:
                self._anchor_heading()
        p0, e0 = self.anchor
        # nudges move the anchor's gripper point along the current arm direction
        if d_fwd or d_up:
            heading = Rotation.from_euler("z", self.pan)
            e0 = e0 + heading.apply([d_fwd, 0.0, d_up])
            self.anchor = (p0, e0)
        # user frame (x toward camera, y left, z up) == robot frame (x forward, y left, z up)
        goal = e0 + self.scale * (hand_pos - p0)
        r = math.hypot(goal[0], goal[1])
        pan = math.atan2(goal[1], goal[0]) if r > 1e-3 else self.pan
        self.x = min(max(r, REACH_MIN), REACH_MAX)
        self.z = min(max(goal[2], GLIMIT_MIN[2]), GLIMIT_MAX[2])
        return min(max(pan, GLIMIT_MIN[5]), GLIMIT_MAX[5])

    def _ik(self, q_now, target):
        T = np.eye(4)
        T[:3, :3] = Rotation.from_euler("xyz", target[3:]).as_matrix()
        T[:3, 3] = target[:3]
        return self.robot.ikine_LM(Tep=T, q0=q_now, ilimit=10, slimit=2, tol=1e-3)

    def _solve(self, target):
        sol = self._ik(self.q, target)
        if not sol.success:
            pitch_now = Rotation.from_matrix(self.robot.fkine(self.q).R).as_euler("xyz")[1]
            for s in (0.5, 0.25, 0.125, 0.0):
                relaxed = target.copy()
                relaxed[4] = pitch_now + s * (target[4] - pitch_now)
                sol = self._ik(self.q, relaxed)
                if sol.success:
                    break
        if not sol.success:
            return self.q, False
        return smooth_joint_motion(self.q, sol.q), True

    def command(self):
        """Target joints for the viewer + target/achieved poses in the URDF root frame."""
        lift, elbow, wflex, wroll = self.q
        urdf_q = self.map.to_urdf(self.pan, lift, elbow, wflex, wroll, self.gripper)
        R_b, t_b = self.map.ik_base_frame()
        T = self.robot.fkine(self.q)
        rz = Rotation.from_euler("z", self.pan)

        def to_urdf_frame(pos, rot):
            return (R_b @ pos + t_b).tolist(), (Rotation.from_matrix(R_b) * rot).as_quat().tolist()

        tpos, trot = self.target
        ach_pos, ach_rot = rz.apply(T.t), rz * Rotation.from_matrix(T.R)
        pos_err = float(np.linalg.norm(tpos - ach_pos))
        ang_err = float((trot * ach_rot.inv()).magnitude())
        tp, tq = to_urdf_frame(tpos, trot)
        ap, aq = to_urdf_frame(ach_pos, ach_rot)
        return {
            "joints": self.map.normalized(urdf_q),
            "target": {"pos": tp, "quat": tq},
            "achieved": {"pos": ap, "quat": aq},
            "ik_ok": self.ik_ok,
            "pos_err": pos_err,
            "ang_err": ang_err,
            "gripper_open": self.gripper > 0.5,
            "gripper": round(float(self.gripper), 3),
            "mode": self.mode,
            "scale": self.scale,
            "hand_tracked": self.hand_tracked,
            "anchored": self.anchor is not None,
        }


class PoseTeleop(ArmTeleop):
    """6-DoF controller (phone) -> gripper, with a clutch ("hold to move").

    While the clutch is held, the gripper follows the controller's motion since the press:
    position and orientation changes are applied 1:1 (position times `scale`) to the gripper pose
    at the press. The controller's heading at the press is aligned with the gripper's heading, so
    pushing the phone the way it points moves the gripper the way it points, wherever you stand.
    Releasing the clutch freezes the arm; press again anywhere to continue (like lifting a mouse).

    The SO-101 has 5 joints, so the target is projected: the pan follows the target position,
    pitch and roll follow the controller, and the controller's yaw relative to the arm is dropped.
    """

    def __init__(self, mapping, controller, current_urdf_q, scale=1.0):
        super().__init__(mapping, controller, current_urdf_q, vision=None, mode="pose", scale=scale)
        self.tracking = False
        self.clutch = False
        tpos, trot = self._achieved()
        self.target = (tpos, trot)

    def _achieved(self):
        T = self.robot.fkine(self.q)
        rz = Rotation.from_euler("z", self.pan)
        return rz.apply(T.t), rz * Rotation.from_matrix(T.R)

    def set_mode(self, mode, scale=None):
        if scale is not None:
            self.scale = scale
        self.anchor = None

    def update(self, dt):
        s = self.jc.snapshot()
        self.tracking, self.clutch = s["tracking"], s["clutch"]
        self.hand_tracked = self.tracking
        if s["grip"] is not None:
            self.gripper = s["grip"]
        if not (self.tracking and self.clutch):
            self.anchor = None
            return True
        if self.anchor is None:
            p_e0, r_e0 = self.target if self.ik_ok else self._achieved()
            fwd = s["rot"].apply([1.0, 0.0, 0.0])
            heading0 = math.atan2(fwd[1], fwd[0])
            align = Rotation.from_euler("z", self.pan - heading0)
            self.anchor = (s["pos"], s["rot"], np.asarray(p_e0), r_e0, align)
        p0, r0, p_e0, r_e0, align = self.anchor

        goal = p_e0 + self.scale * align.apply(s["pos"] - p0)
        goal_rot = align * (s["rot"] * r0.inv()) * align.inv() * r_e0

        r = math.hypot(goal[0], goal[1])
        pan = math.atan2(goal[1], goal[0]) if r > 0.02 else self.pan
        pan = min(max(pan, GLIMIT_MIN[5]), GLIMIT_MAX[5])
        x = min(max(r, REACH_MIN), REACH_MAX)
        z = min(max(goal[2], GLIMIT_MIN[2]), GLIMIT_MAX[2])
        _, pitch, roll = (Rotation.from_euler("z", -pan) * goal_rot).as_euler("ZYX")
        pitch = min(max(pitch, GLIMIT_MIN[4]), GLIMIT_MAX[4])
        roll = min(max(roll, GLIMIT_MIN[3]), GLIMIT_MAX[3])

        q, ok = self._solve(np.array([x, IK_Y, z, roll, pitch, 0.0]))
        self.ik_ok = ok
        if ok:
            self.q, self.pan, self.x, self.z = q, pan, x, z
        rz = Rotation.from_euler("z", pan)
        self.target = (rz.apply([x, IK_Y, z]), rz * Rotation.from_euler("xyz", [roll, pitch, 0.0]))
        return True

    def command(self):
        cmd = super().command()
        cmd.update({"tracking": self.tracking, "clutch": self.clutch})
        return cmd
