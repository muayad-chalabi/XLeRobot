"""Cartesian control of an SO-101 mounted on its side ("shoulder" mount, rack variant).

The arm's base is bolted to a vertical carriage plate, so joint 1 turns about a horizontal axis like a
shoulder. joy_station's IK assumes an upright arm (joint 1 = heading), so this module solves IK
directly for any mount: targets are given in the carriage frame (x forward, y left, z up, metres),
converted into the arm's URDF frame, and solved with damped least squares on joints 1-4 for the
fingertip position (priority) and the gripper's pointing direction; joint 5 is the roll.

A 5-joint arm keeps its gripper in the plane of joints 2-4, which always contains the shoulder axis:
any point can be reached, but not with any direction, so the direction is a soft goal.
"""
import math
import os
import sys

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

ARM_Q = ["1", "2", "3", "4", "5"]
STEP_LIMIT = 0.12            # rad per joint per update (50 Hz -> 6 rad/s)
LIN_SPEED = 0.10             # m/s for keys / stick, as joy_station
ANG_SPEED = 1.2              # rad/s for pitch / roll keys
GRIP_SPEED = 1.5             # opening fraction per second
HOME = dict(fwd=0.20, out=0.06, up=-0.12, pitch=0.6)   # from the shoulder (joint 1 axis at the base)


class ArmIK:
    """Standalone SO-101 (joy_station's URDF) for kinematics: fingertip = 'gripperframe', tool axis = its x."""

    def __init__(self):
        from model import _arm_spec
        self.m = _arm_spec().compile()
        self.d = mujoco.MjData(self.m)
        self.qadr = [self.m.joint(j).qposadr[0] for j in ARM_Q]
        self.dadr = [self.m.joint(j).dofadr[0] for j in ARM_Q]
        self.lo = np.array([self.m.jnt_range[self.m.joint(j).id][0] for j in ARM_Q])
        self.hi = np.array([self.m.jnt_range[self.m.joint(j).id][1] for j in ARM_Q])
        self.tcp = self.m.body("gripperframe").id
        jaw = self.m.joint("6").id
        self.jaw = tuple(self.m.jnt_range[jaw])
        mujoco.mj_forward(self.m, self.d)
        self.pan_anchor = self.d.xanchor[self.m.joint("1").id].copy()   # joint 1 axis point (URDF frame)
        self.pan_axis = self.d.xaxis[self.m.joint("1").id].copy()

    def fk(self, q):
        self.d.qpos[self.qadr] = q
        mujoco.mj_kinematics(self.m, self.d)
        return self.d.xpos[self.tcp].copy(), self.d.xmat[self.tcp].reshape(3, 3)[:, 0].copy()

    def solve(self, q0, p, d, iters=40, lam=0.01):
        """joints 1-4 for fingertip p (primary) and tool direction d (secondary, in the null space of the
        position task), URDF frame; joint 5 kept. Returns q, position error."""
        q = np.array(q0, float)
        jp, jr = np.zeros((3, self.m.nv)), np.zeros((3, self.m.nv))
        cols = self.dadr[:4]
        I4 = np.eye(4)
        for _ in range(iters):
            pos, axis = self.fk(q)
            e_p = p - pos
            e_d = np.cross(axis, d)                      # rotation that turns the axis onto d
            if np.linalg.norm(e_p) < 1e-4 and np.linalg.norm(e_d) < 1e-3:
                break
            mujoco.mj_jacBody(self.m, self.d, jp, jr, self.tcp)
            Jp, Jd = jp[:, cols], jr[:, cols]
            Jp_pinv = Jp.T @ np.linalg.inv(Jp @ Jp.T + lam ** 2 * np.eye(3))
            dq = Jp_pinv @ e_p
            N = I4 - Jp_pinv @ Jp
            JdN = Jd @ N
            dq = dq + N @ (JdN.T @ np.linalg.solve(JdN @ JdN.T + 0.05 ** 2 * np.eye(3), e_d - Jd @ dq))
            q[:4] = np.clip(q[:4] + np.clip(dq, -0.3, 0.3), self.lo[:4], self.hi[:4])
        pos, _ = self.fk(q)
        return q, float(np.linalg.norm(p - pos))

    def jaw_angle(self, frac):
        lo, hi = self.jaw
        return lo + min(max(frac, 0.0), 1.0) * 0.573 * (hi - lo)   # same opening as joy_station's mapping

    def jaw_frac(self, angle):
        lo, hi = self.jaw
        return (angle - lo) / (0.573 * (hi - lo))


class ShoulderTeleop:
    """Keyboard / gamepad / Joy-Con rates -> fingertip target in the carriage frame -> joints.

    mount: (R, t) of the arm's URDF frame in the carriage frame.
    """

    def __init__(self, ik, mount, q_urdf, keys=None):
        self.ik, self.keys = ik, keys
        self.R, self.t = np.asarray(mount[0], float), np.asarray(mount[1], float)
        self.q = np.array([q_urdf[j] for j in ARM_Q], float)
        self.gripper = min(max(ik.jaw_frac(q_urdf["6"]), 0.0), 1.0)
        self.shoulder = self.R @ ik.pan_anchor + self.t
        pos, axis = self._fk_c(self.q)
        self.p = pos
        self.pitch = -math.asin(max(-1.0, min(1.0, axis[2])))
        self.yaw = math.atan2(axis[1], axis[0])
        self.roll = self.q[4]
        self.ik_ok, self.pos_err = True, 0.0
        self.last_good = (self.p.copy(), self.pitch, self.yaw)
        self.homing = False
        self.orient_ref = None
        self.target = None

    # carriage frame <-> URDF frame
    def _fk_c(self, q):
        pos, axis = self.ik.fk(q)
        return self.R @ pos + self.t, self.R @ axis

    def direction(self):
        cp = math.cos(self.pitch)
        return np.array([cp * math.cos(self.yaw), cp * math.sin(self.yaw), -math.sin(self.pitch)])

    def home_target(self):
        side = 1.0 if self.shoulder[1] > 0 else -1.0
        p = self.shoulder + np.array([HOME["fwd"], side * HOME["out"], HOME["up"]])
        return p, HOME["pitch"], 0.0

    # ---------------------------------------------------------------- inputs
    def update(self, dt, down=frozenset()):
        """keyboard: keys = {'x+': key, ...} in the cart frame"""
        k = {name: key in down for name, key in self.keys.items()}
        r = {"x": k["x+"] - k["x-"], "y": k["pan+"] - k["pan-"], "z": k["z+"] - k["z-"],
             "pitch": k["pitch+"] - k["pitch-"], "roll": k["roll+"] - k["roll-"], "grip": k["grip+"] - k["grip-"],
             "home": k["home"]}
        return self.drive(dt, r)

    def drive(self, dt, r, orient=None):
        """rates in [-1, 1] (x forward, y left, z up in the cart frame; pitch, roll, grip), "home",
        "toggle_grip"; orient = (d_roll, d_pitch, d_yaw) of a motion controller since it was switched on,
        or None. With orient, the gripper's roll, pitch and heading follow it (orientation only)."""
        step = LIN_SPEED * dt
        if r.get("home"):
            self.homing = True
        if any(abs(r.get(n, 0.0)) > 1e-6 for n in ("x", "y", "z", "pitch", "roll")) or orient is not None:
            self.homing = False
        if r.get("toggle_grip"):
            self.gripper = 0.0 if self.gripper > 0.5 else 1.0
        dp = np.array([r.get("x", 0.0), r.get("y", 0.0), r.get("z", 0.0)], float) * step
        if orient is None:
            self.orient_ref = None
            self.pitch += ANG_SPEED * dt * r.get("pitch", 0.0)            # pitch > 0: gripper tips down
            self.roll += ANG_SPEED * dt * r.get("roll", 0.0)
        else:
            if self.orient_ref is None:
                self.orient_ref = (self.roll, self.pitch, self.yaw)
            self.roll = self.orient_ref[0] + orient[0]
            self.pitch = self.orient_ref[1] + orient[1]
            self.yaw = self.orient_ref[2] + orient[2]
        self.gripper = min(1.0, max(0.0, self.gripper + GRIP_SPEED * dt * r.get("grip", 0.0)))
        self._move(dp, dt)
        return True

    def _cyl(self, p):
        """fingertip around the shoulder axis: (along the axis, distance from it, swing angle)"""
        ax = self.R @ self.ik.pan_axis
        v = p - self.shoulder
        a = float(v @ ax)
        rad = v - a * ax
        fwd = np.array([1.0, 0, 0]) - (np.array([1.0, 0, 0]) @ ax) * ax
        fwd /= np.linalg.norm(fwd)
        up = np.cross(ax, fwd)
        up = up if up[2] > 0 else -up
        return a, float(np.linalg.norm(rad)), math.atan2(float(rad @ up), float(rad @ fwd)), ax, fwd, up

    def _beta(self):
        """current gripper angle in the arm's plane, measured from the radial direction towards outward"""
        a, r, phi, ax, fwd, up = self._cyl(self.p)
        side = 1.0 if self.shoulder[1] > 0 else -1.0
        rad_dir = math.cos(phi) * fwd + math.sin(phi) * up
        d = self.direction()
        return math.atan2(float(d @ (ax * side)), float(d @ rad_dir))

    # ---------------------------------------------------------------- solve
    def _move(self, dp, dt):
        if self.homing:
            hp, hpitch, hyaw = self.home_target()
            d = hp - self.p
            n = np.linalg.norm(d)
            self.p = self.p + (d if n < 2 * LIN_SPEED * dt else d / n * 2 * LIN_SPEED * dt)
            self.pitch += max(-2 * ANG_SPEED * dt, min(2 * ANG_SPEED * dt, hpitch - self.pitch))
            self.yaw += max(-2 * ANG_SPEED * dt, min(2 * ANG_SPEED * dt, hyaw - self.yaw))
            self.homing = n > 1e-3
        else:
            self.p = self.p + dp
        self.pitch = min(max(self.pitch, -1.5), 1.5)
        self.roll = min(max(self.roll, self.ik.lo[4]), self.ik.hi[4])
        self._solve()

    def _solve(self):
        p_u = self.R.T @ (self.p - self.t)
        d_u = self.R.T @ self.direction()
        q, err = self.ik.solve(self.q, p_u, d_u)
        self.pos_err = err
        self.ik_ok = err < 0.004
        if self.ik_ok:
            q[4] = self.roll
            self.q = self.q + np.clip(q - self.q, -STEP_LIMIT, STEP_LIMIT)
            self.last_good = (self.p.copy(), self.pitch, self.yaw)
        else:                                        # out of reach: stay at the last reachable target
            self.p, self.pitch, self.yaw = self.last_good[0].copy(), self.last_good[1], self.last_good[2]
        self.target = (self.p.copy(), self.direction())

    def urdf_q(self):
        out = {j: float(v) for j, v in zip(ARM_Q, self.q)}
        out["6"] = self.ik.jaw_angle(self.gripper)
        return out


def solve_home(ik, mount, q_seed=None):
    """joints of the home pose for an arm on this mount (tries a few seeds)"""
    seeds = [np.zeros(5)] + [np.array(s, float) for s in ([0.6, 0.8, -0.8, 0.6, 0], [-0.6, 0.8, -0.8, 0.6, 0],
                                                         [0.6, -0.8, 0.8, -0.6, 0], [-0.6, -0.8, 0.8, -0.6, 0])]
    best = None
    for s in ([q_seed] if q_seed is not None else []) + seeds:
        t = ShoulderTeleop(ik, mount, {**{j: float(v) for j, v in zip(ARM_Q, s)}, "6": ik.jaw_angle(0.0)}, keys=None)
        p, pitch, yaw = t.home_target()
        q, err = ik.solve(t.q, t.R.T @ (p - t.t), t.R.T @ np.array([math.cos(pitch), 0, -math.sin(pitch)]), iters=400)
        if best is None or err < best[1]:
            best = (q, err)
    q, err = best
    if err > 0.004:
        raise RuntimeError(f"home pose out of reach ({err * 1000:.1f} mm)")
    out = {j: float(v) for j, v in zip(ARM_Q, q)}
    out["5"] = 0.0
    out["6"] = ik.jaw_angle(0.0)
    return out


def mount_from(pos, quat):
    """(R, t) from a MuJoCo frame pos + quat (w, x, y, z)"""
    w, x, y, z = quat
    return Rotation.from_quat([x, y, z, w]).as_matrix(), np.asarray(pos, float)
