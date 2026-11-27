"""URDF forward kinematics and the mapping between the SO101 IK model (so101_ik) and the
SO101 URDF used by the station viewer.

Both describe the same arm with different joint zeros/directions; the mapping is fitted from the
URDF at startup (segment angles of the planar lift/elbow/wrist chain, pan heading, roll sense),
so viewer joint angles and IK joint angles describe the same arm shape.
"""
import math
import xml.etree.ElementTree as ET

import numpy as np

from so101_ik import CHAIN

# IK model offsets in its x-forward / z-up plane
LK_SHOULDER = np.array(CHAIN[0][0])[[0, 2]]  # pan frame origin -> shoulder-lift axis
LK_UPPER = np.array(CHAIN[1][0])[[0, 2]]     # shoulder-lift axis -> elbow axis (q = 0)
LK_FOREARM = np.array(CHAIN[2][0])[[0, 2]]   # elbow axis -> wrist-flex axis (q = 0)
LK_SEGMENT_ANGLE0 = np.array([math.atan2(LK_UPPER[1], LK_UPPER[0]),
                              math.atan2(LK_FOREARM[1], LK_FOREARM[0]), 0.0])


def _rot(axis, a):
    axis = np.asarray(axis, float) / np.linalg.norm(axis)
    x, y, z = axis
    c, s, C = math.cos(a), math.sin(a), 1 - math.cos(a)
    return np.array([[c + x * x * C, x * y * C - z * s, x * z * C + y * s],
                     [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
                     [z * x * C - y * s, z * y * C + x * s, c + z * z * C]])


def _rpy(r, p, y):
    return _rot([0, 0, 1], y) @ _rot([0, 1, 0], p) @ _rot([1, 0, 0], r)


def _tf(R=np.eye(3), t=(0, 0, 0)):
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = t
    return T


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Urdf:
    def __init__(self, path):
        root = ET.parse(path).getroot()
        self.joints, self.parent_joint = {}, {}
        for j in root.findall("joint"):
            o, a, lim = j.find("origin"), j.find("axis"), j.find("limit")
            xyz = [float(v) for v in o.get("xyz", "0 0 0").split()] if o is not None else [0.0] * 3
            rpy = [float(v) for v in o.get("rpy", "0 0 0").split()] if o is not None else [0.0] * 3
            child = j.find("child").get("link")
            self.joints[j.get("name")] = dict(
                type=j.get("type"), parent=j.find("parent").get("link"), child=child,
                T=_tf(_rpy(*rpy), xyz),
                axis=[float(v) for v in a.get("xyz").split()] if a is not None else [1.0, 0.0, 0.0],
                limits=(float(lim.get("lower")), float(lim.get("upper"))) if lim is not None and lim.get("lower") else None,
            )
            self.parent_joint[child] = j.get("name")

    def link_tf(self, link, q):
        T = np.eye(4)
        while link in self.parent_joint:
            name = self.parent_joint[link]
            j = self.joints[name]
            Tj = j["T"]
            if j["type"] in ("revolute", "continuous"):
                Tj = Tj @ _tf(_rot(j["axis"], q.get(name, 0.0)))
            T = Tj @ T
            link = j["parent"]
        return T

    def joint_axis_world(self, name, q):
        j = self.joints[name]
        return (self.link_tf(j["parent"], q) @ j["T"])[:3, :3] @ np.asarray(j["axis"], float)


class ArmMapping:
    """IK-model angles <-> URDF joint angles for one SO101 arm.

    joints: URDF joint names (pan, lift, elbow, wrist_flex, wrist_roll, jaw)
    links:  URDF links whose origins lie on the lift, elbow, wrist-flex and wrist-roll axes
    """

    def __init__(self, urdf, joints, links, up=(0.0, 0.0, 1.0), jaw_open_frac_of_range=0.573):
        self.urdf = urdf
        self.joints = list(joints)
        self.j_pan, self.j_lift, self.j_elbow, self.j_wflex, self.j_wroll, self.j_jaw = joints
        self.links = links
        self.up = np.asarray(up, float)

        # "forward" = reach direction at URDF pan 0 (middle of the pan range)
        p = self._points({})
        d = p[2] - p[0]
        d = d - (d @ self.up) * self.up
        self.fwd = d / np.linalg.norm(d)
        left = np.cross(self.up, self.fwd)

        def heading(q_pan):
            pp = self._points({self.j_pan: q_pan})
            dd = pp[2] - pp[0]
            return math.atan2(dd @ left, dd @ self.fwd)

        h0 = heading(0.0)
        self.pan_sign = 1.0 if _wrap(heading(0.1) - h0) > 0 else -1.0
        self.pan_offset = _wrap(-h0) * self.pan_sign

        q_fwd = {self.j_pan: self.pan_offset}
        phi0 = self._segment_angles(q_fwd)
        S = np.zeros((3, 3))
        for k, jn in enumerate((self.j_lift, self.j_elbow, self.j_wflex)):
            S[:, k] = np.round((self._segment_angles({**q_fwd, jn: 1e-3}) - phi0) / 1e-3)
        self.phi_u0, self.S, self.S_inv = phi0, S, np.linalg.inv(S)

        pp = self._points(q_fwd)
        forearm = (pp[3] - pp[2]) / np.linalg.norm(pp[3] - pp[2])
        self.roll_sign = 1.0 if self.urdf.joint_axis_world(self.j_wroll, q_fwd) @ forearm > 0 else -1.0

        lo, hi = self.urdf.joints[self.j_jaw]["limits"]
        self.jaw_closed, self.jaw_open = lo, lo + jaw_open_frac_of_range * (hi - lo)

    def _points(self, q):
        return [self.urdf.link_tf(l, q)[:3, 3] for l in self.links]

    def _segment_angles(self, q):
        p = self._points(q)
        out = []
        for a, b in ((0, 1), (1, 2)):
            d = p[b] - p[a]
            out.append(math.atan2(d @ self.up, d @ self.fwd))
        ax = self.urdf.joint_axis_world(self.j_wroll, q)
        ax = ax if ax @ (p[3] - p[2]) > 0 else -ax
        out.append(math.atan2(ax @ self.up, ax @ self.fwd))
        return np.array(out)

    def to_urdf(self, pan, lift, elbow, wflex, wroll, gripper_open_frac):
        """IK model (pan = CCW yaw from forward) -> {urdf joint: angle}."""
        phi_lk = LK_SEGMENT_ANGLE0 - np.cumsum([lift, elbow, wflex])
        planar = self.S_inv @ (phi_lk - self.phi_u0)
        frac = min(max(gripper_open_frac, 0.0), 1.0)
        return {
            self.j_pan: self.pan_offset + self.pan_sign * pan,
            self.j_lift: planar[0], self.j_elbow: planar[1], self.j_wflex: planar[2],
            self.j_wroll: self.roll_sign * wroll,
            self.j_jaw: self.jaw_closed + frac * (self.jaw_open - self.jaw_closed),
        }

    def from_urdf(self, q):
        """{urdf joint: angle} -> (pan, lift, elbow, wflex, wroll, gripper_open_frac) in the IK model."""
        pan = (q[self.j_pan] - self.pan_offset) * self.pan_sign
        phi_lk = self.S @ np.array([q[self.j_lift], q[self.j_elbow], q[self.j_wflex]]) + self.phi_u0
        cum = LK_SEGMENT_ANGLE0 - phi_lk
        span = self.jaw_open - self.jaw_closed
        frac = (q[self.j_jaw] - self.jaw_closed) / span if span else 1.0
        return pan, cum[0], cum[1] - cum[0], cum[2] - cum[1], self.roll_sign * q[self.j_wroll], frac

    def ik_base_frame(self):
        """(R, t) of the IK model's base frame in the URDF root frame."""
        p_shoulder = self._points({self.j_pan: self.pan_offset})[0]
        t = p_shoulder - LK_SHOULDER[0] * self.fwd - LK_SHOULDER[1] * self.up
        R = np.column_stack([self.fwd, np.cross(self.up, self.fwd), self.up])
        return R, t

    def normalized(self, q):
        """{urdf joint: angle} -> {urdf joint: 0..1 within URDF limits} (the viewer's convention)."""
        out = {}
        for name, v in q.items():
            lo, hi = self.urdf.joints[name]["limits"]
            out[name] = (v - lo) / (hi - lo)
        return out

    def from_normalized(self, norm):
        q = {}
        for name, v in norm.items():
            lo, hi = self.urdf.joints[name]["limits"]
            q[name] = lo + v * (hi - lo)
        return q
