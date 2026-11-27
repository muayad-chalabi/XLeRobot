"""SO101 arm model (shoulder lift .. wrist roll) and a Levenberg-Marquardt IK solver.

Replaces the parts of lerobot_kinematics (box2ai-robotics) that the bridge used: the "so101"
kinematic chain (same link offsets, same joint order and limits; the shoulder pan is handled
outside the IK) and ikine_LM with the "chan" damping, so behaviour matches without its pinned
dependencies.

Frames: x forward, z up, origin on the shoulder-pan axis at the pan joint. Joints: shoulder lift,
elbow, wrist flex (all about y) and wrist roll (about x).
"""
import numpy as np

# (translation to the joint, rotation axis)
CHAIN = [
    ((0.02943, 0.0, 0.05504), "y"),   # shoulder lift
    ((0.02798, 0.0, 0.1127), "y"),    # elbow
    ((0.13504, 0.0, 0.00519), "y"),   # wrist flex
    ((0.0593, 0.0, 0.00996), "x"),    # wrist roll
]
QLIM = np.array([[-1.57, -1.57, -1.5, -np.pi], [1.57, 1.57, 1.5, np.pi]])
MAX_JOINT_STEP = 0.1  # rad per call of smooth_joint_motion


def _rot(axis, a):
    c, s = np.cos(a), np.sin(a)
    if axis == "x":
        return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


class Pose:
    def __init__(self, R, t):
        self.R, self.t = R, t


class IKResult:
    def __init__(self, q, success):
        self.q, self.success = q, success


class So101Arm:
    qlim = QLIM
    n = len(CHAIN)

    def __init__(self, seed=None):
        self.rng = np.random.default_rng(seed)

    def _frames(self, q):
        """Joint origins and axes (base frame) and the end pose."""
        R, t = np.eye(3), np.zeros(3)
        origins, axes = [], []
        for (offset, axis), qi in zip(CHAIN, q):
            t = t + R @ np.array(offset)
            origins.append(t)
            axes.append(R[:, 0 if axis == "x" else 1])
            R = R @ _rot(axis, qi)
        return origins, axes, R, t

    def fkine(self, q):
        _, _, R, t = self._frames(q)
        return Pose(R, t)

    def jacob0(self, q):
        origins, axes, _, t = self._frames(q)
        J = np.zeros((6, self.n))
        for i, (o, a) in enumerate(zip(origins, axes)):
            J[:3, i] = np.cross(a, t - o)
            J[3:, i] = a
        return J

    @staticmethod
    def _error(Te, Tep):
        """Position error and angle-axis rotation error (as in robotics-toolbox's _angle_axis)."""
        e = np.zeros(6)
        e[:3] = Tep[:3, 3] - Te.t
        R = Tep[:3, :3] @ Te.R.T
        li = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
        n = np.linalg.norm(li)
        if n < 1e-6:
            e[3:] = 0.0 if np.trace(R) > 0 else np.pi / 2 * (np.diag(R) + 1)
        else:
            e[3:] = np.arctan2(n, np.trace(R) - 1) * li / n
        return e

    def ikine_LM(self, Tep, q0, ilimit=10, slimit=2, tol=1e-3, k=1.0):
        """Levenberg-Marquardt with Chan's damping (Wn = k * E * I), as robotics-toolbox's IK_LM:
        each step reports the error *before* it, and a search ends once that error is below tol
        (keeping the stepped q). The first search starts at q0, later ones at random joint
        positions; solutions outside the joint limits are rejected."""
        q = np.array(q0, dtype=float)
        for search in range(slimit):
            q = np.array(q0, dtype=float) if search == 0 else self.rng.uniform(QLIM[0], QLIM[1])
            for _ in range(ilimit):
                e = self._error(self.fkine(q), Tep)
                E = 0.5 * e @ e
                J = self.jacob0(q)
                try:
                    q = q + np.linalg.solve(J.T @ J + k * E * np.eye(self.n), J.T @ e)
                except np.linalg.LinAlgError:
                    break
                if E < tol:
                    q = (q + np.pi) % (2 * np.pi) - np.pi
                    if np.all(q >= QLIM[0]) and np.all(q <= QLIM[1]):
                        return IKResult(q, True)
                    break
        return IKResult(q, False)


def smooth_joint_motion(q_now, q_new):
    """Limit each joint's change to MAX_JOINT_STEP."""
    return q_now + np.clip(q_new - q_now, -MAX_JOINT_STEP, MAX_JOINT_STEP)
