"""Couples the twin's teleop to the real robot (twin.py --real).

After every teleop update, per motor (names are the twin's joint names):
  missing             the twin holds that joint where it was (wheel: stopped) and the UI greys it out
  off / hold / homing the twin follows the real motor (arm joints, Z); wheels stay stopped
  on                  the real motor follows the twin's target

So with an arm limp, moving it by hand moves the twin; switching it to "on" then starts from where it
is, without a jump. The arm IK still solves for all six joints; a missing joint just stays put.
"""
from control import ARM_JOINTS

FOLLOWS_REAL = ("off", "hold", "homing")


class RealLink:
    def __init__(self, teleop, robot, meta, model):
        self.t, self.robot = teleop, robot
        # joint motors (arms, head): 0..1 spans the model's joint range (= the URDF limits for the arms)
        self.limits = {name: tuple(model.jnt_range[model.joint(mo["joint"]).id])
                       for name, mo in meta["motors"].items() if mo["kind"] == "joint"}
        self.z_axes = {a["name"]: f"{a['side']}_z" for a in meta["z"]["axes"] if a.get("side")}
        self.wheels = [n for n, mo in meta["motors"].items() if mo["kind"] == "wheel"]
        self.frozen = {}              # motor -> value the twin holds while it is missing

    def to_urdf(self, name, norm):
        lo, hi = self.limits[name if name in self.limits else f"left_{name}"]
        return lo + norm * (hi - lo)

    def to_norm(self, name, q):
        lo, hi = self.limits[name if name in self.limits else f"left_{name}"]
        return (q - lo) / (hi - lo)

    def on_reset(self):
        self.frozen.clear()

    def _hold(self, name, value):
        """Missing (or not mappable): keep the value the twin had when it went."""
        return self.frozen.setdefault(name, value)

    def after_update(self):
        """Call right after Teleop.update(), with the teleop lock held."""
        t, r = self.t, self.robot
        joints = {}
        for side, arm in t.arms.items():
            any_on = False
            for jn in ARM_JOINTS:
                name = f"{side}_{jn}"
                state, meas = r.state(name), r.measured(name)
                if state == "on":
                    self.frozen.pop(name, None)
                    any_on = True
                elif state in FOLLOWS_REAL and meas is not None:
                    self.frozen.pop(name, None)
                    arm.q[jn] = self.to_urdf(name, meas)
                else:
                    arm.q[jn] = self._hold(name, arm.q[jn])
                joints[name] = self.to_norm(name, arm.q[jn])
            if not any_on and arm.owner is not None:
                arm.release()          # nothing to drive: the next controller starts from the real pose
        for name in t.head:
            state, meas = r.state(name), r.measured(name)
            if state == "on":
                self.frozen.pop(name, None)
            elif state in FOLLOWS_REAL and meas is not None:
                self.frozen.pop(name, None)
                t.head[name] = self.to_urdf(name, meas)
            else:
                t.head[name] = self._hold(name, t.head[name])
            joints[name] = self.to_norm(name, t.head[name])

        wheels = dict(t.wheels)
        for name in self.wheels:
            if r.state(name) != "on":
                wheels[name] = 0.0
        if any(wheels[n] != t.wheels[n] for n in self.wheels):
            # a wheel that can't drive: the twin's base stops too (it could not follow the command)
            t.base.v = t.base.vy = t.base.w = 0.0
            wheels = {n: 0.0 for n in wheels}
        t.wheels = wheels

        z = {}
        for axis, name in self.z_axes.items():
            state, meas = r.state(name), r.measured(name)
            if state == "on":
                self.frozen.pop(name, None)
            elif state in FOLLOWS_REAL and meas is not None:
                self.frozen.pop(name, None)
                t.z[axis] = min(max(meas, 0.0), t.z_travel)
            else:
                t.z[axis] = self._hold(name, t.z[axis])
            z[name] = t.z[axis]
        r.command(joints, wheels, z)

    def disabled(self):
        """{motor: "missing" | "unmapped"}: motors the twin holds still. Unmapped = present, but its reading
        can't be shown (arm not calibrated, Z not referenced)."""
        out = {}
        for name, m in self.robot.motors.items():
            if m.state == "missing":
                out[name] = "missing"
            elif m.kind != "wheel" and m.state in FOLLOWS_REAL and self.robot.measured(name) is None:
                out[name] = "unmapped"
        return out

    def handle(self, msg):
        """Web UI messages for the real robot; returns a list of problems."""
        r, kind = self.robot, msg["type"]
        if kind == "real_group":
            return r.set_group(msg["group"], msg["state"])
        if kind == "real_motor":
            return r.set_motor(msg["name"], msg["state"])
        if kind == "real_estop":
            return r.estop()
        if kind == "real_home_z":
            return r.home_z(msg.get("name"))
        if kind == "real_zero_z":
            return r.zero_z(msg.get("name"))
        if kind == "real_calibrate":
            return r.calibrate(msg.get("group") or msg["side"], msg["action"])
        if kind == "real_swap_arms":
            return r.swap_arms()
        return [f"unknown message {kind}"]
