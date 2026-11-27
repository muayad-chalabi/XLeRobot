#!/usr/bin/env python3
"""Hardware-free checks of the xlerobot_lite / xlerobot_max lerobot plugins (a fake Feetech bus).

    python software/plugins/test_variant_plugins.py      # in an environment with lerobot installed

  - both register with lerobot (RobotConfig choice + make_robot_from_config)
  - connect / configure: arms in position mode, base servos in velocity mode
  - x.vel drives every wheel forward (in each servo's own direction), theta.vel turns, y.vel strafes in an
    X (Max), and get_observation reads back the body velocity it was sent
  - Max: Z P loop moves the carriages to the target height and reports it; home_z stops on the end stop
"""
import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
for p in ("lerobot_robot_xlerobot_lite", "lerobot_robot_xlerobot_max"):
    sys.path.insert(0, os.path.join(HERE, p))

import lerobot_robot_xlerobot_lite.xlerobot_lite as lite_mod  # noqa: E402
import lerobot_robot_xlerobot_max  # noqa: E402,F401  (registers xlerobot_max)
from lerobot.robots.config import RobotConfig  # noqa: E402

FAILS = []


def check(ok, what):
    print(f"  {'ok  ' if ok else 'FAIL'} {what}")
    if not ok:
        FAILS.append(what)


class FakeBus:
    """Enough of FeetechMotorsBus: registers per motor, velocity mode integrates, position mode jumps."""
    instances = []

    def __init__(self, port, motors, calibration=None):
        self.port, self.motors, self.calibration = port, motors, calibration or {}
        self.is_connected = False
        self.regs = {n: {"Operating_Mode": 0, "Goal_Velocity": 0, "Present_Velocity": 0, "Present_Position": 2048.0,
                         "Goal_Position": 0.0, "Torque_Enable": 0} for n in motors}
        self.stops = {}                    # motor -> (lo, hi) unwrapped steps (Z end stops)
        self.unwrapped = {n: 2048.0 for n in motors}
        self.t = time.monotonic()
        FakeBus.instances.append(self)

    def _step(self):
        now = time.monotonic()
        dt, self.t = now - self.t, now
        for n, r in self.regs.items():
            if r["Operating_Mode"] == 1 and r["Torque_Enable"]:
                u = self.unwrapped[n] + r["Goal_Velocity"] * dt
                lo, hi = self.stops.get(n, (-1e9, 1e9))
                u2 = min(max(u, lo), hi)
                r["Present_Velocity"] = r["Goal_Velocity"] if u2 == u else 0
                self.unwrapped[n] = u2
                r["Present_Position"] = u2 % 4096

    def connect(self):
        self.is_connected = True

    def disconnect(self, disable_torque=True):
        self.is_connected = False

    is_calibrated = True

    def configure_motors(self):
        pass

    def disable_torque(self, motors=None):
        for n in (motors or self.motors):
            self.regs[n]["Torque_Enable"] = 0

    def enable_torque(self, motors=None):
        for n in (motors or self.motors):
            self.regs[n]["Torque_Enable"] = 1

    def write(self, name, motor, value, **kw):
        self._step()
        self.regs[motor][name] = value

    def sync_write(self, name, values, **kw):
        self._step()
        for n, v in values.items():
            self.regs[n][name] = v

    def sync_read(self, name, motors=None, **kw):
        self._step()
        return {n: self.regs[n][name] for n in (motors or self.motors)}


lite_mod.FeetechMotorsBus = FakeBus


def make(kind):
    from lerobot.robots.utils import make_robot_from_config
    cfg = RobotConfig.get_choice_class(kind)(id="test")
    return make_robot_from_config(cfg)


def run(kind):
    print(f"=== {kind}")
    FakeBus.instances.clear()
    r = make(kind)
    check(type(r).__name__ == {"xlerobot_lite": "XLerobotLite", "xlerobot_max": "XLerobotMax"}[kind],
          f"--robot.type={kind} makes {type(r).__name__}")
    r.connect(calibrate=False)
    b1, b2, b3 = FakeBus.instances
    check(all(b1.regs[n]["Operating_Mode"] == 0 for n in b1.regs) and all(b3.regs[n]["Operating_Mode"] == 1 for n in b3.regs),
          "arms in position mode, base servos in velocity mode, three buses")
    feats = set(r.action_features)
    base = {"x.vel", "theta.vel"} | ({"y.vel", "left_z.pos", "right_z.pos"} if kind == "xlerobot_max" else set())
    check(base <= feats and len(feats) == 12 + len(base), f"{len(feats)} action features: arms + {sorted(base)}")

    signs = r.config.base_signs
    act = {"x.vel": 0.2, "theta.vel": 0.0}
    if kind == "xlerobot_max":
        act.update({"y.vel": 0.0, "left_z.pos": 0.0, "right_z.pos": 0.0})
    r.send_action(act)
    gv = {n: b3.regs[n]["Goal_Velocity"] for n in r.base_motors}
    check(all(signs[n] * v > 0 for n, v in gv.items()), f"x.vel drives every wheel forward: {gv}")
    obs = r.get_observation()
    check(abs(obs["x.vel"] - 0.2) < 0.01 and abs(obs["theta.vel"]) < 0.5, f"observation reads it back ({obs['x.vel']:.3f} m/s)")
    act.update({"x.vel": 0.0, "theta.vel": 30.0})
    r.send_action(act)
    obs = r.get_observation()
    check(abs(obs["theta.vel"] - 30.0) < 1.0 and abs(obs["x.vel"]) < 0.01, f"theta.vel turns ({obs['theta.vel']:.1f} deg/s)")
    if kind == "xlerobot_max":
        act.update({"theta.vel": 0.0, "y.vel": 0.15})
        r.send_action(act)
        gv = {n.replace("base_", "").replace("_wheel", ""): signs[n] * b3.regs[n]["Goal_Velocity"] for n in r.base_motors}
        check(gv["front_left"] < 0 < gv["front_right"] and gv["rear_left"] > 0 > gv["rear_right"],
              f"y.vel strafes left: wheels in an X ({gv})")
        obs = r.get_observation()
        check(abs(obs["y.vel"] - 0.15) < 0.01, f"observation reads y.vel back ({obs['y.vel']:.3f} m/s)")
        # upstream xlerobot_mecanum's raw matrix (rows FL, FR, RL, RR: [-1,1,k], [1,1,k], [-1,-1,k], [1,-1,k])
        k = r.config.half_wheelbase_m + r.config.half_track_m
        up = [[-1, 1, k], [1, 1, k], [-1, -1, k], [1, -1, k]]
        for vec in ((0.2, 0, 0), (0, 0.2, 0), (0, 0, 0.5)):
            act.update({"x.vel": vec[0], "y.vel": vec[1], "theta.vel": math.degrees(vec[2])})
            r.send_action(act)
            mine = [b3.regs[n]["Goal_Velocity"] for n in r.base_motors]
            theirs = [sum(a * v for a, v in zip(row, vec)) for row in up]
            same = all((a > 0) == (b > 0) or abs(b) < 1e-9 for a, b in zip(mine, theirs))
            check(same, f"same wheel directions as upstream xlerobot_mecanum for {vec}")
        act.update({"x.vel": 0.0, "y.vel": 0.0, "theta.vel": 0.0, "left_z.pos": 120.0, "right_z.pos": 60.0})
        t_end = time.monotonic() + 6
        while time.monotonic() < t_end:
            r.send_action(act)
            time.sleep(0.02)
        obs = r.get_observation()
        check(abs(obs["left_z.pos"] - 120) < 2 and abs(obs["right_z.pos"] - 60) < 2,
              f"Z goes to its targets ({obs['left_z.pos']:.1f}, {obs['right_z.pos']:.1f} mm)")
        for n in ("left_z", "right_z"):         # bottom cap 30 mm below where it is now
            u = b3.unwrapped[n]
            dn = -signs[n] * 30 / r.config.z_mm_per_turn * 4096
            b3.stops[n] = (u + dn, 1e9) if dn < 0 else (-1e9, u + dn)
        r.home_z()
        obs = r.get_observation()
        check(abs(obs["left_z.pos"]) < 0.5 and abs(obs["right_z.pos"]) < 0.5, "home_z stops on the end stops: Z = 0 there")
    r.disconnect()
    check(all(b3.regs[n]["Goal_Velocity"] == 0 for n in b3.regs), "disconnect stops the base")


if __name__ == "__main__":
    import lerobot
    print("lerobot", getattr(lerobot, "__version__", "?"))
    for k in ("xlerobot_lite", "xlerobot_max"):
        run(k)
    print("\nAll plugin checks passed" if not FAILS else f"\n{len(FAILS)} FAILED")
    sys.exit(1 if FAILS else 0)
