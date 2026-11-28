#!/usr/bin/env python3
"""Checks for the real-robot link (robot.py + real.py) on simulated buses: no hardware needed.

    python3 variants/twin/test_real.py      # about 30 s
"""
import tempfile
import threading
import time

import robot as R

R.CAL_DIR = tempfile.mkdtemp()     # never touch the real calibrations
R.LOCAL = R.CAL_DIR + "/local.json"
from twin import Twin  # noqa: E402

FAILS = []


def check(ok, what):
    print(f"  {'ok  ' if ok else 'FAIL'} {what}", flush=True)
    if not ok:
        FAILS.append(what)


def wait(cond, timeout=5.0):
    t_end = time.monotonic() + timeout
    while time.monotonic() < t_end:
        if cond():
            return True
        time.sleep(0.05)
    return False


def default_layout():
    """upstream XLeRobot's two buses (arm + head, arm + LeKiwi) are told apart by their IDs"""
    print("=== default")
    t = Twin(None, variant="default", real={"sim": "port2=1-9;port1=1-8"})
    r = t.robot
    threading.Thread(target=t.control_loop, daemon=True).start()
    check(wait(lambda: len(r.buses) == 2), "both buses found")
    wait(lambda: r.state("back_wheel") != "missing" and r.state("head_pan") != "missing")
    check(r.buses["port1"].port.device == "sim:port1" and r.buses["port2"].port.device == "sim:port2",
          "port1 (IDs 1-8: left arm + head) and port2 (1-9: right arm + LeKiwi) are told apart")
    check(r.set_group("head", "on") == [], "the head follows (calibrated with its bus)")
    with t.lock:
        t.keys[1] = {"<"}
    time.sleep(1.0)
    with t.lock:
        t.keys.clear()
    time.sleep(0.8)
    check(abs(r.measured("head_pan") - t.link.to_norm("head_pan", t.teleop.head["head_pan"])) < 0.02
          and t.teleop.head["head_pan"] > 0.5, "< pans the real head with the twin's")
    t.running = False
    r.close()


def main():
    default_layout()
    print("=== max")
    # right arm without ID 4, base without the right rack (ID 1)
    t = Twin(None, variant="max", real={"sim": "left_arm=1-6;right_arm=1,2,3,5,6;base=7-10,3"})
    r = t.robot
    threading.Thread(target=t.control_loop, daemon=True).start()
    check(wait(lambda: len(r.buses) == 3), "three buses found and told apart (arms 12 V, base 7.4 V)")
    wait(lambda: r.state("front_left_wheel") != "missing")
    time.sleep(0.3)

    print("missing motors")
    dis = t.link.disabled()
    check(dis.get("right_4") == "missing" and dis.get("right_z") == "missing", "missing motors are reported")
    q4, zr = t.teleop.arms["right"].q["4"], t.teleop.z["right"]
    with t.lock:
        t.keys[1] = {"8", "home"}           # right arm forward, right Z up
    time.sleep(1.0)
    with t.lock:
        t.keys.clear()
    check(t.teleop.arms["right"].q["4"] == q4 and t.teleop.z["right"] == zr, "the twin holds missing motors still")

    print("limp arm: the twin mirrors it")
    sim_left = r.sim[0].motors
    sim_left[2].u = 1500
    check(wait(lambda: abs(t.link.to_norm("2", t.teleop.arms["left"].q["2"]) - (1500 - 1024) / 2048) < 0.01),
          "moving the limp arm moves the twin")

    print("Follow")
    before = r.motors["left_2"].raw
    check(r.set_group("left_arm", "on") == [], "left arm follows")
    time.sleep(0.3)
    check(abs(r.motors["left_2"].raw - before) <= 2, "switching to Follow does not move the arm")
    with t.lock:
        t.keys[1] = {"w"}
    time.sleep(1.0)
    with t.lock:
        t.keys.clear()
    time.sleep(0.8)
    n_twin = t.link.to_norm("2", t.teleop.arms["left"].q["2"])
    check(abs(r.measured("left_2") - n_twin) < 0.02 and abs(r.motors["left_2"].raw - before) > 50,
          "keys move the real arm to the twin's pose")

    print("Z")
    check(any("not referenced" in e for e in r.set_group("z", "on")), "Z refuses to follow before it is referenced")
    check(r.home_z() == [] and wait(lambda: r.state("left_z") == "hold", 10), "homing stalls on the bottom cap")
    check(abs(r.measured("left_z")) < 1e-6 and abs(t.teleop.z["left"]) < 1e-3, "homed: Z = 0, the twin follows")
    check(r.set_group("z", "on") == [], "Z follows once referenced")
    with t.lock:
        t.keys[1] = {"insert"}
    time.sleep(1.5)
    with t.lock:
        t.keys.clear()
    check(wait(lambda: abs(r.measured("left_z") - t.teleop.z["left"]) < 0.002, 4) and t.teleop.z["left"] > 0.05,
          f"real Z follows the twin ({r.measured('left_z') * 1000:.0f} mm)")

    print("wheels")
    check(r.set_group("wheels", "on") == [], "wheels follow")
    with t.lock:
        t.keys[1] = {"i"}
    time.sleep(1.0)
    check(all(abs(r.measured(n) - t.teleop.wheels[n]) < 0.2 for n in t.teleop.wheels) and t.teleop.wheels["front_left_wheel"] > 0.5,
          "all four wheels turn at the twin's speed")
    with t.lock:
        t.keys[1] = {"j"}
    time.sleep(1.0)
    w = t.teleop.wheels
    check(w["front_left_wheel"] < -0.5 and w["front_right_wheel"] > 0.5 and abs(r.measured("front_left_wheel") - w["front_left_wheel"]) < 0.2,
          "strafing turns the mecanum wheels in an X (front-left back, front-right forward)")
    with t.lock:
        t.keys.clear()
    r.cmd_time = 0.0
    t.running = False                       # the control loop stops: the watchdog must stop the wheels
    time.sleep(1.0)
    check(abs(r.measured("front_left_wheel")) < 0.05, "watchdog stops the wheels when commands stop")
    t.running = True
    threading.Thread(target=t.control_loop, daemon=True).start()

    print("stop")
    check(r.estop() == [], "stop")
    check(r.state("front_left_wheel") == "off" and r.state("left_z") == "off" and r.state("left_2") == "hold"
          and r.state("right_2") == "off", "wheels and Z off, following arm holds, limp arm stays limp")

    print("unplug / plug in")
    gone = sim_left.pop(3)
    check(wait(lambda: r.state("left_3") == "missing"), "an unplugged motor goes missing")
    check(t.link.disabled().get("left_3") == "missing", "... and the twin disables it")
    sim_left[3] = gone
    check(wait(lambda: r.state("left_3") != "missing", 3), "plugged back in, it is found again")
    r.sim[2].motors[1] = R.SimMotor(7.4, 2048, stops=(1600, 20000))
    check(wait(lambda: r.state("right_z") == "off", 3), "a motor that was never there is picked up later")

    print("wheel calibration")
    wheel_names = list(t.meta["wheel_module"]["wheels"])
    w0 = wheel_names[0]              # works for any variant's wheel naming (diff, mecanum, omni3)
    r.set_group("wheels", "on")      # the "stop" test above left them off
    time.sleep(0.3)
    manual = t.handle(1, {"type": "real_wheel_test_start", "pattern": "forward", "speed": 1.2})
    check(manual["errors"] == [], f"a manual pattern test drives every wheel ({manual['errors']})")
    time.sleep(0.4)
    measured = {n: r.measured(n) for n in wheel_names}
    check(all(abs(v) > 0.1 for v in measured.values()), f"every wheel is moving ({measured})")
    t.handle(1, {"type": "real_wheel_test_stop"})
    time.sleep(0.2)
    check(abs(r.measured(w0)) < 0.05, "stopping the test actually stops the wheels")

    r.set_wheel_trim(w0, "neg", 0.6)       # stand in for a servo that under-responds in reverse
    t.handle(1, {"type": "real_wheel_test_start", "pattern": "single", "wheel": w0, "direction": "neg", "speed": 1.5})
    time.sleep(0.5)
    biased = r.measured(w0)
    t.handle(1, {"type": "real_wheel_test_stop"})
    check(biased is not None and abs(biased - (-0.9)) < 0.15, f"the biased trim shows up as a weak response ({biased:.2f} rad/s, not -1.5)")

    autocal = t.handle(1, {"type": "real_wheel_autocal_start", "speed": 1.5})
    check(autocal["errors"] == [], f"auto-calibrate starts ({autocal['errors']})")
    check(wait(lambda: t.wheel_autocal is not None and not t.wheel_autocal["running"], 20.0),
          "auto-calibrate finishes on its own")
    log = {(e["wheel"], e["direction"]): e for e in t.wheel_autocal["log"]}
    check(len(log) == 2 * len(wheel_names) and all(abs(e["measured"] - e["target"]) < 0.1 for e in log.values()),
          f"it converges every wheel/direction to its target ({log})")
    check(abs(r.get_wheel_trim(w0)["neg"] - 1.0) < 0.05,
          f"it corrects the biased trim back towards 1.0 ({r.get_wheel_trim(w0)['neg']:.3f})")
    t.handle(1, {"type": "real_wheel_test_start", "pattern": "single", "wheel": w0, "direction": "neg", "speed": 1.5})
    time.sleep(0.5)
    fixed = r.measured(w0)
    t.handle(1, {"type": "real_wheel_test_stop"})
    check(fixed is not None and abs(fixed - (-1.5)) < 0.1, f"and the real response now matches the target ({fixed:.2f} rad/s)")
    time.sleep(0.2)
    check(abs(r.measured(w0)) < 0.05, "stopping clears the override here too")

    print("arm goal ramp")
    t.running = False                       # command directly, without the twin
    time.sleep(0.1)
    b = r.buses["left_arm"]
    b.cal = R.Calibration("x", {str(j): {"min": 500, "span": 3000, "invert": False} for j in range(1, 7)})
    r.set_group("left_arm", "off")
    sim_left[2].u = 600
    time.sleep(0.2)
    r.set_group("left_arm", "on")
    path = []
    for _ in range(40):
        r.command({"left_2": 0.95})
        path.append(r.motors["left_2"].goal_raw)
        time.sleep(0.03)
    check(all(b >= a for a, b in zip(path, path[1:])) and path[-1] > 2000,
          "the goal ramps through the calibrated range, never round through the end stops")

    r.close()
    print(f"\n{'All real-robot checks passed' if not FAILS else f'{len(FAILS)} FAILED'}")
    return 1 if FAILS else 0


if __name__ == "__main__":
    raise SystemExit(main())
