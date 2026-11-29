#!/usr/bin/env python3
"""Checks every variant end to end, without a browser, gamepad or real Joy-Cons.

    python3 variants/twin/test_twin.py              # default, lite, max (about a minute)
    python3 variants/twin/test_twin.py max          # one

  - the model builds, its ground contacts carry the robot's weight
  - the drive modules, trays, racks and carriages don't intersect (meshes as placed in the model)
  - keyboard: drive, turn, strafe (holonomic only), arms reach / pan / home, head (default), Z (max)
  - a scripted gamepad: DRIVE drives, Start switches to ARMS, the sticks move the arms, LT the gripper
  - a scripted Joy-Con: its buttons take its arm and the stick doesn't move anything; motion off:
    tilting does nothing; motion on: tilting turns the gripper, switching on does not jump; L/R
    switches it to drive the base instead, by button, and back
  - the standalone MJCF in variants/twin/build loads
"""
import math
import os
import sys

import mujoco
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from twin import Twin  # noqa: E402  (puts joy_station's bridge on the path)
from joycon import BUTTONS as BUTTONS_ALL  # noqa: E402

failures = []


def check(ok, what):
    print(f"  {'ok  ' if ok else 'FAIL'} {what}")
    if not ok:
        failures.append(what)


class FakeAttitude:
    def reset_heading(self):
        pass


class FakeJoyCon:
    """Enough of joy_station's JoyCon for ArmTeleop and the twin's Teleop."""

    def __init__(self, side):
        self.side, self.id = side, f"{side}:fake"
        self.attitude = FakeAttitude()
        self.rpy = [0.0, 0.0, 0.0]
        self.stick = [0.0, 0.0]
        self.buttons = {b: False for b in BUTTONS_ALL}

    def snapshot(self):
        return {"id": self.id, "side": self.side, "calibrating": False, "stick": list(self.stick),
                "buttons": dict(self.buttons), "rpy": list(self.rpy), "battery": None, "imu_rate": 0}

    def anchor_yaw(self, heading):
        pass

    def start_calibration(self):
        pass


class FakeManager:
    def __init__(self):
        self.jcs = {}

    def connect(self, jc):
        self.jcs[jc.id] = jc

    def all(self):
        return list(self.jcs.values())

    def get(self, i):
        return self.jcs.get(i)


def in_base(d, p):
    """World point -> robot base frame."""
    R = d.xmat[1].reshape(3, 3)
    return R.T @ (p - d.xpos[1])


def in_base_body(d, m, body, p):
    b = m.body(body).id
    return d.xmat[b].reshape(3, 3).T @ (p - d.xpos[b])


def yaw(d):
    q = d.qpos[3:7]
    return math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2))


def interferences(tw):
    """Intersect meshes as placed in the model: drive modules with the cart; on the Max also the rack
    parts with the cart, and everything that moves with the carriages over their whole travel."""
    import manifold3d as m3d
    import trimesh

    m, d = tw.m, tw.d

    def placed(geom, z=None):
        """mesh of a geom in the base frame, with every Z axis at z (m)"""
        g = m.geom(geom).id if isinstance(geom, str) else geom
        if z is not None:
            for ax in tw.z["axes"]:
                d.qpos[tw.qadr[ax["joint"]]] = z
                for jn, sgn in ax["turns"]:
                    d.qpos[tw.qadr[jn]] = sgn * z * 1000 / tw.z["mm_per_rad"]
        d.qpos[:7] = [0, 0, 0, 1, 0, 0, 0]
        mujoco.mj_kinematics(m, d)
        mid = m.geom_dataid[g]
        v = m.mesh_vert[m.mesh_vertadr[mid]:m.mesh_vertadr[mid] + m.mesh_vertnum[mid]].astype(np.float64)
        f = m.mesh_face[m.mesh_faceadr[mid]:m.mesh_faceadr[mid] + m.mesh_facenum[mid]]
        v = v @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g]
        t = trimesh.Trimesh(v, f, process=True)
        t.merge_vertices()
        man = m3d.Manifold(m3d.Mesh(vert_properties=np.asarray(t.vertices, np.float32), tri_verts=np.asarray(t.faces, np.uint32)))
        if man.status() != m3d.Error.NoError:
            check(False, f"{m.geom(g).name} mesh is not a closed solid ({man.status()})")
        return man

    def overlap(a, b):
        return (a ^ b).volume() * 1e9            # mm³

    names = {m.geom(i).name for i in range(m.ngeom)}
    cart = {n: placed(n, 0.0) for n in ("cart_frame", "cart_casters", "tray_bottom", "tray_middle", "tray_top") if n in names}
    kind = tw.meta["wheel_module"]["kind"]
    parts = {"diff": ("fork", "servo", "visual"), "mecanum": ("bracket", "servo", "visual")}.get(kind)
    if parts:
        worst, bad = 0.0, []
        for w in tw.meta["wheel_module"]["wheels"]:
            for part in parts:
                a = placed(f"{w}_{part}", 0.0)
                for n, b in cart.items():
                    vol = overlap(a, b)
                    worst = max(worst, vol)
                    if vol > 1.0:
                        bad.append(f"{w} {part} / {n} {vol:.0f} mm³")
        check(not bad, f"{'spool' if kind == 'diff' else 'mecanum'} modules clear the cart frame, trays and casters "
              f"(largest overlap {worst:.2f} mm³)" + (f": {', '.join(bad)}" if bad else ""))
        if kind == "mecanum":
            wh = [placed(f"{w}_visual", 0.0) for w in tw.meta["wheel_module"]["wheels"]]
            br = [placed(f"{w}_bracket", 0.0) for w in tw.meta["wheel_module"]["wheels"]]
            vol = max(overlap(a, b) for i, a in enumerate(wh) for j, b in enumerate(br) if i != j)
            check(vol <= 1.0, f"the four mecanum modules clear each other ({vol:.2f} mm³)")
    if not tw.z["axes"]:
        return
    st = {n: placed(n, 0.0) for n in ("rz_clamps_front", "rz_clamps_back", "rz_racks", "rz_top_caps", "rz_bottom_caps", "rz_extrusion")}
    printed = ("rz_clamps_front", "rz_clamps_back", "rz_racks", "rz_top_caps", "rz_bottom_caps")
    for n in printed + ("rz_extrusion",):
        vols = {c: overlap(st[n], b) for c, b in cart.items()}
        check(max(vols.values()) <= 1.0, f"{n.replace('rz_', '').replace('_', ' ')} clear the posts and trays "
              f"({max(vols.values()):.2f} mm³)")
    travel = tw.z["travel_mm"] / 1000

    def arm_base(side):
        b = m.body(f"{side}_base").id
        out = None
        for g in range(m.ngeom):
            if m.geom_bodyid[g] == b and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH:
                mn = placed(g)
                out = mn if out is None else out + mn
        return out

    for z in (0.0, travel / 2, travel):
        bad = []
        for side in ("left", "right"):
            moving = {f"carriage {side}": placed(f"rz_carriage_printed_{side}", z),
                      f"servo {side}": placed(f"rz_carriage_servo_{side}", z), f"arm base {side}": arm_base(side)}
            for a_name, a in moving.items():
                for b_name, b in list(cart.items()) + [(n, st[n]) for n in printed] + [("extrusion", st["rz_extrusion"])]:
                    vol = overlap(a, b)
                    if vol > 1.0:
                        bad.append(f"{a_name}/{b_name} {vol:.0f} mm³")
        check(not bad, f"carriages, servos and arm bases clear the posts, trays, clamps, racks and caps at "
              f"{z * 1000:.0f} mm" + (f": {', '.join(bad)}" if bad else ""))
        pin = max(overlap(placed(f"{s_}_pinion", z), st["rz_racks"]) for s_ in ("left", "right"))
        check(pin < 20, f"the pinions mesh with the racks at {z * 1000:.0f} mm ({pin:.1f} mm³)")


def grip(tw, side):
    return in_base(tw.d, tw.d.xpos[tw.m.body(f"{side}_gripperframe").id].copy())


def arm_q(tw, side):
    return np.array([tw.d.qpos[tw.qadr[f"{side}_{j}"]] for j in "12345"])


def main(variant):
    print(f"=== {variant}")
    right, manager = FakeJoyCon("right"), FakeManager()
    tw = Twin(manager, variant=variant)
    m, d = tw.m, tw.d
    holo = tw.holonomic

    print("ground contact")
    tw.advance(1.0)
    load = {}
    for i in range(d.ncon):
        c = d.contact[i]
        f = np.zeros(6)
        mujoco.mj_contactForce(m, d, i, f)
        g = c.geom2 if c.geom1 == m.geom("floor").id else c.geom1
        load[m.geom(g).name] = load.get(m.geom(g).name, 0.0) + f[0]
    weight = sum(m.body_mass) * 9.81
    n_expected = {"diff": 6, "mecanum": 4, "omni3": 3}[tw.meta["wheel_module"]["kind"]]
    check(len(load) == n_expected and all(v > 1 for v in load.values()),
          f"{n_expected} loaded contacts: { {k: round(v) for k, v in load.items()} } N")
    check(abs(sum(load.values()) - weight) < 0.02 * weight, f"they carry the weight ({sum(load.values()):.0f} of {weight:.0f} N)")

    print("geometry")
    interferences(tw)
    tw.reset()
    tw.advance(0.5)

    print("keyboard: base")
    x0, y0 = d.qpos[0], d.qpos[1]
    tw.advance(3.0, {"i"})
    v_set = tw.teleop.base.cfg["max_speed"] * tw.teleop.base.scale
    check(d.qpos[0] - x0 > 0.8 * v_set * 2.5, f"i drives forward: {d.qpos[0] - x0:.3f} m in 3 s at {v_set:.2f} m/s")
    tw.advance(1.0)
    yw = yaw(d)
    tw.advance(2.0, {"u"})
    check(yaw(d) - yw > 0.5, f"u turns left: {math.degrees(yaw(d) - yw):.0f}°")
    tw.advance(1.5)
    check(abs(d.qvel[0]) < 0.02 and abs(d.qvel[5]) < 0.05, "stops when the keys are released")
    p0 = in_base(d, d.qpos[:3].copy() * 0) * 0 + d.qpos[:3].copy()
    tw.advance(2.0, {"j"})
    lateral = np.array([-math.sin(yaw(d)), math.cos(yaw(d))]) @ (d.qpos[:2] - p0[:2])
    if holo:
        check(lateral > 0.2, f"j strafes left ({lateral:.2f} m)")
    else:
        check(abs(lateral) < 0.01, f"j does nothing on a differential base ({lateral:.3f} m)")
    tw.advance(1.0)

    print("keyboard: arms")
    shoulder = tw.z.get("arm_mount") == "shoulder"
    tw.advance(0.5)
    g0 = grip(tw, "left")
    tw.advance(1.0, {"w"})
    g1 = grip(tw, "left")
    check(g1[0] - g0[0] > 0.04, f"w moves the left gripper forward ({(g1[0] - g0[0]) * 1000:.0f} mm)")
    tw.advance(1.0, {"a"})
    check(grip(tw, "left")[2] - g1[2] > 0.04, f"a moves it up ({(grip(tw, 'left')[2] - g1[2]) * 1000:.0f} mm)")
    g2 = grip(tw, "left")
    tw.advance(1.0, {"q"})
    check(grip(tw, "left")[1] - g2[1] > 0.03, f"q moves it left ({(grip(tw, 'left')[1] - g2[1]) * 1000:.0f} mm)")
    tw.advance(4.0, {"c"})
    tw.advance(0.5)
    check(np.linalg.norm(grip(tw, "left") - g0) < 0.01, f"c returns it home ({np.linalg.norm(grip(tw, 'left') - g0) * 1000:.1f} mm away)")
    r0 = grip(tw, "right")
    tw.advance(1.0, {"8"})
    check(grip(tw, "right")[0] - r0[0] > 0.04, "8 moves the right gripper forward")
    del shoulder

    if tw.teleop.head:
        print("keyboard: head")
        tw.advance(1.0, {"<", ","})
        check(d.qpos[tw.qadr["head_pan"]] > 0.5 and d.qpos[tw.qadr["head_tilt"]] > 0.5,
              f"< and , pan and tilt the head ({d.qpos[tw.qadr['head_pan']]:.2f}, {d.qpos[tw.qadr['head_tilt']]:.2f} rad)")
        tw.advance(1.0, {"?"})
        check(abs(d.qpos[tw.qadr["head_pan"]]) < 0.05, "? centres it")

    if tw.z["axes"]:
        print("keyboard: Z")
        zj = lambda a: d.qpos[tw.qadr[a["joint"]]] * 1000         # noqa: E731
        axes = tw.z["axes"]
        s0 = [zj(a) for a in axes]
        tw.advance(3.0, {"pagedown"})
        speed = tw.teleop.cfg["lift"]["speed"] * 1000
        check(all(abs((s - zj(a)) - 3 * speed) < 0.15 * 3 * speed for s, a in zip(s0, axes)),
              f"PgDn lowers both Z axes at {speed:.0f} mm/s")
        za, zb = zj(axes[0]), zj(axes[1])
        tw.advance(1.0, {"insert"})
        check(zj(axes[0]) - za > 0.8 * speed and abs(zj(axes[1]) - zb) < 1.0, "Insert raises only the left arm's Z")
        gl = m.body("left_gripperframe").id
        p_before = d.xpos[gl][2]
        tw.advance(1.0, {"insert"})
        check(abs((d.xpos[gl][2] - p_before) * 1000 - speed) < 0.2 * speed, "the left arm rides its carriage")

    print("gamepad (scripted)")
    pad = {"name": "Test pad (STANDARD GAMEPAD)", "axes": [0, 0, 0, 0], "buttons": [0.0] * 17}
    with tw.lock:
        tw.pads[1] = {"0": pad}
    tw.advance(1.0)
    x0 = d.qpos[:2].copy()
    pad["axes"] = [0, -1, 0, 0]
    tw.advance(2.0)
    fwd = np.array([math.cos(yaw(d)), math.sin(yaw(d))]) @ (d.qpos[:2] - x0)
    check(fwd > 0.15, f"DRIVE: the left stick drives ({fwd:.2f} m)")
    pad["axes"] = [0, 0, 0, 0]
    tw.advance(1.0)
    pad["buttons"][9] = 1.0
    tw.advance(0.1)
    pad["buttons"][9] = 0.0
    tw.advance(0.1)
    check(tw.teleop.pad_mode["1:0"] == "arms", "Start switches it to ARMS")
    g0 = grip(tw, "left")
    pad["axes"] = [0, -1, 0, 0]
    tw.advance(1.0)
    pad["axes"] = [0, 0, 0, 0]
    tw.advance(0.3)
    check(tw.teleop.arms["left"].owner == "gamepad:1:0" and grip(tw, "left")[0] - g0[0] > 0.04,
          f"ARMS: the left stick moves the left arm ({(grip(tw, 'left')[0] - g0[0]) * 1000:.0f} mm)")
    open0 = tw.teleop.arms["left"].teleop.gripper
    pad["buttons"][6] = 1.0
    tw.advance(0.1)
    pad["buttons"][6] = 0.0
    tw.advance(0.1)
    check(abs(tw.teleop.arms["left"].teleop.gripper - open0) > 0.5, "LT toggles the left gripper")
    with tw.lock:
        tw.pads.clear()
    tw.advance(0.2)

    print("Joy-Con (scripted)")
    tw.advance(4.0, {"0"})                           # right arm home first
    manager.connect(right)
    tw.advance(0.3)
    arm = tw.teleop.arms["right"]
    check(arm.owner == f"joycon:{right.id}", "the right Joy-Con takes the right arm")
    right.stick = [-0.9, 0.9]                        # the stick is abandoned: too drifty to trust at all
    g0 = grip(tw, "right")
    tw.advance(0.5)
    check(np.linalg.norm(grip(tw, "right") - g0) < 1e-4, "the stick doesn't move the arm")
    right.buttons["up_x"] = True                     # D-pad: forward
    tw.advance(0.6)
    right.buttons["up_x"] = False
    tw.advance(0.3)
    check(grip(tw, "right")[0] - g0[0] > 0.04, f"D-pad up moves the gripper forward ({(grip(tw, 'right')[0] - g0[0]) * 1000:.0f} mm)")
    g1 = grip(tw, "right")
    right.buttons["sl"] = True                       # SL up, SR down
    tw.advance(0.6)
    right.buttons["sl"] = False
    tw.advance(0.3)
    check(grip(tw, "right")[2] - g1[2] > 0.04, f"SL moves the gripper up ({(grip(tw, 'right')[2] - g1[2]) * 1000:.0f} mm)")
    g2 = grip(tw, "right")
    right.buttons["left_y"] = True                   # D-pad: pan
    tw.advance(0.6)
    right.buttons["left_y"] = False
    tw.advance(0.3)
    check(abs(grip(tw, "right")[1] - g2[1]) > 0.03, f"D-pad left pans it ({(grip(tw, 'right')[1] - g2[1]) * 1000:.0f} mm)")
    right.stick = [0.0, 0.0]
    right.buttons["right_a"] = True                  # undo the pan and the up, back to forward-only:
    tw.advance(0.6)                                  # off its own plane, this arm can't also turn much
    right.buttons["right_a"] = False
    tw.advance(0.3)
    right.buttons["sr"] = True
    tw.advance(0.6)
    right.buttons["sr"] = False
    tw.advance(0.3)
    right.buttons["up_x"] = True                     # a bit further out: room enough to also rotate
    tw.advance(0.4)
    right.buttons["up_x"] = False
    tw.advance(0.3)
    q0 = arm_q(tw, "right")
    # upright arms: tilt; the Max's arm lies on its side, so its gripper turns in the arm's plane: twist
    tilt = (lambda a: [0.0, a, 0.0]) if tw.z.get("arm_mount") != "shoulder" else (lambda a: [0.0, 0.0, a])
    right.rpy = tilt(0.4)
    tw.advance(0.6)
    check(np.abs(arm_q(tw, "right") - q0).max() < 1e-3, "motion off: tilting it does nothing")
    right.buttons["stick"] = True                    # clicking the stick switches motion control on
    tw.advance(0.1)
    right.buttons["stick"] = False
    tw.advance(0.4)
    check(tw.teleop.jc_motion.get(right.id) is not None and np.abs(arm_q(tw, "right") - q0).max() < 0.02,
          "clicking the stick switches motion on without a jump")
    right.rpy = tilt(0.0)
    tw.advance(1.0)
    turned = np.abs(arm_q(tw, "right") - q0).max()
    check(turned > 0.2, f"motion on: {'tilting' if tw.z.get('arm_mount') != 'shoulder' else 'twisting'} it back "
          f"turns the gripper ({math.degrees(turned):.0f}° on a joint)")
    right.rpy = [0.5, 0.0, 0.0]
    q1 = arm_q(tw, "right")
    tw.advance(1.0)
    check(abs(arm_q(tw, "right")[4] - q1[4]) > 0.3, "rolling it rolls the gripper")
    right.buttons["stick"] = True
    tw.advance(0.1)
    right.buttons["stick"] = False
    tw.advance(1.0)                                  # let the arm settle on its last target
    q2 = arm_q(tw, "right")
    right.rpy = [0.0, 0.3, 0.3]
    tw.advance(0.6)
    check(tw.teleop.jc_motion.get(right.id) is None and np.abs(arm_q(tw, "right") - q2).max() < 1e-3,
          "clicking the stick again switches it off: the gripper stays put")

    print("Joy-Con: L/R switches it to drive the base, by button")
    q_before = dict(arm.q)
    right.buttons["shoulder"] = True                 # R: arm -> wheel
    tw.advance(0.1)
    right.buttons["shoulder"] = False
    tw.advance(0.2)
    check(tw.teleop.jc_mode[right.id] == "wheel", "R switches it to wheel mode")
    x0 = d.qpos[:2].copy()
    right.buttons["up_x"] = True                     # D-pad forward, in wheel mode
    tw.advance(2.0)
    right.buttons["up_x"] = False
    check(np.linalg.norm(d.qpos[:2] - x0) > 0.1, f"D-pad up now drives the base forward ({np.linalg.norm(d.qpos[:2] - x0):.2f} m)")
    check(max(abs(arm.q[k] - q_before[k]) for k in q_before) < 1e-9, "driving the base doesn't move the arm")
    tw.advance(1.0)
    yw = yaw(d)
    right.buttons["left_y"] = True                   # D-pad turn, in wheel mode
    tw.advance(2.0)
    right.buttons["left_y"] = False
    d_yaw = (yaw(d) - yw + math.pi) % (2 * math.pi) - math.pi      # unwrap: may have crossed +-180 by now
    check(d_yaw > 0.3, f"D-pad left turns the base left ({math.degrees(d_yaw):.0f}°)")
    right.buttons["shoulder"] = True                 # R again: wheel -> arm
    tw.advance(0.1)
    right.buttons["shoulder"] = False
    tw.advance(0.2)
    check(tw.teleop.jc_mode[right.id] == "arm" and arm.owner == f"joycon:{right.id}", "R switches it back to the arm")
    manager.jcs.clear()
    tw.advance(0.2)
    check(arm.owner is None, "when the Joy-Con goes, the arm holds and the keyboard can take over")

    print("standalone MJCF")
    from model import export_xml
    path = export_xml(tw.spec)
    mm = mujoco.MjModel.from_xml_path(path)
    check(mm.nu == m.nu and mm.nbody == m.nbody, f"{os.path.relpath(path, os.path.dirname(HERE))} loads ({mm.nbody - 1} bodies, {mm.nu} actuators)")


if __name__ == "__main__":
    from model import VARIANTS
    for v in (sys.argv[1:] or VARIANTS):
        main(v)
    print()
    print("All twin checks passed" if not failures else f"{len(failures)} check(s) failed")
    sys.exit(1 if failures else 0)
