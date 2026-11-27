"""MuJoCo models of the three XLeRobot variants, assembled from the hardware sources.

  default  upstream XLeRobot: LeKiwi 3-omni-wheel base under the cart (upstream meshes from
           simulation/mujoco/assets), stock trays, arms and the 2-servo head on top
  lite     two spool-wheel modules under the raised bottom tray (hardware/wheel_module), casters kept;
           top tray flipped, middle tray raised against it (a closed box for the electronics);
           arms and laptop on top
  max      four mecanum modules under the stock bottom tray, X layout, casters removed
           (hardware/mecanum_module); same box; arms on the rack-and-pinion shoulder Z axes
           (hardware/rack_z); laptop on top

Every model has the same interface for the twin (meta["motors"]): motor name -> joint, kind
("joint" arm/head position servo, "wheel" velocity, "z" Z axis). Holonomic bases (default, max) are
driven by body-frame velocity servos on the base (wheel rollers are not simulated); their wheels
spin to match. The Lite's spool wheels are real contacts.

    python3 variants/twin/model.py [--variant default|lite|max]   # writes build/<variant>/xlerobot_<variant>.xml
"""
import json
import math
import os
import re
import shutil

import mujoco
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)                          # variants/
REPO = os.path.dirname(ROOT)
ASSETS = os.path.join(HERE, "assets")
SO101_DIR = os.path.join(ROOT, "teleop", "so101")
SO101_URDF = os.path.join(SO101_DIR, "so101_robot_follower.urdf")
UPSTREAM_MJCF = os.path.join(REPO, "simulation", "mujoco", "xlerobot.xml")
ARM_JOINTS = ["1", "2", "3", "4", "5", "6"]
MM = 0.001
VARIANTS = ("default", "lite", "max")


def load_config(variant="lite"):
    path = variant if variant.endswith(".json") else os.path.join(HERE, "config", f"{variant}.json")
    with open(path) as f:
        return json.load(f)


def _quat_z(a):
    return [math.cos(a / 2), 0.0, 0.0, math.sin(a / 2)]


def _visual(body, mesh, rgba, pos=(0, 0, 0), quat=(1, 0, 0, 0), name=None):
    g = body.add_geom()
    if name:
        g.name = name
    g.type = mujoco.mjtGeom.mjGEOM_MESH
    g.meshname = mesh
    g.rgba = rgba
    g.pos = list(pos)
    g.quat = list(quat)
    g.contype = g.conaffinity = 0
    g.density = 0
    g.group = 1
    return g


def _box(body, size, pos, rgba, name=None, quat=(1, 0, 0, 0)):
    """visual box from its full size (m)"""
    g = body.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[s / 2 for s in size], pos=list(pos), rgba=rgba, quat=list(quat))
    if name:
        g.name = name
    g.contype = g.conaffinity = 0
    g.density = 0
    g.group = 1
    return g


def _inertial(body, mass, com=(0, 0, 0), diag=None):
    body.explicitinertial = True
    body.mass = mass
    body.ipos = list(com)
    body.inertia = list(diag if diag is not None else [mass * 1e-3] * 3)


def _support(base, name, pos, r):
    """frictionless sphere under the base (a caster, or a holonomic wheel's contact)"""
    g = base.add_geom(name=name, type=mujoco.mjtGeom.mjGEOM_SPHERE, size=[r, 0, 0], pos=list(pos))
    g.condim = 1                # priority: the pair uses this geom's condim/friction, not the floor's
    g.priority = 1
    g.friction = [0, 0, 0]
    g.rgba = [0, 0, 0, 0]
    g.group = 3
    g.density = 0


def _velocity(spec, name, kv, limit, joint=None, site=None, gear=None):
    a = spec.add_actuator(name=name, target=joint or site,
                          trntype=mujoco.mjtTrn.mjTRN_JOINT if joint else mujoco.mjtTrn.mjTRN_SITE)
    if gear is not None:
        a.gear = list(gear)
    a.gaintype = mujoco.mjtGain.mjGAIN_FIXED
    a.gainprm[0] = kv
    a.biastype = mujoco.mjtBias.mjBIAS_AFFINE
    a.biasprm[:3] = [0, 0, -kv]
    a.forcelimited = True
    a.forcerange = [-limit, limit]
    return a


def _arm_spec():
    """SO-101 follower URDF as an MjSpec whose root body is 'base' (not fused into the world)."""
    with open(SO101_URDF) as f:
        urdf = f.read()
    extra = ('<mujoco><compiler fusestatic="false" discardvisual="true" strippath="false"/></mujoco>\n'
             '  <link name="mount"/>\n'
             '  <joint name="mount_fixed" type="fixed"><parent link="mount"/><child link="base"/>'
             '<origin xyz="0 0 0" rpy="0 0 0"/></joint>\n')
    urdf = re.sub(r"(<robot[^>]*>)", r"\1\n  " + extra, urdf, count=1)
    spec = mujoco.MjSpec.from_string(urdf)
    spec.meshdir = SO101_DIR + os.sep
    return spec


def arm_geometry():
    """Pan-axis position and lowest point of the arm base in the URDF frame."""
    spec = _arm_spec()
    m = spec.compile()
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    base = m.body("base").id
    zmin = math.inf
    for g in range(m.ngeom):
        if m.geom_bodyid[g] != base or m.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH:
            continue
        mid = m.geom_dataid[g]
        v = m.mesh_vert[m.mesh_vertadr[mid]:m.mesh_vertadr[mid] + m.mesh_vertnum[mid]]
        w = v @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g]
        zmin = min(zmin, float(w[:, 2].min()))
    jid = m.joint("1").id
    return d.xanchor[jid].copy(), zmin


# ---------------------------------------------------------------------- the model
def build_spec(cfg, scene=None):
    """scene(spec, world): optional hook that adds objects (tasks, demos) before compiling"""
    col = cfg["colors"]
    variant = cfg["variant"]
    spec = mujoco.MjSpec()
    spec.modelname = f"xlerobot_{variant}"
    spec.option.timestep = 0.002
    spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    spec.visual.headlight.diffuse = [0.6, 0.6, 0.6]
    spec.visual.headlight.ambient = [0.3, 0.3, 0.3]
    spec.visual.global_.offwidth = 1920
    spec.visual.global_.offheight = 1080
    spec.add_texture(name="sky", type=mujoco.mjtTexture.mjTEXTURE_SKYBOX, builtin=mujoco.mjtBuiltin.mjBUILTIN_GRADIENT,
                     width=512, height=3072, rgb1=[0.93, 0.95, 0.97], rgb2=[0.62, 0.70, 0.80])
    spec.add_texture(name="grid", type=mujoco.mjtTexture.mjTEXTURE_2D, builtin=mujoco.mjtBuiltin.mjBUILTIN_CHECKER,
                     width=512, height=512, rgb1=[0.82, 0.84, 0.86], rgb2=[0.74, 0.76, 0.79])
    mat = spec.add_material(name="floor")
    mat.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = "grid"
    mat.texrepeat = [4, 4]
    mat.texuniform = True
    world = spec.worldbody
    floor = world.add_geom(name="floor", type=mujoco.mjtGeom.mjGEOM_PLANE, size=[0, 0, 0.05], material="floor")
    floor.friction = [1.0, 0.005, 0.0001]
    world.add_light(name="sun", pos=[0, 0, 3], dir=[0, 0, -1], type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL, diffuse=[0.6, 0.6, 0.6])

    def mesh(name, path, scale=MM):
        if not any(m.name == name for m in spec.meshes):
            spec.add_mesh(name=name, file=path, scale=[scale] * 3)
        return name

    meta = {"config": cfg, "variant": variant, "motors": {}}

    # ------------------------------------------------------------------ base: cart
    base = world.add_body(name="base", pos=[0, 0, 0])
    base.add_freejoint(name="base_free")
    ch = cfg["chassis"]
    _inertial(base, ch["mass"], ch["com"], [ch["mass"] / 12 * (0.45 ** 2 + 0.7 ** 2),
                                           ch["mass"] / 12 * (0.35 ** 2 + 0.7 ** 2),
                                           ch["mass"] / 12 * (0.35 ** 2 + 0.45 ** 2)])
    cc = cfg["cart"]
    dz = cc.get("dz", 0.0) * MM                       # cart raised (default: sits on LeKiwi, casters off)
    C = os.path.join(ASSETS, "cart")
    _visual(base, mesh("cart_frame", os.path.join(C, "cart_frame.stl")), col["cart_frame"], (0, 0, dz), name="cart_frame")
    if cc.get("casters", True):
        _visual(base, mesh("cart_casters", os.path.join(C, "cart_casters.stl")), col["casters"], name="cart_casters")
        r = 0.024
        for sx in (-1, 1):                            # casters swivel: frictionless spheres
            for sy in (-1, 1):
                _support(base, f"caster_{'f' if sx > 0 else 'b'}{'l' if sy > 0 else 'r'}", [sx * 0.203, sy * 0.244, r], r)
    for name, (z0, flipped) in cc["trays"].items():
        part = "tray_flipped" if flipped else "tray_upright"
        _visual(base, mesh(part, os.path.join(C, part + ".stl")), col["cart"], (0, 0, z0 * MM + dz), name=f"tray_{name}")
    meta["trays"] = {k: (v[0] + cc.get("dz", 0.0), v[1]) for k, v in cc["trays"].items()}
    if cfg.get("electronics_box"):
        _electronics(base, cfg, col)
    if cfg.get("laptop"):
        _laptop(base, cfg["laptop"], col)

    # ------------------------------------------------------------------ drive base
    kind = cfg["base"]["type"]
    if kind == "spool":
        meta["wheel_module"] = _spool_base(spec, base, cfg, mesh)
    elif kind == "mecanum":
        meta["wheel_module"] = _mecanum_base(spec, base, cfg, mesh)
    elif kind == "omni3":
        meta["wheel_module"] = _omni3_base(spec, base, cfg)
    else:
        raise ValueError(f"unknown base type {kind}")
    for w in meta["wheel_module"]["wheels"]:
        meta["motors"][w] = {"joint": meta["wheel_module"]["joints"][w], "kind": "wheel"}

    # ------------------------------------------------------------------ Z axes and arm mounts
    ac = cfg["arms"]
    if ac["mount"] == "rack":
        z, arm_mounts = _rack(spec, base, cfg, mesh)
        for a in z["axes"]:
            meta["motors"][f"{a['side']}_z"] = {"joint": a["joint"], "kind": "z", "also": [a["turns"][0][0]]}
    else:
        z = {"axes": [], "travel_mm": 0.0, "top0_mm": 0.0, "label": "", "what": "", "note": "", "start": 0.0,
             "mm_per_rad": 1.0}
        top = ac["z"] * MM
        arm_mounts = {s: (base, (*ac[s]["pan_axis"], top), (0, 0, 1)) for s in ("left", "right")}
        if ac.get("riser"):                           # printed arm base under each SO-101 (default)
            for s in ("left", "right"):
                px, py = ac[s]["pan_axis"]
                _box(base, [0.13, 0.12, ac["riser"] * MM], [px - 0.015, py, top - ac["riser"] * MM / 2], col["arm_printed"],
                     name=f"{s}_arm_riser")
    meta["z"] = z

    # ------------------------------------------------------------------ arms
    pan0, zmin0 = arm_geometry()
    z["arm_frames"] = {}
    for side in ("left", "right"):
        parent, (px, py, pz), up = arm_mounts[side]
        if up[2] > 0.5:
            quat = np.array([1.0, 0, 0, 0])
        else:
            a = -math.pi / 2 if up[1] > 0 else math.pi / 2                  # about x: base up -> +-y
            quat = np.array([math.cos(a / 2), math.sin(a / 2), 0, 0])
        Rm = np.zeros(9)
        mujoco.mju_quat2Mat(Rm, quat)
        pos = np.array([px, py, pz]) - Rm.reshape(3, 3) @ np.array([pan0[0], pan0[1], zmin0])
        frame = parent.add_frame(pos=pos.tolist(), quat=quat.tolist())
        z["arm_frames"][side] = {"pos": pos.tolist(), "quat": quat.tolist(), "parent": parent.name}
        frame.attach_body(_arm_spec().body("base"), f"{side}_", "")
    for b in spec.bodies:
        if not b.name.startswith(("left_", "right_")) or b.name.endswith(("_wheel", "_carriage", "_pinion")):
            continue                               # only the SO-101 links
        for g in b.geoms:                          # URDF geoms are unnamed: go by body
            g.contype = g.conaffinity = 0
            g.group = 1
            g.material = ""
            g.rgba = col["arm_motor"] if "sts3215" in (g.meshname or "") else col["arm_printed"]
    for side in ("left", "right"):              # a payload at the fingertip: mass set at run time
        pb = spec.body(f"{side}_gripperframe").add_body(name=f"{side}_payload")
        _inertial(pb, 1e-6, diag=[1e-9] * 3)
        g = pb.add_geom(name=f"{side}_payload", type=mujoco.mjtGeom.mjGEOM_SPHERE, size=[0.018, 0, 0], rgba=[0.2, 0.35, 0.8, 0])
        g.contype = g.conaffinity = 0
        g.density = 0
        g.group = 2
        for jn in ARM_JOINTS:
            _position(spec, spec.joint(f"{side}_{jn}"), f"{side}_{jn}", ac)
            meta["motors"][f"{side}_{jn}"] = {"joint": f"{side}_{jn}", "kind": "joint"}

    # ------------------------------------------------------------------ head (default)
    if cfg.get("head"):
        for jn in _head(spec, base, cfg, mesh):
            meta["motors"][jn] = {"joint": jn, "kind": "joint"}

    world.add_camera(name="overview", pos=[1.6, -1.2, 1.3], xyaxes=[0.6, 0.8, 0, -0.35, 0.26, 0.9])
    base.add_camera(name="follow", pos=[1.4, -1.0, 1.1], xyaxes=[0.58, 0.81, 0, -0.38, 0.27, 0.88],
                    mode=mujoco.mjtCamLight.mjCAMLIGHT_TRACKCOM)
    if scene is not None:
        scene(spec, world)
    return spec, meta


def _position(spec, joint, name, ac):
    joint.damping = [ac["damping"], 0, 0]
    joint.armature = ac["armature"]
    joint.frictionloss = ac["frictionloss"]
    a = spec.add_actuator(name=name, target=joint.name, trntype=mujoco.mjtTrn.mjTRN_JOINT)
    a.gaintype = mujoco.mjtGain.mjGAIN_FIXED
    a.gainprm[0] = ac["kp"]
    a.biastype = mujoco.mjtBias.mjBIAS_AFFINE
    a.biasprm[:3] = [0, -ac["kp"], 0]
    a.forcelimited = True
    a.forcerange = [-ac["max_torque"], ac["max_torque"]]


# ---------------------------------------------------------------------- bases
def _spool_base(spec, base, cfg, mesh):
    """two spool-wheel modules, differential drive with real wheel contacts (Lite)"""
    col, wc = cfg["colors"], cfg["base"]
    W = os.path.join(ASSETS, "wheel_module")
    with open(os.path.join(W, "wheel_module.json")) as f:
        wmod = json.load(f)
    bottom = cfg["cart"]["trays"]["bottom"][0]
    if abs(bottom - wmod["shelf_underside_above_floor"]) > 0.5:
        raise SystemExit(f"bottom tray at {bottom} mm, but the wheel modules need {wmod['shelf_underside_above_floor']} mm")
    for part in ("wm_fork", "wm_servo", "wm_wheel"):
        mesh(part, os.path.join(W, part + ".stl"))
    R = wmod["wheel_radius"] * MM
    for side, sy in (("left", 1), ("right", -1)):
        out = sy if wc["servo_inward"] else -sy
        q = _quat_z(math.pi / 2 if out > 0 else -math.pi / 2)
        pos = [0.0, sy * wc["center_y"], R]
        _visual(base, "wm_fork", col["wheel_fork"], pos, q, name=f"{side}_wheel_fork")
        _visual(base, "wm_servo", col["servo"], pos, q, name=f"{side}_wheel_servo")
        wb = base.add_body(name=f"{side}_wheel", pos=pos)
        _inertial(wb, 0.45, diag=[0.45 * R * R / 2] * 3)
        j = wb.add_joint(name=f"{side}_wheel", type=mujoco.mjtJoint.mjJNT_HINGE, axis=[0, 1, 0])
        j.damping = [0.01, 0, 0]
        j.armature = 0.01
        _visual(wb, "wm_wheel", col["wheel"], (0, 0, 0), q, name=f"{side}_wheel_visual")
        tire = wb.add_geom(name=f"{side}_tire", type=mujoco.mjtGeom.mjGEOM_CYLINDER,
                           size=[R, wmod["spool_width"] * MM / 2, 0], quat=[math.sqrt(0.5), math.sqrt(0.5), 0, 0])
        tire.friction = [wc["friction"], 0.005, 0.0001]
        tire.priority = 1
        tire.rgba = [0, 0, 0, 0]
        tire.group = 3
        tire.density = 0
        _velocity(spec, f"{side}_wheel", wc["kv"], wc["max_torque"], joint=f"{side}_wheel")
    return {"kind": "diff", "radius": R, "track": 2 * wc["center_y"], "wheels": ["left_wheel", "right_wheel"],
            "joints": {"left_wheel": "left_wheel", "right_wheel": "right_wheel"},
            "shelf_underside_above_floor": wmod["shelf_underside_above_floor"], "spool_width": wmod["spool_width"]}


def _holonomic_drive(spec, base, cfg):
    """body-frame velocity servos on the base: vx, vy, wz (the rollers are not simulated)"""
    hc = cfg["base"]
    base.add_site(name="base_drive", pos=[0, 0, 0.1], size=[0.01, 0, 0])
    _velocity(spec, "base_vx", hc["kv_lin"], hc["max_force"], site="base_drive", gear=[1, 0, 0, 0, 0, 0])
    _velocity(spec, "base_vy", hc["kv_lin"], hc["max_force"], site="base_drive", gear=[0, 1, 0, 0, 0, 0])
    _velocity(spec, "base_wz", hc["kv_ang"], hc["max_torque_z"], site="base_drive", gear=[0, 0, 0, 0, 0, 1])


def _mecanum_base(spec, base, cfg, mesh):
    """four mecanum modules in an X layout under the stock bottom tray (Max)"""
    col, hc = cfg["colors"], cfg["base"]
    W = os.path.join(ASSETS, "mecanum_module")
    with open(os.path.join(W, "mecanum_module.json")) as f:
        mmod = json.load(f)
    bottom = cfg["cart"]["trays"]["bottom"][0]
    if abs(bottom - mmod["shelf_underside_above_floor"]) > 0.5:
        raise SystemExit(f"bottom tray at {bottom} mm, but the mecanum modules need {mmod['shelf_underside_above_floor']} mm")
    for part in ("mm_bracket", "mm_servo", "mm_wheel_l", "mm_wheel_r"):
        mesh(part, os.path.join(W, part + ".stl"))
    R = mmod["wheel_radius"] * MM
    names, joints = [], {}
    for fb, sx in (("front", 1), ("rear", -1)):
        for side, sy in (("left", 1), ("right", -1)):
            name = f"{fb}_{side}_wheel"
            q = _quat_z(math.pi / 2 if sy > 0 else -math.pi / 2)     # module +X (outboard) -> robot +-y
            pos = [sx * hc["center_x"], sy * hc["center_y"], R]
            _visual(base, "mm_bracket", col["wheel_fork"], pos, q, name=f"{name}_bracket")
            _visual(base, "mm_servo", col["servo"], pos, q, name=f"{name}_servo")
            wb = base.add_body(name=name, pos=pos)
            _inertial(wb, 0.3, diag=[1e-3] * 3)
            j = wb.add_joint(name=name, type=mujoco.mjtJoint.mjJNT_HINGE, axis=[0, 1, 0])
            j.damping = [0.002, 0, 0]
            j.armature = 0.002
            # X layout seen from above: front-left / rear-right one hand, the other two the other
            hand = "mm_wheel_l" if (sx * sy > 0) else "mm_wheel_r"
            _visual(wb, hand, col["wheel"], (0, 0, 0), q, name=f"{name}_visual")
            _velocity(spec, name, 0.5, 5.0, joint=name)
            _support(base, f"{name}_contact", [sx * hc["center_x"], sy * hc["center_y"], 0.02], 0.02)
            names.append(name)
            joints[name] = name
    _holonomic_drive(spec, base, cfg)
    return {"kind": "mecanum", "radius": R, "half_wheelbase": hc["center_x"], "half_track": hc["center_y"],
            "wheels": names, "joints": joints, "shelf_underside_above_floor": mmod["shelf_underside_above_floor"]}


# upstream XLeRobot wheel order and kinematics (software/src/robots/xlerobot/xlerobot.py)
OMNI3_WHEELS = ["left_wheel", "back_wheel", "right_wheel"]
OMNI3_ANGLES = [240.0, 0.0, 120.0]       # - 90°: each row of the matrix is (cos a, sin a, base_radius)


def _omni3_base(spec, base, cfg):
    """LeKiwi under the cart: upstream's meshes (simulation/mujoco), three omni wheels (default)"""
    hc = cfg["base"]
    up = mujoco.MjSpec.from_file(UPSTREAM_MJCF)
    up.meshdir = os.path.join(os.path.dirname(UPSTREAM_MJCF), "assets") + os.sep
    frame = base.add_frame(pos=[0, 0, hc["plate_z"]], quat=_quat_z(math.radians(hc.get("yaw_deg", 0.0))))
    frame.attach_body(up.body("base_plate_layer1-v5-1"), "lk_", "")
    for b in spec.bodies:
        if b.name.startswith("lk_"):
            for g in b.geoms:
                g.contype = g.conaffinity = 0
                g.group = 1
            for j in b.joints:
                j.damping = [0.002, 0, 0]
                j.armature = 0.002
    # upstream joint of each wheel (its actuators wheel1..3 in xlerobot.xml), in upstream's real order
    upstream = ["ST3215_Servo_Motor-v1-1_Hub-2---Servo", "ST3215_Servo_Motor-v1_Revolute-40",
                "ST3215_Servo_Motor-v1-2_Hub---Servo"]
    joints = {}
    for name, uj in zip(OMNI3_WHEELS, upstream):
        joints[name] = f"lk_{uj}"
        _velocity(spec, name, 0.5, 5.0, joint=joints[name])
    for i, a in enumerate(OMNI3_ANGLES):
        t = math.radians(a - 90.0)
        _support(base, f"omni_{i}_contact", [hc["base_radius"] * math.cos(t), hc["base_radius"] * math.sin(t), 0.02], 0.02)
    _holonomic_drive(spec, base, cfg)
    return {"kind": "omni3", "radius": hc["wheel_radius"], "base_radius": hc["base_radius"], "wheels": list(OMNI3_WHEELS),
            "joints": joints}


# ---------------------------------------------------------------------- head, laptop, electronics
def _head(spec, base, cfg, mesh):
    """2-servo pan / tilt head with a camera on a neck at the back of the top tray (default)"""
    col, hc = cfg["colors"], cfg["head"]
    servo = mesh("sts3215", os.path.join(SO101_DIR, "assets", "sts3215_03a_v1.stl"), scale=1.0)
    x, z0, z1 = hc["x"], hc["neck_bottom"], hc["pan_z"]
    _box(base, [0.05, 0.05, z1 - z0 - 0.03], [x, 0.0, (z0 + z1 - 0.03) / 2], col["arm_printed"], name="head_neck")
    pan = base.add_body(name="head_pan_link", pos=[x, 0.0, z1])
    _inertial(pan, 0.15, diag=[2e-4] * 3)
    jp = pan.add_joint(name="head_pan", type=mujoco.mjtJoint.mjJNT_HINGE, axis=[0, 0, 1],
                         range=[math.degrees(a) for a in hc["pan_range"]])      # the spec's compiler works in degrees
    jp.limited = True
    _visual(pan, servo, col["servo"], pos=[0.0, 0.0, -0.02], quat=[0.7071, 0.7071, 0, 0], name="head_pan_servo")
    _box(pan, [0.05, 0.07, 0.006], [0.0, 0, 0.012], col["arm_printed"], name="head_bracket")
    tilt = pan.add_body(name="head_tilt_link", pos=[0.0, 0, 0.06])
    _inertial(tilt, 0.25, diag=[3e-4] * 3)
    jt = tilt.add_joint(name="head_tilt", type=mujoco.mjtJoint.mjJNT_HINGE, axis=[0, 1, 0],
                          range=[math.degrees(a) for a in hc["tilt_range"]])
    jt.limited = True
    _box(tilt, [0.03, 0.10, 0.03], [0.0, 0, 0], col["servo"], name="head_camera_body")
    _box(tilt, [0.006, 0.08, 0.02], [0.018, 0, 0], [0.1, 0.12, 0.16, 1.0], name="head_camera_glass")
    for name in ("head_pan", "head_tilt"):
        _position(spec, spec.joint(name), name, cfg["arms"])
    return ["head_pan", "head_tilt"]


def _laptop(base, lc, col):
    x, y, z = lc["pos"]
    w, d = lc["size"]                                 # along y, along x (m)
    _box(base, [d, w, 0.018], [x, y, z + 0.009], col["laptop"], name="laptop_base")
    a = math.radians(lc.get("open_deg", 105.0) - 90.0)
    q = [math.cos(-a / 2), 0, math.sin(-a / 2), 0]
    _box(base, [0.006, w, d], [x - d / 2 - math.sin(a) * d / 2, y, z + 0.018 + math.cos(a) * d / 2], col["laptop"],
         name="laptop_lid", quat=q)


def _electronics(base, cfg, col):
    """the box between the raised middle tray and the flipped top tray: power bank + bus boards"""
    tr = cfg["cart"]["trays"]
    z = (tr["middle"][0] + 3.0) * MM                  # on the middle tray's floor
    _box(base, [0.17, 0.26, 0.045], [-0.05, 0.0, z + 0.0225], col["battery"], name="electronics_battery")
    for i in range(int(cfg["electronics_box"])):
        _box(base, [0.045, 0.06, 0.016], [0.1, -0.1 + 0.075 * i, z + 0.008], col["board"], name=f"electronics_board_{i}")


# ---------------------------------------------------------------------- rack Z (max)
def _slide_servo(spec, name, joint, kp, max_force, travel, mass):
    a = spec.add_actuator(name=name, target=joint, trntype=mujoco.mjtTrn.mjTRN_JOINT)
    a.gaintype = mujoco.mjtGain.mjGAIN_FIXED
    a.gainprm[0] = kp
    a.biastype = mujoco.mjtBias.mjBIAS_AFFINE
    a.biasprm[:3] = [0, -kp, -2 * math.sqrt(kp * mass)]
    a.forcelimited = True
    a.forcerange = [-max_force, max_force]
    a.ctrllimited = True
    a.ctrlrange = [0, travel]


def _rack(spec, base, cfg, mesh):
    """Shoulder Z axes: per arm a carriage on a slide (V-wheels on a 2040 extrusion), a position servo
    (the 7.4 V STS3215 at the pinion), a constant force (its spring) and the pinion turning with it. The
    SO-101 is mounted on its side on the carriage's outer face."""
    col, lc = cfg["colors"], cfg["lift"]
    R = os.path.join(ASSETS, "rack_z")
    with open(os.path.join(R, "rack_z.json")) as f:
        rz = json.load(f)
    travel = rz["travel"] * MM
    for part, c in (("rz_clamps_front", "rack_printed"), ("rz_clamps_back", "rack_printed"), ("rz_racks", "rack_printed"),
                    ("rz_top_caps", "rack_printed"), ("rz_bottom_caps", "rack_printed"), ("rz_extrusion", "aluminium")):
        _visual(base, mesh(part, os.path.join(R, part + ".stl")), col[c], name=part)
    mesh("rz_pinion", os.path.join(R, "rz_pinion.stl"))
    r = rz["pinion_radius"] * MM
    max_force = rz["servo_stall_Nm"] / r
    arm_kg = 0.632                                   # the SO-101 is its own set of bodies
    ph = rz["pinion_phase"]
    axes, mounts = [], {}
    for side, sgn in (("left", 1), ("right", -1)):
        end = rz["ends"][side]
        car = base.add_body(name=f"{side}_carriage")
        _inertial(car, rz["moving_kg"] - arm_kg, com=[0.0, sgn * 0.300, (rz["carriage_z"][0] - 20) * MM], diag=[3e-3] * 3)
        js = car.add_joint(name=f"{side}_z", type=mujoco.mjtJoint.mjJNT_SLIDE, axis=[0, 0, 1], range=[0, travel])
        js.limited = True
        js.damping = [10.0, 0, 0]
        js.armature = 0.02
        for part, c in (("printed", "rack_printed"), ("hardware", "wheel"), ("servo", "servo")):
            name = f"rz_carriage_{part}_{side}"
            _visual(car, mesh(name, os.path.join(R, name + ".stl")), col[c], name=name)
        pb = car.add_body(name=f"{side}_pinion", pos=[v * MM for v in end["pinion_axis"]])
        _inertial(pb, 0.02, diag=[1e-5] * 3)
        j = pb.add_joint(name=f"{side}_pinion", type=mujoco.mjtJoint.mjJNT_HINGE, axis=[1, 0, 0])
        j.armature = 1e-4
        q_ph = [math.cos(ph / 2), math.sin(ph / 2), 0, 0]
        _visual(pb, "rz_pinion", col["lift_hardware"], quat=q_ph if sgn > 0 else [0, 0, q_ph[1], q_ph[0]], name=f"{side}_pinion")
        eq = spec.add_equality(type=mujoco.mjtEq.mjEQ_JOINT, name1=f"{side}_pinion", name2=f"{side}_z")
        eq.data[:5] = [0, sgn / r, 0, 0, 0]
        _slide_servo(spec, f"{side}_z", f"{side}_z", lc["kp"], max_force, travel, rz["moving_kg"])
        springs = spec.add_actuator(name=f"{side}_spring", target=f"{side}_z", trntype=mujoco.mjtTrn.mjTRN_JOINT)
        springs.gaintype = mujoco.mjtGain.mjGAIN_FIXED
        springs.gainprm[0] = 0.0
        springs.biastype = mujoco.mjtBias.mjBIAS_AFFINE
        springs.biasprm[:3] = [rz["spring_force_N"], 0, 0]
        axes.append({"name": side, "side": side, "joint": f"{side}_z", "actuators": [f"{side}_z"],
                     "turns": [[f"{side}_pinion", sgn]]})
        mounts[side] = (car, [v * MM for v in end["arm_pan_on_plate"]], end["arm_up"])
    z = {"axes": axes, "travel_mm": rz["travel"], "top0_mm": rz["carriage_z"][0] + 40.0, "label": "Shoulder Z axes",
         "what": "shoulder", "start": 1.0 if lc.get("start") == "top" else 0.0,
         "note": f"{rz['travel']:.0f} mm each; rack and pinion on V-slot; spring carries {rz['spring_force_N']:.1f} N",
         "mm_per_rad": rz["pinion_radius"], "spring_N": rz["spring_force_N"], "servo_force_N": max_force,
         "arm_mount": "shoulder", "rz": rz}
    return z, mounts


def build(cfg="lite", scene=None):
    if isinstance(cfg, str):
        cfg = load_config(cfg)
    spec, meta = build_spec(cfg, scene)
    return spec, spec.compile(), meta


def export_xml(spec, out_dir=None):
    """Plain MJCF + meshes, e.g. for `python3 -m mujoco.viewer --mjcf variants/twin/build/max/xlerobot_max.xml`."""
    variant = spec.modelname.replace("xlerobot_", "")
    out_dir = out_dir or os.path.join(HERE, "build", variant)
    mesh_dir = os.path.join(out_dir, "meshes")
    os.makedirs(mesh_dir, exist_ok=True)
    s = spec.copy()
    for m in s.meshes:
        if os.path.isabs(m.file):
            src = m.file
        elif os.path.exists(os.path.join(SO101_DIR, m.file)):
            src = os.path.join(SO101_DIR, m.file)
        else:
            src = os.path.join(os.path.dirname(UPSTREAM_MJCF), "assets", m.file)
        dst = os.path.join(mesh_dir, os.path.basename(m.file))
        shutil.copyfile(src, dst)
        m.file = dst
    s.compile()
    xml = s.to_xml().replace(f'file="{mesh_dir}{os.sep}', 'file="meshes/')
    xml = re.sub(r'\s(meshdir|texturedir)="[^"]*"', "", xml)
    path = os.path.join(out_dir, f"xlerobot_{variant}.xml")
    with open(path, "w") as f:
        f.write(xml)
    mujoco.MjModel.from_xml_path(path)
    return path


if __name__ == "__main__":
    import argparse
    import time
    ap = argparse.ArgumentParser()
    ap.add_argument("--variant", default="lite", help=f"{' | '.join(VARIANTS)} or a config .json")
    variant = ap.parse_args().variant
    t = time.time()
    spec, m, meta = build(variant)
    print(f"compiled in {time.time() - t:.1f} s: {m.nbody} bodies, {m.njnt} joints, {m.nu} actuators, "
          f"{m.ngeom} geoms, {m.nmesh} meshes ({m.nmeshvert} vertices)")
    print("motors:", {k: v["kind"] for k, v in meta["motors"].items()})
    print("wrote", export_xml(spec))
