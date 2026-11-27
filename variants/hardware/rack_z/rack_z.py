#!/usr/bin/env python3
"""
Shoulder Z axes for XLeRobot (variant "rack"): each SO-101 is bolted flat to the outer face of its
own carriage, turned 90° so its first joint works like a shoulder (axis pointing out of the cart's
side), and the carriage rides up and down the outside of one of the cart's post pairs, driven by its
own 7.4 V STS3215 through a rack and pinion.

At each end of the cart (one per arm):
  extrusion   2040 V-slot aluminium, 700 mm, held to both Ø30 tubes by three printed two-part
              clamps placed between the trays (nothing is drilled).
  rack        printed module-2 rack segments bolted into the extrusion's front slot (M5 + T-nuts).
  carriage    printed plate on 4 Delrin V-wheels (2x 625ZZ each, eccentric spacers on one side for
              preload), wheels 200 mm apart vertically. Carries the 7.4 V STS3215 + printed pinion,
              and the SO-101 base on 4 M4 heat-set inserts that match the base's own 4 holes.
  spring      one constant-force spring (coil on the carriage, strip anchored in the top cap)
              carries carriage + arm, so the servo only handles payload, friction and
              acceleration, and the arm doesn't drop when the power is off.
  caps        top cap (spring anchor, top stop) and bottom cap (bottom stop), bolted into the
              extrusion's tapped centre holes.
  cables      the servo's connectors exit through windows in the servo wall, the arm's bus cable
              through a slot behind the SO-101 base; both run to zip-tie anchors on the carriage's
              cable tab and hang as a service loop to an anchor on the middle clamp.
The two ends are mirror images (the right carriage and top cap are printed mirrored), so both arms
face forward and both servos sit at the back.

Local frame of one end (millimetres): x = forward (robot x), y = outward from the post pair,
z = up from the floor; the two tubes are at x = ±POST_DX, y = 0. Carriage parts are built around
the carriage centre (z = 0).

    python3 rack_z.py            # STLs + report.md in this folder
    python3 rack_z.py --twin DIR # meshes placed in the robot frame for the digital twin
"""
import argparse
import json
import math
import os
import sys

import manifold3d as m3d
import numpy as np
import trimesh

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
SERVO_STL = os.path.join(ROOT, "teleop", "so101", "assets",
                         "sts3215_03a_v1.stl")

# ======================= parameters =======================
# cart (hardware/z_lift/src/screw/raskog.js; bottom tray raised to 217 mm for the wheel modules)
POST_D, POST_DX, POST_Y, POST_TOP = 30.0, 32.5, 237.0, 773.5
TRAY = dict(L=450.0, W=350.0, H=90.0, wall=1.2, floor=3.0, r=28.0, rim=8.0)
TRAY_Z = dict(bottom=133.5, middle=593.5, top=683.5)    # tray bottoms above the floor (XLeRobot Max: bottom tray
                                                         # stock, top tray flipped, middle tray raised against it)

# 2040 V-slot extrusion (40 wide across the cart, 20 deep), on the outside of the post pair
EXT_HW, EXT_W0, EXT_D = 20.0, 24.0, 20.0                 # half width, back face y, depth
EXT_Z = (100.0, 800.0)                                   # 700 mm long
SLOT_HW, SLOT_V, SLOT_DEPTH = 4.6, 1.5, 6.0              # V-slot: half width at the face, V depth, slot depth
SLOT_IN_HW = SLOT_HW - SLOT_V                            # slot half width below the V (3.1 = 6.2 mm slot)

# post clamps (front block + back strap around both tubes), between the trays
CLAMP_Z = (250.0, 410.0, 570.0)                          # centres: between the bottom tray and the box
CLAMP_H = 40.0
CLAMP_HW = 62.0
CLAMP_FRONT = (4.0, 21.0)                                # wings (y); the centre boss reaches the extrusion
CLAMP_BACK = (-20.0, -4.0)
CLAMP_BOLT_X = 54.0                                      # 2x M5 x 50 through both halves
SADDLE_R = POST_D / 2 + 0.25

# rack (involute, 20°), bolted into the front slot at x = +10, teeth at x in [-12, 0]
MODULE, PINION_Z, FACE, BACKLASH = 2.0, 18, 12.0, 0.15
RACK_X = (-14.0, 16.0)
RACK_TEETH_X = (-12.0, 0.0)
RACK_BASE_T = 6.0
TEETH_PER_SEG = 27                                       # 27 x 2π = 169.6 mm segments
N_RACK = 4
RACK_Z0 = 110.0
RACK_BOLT_X = 10.0

# V-wheels (Delrin solid V wheel: 24.4 OD, 10.2 wide, 2x 625ZZ)
WHEEL_TIP_R, WHEEL_W, WHEEL_HUB_R = 12.2, 10.2, 7.6
WHEEL_X = EXT_HW - SLOT_HW + WHEEL_TIP_R + 0.05          # ridge flanks on the slot's 45° lips
WHEEL_Y = EXT_W0 + EXT_D / 2                             # side slot centre
WHEEL_Z = 90.0                                           # ± from the carriage centre (180 mm apart)

# carriage plate (centre at z = 0)
PLATE_Y0, PLATE_T, PLATE_HW, PLATE_HH = 56.0, 10.0, 60.0, 105.0
TAB_X = (-74.0, -60.0)                                   # cable tab (zip-tie slots), at the bottom
TAB_Z = (-105.0, -72.0)
PINION_ZC = -40.0                                        # pinion axis below the carriage centre
HUB_T, HUB_R = 3.0, 14.0
HORN_HOLE_D, HORN_HOLE_XY, HORN_CENTER_D, HORN_CBORE = 3.4, 4.95, 7.0, (6.3, 3.0)
SV_L, SV_W = 45.4, 24.8                                  # STS3215 case (same as the wheel modules)
SV_SHAFT_X, SV_BOT_Z, SV_HORN_Z = 12.5, -15.9, 18.7
SV_M2 = [(4.2, 10.25), (4.2, -10.25), (-20.3, 10.25), (-20.3, -10.25)]
SV_BACK_REC = (-18.5, 23.0, 10.3, 2.4)                   # back cover recess: x from, x to, half width, depth
SV_BACK_WIN = [(-4.3, 1.8, 9.8), (9.0, 16.0, 3.6)]       # connector / cable windows through the wall
SERVO_WALL = 6.0

# SO-101 on the carriage: base bottom on the plate's outer face, base "up" = outward, base forward = +x
ARM_PAN = (20.0, 40.0)                                   # joint-1 axis on the plate (x, z from the centre)
ARM_HOLES = [(-53.1, 31.8), (-53.1, -31.8), (16.7, 27.8), (16.7, -27.8)]   # base holes (fwd, left) from its pan axis
ARM_FOOT = dict(back=61.2, front=25.8, half=55.5)
INSERT_M4 = (5.7, 8.5)                                   # heat-set insert hole: diameter, depth
ARM_CABLE_SLOT = (-56.0, -46.0, 20.0, 60.0)              # x from, x to, z from, z to

# constant-force spring (one per carriage): coil on the carriage, strip up to the top cap
SPRING_POST = (48.0, 70.0)                               # x, z of the drum axle (axis along y)
SPRING_COIL_D, SPRING_W = 22.0, 10.0
SPRING_STRIP_X = SPRING_POST[0] + SPRING_COIL_D / 2      # strip runs up at this x

# caps
TOP_CAP_T, BOTTOM_CAP_T, BUMPER_H = 10.0, 10.0, 12.0

# load and material (checks)
ARM_KG = 0.632                                           # SO-101 follower (URDF masses, incl. its base)
PAYLOAD_TYP, PAYLOAD_MAX = 0.2, 0.5                      # kg in the gripper
ARM_REACH = 0.45                                         # m, plate to gripper at full extension (outboard + forward)
ARM_COM_LEVER = 0.25                                     # m, worst lever of the arm's own centre of mass
SERVO_STALL = 1.91                                       # N·m, STS3215 7.4 V (19.5 kg·cm), on the base bus
SERVO_RPM, SERVO_TURNS = 45.0, 7.0
PRINT_STRENGTH = 50.0 * 0.6                              # MPa, PETG bulk x print factor
E_ALU, I_2040 = 69000.0, (6977.0, 27780.0)               # MPa; mm⁴ about x (weak, bending in y-z) and y
WHEEL_LOAD_OK = 50.0                                     # N, conservative working load per Delrin V-wheel
INSERT_PULL = 600.0                                      # N, M4 heat-set insert pull-out in PETG
CLAMP_PRELOAD, CLAMP_MU = 1500.0, 0.3                    # N per M5 into a printed clamp, PETG on painted steel
INFILL, DENSITY = 0.45, 1.27
BED = (220.0, 220.0, 250.0)
OVERHANG = 45.0
SEG = 96
M5, M4, M3 = 5.4, 4.4, 3.4

# ======================= derived =======================
P = math.pi * MODULE
R_P = MODULE * PINION_Z / 2
ADD, DED = MODULE, 1.25 * MODULE
RACK_ROOT = EXT_W0 + EXT_D + RACK_BASE_T                # teeth stand on the rack base
RACK_PITCH = RACK_ROOT + DED
PINION_Y = RACK_PITCH + R_P
PINION_X = sum(RACK_TEETH_X) / 2                         # pinion face centre
U_HORN = RACK_TEETH_X[0] - HUB_T                         # servo horn face
SEG_LEN = TEETH_PER_SEG * P
PLATE_Y1 = PLATE_Y0 + PLATE_T
Z_C_MIN = EXT_Z[0] + BUMPER_H + PLATE_HH                 # carriage centre: plate bottom on the bottom bumper
Z_C_MAX = EXT_Z[1] - PLATE_HH                            # plate top under the top cap
TRAVEL = Z_C_MAX - Z_C_MIN


# ======================= helpers =======================
def box(x0, x1, y0, y1, z0, z1):
    return m3d.Manifold.cube((x1 - x0, y1 - y0, z1 - z0)).translate((x0, y0, z0))


def union(parts):
    parts = [p for p in parts if p is not None]
    return m3d.Manifold.batch_boolean(parts, m3d.OpType.Add) if parts else m3d.Manifold()


def _cs(pts):
    return m3d.CrossSection([pts], m3d.FillRule.NonZero)


def prism_xy(pts, z0, z1):
    """polygon in (x, y), extruded along z"""
    return _cs(pts).extrude(z1 - z0).translate((0, 0, z0))


_XZ = [[1, 0, 0, 0], [0, 0, 1, 0], [0, 1, 0, 0]]          # build in (x, z) as (x, y), extrude along y


def prism_xz(pts, y0, y1):
    """polygon in (x, z), extruded along y"""
    return prism_xy(pts, y0, y1).transform(_XZ)


def prism_zy(pts, x0, x1):
    """polygon in (z, y), extruded along x"""
    return _cs(pts).extrude(x1 - x0).transform([[0, 0, 1, x0], [0, 1, 0, 0], [1, 0, 0, 0]])


def prism_yz(pts, x0, x1):
    """polygon in (y, z), extruded along x"""
    return _cs(pts).extrude(x1 - x0).transform([[0, 0, 1, x0], [1, 0, 0, 0], [0, 1, 0, 0]])


def cyl_y(d, y0, y1, x=0.0, z=0.0, seg=48):
    return m3d.Manifold.cylinder(y1 - y0, d / 2, d / 2, seg).transform([[1, 0, 0, x], [0, 0, 1, y0], [0, -1, 0, z]])


def cyl_x(d, x0, x1, y=0.0, z=0.0, seg=48):
    return m3d.Manifold.cylinder(x1 - x0, d / 2, d / 2, seg).transform([[0, 0, 1, x0], [1, 0, 0, y], [0, 1, 0, z]])


def cyl_z(d, z0, z1, x=0.0, y=0.0, seg=48):
    return m3d.Manifold.cylinder(z1 - z0, d / 2, d / 2, seg).translate((x, y, z0))


def _teardrop_pts(d, c1, c2, up):
    """teardrop around (c1, c2) with its 45° roof towards `up` (a 2D direction)"""
    r = d / 2
    arc = [(r * math.cos(a), r * math.sin(a)) for a in np.linspace(-0.75 * math.pi, 0.75 * math.pi, 28)]
    pts = arc + [(-r * math.sqrt(2), 0.0)]
    ang = math.atan2(up[1], up[0]) + math.pi
    c, s_ = math.cos(ang), math.sin(ang)
    return [(c1 + c * a - s_ * b, c2 + s_ * a + c * b) for a, b in pts]


def teardrop_x(d, x0, x1, y, z, up=(0, 1)):
    """hole along x; up is a direction in (y, z)"""
    return prism_yz(_teardrop_pts(d, y, z, up), x0, x1)


def teardrop_y(d, y0, y1, x, z, up=(0, 1)):
    """hole along y; up is a direction in (x, z)"""
    return prism_xz(_teardrop_pts(d, x, z, up), y0, y1)


def hex_y(flats, y0, y1, x, z):
    """hex pocket along y, flats top and bottom: printed with the axis horizontal its roof is a short
    bridge (= the flats width / sqrt 3)"""
    r = flats / 2 / math.cos(math.pi / 6)
    return prism_xz([(x + r * math.cos(math.pi / 3 * i), z + r * math.sin(math.pi / 3 * i)) for i in range(6)], y0, y1)


def stadium(x0, x1, z0, z1, n=16):
    """rounded slot in (x, z)"""
    r = min(x1 - x0, z1 - z0) / 2
    pts = []
    if x1 - x0 <= z1 - z0:
        cx = (x0 + x1) / 2
        for cz, a0 in ((z1 - r, 0.0), (z0 + r, math.pi)):
            pts += [(cx + r * math.cos(a), cz + r * math.sin(a)) for a in np.linspace(a0, a0 + math.pi, n)]
    else:
        cz = (z0 + z1) / 2
        for cx, a0 in ((x1 - r, -math.pi / 2), (x0 + r, math.pi / 2)):
            pts += [(cx + r * math.cos(a), cz + r * math.sin(a)) for a in np.linspace(a0, a0 + math.pi, n)]
    return pts


# ======================= gears =======================
def involute_gear_section(z, m, backlash=BACKLASH, alpha=math.radians(20), n_flank=10):
    rp = m * z / 2
    rb = rp * math.cos(alpha)
    ra, rf = rp + m, rp - 1.25 * m
    inv = lambda a: math.tan(a) - a  # noqa: E731
    half = (math.pi * m / 2 - backlash) / 2 / rp + inv(alpha)
    pts = []
    for k in range(z):
        c = 2 * math.pi * k / z
        flank = []
        for i in range(n_flank + 1):
            r = max(rb, rf) + (ra - max(rb, rf)) * i / n_flank
            a = math.acos(min(1.0, rb / r))
            flank.append((r, half - inv(a)))
        left = [(rf, c - half)] + [(r, c - t) for r, t in flank]
        right = [(r, c + t) for r, t in reversed(flank)] + [(rf, c + half)]
        for r, t in left + right:
            pts.append((r * math.cos(t), r * math.sin(t)))
    return m3d.CrossSection([pts])


def pinion():
    """Axis along x through the origin; gear at x in RACK_TEETH_X, hub towards -x onto the horn."""
    gear = involute_gear_section(PINION_Z, MODULE).extrude(FACE)
    hub = m3d.Manifold.cylinder(HUB_T + 0.01, HUB_R, HUB_R, SEG).translate((0, 0, -HUB_T))
    p = gear + hub
    cuts = [m3d.Manifold.cylinder(40, HORN_CENTER_D / 2, HORN_CENTER_D / 2, 40).translate((0, 0, -20))]
    for sx in (-1, 1):
        for sy in (-1, 1):
            cuts.append(m3d.Manifold.cylinder(40, HORN_HOLE_D / 2, HORN_HOLE_D / 2, 24).translate((sx * HORN_HOLE_XY, sy * HORN_HOLE_XY, -20)))
            cuts.append(m3d.Manifold.cylinder(HORN_CBORE[1] + 1, HORN_CBORE[0] / 2, HORN_CBORE[0] / 2, 32)
                        .translate((sx * HORN_HOLE_XY, sy * HORN_HOLE_XY, FACE - HORN_CBORE[1])))
    p = p - union(cuts)
    return p.transform([[0, 0, 1, RACK_TEETH_X[0]], [1, 0, 0, 0], [0, 1, 0, 0]])


def rack_teeth(z0, z1):
    t = math.tan(math.radians(20))
    s_pitch = P / 2 - BACKLASH / 2
    parts = []
    for n in range(math.floor((z0 - RACK_Z0) / P), math.ceil((z1 - RACK_Z0) / P) + 1):
        zc = RACK_Z0 + (n + 0.5) * P
        hr, ht = s_pitch / 2 + DED * t, s_pitch / 2 - ADD * t
        prof = [(zc - hr, RACK_ROOT - 0.01), (zc + hr, RACK_ROOT - 0.01), (zc + ht, RACK_PITCH + ADD), (zc - ht, RACK_PITCH + ADD)]
        parts.append(prism_zy(prof, *RACK_TEETH_X))
    return union(parts) ^ box(RACK_TEETH_X[0] - 1, RACK_TEETH_X[1] + 1, RACK_ROOT - 1, RACK_PITCH + ADD + 1, z0, z1)


# ======================= extrusion, wheels (hardware, for the twin and the checks) =======================
def vslot_cut(face, centre):
    """one V-slot in the 2040 profile: face 'x+' / 'x-' / 'y+' / 'y-', centre along that face"""
    v = [(-SLOT_HW, 0.0), (-SLOT_IN_HW, SLOT_V), (-SLOT_IN_HW, SLOT_DEPTH), (SLOT_IN_HW, SLOT_DEPTH),
         (SLOT_IN_HW, SLOT_V), (SLOT_HW, 0.0), (SLOT_HW, -1.0), (-SLOT_HW, -1.0)]   # (along face, depth)
    if face == "x+":
        return [(EXT_HW - d, centre + a) for a, d in v]
    if face == "x-":
        return [(-EXT_HW + d, centre + a) for a, d in v]
    if face == "y+":
        return [(centre + a, EXT_W0 + EXT_D - d) for a, d in v]
    return [(centre + a, EXT_W0 + d) for a, d in v]


def extrusion():
    body = box(-EXT_HW, EXT_HW, EXT_W0, EXT_W0 + EXT_D, *EXT_Z)
    yc = EXT_W0 + EXT_D / 2
    cuts = [prism_xy(vslot_cut(f, c), EXT_Z[0] - 1, EXT_Z[1] + 1)
            for f, c in (("x+", yc), ("x-", yc), ("y+", -10.0), ("y+", 10.0), ("y-", -10.0), ("y-", 10.0))]
    cuts += [cyl_z(4.2, EXT_Z[0] - 1, EXT_Z[1] + 1, sx * 10.0, yc, 24) for sx in (-1, 1)]   # tapped M5 core holes
    return body - union(cuts)


def wheel():
    """Delrin V-wheel with its two bearings, axis along z, centred at the origin"""
    h = WHEEL_W / 2
    a_v = WHEEL_TIP_R - WHEEL_HUB_R
    prof = [(2.6, -h), (WHEEL_HUB_R, -h), (WHEEL_HUB_R, -a_v), (WHEEL_TIP_R, 0.0), (WHEEL_HUB_R, a_v), (WHEEL_HUB_R, h), (2.6, h)]
    return m3d.CrossSection([prof]).revolve(SEG)


def wheel_spacer():
    """eccentric spacer + 10 mm spacer between the wheel and the plate (axis along z, z from 0)"""
    L = PLATE_Y0 - (WHEEL_Y + WHEEL_W / 2)
    return cyl_z(10.0, 0, L, 0, 0, 32) - cyl_z(5.2, -1, L + 1, 0, 0, 24)


# ======================= printed parts =======================
def clamp_front():
    """Front block: wings over both tubes, centre boss under the extrusion. Built around z = 0, printed
    on its z face, so the profile has no overhangs; holes along y are teardrops (roof +z)."""
    y0, y1 = CLAMP_FRONT
    prof = [(-CLAMP_HW, y0), (CLAMP_HW, y0), (CLAMP_HW, y1), (EXT_HW, y1), (EXT_HW, EXT_W0), (-EXT_HW, EXT_W0),
            (-EXT_HW, y1), (-CLAMP_HW, y1)]
    h = CLAMP_H / 2
    body = prism_xy(prof, -h, h)
    cuts = [cyl_z(2 * SADDLE_R, -h - 1, h + 1, sx * POST_DX, 0, 96) for sx in (-1, 1)]
    for sx in (-1, 1):
        cuts.append(teardrop_y(M5, y0 - 1, y1 + 1, sx * CLAMP_BOLT_X, 0))                   # clamp bolts
        cuts.append(teardrop_y(M5, y0 - 1, EXT_W0 + 1, sx * 10.0, 0))                       # into the extrusion
        cuts.append(teardrop_y(9.0, y0 - 1, 12.0, sx * 10.0, 0))                            # head counterbore
    cuts.append(box(-CLAMP_HW + 2, -CLAMP_HW + 5, y0 - 1, y1 + 1, -6, 6))                   # zip-tie anchor slot
    return body - union(cuts)


def clamp_back():
    y0, y1 = CLAMP_BACK
    h = CLAMP_H / 2
    body = prism_xy([(-CLAMP_HW, y0), (CLAMP_HW, y0), (CLAMP_HW, y1), (-CLAMP_HW, y1)], -h, h)
    cuts = [cyl_z(2 * SADDLE_R, -h - 1, h + 1, sx * POST_DX, 0, 96) for sx in (-1, 1)]
    for sx in (-1, 1):
        cuts.append(teardrop_y(M5, y0 - 1, y1 + 1, sx * CLAMP_BOLT_X, 0))
        cuts.append(hex_y(8.2, y0 - 1, y0 + 5.0, sx * CLAMP_BOLT_X, 0))                      # M5 nut trap
    return body - union(cuts)


def rack_segment(i=0):
    z0 = RACK_Z0 + i * SEG_LEN
    z1 = z0 + SEG_LEN
    yb = EXT_W0 + EXT_D
    body = box(RACK_X[0], RACK_X[1], yb, RACK_ROOT, z0, z1) + rack_teeth(z0, z1)
    cuts = []
    for f in (0.125, 0.375, 0.625, 0.875):
        z = z0 + f * SEG_LEN
        cuts.append(cyl_y(M5, yb - 1, RACK_ROOT + 1, RACK_BOLT_X, z, 32))
        cuts.append(cyl_y(10.5, RACK_ROOT - 3.0, RACK_ROOT + 1, RACK_BOLT_X, z, 40))         # button-head counterbore
    return body - union(cuts)


def arm_inserts():
    """(x, z) of the four M4 inserts for the SO-101 base (its holes, turned onto the plate)"""
    return [(ARM_PAN[0] + fx, ARM_PAN[1] - ly) for fx, ly in ARM_HOLES]


def carriage():
    """Left-end carriage (the right end is its mirror image). Printed inner face (-y) down."""
    y0, y1 = PLATE_Y0, PLATE_Y1
    body = [box(-PLATE_HW, PLATE_HW, y0, y1, -PLATE_HH, PLATE_HH),
            box(TAB_X[0], -PLATE_HW + 0.01, y0, y1, *TAB_Z)]                                  # cable tab
    cuts = []
    for sx in (-1, 1):                       # wheels: fixed at -x, eccentric spacers (7.2 mm) at +x
        for sz in (-1, 1):
            cuts.append(cyl_y(5.2 if sx < 0 else 7.2, y0 - 1, y1 + 1, sx * WHEEL_X, sz * WHEEL_Z, 32))
            cuts.append(cyl_y(10.0, y1 - 3.5, y1 + 1, sx * WHEEL_X, sz * WHEEL_Z, 40))   # button head flush (under the arm base)
    cuts.append(box(RACK_TEETH_X[0] - 2, RACK_TEETH_X[1] + 2, y0 - 1, y1 + 1, PINION_ZC - R_P - 6, PINION_ZC + R_P + 6))
    # servo: wall against the case back (4x M2), cover recess, cable windows; case passes through the plate
    back = U_HORN - (SV_HORN_Z - SV_BOT_Z)
    zc = PINION_ZC - SV_SHAFT_X              # case centre (servo x -> carriage z)
    sz0, sz1 = zc - SV_L / 2 - 0.25, zc + SV_L / 2 + 0.25
    wall_top = PINION_Y + SV_W / 2 + 3
    body.append(box(back - SERVO_WALL, back + 0.01, y1 - 0.01, wall_top, sz0 - 3, sz1 + 3))
    for zz in (sz0 - 3, sz1):
        body.append(box(back - SERVO_WALL, U_HORN - 6, y1 - 0.01, y1 + 12, zz, zz + 3))
    cuts.append(box(back, U_HORN + 0.25, PINION_Y - SV_W / 2 - 0.25, PINION_Y + SV_W / 2 + 0.25, sz0, sz1))
    x0, x1, hw, dep = SV_BACK_REC
    cuts.append(box(back - dep, back + 0.5, PINION_Y - hw, PINION_Y + hw, PINION_ZC + x0 - SV_SHAFT_X, PINION_ZC + x1 - SV_SHAFT_X))
    for x0, x1, hw in SV_BACK_WIN:           # connectors: the cables leave through the wall towards -x
        cuts.append(box(back - SERVO_WALL - 1, back + 1, PINION_Y - hw, PINION_Y + hw,
                        PINION_ZC + x0 - SV_SHAFT_X, PINION_ZC + x1 - SV_SHAFT_X))
    for sx_s, sy_s in SV_M2:
        cuts.append(teardrop_x(2.4, back - SERVO_WALL - 1, back + 1, PINION_Y - sy_s, PINION_ZC + sx_s - SV_SHAFT_X, up=(1, 0)))
    # SO-101 base: 4 M4 heat-set inserts matching its holes; bus cable slot behind it
    for x, z in arm_inserts():
        cuts.append(cyl_y(INSERT_M4[0], y1 - INSERT_M4[1], y1 + 1, x, z, 32))
    cuts.append(prism_xz(stadium(*ARM_CABLE_SLOT), y0 - 1, y1 + 1))
    # cable tab: two pairs of zip-tie slots
    for z in (-98.0, -82.0):
        for x in (-71.0, -64.0):
            cuts.append(box(x - 1.5, x + 1.5, y0 - 1, y1 + 1, z - 2.5, z + 2.5))
    # constant-force spring post: 2x M3 heat-set inserts from the inner face (printed face down)
    for dx in (-9.0, 9.0):
        cuts.append(cyl_y(4.2, y0 - 1, y0 + 6.0, SPRING_POST[0] + dx, SPRING_POST[1] + 14.0, 24))
    return union(body) - union(cuts)


def spring_post():
    """Holds the spring coil's drum on an M4 axle (along y), under the carriage plate"""
    xs, zs = SPRING_POST
    y_top = PLATE_Y0
    y_drum0 = y_top - 4.0 - SPRING_W - 1.0
    flange = box(xs - 12, xs + 12, y_top - 4.0, y_top, zs + 6, zs + 22)
    boss = box(xs - 6, xs + 6, y_top - 4.0, y_top, zs, zs + 6.01)
    axle = cyl_y(9.0, y_top - 4.0 - 0.6, y_top - 3.99, xs, zs, 32)      # thrust face for the drum
    cuts = [cyl_y(3.4, y_top - 6, y_top + 1, xs + dx, zs + 14.0, 24) for dx in (-9.0, 9.0)]
    cuts.append(cyl_y(3.3, y_drum0 - 1, y_top + 1, xs, zs, 24))          # M4 tapped / self-tapped axle hole
    return union([flange, boss, axle]) - union(cuts)


def drum():
    return cyl_z(SPRING_COIL_D - 8, 0, SPRING_W + 1, 0, 0, 64) - cyl_z(M4, -1, SPRING_W + 2, 0, 0, 32)


def top_cap():
    """On the extrusion's top end: top stop for the carriage plate, spring strip anchor (left end)."""
    z0 = EXT_Z[1]
    y_hi = PLATE_Y1
    plate = box(-EXT_HW - 2, SPRING_STRIP_X + 4, EXT_W0, y_hi, z0, z0 + TOP_CAP_T)
    tab = box(SPRING_STRIP_X - 6.5, SPRING_STRIP_X - 0.5, PLATE_Y0 - 15, PLATE_Y0 - 3, z0 - 8, z0 + 0.01)
    cuts = []
    for sx in (-1, 1):
        cuts.append(cyl_z(M5, z0 - 1, z0 + TOP_CAP_T + 1, sx * 10.0, WHEEL_Y, 32))
        cuts.append(cyl_z(9.5, z0 + TOP_CAP_T - 5.0, z0 + TOP_CAP_T + 1, sx * 10.0, WHEEL_Y, 40))
    cuts.append(teardrop_x(M3, SPRING_STRIP_X - 8, SPRING_STRIP_X + 1, PLATE_Y0 - 9, z0 - 4, up=(0, -1)))
    return union([plate, tab]) - union(cuts)


def bottom_cap():
    z1 = EXT_Z[0]
    plate = box(-EXT_HW - 2, EXT_HW + 2, EXT_W0, PLATE_Y1, z1 - BOTTOM_CAP_T, z1)
    bumper = box(-EXT_HW, EXT_HW, PLATE_Y0, PLATE_Y1, z1 - 0.01, z1 + BUMPER_H)
    cuts = []
    for sx in (-1, 1):
        cuts.append(cyl_z(M5, z1 - BOTTOM_CAP_T - 1, z1 + 1, sx * 10.0, WHEEL_Y, 32))
        cuts.append(cyl_z(9.5, z1 - BOTTOM_CAP_T - 1, z1 - BOTTOM_CAP_T + 5.0, sx * 10.0, WHEEL_Y, 40))
    return union([plate, bumper]) - union(cuts)


# ======================= trays, servo (twin) =======================
def union2(cs):
    out = cs[0]
    for c in cs[1:]:
        out = out + c
    return out


def tray(flipped=False):
    """RÅSKOG tray, 0 <= z <= H. Upright: floor at the bottom, rim on top. Flipped: the reverse."""
    t = TRAY

    def rr(hl, hw, r):
        return m3d.CrossSection.square((2 * (hl - r), 2 * hw)).translate((-(hl - r), -hw)) + \
            m3d.CrossSection.square((2 * hl, 2 * (hw - r))).translate((-hl, -(hw - r))) + \
            union2([m3d.CrossSection.circle(r, 32).translate((sx * (hl - r), sy * (hw - r))) for sx in (-1, 1) for sy in (-1, 1)])

    outer = rr(t["W"] / 2, t["L"] / 2, t["r"])
    inner = rr(t["W"] / 2 - t["wall"], t["L"] / 2 - t["wall"], t["r"] - t["wall"])
    tr = (outer - inner).extrude(t["H"]) + inner.extrude(t["floor"]) + \
        (rr(t["W"] / 2 + 2, t["L"] / 2 + 2, t["r"] + 2) - inner).extrude(t["rim"]).translate((0, 0, t["H"] - t["rim"]))
    return tr.mirror((0, 0, 1)).translate((0, 0, t["H"])) if flipped else tr


def servo_mesh():
    """STS3215 on the carriage (centre at z = 0): shaft along +x at the pinion, case below it"""
    t = trimesh.load(SERVO_STL)
    t.apply_scale(1000.0)
    v = t.vertices
    out = np.column_stack([U_HORN + (v[:, 2] - SV_HORN_Z), PINION_Y - v[:, 1], PINION_ZC + (v[:, 0] - SV_SHAFT_X)])
    return trimesh.Trimesh(out, t.faces, process=False)


def to_trimesh(man):
    mesh = man.to_mesh()
    return trimesh.Trimesh(vertices=np.asarray(mesh.vert_properties)[:, :3], faces=np.asarray(mesh.tri_verts), process=False)


# ======================= print orientation, printability =======================
PRINT_DOWN = {"rz_clamp_front": [0, 0, -1], "rz_clamp_back": [0, 0, -1], "rz_rack": [0, -1, 0],
              "rz_carriage": [0, -1, 0], "rz_carriage_mirror": [0, -1, 0], "rz_pinion": [1, 0, 0],
              "rz_spring_post": [0, 1, 0], "rz_drum": [0, 0, -1], "rz_top_cap": [0, 0, 1],
              "rz_top_cap_mirror": [0, 0, 1], "rz_bottom_cap": [0, 0, -1]}


def lay_flat(tm, down):
    t = tm.copy()
    t.apply_transform(trimesh.geometry.align_vectors(down, [0, 0, -1]))
    t.apply_translation(-t.bounds[0])
    t.apply_translation([-t.extents[0] / 2, -t.extents[1] / 2, 0])
    return t


def overhangs(t, limit=OVERHANG):
    """(area steeper than the limit, longest flat-ceiling bridge span) above the bed"""
    n = t.face_normals
    z = t.triangles_center[:, 2]
    cos_lim = math.cos(math.radians(90 - limit))
    down = (n[:, 2] < -cos_lim - 1e-3) & (z > 0.3)
    flat = down & (n[:, 2] < -0.999)
    steep = down & ~flat
    span = 0.0
    idx = np.nonzero(flat)[0]
    if len(idx):
        adj = t.face_adjacency
        keep = flat[adj[:, 0]] & flat[adj[:, 1]]
        for comp in trimesh.graph.connected_components(adj[keep], nodes=idx):
            pts = t.vertices[t.faces[comp]].reshape(-1, 3)
            ext = pts[:, :2].max(axis=0) - pts[:, :2].min(axis=0)
            span = max(span, float(min(ext)))
    return float(t.area_faces[steep].sum()), span


def build_parts():
    return {
        "rz_clamp_front": (clamp_front(), 2 * len(CLAMP_Z)),
        "rz_clamp_back": (clamp_back(), 2 * len(CLAMP_Z)),
        "rz_rack": (rack_segment(0), 2 * N_RACK),
        "rz_carriage": (carriage(), 1),
        "rz_carriage_mirror": (carriage().mirror((1, 0, 0)), 1),
        "rz_pinion": (pinion(), 2),
        "rz_spring_post": (spring_post(), 2),
        "rz_drum": (drum(), 2),
        "rz_top_cap": (top_cap(), 1),
        "rz_top_cap_mirror": (top_cap().mirror((1, 0, 0)), 1),
        "rz_bottom_cap": (bottom_cap(), 2),
    }


# ======================= loads =======================
def analysis(mass_g):
    """Per carriage, for typical and maximum payload at full extension."""
    g = 9.81
    printed = (mass_g["rz_carriage"] + mass_g["rz_pinion"] + mass_g["rz_spring_post"] + mass_g["rz_drum"]) / 1000
    hardware = 4 * 0.014 + 4 * 0.006 + 0.055 + 0.040 + 0.030      # wheels, spacers, servo, spring coil, bolts + cables
    moving = ARM_KG + printed + hardware
    spring_kgf = round((moving + PAYLOAD_TYP / 2) * 4) / 4         # one spring, nearest 0.25 kgf
    r = R_P / 1000
    out = dict(moving_kg=moving, spring_kgf=spring_kgf, spring_N=spring_kgf * g)
    for name, mp in (("typ", PAYLOAD_TYP), ("max", PAYLOAD_MAX)):
        Fz = (moving + mp) * g
        # worst moment on the carriage: the arm's weight and the payload as far out as they reach
        M = g * (ARM_KG * ARM_COM_LEVER + mp * ARM_REACH)
        z_servo = abs(Fz - out["spring_N"]) * r + 0.3 * g * r     # + ~0.3 kgf rolling/rack friction
        wheel_out = M / (2 * WHEEL_Z / 1000) / 2                    # moment about x: top pair pulled out, bottom pushed in
        wheel_side = M / (2 * WHEEL_Z / 1000) / 2                   # moment about y (forward reach): in-plane couple
        wheel = math.hypot(wheel_out, wheel_side)
        cant = (EXT_Z[1] - (CLAMP_Z[-1] + CLAMP_H / 2))             # extrusion above the top clamp (mm)
        defl = M * 1000 * cant ** 2 / (2 * E_ALU * I_2040[0])       # mm, end moment on a cantilever
        tilt = M * 1000 * cant / (E_ALU * I_2040[0])                # rad
        sigma_ext = M * 1000 * EXT_D / 2 / I_2040[0]
        insert = M / 0.060 / 2                                      # pull on the two inserts on the tension side
        plate_sigma = M * 1000 / (2 * PLATE_HW * PLATE_T ** 2 / 6)
        clamp_hold = len(CLAMP_Z) * 2 * CLAMP_PRELOAD * 2 * CLAMP_MU   # 3 clamps, 2 bolts, 2 contact faces
        Y = 0.309
        out[name] = dict(payload=mp, Fz=Fz, M=M, z_servo=z_servo, z_servo_nospring=Fz * r + 0.3 * g * r,
                         wheel=wheel, defl=defl, tip=tilt * (ARM_REACH * 1000), sigma_ext=sigma_ext, insert=insert,
                         plate_sigma=plate_sigma, clamp_sf=clamp_hold / Fz, insert_sf=INSERT_PULL / insert,
                         wheel_sf=WHEEL_LOAD_OK / wheel,
                         tooth_sigma=(z_servo / r) / (FACE * MODULE * Y), tooth_stall=(SERVO_STALL / r) / (FACE * MODULE * Y))
    out["speed"] = SERVO_RPM / 60 * 2 * math.pi * r
    out["turns"] = TRAVEL / (2 * math.pi * R_P)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--twin", help="write meshes placed in the robot frame for the digital twin")
    args = ap.parse_args()

    parts = build_parts()
    rows, mass, problems = [], {}, []
    for name, (man, qty) in parts.items():
        tm = lay_flat(to_trimesh(man), PRINT_DOWN[name])
        tm.export(os.path.join(HERE, name + ".stl"))
        e = tm.extents
        steep, span = overhangs(tm)
        vol = tm.volume / 1000
        mass[name] = vol * DENSITY * (INFILL + (1 - INFILL) * min(1.0, 12 * tm.area / 1000 / max(vol, 1e-6) * 0.08))
        fits = ((e[0] <= BED[0] and e[1] <= BED[1]) or (e[0] <= BED[1] and e[1] <= BED[0])) and e[2] <= BED[2]
        rows.append((name, qty, e, vol, mass[name], tm.is_watertight, steep, span, fits))
        if not tm.is_watertight:
            problems.append(f"{name} is not watertight")
        if steep > 1.0:
            problems.append(f"{name}: {steep:.0f} mm² steeper than {OVERHANG}°")
        if span > 10.0:
            problems.append(f"{name}: a {span:.1f} mm bridge")
        if not fits:
            problems.append(f"{name} does not fit the {BED[0]:.0f} × {BED[1]:.0f} bed")
    for name in ("rz_carriage", "rz_top_cap"):
        mass[name + "_mirror"] = mass[name]

    A = analysis(mass)
    lines = ["# Shoulder Z axes: rack and pinion on V-slot (one per arm)", "",
             f"Carriage centre {Z_C_MIN:.0f} → {Z_C_MAX:.0f} mm above the floor ({TRAVEL:.0f} mm); the SO-101's shoulder "
             f"(joint 1) rides {ARM_PAN[1]:.0f} mm above it, so it travels {Z_C_MIN + ARM_PAN[1]:.0f} → "
             f"{Z_C_MAX + ARM_PAN[1]:.0f} mm.", "",
             "## Printed parts", "",
             "| Part | Qty | Size (mm) | ≈ Mass | Watertight | Overhang > 45° | Longest bridge |", "|---|---|---|---|---|---|---|"]
    for name, qty, e, vol, ms, wt, steep, span, fits in rows:
        lines.append(f"| `{name}.stl` | {qty} | {e[0]:.0f} × {e[1]:.0f} × {e[2]:.0f} | {ms:.0f} g | "
                     f"{'yes' if wt else 'NO'} | {steep:.0f} mm² | {span:.1f} mm |")
    t, mx = A["typ"], A["max"]
    lines += ["", "## Loads (per arm)", "",
              f"Moving mass ≈ {A['moving_kg']:.2f} kg (SO-101 {ARM_KG} kg, carriage, wheels, servo, spring). "
              f"Worst moment on the carriage = arm weight at {ARM_COM_LEVER * 1000:.0f} mm + payload at "
              f"{ARM_REACH * 1000:.0f} mm (full extension). The arm's own joints are checked in the twin "
              f"(`variants/twin`).", "",
              "| | typical, {:.1f} kg | maximum, {:.1f} kg | limit |".format(PAYLOAD_TYP, PAYLOAD_MAX), "|---|---|---|---|",
              f"| Moment on the carriage | {t['M']:.2f} N·m | {mx['M']:.2f} N·m | |",
              f"| Z servo torque with the spring | {t['z_servo']:.3f} N·m | {mx['z_servo']:.3f} N·m | {SERVO_STALL} N·m stall |",
              f"| Z servo torque without the spring | {t['z_servo_nospring']:.3f} N·m | {mx['z_servo_nospring']:.3f} N·m | |",
              f"| Load per V-wheel | {t['wheel']:.1f} N | {mx['wheel']:.1f} N | {WHEEL_LOAD_OK:.0f} N (SF {mx['wheel_sf']:.1f}) |",
              f"| Extrusion stress above the top clamp | {t['sigma_ext']:.1f} MPa | {mx['sigma_ext']:.1f} MPa | ~150 MPa (6063-T5) |",
              f"| Extrusion tip deflection (carriage at the top) | {t['defl']:.3f} mm | {mx['defl']:.3f} mm | |",
              f"| … seen at the gripper | {t['tip']:.2f} mm | {mx['tip']:.2f} mm | |",
              f"| Pull on an arm insert | {t['insert']:.0f} N | {mx['insert']:.0f} N | {INSERT_PULL:.0f} N (SF {mx['insert_sf']:.0f}) |",
              f"| Carriage plate bending | {t['plate_sigma']:.1f} MPa | {mx['plate_sigma']:.1f} MPa | {PRINT_STRENGTH:.0f} MPa |",
              f"| Clamps vs sliding down the posts | SF {t['clamp_sf']:.0f} | SF {mx['clamp_sf']:.0f} | |",
              f"| Rack tooth bending (Lewis) | {t['tooth_sigma']:.1f} MPa | {mx['tooth_sigma']:.1f} MPa | "
              f"{PRINT_STRENGTH:.0f} MPa ({mx['tooth_stall']:.0f} at servo stall) |", "",
              f"- Constant-force spring: **{A['spring_kgf']:.2f} kgf**, 10 mm wide, ≥ {TRAVEL + 60:.0f} mm extension "
              f"(balances the carriage and arm with {PAYLOAD_TYP / 2:.1f} kg).",
              f"- Pinion module {MODULE:g}, {PINION_Z} teeth: {A['turns']:.2f} turns over the travel (STS3215 in velocity mode, turns counted by the controller); "
              f"{A['speed'] * 1000:.0f} mm/s at {SERVO_RPM:g} rpm.",
              "", "## Hardware (both arms)", "", "| Item | Qty |", "|---|---|",
              "| 2040 V-slot extrusion, 700 mm | 2 |",
              "| Delrin solid V-wheel kit (wheel + 2x 625ZZ) | 8 |",
              "| Eccentric spacer 6 mm + 10 mm aluminium spacer | 4 + 8 |",
              "| M5 × 35 button head + nyloc nut (wheels) | 8 |",
              "| STS3215 servo, 7.4 V (19.5 kg·cm), velocity mode, 3-pin bus cable | 2 |",
              f"| Constant-force spring {A['spring_kgf']:.2f} kgf × 10 mm, ≥ {TRAVEL + 60:.0f} mm | 2 |",
              f"| M5 × 50 + nyloc nut (post clamps) | {4 * len(CLAMP_Z)} |",
              f"| M5 × 12 button head + drop-in T-nut (clamps → extrusion {4 * len(CLAMP_Z)}, racks {2 * N_RACK * 4}) | {4 * len(CLAMP_Z) + 8 * N_RACK} |",
              "| M5 × 20 (caps into the extrusion's tapped ends) | 8 |",
              "| M4 heat-set insert (SO-101 base) + M4 × 12 | 8 |",
              "| M3 heat-set insert + M3 × 8 (spring post) | 4 |",
              "| M4 × 25 (spring drum axle) | 2 |",
              "| M3 × 8 (pinion to horn) + M3 × 6 (spring strip end) | 8 + 2 |",
              "| M2 × 6 (servo into its wall) | 8 |",
              "| Zip ties 3 × 150 mm | 10 |",
              "", "## Checks", ""]
    lines += [f"- **{p}**" for p in problems] or ["- All parts are watertight, fit the bed and print without supports."]
    report = "\n".join(lines) + "\n"
    with open(os.path.join(HERE, "report.md"), "w") as f:
        f.write(report)
    print(report)
    if args.twin:
        export_twin(args.twin, A)
    return 1 if problems else 0


# ======================= twin export =======================
def pinion_phase(z_axis):
    """pinion rotation (about +x) that puts a tooth gap on the rack tooth facing it"""
    n = round((z_axis - RACK_Z0) / P - 0.5)
    tooth_z = RACK_Z0 + (n + 0.5) * P
    gap = math.pi - math.asin((tooth_z - z_axis) / R_P)
    return (gap - math.pi / PINION_Z) % (2 * math.pi / PINION_Z)


def place(tm, end):
    """end frame -> robot frame. The right end is the mirror image of the left (y -> -y)."""
    t = tm.copy()
    v = t.vertices
    if end == "left":
        t.vertices = np.column_stack([v[:, 0], POST_Y + v[:, 1], v[:, 2]])
    else:
        t.vertices = np.column_stack([v[:, 0], -(POST_Y + v[:, 1]), v[:, 2]])
        t.faces = t.faces[:, ::-1]
    return t


def export_twin(out, A):
    os.makedirs(out, exist_ok=True)
    for old in os.listdir(out):
        if old.endswith(".stl"):
            os.remove(os.path.join(out, old))
    z_c0 = Z_C_MIN
    cat = trimesh.util.concatenate
    T = lambda man, dz=0.0: to_trimesh(man).apply_translation([0, 0, dz])   # noqa: E731
    both = lambda tm: cat([place(tm, "left"), place(tm, "right")])          # noqa: E731

    for name, tm in (("rz_clamps_front", cat([T(clamp_front(), z) for z in CLAMP_Z])),
                     ("rz_clamps_back", cat([T(clamp_back(), z) for z in CLAMP_Z])),
                     ("rz_racks", cat([T(rack_segment(i)) for i in range(N_RACK)])),
                     ("rz_top_caps", T(top_cap())), ("rz_bottom_caps", T(bottom_cap()))):
        both(tm).export(os.path.join(out, name + ".stl"))
    both(T(extrusion())).export(os.path.join(out, "rz_extrusion.stl"))

    wheels, spacers = [], []
    for sx in (-1, 1):
        for sz in (-1, 1):
            w = to_trimesh(wheel())
            w.apply_transform(trimesh.transformations.rotation_matrix(-math.pi / 2, [1, 0, 0]))   # axis z -> y
            w.apply_translation([sx * WHEEL_X, WHEEL_Y, sz * WHEEL_Z])
            wheels.append(w)
            s = to_trimesh(wheel_spacer())
            s.apply_transform(trimesh.transformations.rotation_matrix(-math.pi / 2, [1, 0, 0]))
            s.apply_translation([sx * WHEEL_X, WHEEL_Y + WHEEL_W / 2, sz * WHEEL_Z])
            spacers.append(s)
    printed_c = cat([to_trimesh(carriage()), to_trimesh(spring_post()),
                     to_trimesh(drum()).apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2, [1, 0, 0]))
                     .apply_translation([SPRING_POST[0], PLATE_Y0 - 4.0, SPRING_POST[1]])])
    coil = to_trimesh(cyl_y(SPRING_COIL_D, PLATE_Y0 - 4.0 - SPRING_W, PLATE_Y0 - 4.0 - 0.5, SPRING_POST[0], SPRING_POST[1], 48)
                      - cyl_y(SPRING_COIL_D - 8, PLATE_Y0 - 30, PLATE_Y0, SPRING_POST[0], SPRING_POST[1], 48))
    info = {"units": "mm", "frame": "robot: origin on the floor under the cart centre, x forward, y left, z up",
            "travel": TRAVEL, "carriage_z": [Z_C_MIN, Z_C_MAX], "pinion_radius": R_P, "pinion_phase": pinion_phase(z_c0 + PINION_ZC),
            "moving_kg": A["moving_kg"], "spring_force_N": A["spring_N"], "servo_stall_Nm": SERVO_STALL,
            "servo_speed_mm_s": A["speed"] * 1000, "ends": {}}
    for end, sgn in (("left", 1), ("right", -1)):
        for name, tm in (("printed", printed_c), ("hardware", cat(wheels + spacers + [coil])), ("servo", servo_mesh())):
            m = tm.copy()
            m.apply_translation([0, 0, z_c0])
            place(m, end).export(os.path.join(out, f"rz_carriage_{name}_{end}.stl"))
        info["ends"][end] = {
            "pinion_axis": [PINION_X, sgn * (POST_Y + PINION_Y), z_c0 + PINION_ZC],
            # SO-101 mount: base bottom on the plate's outer face, base up = outward, base forward = +x
            "arm_pan_on_plate": [ARM_PAN[0], sgn * (POST_Y + PLATE_Y1), z_c0 + ARM_PAN[1]],
            "arm_up": [0.0, float(sgn), 0.0],
            "spring_strip": {"x": SPRING_STRIP_X, "y": sgn * (POST_Y + PLATE_Y0 - 9.5), "top": EXT_Z[1] - 4.0,
                             "carriage_dz": SPRING_POST[1]},
            "cable": {"carriage": [-67.5, sgn * (POST_Y + PLATE_Y1), -90.0],
                      "anchor": [-CLAMP_HW + 3.5, sgn * (POST_Y + CLAMP_FRONT[1]), CLAMP_Z[1]]},
        }
    to_trimesh(pinion()).export(os.path.join(out, "rz_pinion.stl"))
    with open(os.path.join(out, "rack_z.json"), "w") as f:
        json.dump(info, f, indent=2)
    print(f"twin meshes -> {out}")


if __name__ == "__main__":
    sys.exit(main())
