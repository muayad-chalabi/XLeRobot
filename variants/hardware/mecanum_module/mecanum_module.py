#!/usr/bin/env python3
"""
Mecanum drive module for XLeRobot Max: a 100 mm mecanum wheel on a 7.4 V STS3215, carried by a
printed L-bracket that bolts under the RÅSKOG bottom tray at its stock height (nothing drilled).
Four of them, in an X layout, replace LeKiwi; the cart's casters come off.

The wheel sits on the servo horn through upstream's coupling (hardware/mecanum/
mecanum_wheel_motor_coupling.stl, Ø60 x 12.85 mm), as in upstream's xlerobot_mecanum. The bracket
sizes the gap so that the tray underside is exactly where the stock cart has it (133.5 mm above the
floor with the casters removed and a 100 mm wheel).

Parts (each prints flat, no supports):
  mm_bracket.stl      servo plate + top plate + gussets, one piece (print on the servo plate's outer face)
  mm_shelf_clamp.stl  plate on top of the tray floor that spreads the clamp load (4x M3 through the grid)
Twin meshes (written by `--twin DIR`): mm_bracket, mm_servo, mm_wheel_l / mm_wheel_r (roller hand).

Module frame: X = axle (servo inboard at -X, wheel outboard at +X), Y = driving direction, Z = up,
origin = wheel centre; the floor is at Z = -WHEEL_D / 2.

Run:  python3 mecanum_module.py [--twin DIR]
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
sys.path.insert(0, os.path.join(HERE, "..", "wheel_module"))
import wheel_module as wm  # noqa: E402  (servo dimensions and geometry helpers)

ROOT = os.path.dirname(os.path.dirname(HERE))
SERVO_STL = os.path.join(ROOT, "teleop", "so101", "assets", "sts3215_03a_v1.stl")

# ======================= parameters =======================
WHEEL_D, WHEEL_W = 100.0, 50.0     # mecanum wheel (the common 100 mm / 4" size), width
N_ROLLERS = 9
COUPLING_T = 12.85                 # upstream coupling, horn face -> wheel hub face
SHELF_ABOVE_FLOOR = 133.5          # RÅSKOG bottom tray underside, stock, casters removed
PLATE_T, TOP_T = 6.0, 6.0
LY = 45.0                          # half length of the plates along the driving direction
BOT_Z = -22.0                      # bottom edge of the servo plate (28 mm above the floor)
TOP_INBOARD = 34.0                 # top plate reaches this far inboard of the servo plate
GUSSET_T = 5.0
GRID = 15.0                        # RÅSKOG tray hole grid
CLAMP_T = 3.0
POCKET_CLR, POCKET_WALL, POCKET_H = 0.25, 3.0, 12.0
SEG = 96

# ======================= derived layout =======================
R = WHEEL_D / 2
X_WHEEL_IN = -WHEEL_W / 2                       # wheel hub inner face
X_HORN = X_WHEEL_IN - COUPLING_T                # servo horn face
X_SP_IN = X_HORN - (wm.SV_HORN_Z - wm.SV_BOT_Z)  # servo plate inner face = servo back face
X_SP_OUT = X_SP_IN - PLATE_T
Z_SHELF = SHELF_ABOVE_FLOOR - R                 # tray underside above the axle
Z_TOP = Z_SHELF - TOP_T                         # underside of the top plate
X_TOP = (X_SP_OUT - TOP_INBOARD, X_HORN - 4.0)  # top plate extent (stays clear of the coupling)


def plate():
    """servo plate in the YZ plane: servo pocket around the case, M2 holes, cable windows"""
    outline = [(-LY, Z_TOP), (-LY, Z_TOP - 18), (-26, BOT_Z + 8), (-18, BOT_Z), (18, BOT_Z), (26, BOT_Z + 8),
               (LY, Z_TOP - 18), (LY, Z_TOP)]
    p = wm.yz_prism(outline, X_SP_OUT, X_SP_IN)
    # pocket wall: a rim around the servo case on the inner face (locates it, takes the torque)
    cx0, cx1 = -wm.SV_L / 2 - POCKET_CLR, wm.SV_L / 2 + POCKET_CLR
    cy = wm.SV_W / 2 + POCKET_CLR
    corners = [wm.sv2world(x, y) for x, y in ((cx0 - POCKET_WALL, -cy - POCKET_WALL), (cx1 + POCKET_WALL, cy + POCKET_WALL))]
    (ya, za), (yb, zb) = corners
    rim = wm.box(X_SP_IN, X_SP_IN + POCKET_H, min(ya, yb), max(ya, yb), min(za, zb), max(za, zb))
    (ya, za), (yb, zb) = wm.sv2world(cx0, -cy), wm.sv2world(cx1, cy)
    rim = rim - wm.box(X_SP_IN - 1, X_SP_IN + POCKET_H + 1, min(ya, yb), max(ya, yb), min(za, zb), max(za, zb))
    p = p + rim
    cuts = []
    for sx, sy in wm.SV_M2:
        y, z = wm.sv2world(sx, sy)
        cuts.append(wm.xcyl(2.4, X_SP_OUT - 1, X_SP_IN + 1, y, z, 24))
        cuts.append(wm.xcyl(wm.SV_M2_HEAD[0], X_SP_OUT - 1, X_SP_OUT + wm.SV_M2_HEAD[1], y, z, 24))
    for x0, x1, hw in wm.SV_BACK_WIN:
        (ya, za), (yb, zb) = wm.sv2world(x0, -hw), wm.sv2world(x1, hw)
        cuts.append(wm.box(X_SP_OUT - 1, X_SP_IN + 1, min(ya, yb), max(ya, yb), min(za, zb), max(za, zb)))
    return p - wm.union(cuts)


def shelf_holes():
    """M3 positions on the tray's 15 mm grid, in module (x, y)"""
    xs = [X_TOP[0] + 8, X_TOP[0] + 8 + 2 * GRID]
    return [(x, y) for x in xs for y in (-2 * GRID, 2 * GRID)]


def top_plate():
    t = wm.box(X_TOP[0], X_TOP[1], -LY, LY, Z_TOP, Z_SHELF)
    for x, y in shelf_holes():
        t = t - wm.zcyl(wm.SHELF_SCREW_D, Z_TOP - 1, Z_SHELF + 1, x, y) - wm.hexz(wm.M3_NUT_FLATS, Z_TOP - 1, Z_TOP + wm.M3_NUT_DEPTH, x, y)
    return t


def gussets():
    """two triangles on the inboard side tie the servo plate to the top plate"""
    out = []
    for y in (-LY + GUSSET_T / 2 + 4, LY - GUSSET_T / 2 - 4):
        tri = [(X_SP_OUT, Z_TOP), (X_TOP[0] + 2, Z_TOP), (X_SP_OUT, Z_TOP - 34)]
        out.append(wm.xz_prism(tri, y - GUSSET_T / 2, y + GUSSET_T / 2))
    return wm.union(out)


def bracket():
    return wm.union([plate(), top_plate(), gussets()])


def shelf_clamp():
    t = wm.box(X_TOP[0], X_TOP[1], -LY, LY, 0, CLAMP_T)
    for x, y in shelf_holes():
        t = t - wm.zcyl(wm.SHELF_SCREW_D, -1, CLAMP_T + 1, x, y)
    return t


def wheel(hand):
    """mecanum wheel for the twin: hub + N rollers at ±45° (hand = +1 / -1); X = axle"""
    hub = wm.xcyl(WHEEL_D * 0.62, -WHEEL_W / 2, WHEEL_W / 2, seg=48) + wm.xcyl(64, X_HORN, X_WHEEL_IN, seg=48)
    rollers = []
    rr, rl = WHEEL_D * 0.11, WHEEL_W * 1.25
    for i in range(N_ROLLERS):
        a = 2 * math.pi * i / N_ROLLERS
        r = m3d.Manifold.cylinder(rl, rr, rr, 16, True).scale((1, 1, 1))
        r = r.rotate((hand * 45.0, 0, 0))                  # tilt in the tangent plane
        r = r.rotate((0, 90, 0))                           # roughly along the axle
        r = r.translate((0, 0, R - rr)).rotate((math.degrees(a), 0, 0))
        rollers.append(r)
    return hub + wm.union(rollers)


def servo_mesh():
    """STS3215 in the module frame: shaft on the axle pointing +X, case body up"""
    t = trimesh.load(SERVO_STL)
    t.apply_scale(1000.0)
    v = t.vertices                     # servo frame: shaft +z, body along x, shaft at x = SV_SHAFT_X
    out = np.column_stack([X_HORN + (v[:, 2] - wm.SV_HORN_Z), v[:, 1], wm.SV_SHAFT_X - v[:, 0]])
    return trimesh.Trimesh(out, t.faces[:, ::-1], process=False)


def export_twin(out):
    os.makedirs(out, exist_ok=True)
    wm.to_trimesh(bracket()).export(os.path.join(out, "mm_bracket.stl"))
    servo_mesh().export(os.path.join(out, "mm_servo.stl"))
    for name, hand in (("mm_wheel_l", 1), ("mm_wheel_r", -1)):
        wm.to_trimesh(wheel(hand)).export(os.path.join(out, name + ".stl"))
    info = {"units": "mm", "frame": "X = axle (servo inboard at -X), Y = driving direction, Z = up, origin = wheel centre",
            "wheel_radius": R, "wheel_width": WHEEL_W, "shelf_underside_above_floor": SHELF_ABOVE_FLOOR,
            "x_extent": [X_SP_OUT - TOP_INBOARD, WHEEL_W / 2], "y_extent": [-LY, LY], "bottom_z": BOT_Z}
    with open(os.path.join(out, "mecanum_module.json"), "w") as f:
        json.dump(info, f, indent=2)
    print(f"twin meshes -> {out}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--twin", help="also write the twin meshes to this directory")
    args = ap.parse_args()
    problems = []
    for name, man, down in (("mm_bracket", bracket(), [-1, 0, 0]), ("mm_shelf_clamp", shelf_clamp(), [0, 0, -1])):
        tm = wm.to_trimesh(man)
        if not tm.is_watertight:
            problems.append(f"{name} is not watertight")
        flat = wm.lay_flat(tm, down)
        ext = flat.bounds[1] - flat.bounds[0]
        if max(ext[:2]) > 220 or ext[2] > 250:
            problems.append(f"{name} does not fit a 220 x 220 bed: {np.round(ext, 1)}")
        flat.export(os.path.join(HERE, name + ".stl"))
        print(f"{name:15s} {len(tm.faces):6d} faces, {tm.volume / 1000:6.1f} cm³, print {np.round(ext, 1).tolist()} mm")
    print(f"axle {R:.1f} mm above the floor; tray underside {Z_SHELF:.1f} mm above the axle "
          f"({SHELF_ABOVE_FLOOR} mm, stock); servo plate {X_SP_OUT:.1f}..{X_SP_IN:.1f} mm, horn at {X_HORN:.1f} mm")
    if args.twin:
        export_twin(args.twin)
    for p in problems:
        print("PROBLEM:", p)
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
