#!/usr/bin/env python3
"""
Drive-wheel module for XLeRobot on an IKEA RASKOG cart: a filament-spool wheel driven
by an STS3215 servo on one side and carried by a 30x37x4 bearing on the other.
The fork bolts under a RASKOG shelf through its hole grid (15 mm square grid + centers).
Raise or lower the shelf until the wheels touch the floor.

Parts (each prints flat, no supports):
  wm_servo_plate.stl    - side plate with STS3215 pocket (4x M2 into the servo's back face)
  wm_bearing_plate.stl  - side plate with fixed stub that carries the bearing's inner race
  wm_top_plate.stl      - bridge that ties both plates together and bolts under the shelf
  wm_shelf_clamp.stl    - optional plate that goes on top of the shelf to spread the clamp load
  wm_horn_spacer.stl    - 2.5 mm spacer between the horn and the spool servo hub
  (+ spool_servo_hub / spool_expander_wedge / spool_bearing_hub from spool_hub.py)

World frame (assembly): X = axle (servo side at -X), Y = driving direction, Z = up,
origin = wheel center.  Ground is at Z = -WHEEL_D/2.

Run:  python3 wheel_module.py
"""
import math
import os
import numpy as np
import manifold3d as m3d
import trimesh

import spool_hub as hub

# ======================= parameters =======================
WHEEL_D = 200.0           # spool flange (= wheel) diameter
SPOOL_W = 75.0          # measured: outside of both spool flanges
TOP_CLEAR = 5.0           # gap between wheel top and the fork

PLATE_T = 6.0             # side plate thickness
FL_W, FL_T = 18.0, 6.0    # top flange on the side plates: width (inward), thickness
LY = 65.0                 # half length of plates along the driving direction
BOT_Z = -30.0             # bottom edge of the side plates (below axle)
GUSSET_T, GUSSET_H = 5.0, 26.0

TOP_T = 6.0               # top plate thickness
GRID = 15.0               # RASKOG shelf hole grid pitch (square grid + centers, i.e. 10.6 mm diagonal)
SHELF_SCREW_D = 3.4       # M3
SHELF_YS = (-45.0, 0.0, 45.0)
CLAMP_T = 3.0

M3_D, M3_NUT_FLATS, M3_NUT_DEPTH = 3.4, 5.75, 2.8
FL_BOLT_YS = (-50.0, 0.0, 50.0)

# STS3215 (from TheRobotStudio SO-ARM100 sts3215_03a model, servo frame: shaft = +z, body along x)
SV_L, SV_W = 45.4, 24.8   # case footprint
SV_SHAFT_X = 12.5         # shaft offset from case center along the long side
SV_BOT_Z = -15.9          # flat back face of the case
SV_HORN_Z = 18.7          # horn face
SV_M2 = [(4.2, 10.25), (4.2, -10.25), (-20.3, 10.25), (-20.3, -10.25)]   # M2 holes in back face
SV_BACK_REC = (-18.5, 23.0, 10.3, 2.4)   # shallow recess for the back cover: x from, x to, half width, depth
SV_BACK_WIN = [(-4.3, 1.8, 9.8),          # through windows: connector pins / cable plugs
               (9.0, 16.0, 3.6)]          # center boss under the shaft
SV_M2_HEAD = (4.4, 1.6)                   # M2 head recess on the outside: diameter, depth
POCKET_CLR, POCKET_WALL, POCKET_H = 0.25, 3.0, 14.0
HORN_SPACER_T = 2.5

# bearing stub
STUB_D = 29.90            # slip fit in the 30 mm inner race, ribs make it snug
STUB_RIB_D = 30.15
STUB_L = 3.6              # bearing is 4 wide
SHOULDER_D, SHOULDER_T = 33.0, 1.5    # only touches the inner race
AX_GAP = 0.3              # axial play between shoulder and bearing
STUB_BORE = 18.0

SEG = 128

# ======================= derived layout =======================
R = WHEEL_D / 2
X_HUB_S = -(SPOOL_W / 2 + hub.FLANGE_T)          # servo hub outer face
X_HORN = X_HUB_S - HORN_SPACER_T                 # servo horn face
X_SP_IN = X_HORN - (SV_HORN_Z - SV_BOT_Z)        # servo plate inner face (= servo back face)
X_SP_OUT = X_SP_IN - PLATE_T
X_BRG = SPOOL_W / 2 + hub.FLANGE_T + hub.BRG_PROUD   # bearing outer face
X_SHOULDER = X_BRG + AX_GAP
X_BP_IN = X_SHOULDER + SHOULDER_T
X_BP_OUT = X_BP_IN + PLATE_T
Z_FL = R + TOP_CLEAR                  # flange underside
Z_TOP = Z_FL + FL_T                   # top of side plates = underside of top plate
Z_SHELF = Z_TOP + TOP_T               # underside of the shelf


def sv2world(sx, sy):
    """servo case (x, y) -> world (y, z) on the plate (servo body points up)."""
    return sy, SV_SHAFT_X - sx


# ======================= helpers =======================
_YZX = [[0, 0, 1, 0], [1, 0, 0, 0], [0, 1, 0, 0]]     # (u,v,w) -> (x=w, y=u, z=v)
_XZY = [[1, 0, 0, 0], [0, 0, -1, 0], [0, 1, 0, 0]]    # (u,v,w) -> (x=u, y=-w, z=v)


def yz_prism(pts, x0, x1):
    return m3d.CrossSection([pts]).extrude(x1 - x0).transform(_YZX).translate((x0, 0, 0))


def xz_prism(pts, y0, y1):
    """polygon in (x, z), spanning y0..y1"""
    return m3d.CrossSection([pts]).extrude(y1 - y0).transform(_XZY).translate((0, y1, 0))


def xcyl(d, x0, x1, y=0.0, z=0.0, seg=SEG):
    return m3d.Manifold.cylinder(x1 - x0, d / 2, d / 2, seg).transform(_YZX).translate((x0, y, z))


def zcyl(d, z0, z1, x=0.0, y=0.0, seg=48):
    return m3d.Manifold.cylinder(z1 - z0, d / 2, d / 2, seg).translate((x, y, z0))


def box(x0, x1, y0, y1, z0, z1):
    return m3d.Manifold.cube((x1 - x0, y1 - y0, z1 - z0)).translate((x0, y0, z0))


def hexz(flats, z0, z1, x, y):
    r = flats / 2 / math.cos(math.pi / 6)
    pts = [(r * math.cos(math.pi / 3 * i), r * math.sin(math.pi / 3 * i)) for i in range(6)]
    return m3d.CrossSection([pts]).extrude(z1 - z0).translate((x, y, z0))


def union(parts):
    return m3d.Manifold.batch_boolean(parts, m3d.OpType.Add)


def plate_outline():
    """Side plate silhouette in (y, z): wide at the top for the bolted joint, narrow at the axle."""
    return [(-LY, Z_TOP), (-LY, Z_FL - 22), (-34, BOT_Z + 12), (-22, BOT_Z),
            (22, BOT_Z), (34, BOT_Z + 12), (LY, Z_FL - 22), (LY, Z_TOP)]


def flange_and_gussets(x_in, direction):
    """Top flange + end gussets on the inner face of a side plate. direction = +1 (toward +x) or -1."""
    xa, xb = sorted((x_in, x_in + direction * FL_W))
    parts = [box(xa, xb, -LY, LY, Z_FL, Z_TOP)]
    tri = [(x_in, Z_FL - GUSSET_H), (x_in + direction * FL_W, Z_FL + 0.01), (x_in, Z_FL + 0.01)]
    if direction < 0:
        tri = tri[::-1]
    for y0 in (-LY, LY - GUSSET_T):
        parts.append(xz_prism(tri, y0, y0 + GUSSET_T))
    holes = [zcyl(M3_D, Z_FL - 1, Z_TOP + 1, (xa + xb) / 2, y) for y in FL_BOLT_YS]
    return union(parts), union(holes)


# ======================= parts =======================
def servo_plate():
    body = yz_prism(plate_outline(), X_SP_OUT, X_SP_IN)
    fl, fl_holes = flange_and_gussets(X_SP_IN, +1)
    body += fl

    # pocket that grips the servo case
    y_in, z_lo, z_hi = SV_W / 2 + POCKET_CLR, SV_SHAFT_X - SV_L / 2 - POCKET_CLR, SV_SHAFT_X + SV_L / 2 + POCKET_CLR
    w = POCKET_WALL
    outer = [(-y_in - w, z_lo - w), (y_in + w, z_lo - w), (y_in + w, z_hi + w), (-y_in - w, z_hi + w)]
    inner = [(-y_in, z_lo), (y_in, z_lo), (y_in, z_hi), (-y_in, z_hi)]
    body += yz_prism(outer, X_SP_IN - 0.01, X_SP_IN + POCKET_H) - yz_prism(inner, X_SP_IN - 1, X_SP_IN + POCKET_H + 1)

    cuts = [fl_holes]
    # back cover sits in a shallow recess, so the M2 holes stay full circles below it
    def sv_rect(x0, x1, hw, xa, xb):
        (_, za), (_, zb) = sv2world(x0, 0), sv2world(x1, 0)
        return yz_prism([(-hw, zb), (hw, zb), (hw, za), (-hw, za)], xa, xb)
    x0, x1, hw, dep = SV_BACK_REC
    cuts.append(sv_rect(x0, x1, hw, X_SP_IN - dep, X_SP_IN + 1))
    for x0, x1, hw in SV_BACK_WIN:
        cuts.append(sv_rect(x0, x1, hw, X_SP_OUT - 1, X_SP_IN + 1))
    # M2 screws into the servo back face, heads recessed on the outside
    hd, hdep = SV_M2_HEAD
    for sx, sy in SV_M2:
        y, z = sv2world(sx, sy)
        cuts.append(xcyl(2.4, X_SP_OUT - 1, X_SP_IN + 1, y, z, 24))
        cuts.append(xcyl(hd, X_SP_OUT - 1, X_SP_OUT + hdep, y, z, 32))
    return body - union(cuts)


def bearing_plate():
    body = yz_prism(plate_outline(), X_BP_IN, X_BP_OUT)
    fl, fl_holes = flange_and_gussets(X_BP_IN, -1)
    body += fl
    # shoulder + stub (with a 45 deg lead-in) + crush ribs
    body += xcyl(SHOULDER_D, X_SHOULDER, X_BP_IN + 0.01)
    stub_prof = [(STUB_BORE / 2, -0.5), (STUB_D / 2, -0.5), (STUB_D / 2, STUB_L - 0.6),
                 (STUB_D / 2 - 0.6, STUB_L), (STUB_BORE / 2, STUB_L)]             # lead-in at the tip
    stub = m3d.CrossSection([stub_prof]).revolve(SEG).mirror((0, 0, 1)).transform(_YZX)  # points to -x
    body += stub.translate((X_SHOULDER, 0, 0))
    rib_r = 0.5
    for i in range(8):
        a = 2 * math.pi * i / 8
        rc = STUB_RIB_D / 2 - rib_r
        body += xcyl(2 * rib_r, X_SHOULDER - STUB_L + 1.0, X_SHOULDER + 0.01,
                     rc * math.cos(a), rc * math.sin(a), 20)
    cuts = [fl_holes, xcyl(STUB_BORE, X_SHOULDER - STUB_L - 1, X_BP_OUT + 1)]
    return body - union(cuts)


def shelf_screw_xy():
    """Shelf screws on the RASKOG grid, kept clear of the flange nuts."""
    lo, hi = X_SP_IN + FL_W + 6, X_BP_IN - FL_W - 6
    xs = [GRID * k for k in range(math.ceil(lo / GRID), math.floor(hi / GRID) + 1)]
    xs = xs[::2] if len(xs) > 3 else xs
    return [(x, y) for x in xs for y in SHELF_YS]


def top_plate():
    x0, x1 = X_SP_OUT, X_BP_OUT
    body = box(x0, x1, -LY, LY, Z_TOP, Z_SHELF)
    cuts = []
    # flange bolts: heads under the flanges, nuts trapped in the top face (held by the shelf)
    for xc in (X_SP_IN + FL_W / 2, X_BP_IN - FL_W / 2):
        for y in FL_BOLT_YS:
            cuts.append(zcyl(M3_D, Z_TOP - 1, Z_SHELF + 1, xc, y))
            cuts.append(hexz(M3_NUT_FLATS, Z_SHELF - M3_NUT_DEPTH, Z_SHELF + 1, xc, y))
    # shelf screws: from above through clamp + shelf, nuts trapped in the underside
    for x, y in shelf_screw_xy():
        cuts.append(zcyl(SHELF_SCREW_D, Z_TOP - 1, Z_SHELF + 1, x, y))
        cuts.append(hexz(M3_NUT_FLATS, Z_TOP - 1, Z_TOP + M3_NUT_DEPTH, x, y))
    # lighten the middle (between the screw rows), it only spans air above the wheel
    xs = sorted({x for x, _ in shelf_screw_xy()})
    if len(xs) >= 2:
        for ya, yb in zip(SHELF_YS[:-1], SHELF_YS[1:]):
            cuts.append(box(xs[0] + 8, xs[-1] - 8, ya + 8, yb - 8, Z_TOP - 1, Z_SHELF + 1))
    return body - union(cuts)


def shelf_clamp():
    pts = shelf_screw_xy()
    xs = [p[0] for p in pts]; ys = [p[1] for p in pts]
    m = 9.0
    body = box(min(xs) - m, max(xs) + m, min(ys) - m, max(ys) + m, Z_SHELF + 1, Z_SHELF + 1 + CLAMP_T)
    cuts = [zcyl(SHELF_SCREW_D, Z_SHELF, Z_SHELF + CLAMP_T + 2, x, y) for x, y in pts]
    if len(set(xs)) >= 2:
        for ya, yb in zip(SHELF_YS[:-1], SHELF_YS[1:]):
            cuts.append(box(min(xs) + 8, max(xs) - 8, ya + 8, yb - 8, Z_SHELF, Z_SHELF + CLAMP_T + 2))
    return body - union(cuts)


def horn_spacer():
    s = xcyl(20.0, X_HORN, X_HUB_S) - xcyl(hub.HORN_CENTER_D, X_HORN - 1, X_HUB_S + 1)
    for sy in (-1, 1):
        for sz in (-1, 1):
            s -= xcyl(hub.HORN_HOLE_D, X_HORN - 1, X_HUB_S + 1, sy * hub.HORN_HOLE_XY, sz * hub.HORN_HOLE_XY, 32)
    return s


# ======================= assembly placement of the spool hubs =======================
def hub_to_world(man, side):
    """spool_hub parts are built along +z from their outer face; place them on the axle."""
    if side < 0:   # servo side: hub z -> world +x, outer face at X_HUB_S
        return man.transform(_YZX).translate((X_HUB_S, 0, 0))
    m = man.transform(_YZX).mirror((1, 0, 0))   # bearing side: hub z -> world -x
    return m.translate((SPOOL_W / 2 + hub.FLANGE_T, 0, 0))


def spool_dummy():
    """Simple spool for checks/renders: core tube + two flanges."""
    core = xcyl(hub.SPOOL_BORE + 6, -SPOOL_W / 2, SPOOL_W / 2) - xcyl(hub.SPOOL_BORE, -SPOOL_W / 2 - 1, SPOOL_W / 2 + 1)
    fl = [xcyl(WHEEL_D, s * SPOOL_W / 2 - (2.5 if s > 0 else 0), s * SPOOL_W / 2 + (0 if s > 0 else 2.5))
          - xcyl(hub.SPOOL_BORE, -200, 200) for s in (-1, 1)]
    return core + fl[0] + fl[1]


def servo_dummy(path):
    """STS3215 model in mm (e.g. SO-ARM100 sts3215_03a_v1.stl scaled x1000) placed in the assembly."""
    t = trimesh.load(path)
    # servo frame -> world: z(shaft) -> +x, x -> -z (body up), shaft at origin, horn face at X_HORN
    M = np.eye(4)
    M[:3, :3] = np.array([[0, 0, 1], [0, 1, 0], [-1, 0, 0]])
    t.apply_translation([-SV_SHAFT_X, 0, -SV_HORN_Z])
    t.apply_transform(M)
    t.apply_translation([X_HORN, 0, 0])
    return t


# ======================= print orientation + export =======================
def to_trimesh(man):
    mesh = man.to_mesh()
    return trimesh.Trimesh(vertices=np.asarray(mesh.vert_properties)[:, :3],
                           faces=np.asarray(mesh.tri_verts), process=False)


def lay_flat(tm, normal_down):
    """rotate so the given world direction points to -Z, then drop onto z = 0."""
    t = tm.copy()
    t.apply_transform(trimesh.geometry.align_vectors(normal_down, [0, 0, -1]))
    t.apply_translation(-t.bounds[0] + [0, 0, 0])
    t.apply_translation([-t.extents[0] / 2, -t.extents[1] / 2, 0])
    return t


def build():
    return {
        "wm_servo_plate": (servo_plate(), [-1, 0, 0]),      # outer face on the bed
        "wm_bearing_plate": (bearing_plate(), [1, 0, 0]),
        "wm_top_plate": (top_plate(), [0, 0, 1]),           # shelf face on the bed
        "wm_shelf_clamp": (shelf_clamp(), [0, 0, -1]),
        "wm_horn_spacer": (horn_spacer(), [1, 0, 0]),
    }


if __name__ == "__main__":
    here = os.path.dirname(os.path.abspath(__file__))
    print(f"layout: servo plate x {X_SP_OUT:.1f}..{X_SP_IN:.1f}, bearing plate x {X_BP_IN:.1f}..{X_BP_OUT:.1f}")
    print(f"        shelf underside {Z_SHELF:.1f} mm above axle -> {Z_SHELF + R:.1f} mm above the floor")
    print(f"        ground clearance under the fork {R + BOT_Z:.1f} mm")
    for name, (man, down) in build().items():
        tm = lay_flat(to_trimesh(man), down)
        tm.export(os.path.join(here, name + ".stl"))
        e = tm.extents
        print(f"{name:20s} {e[0]:6.1f} x {e[1]:6.1f} x {e[2]:5.1f} mm  vol {tm.volume / 1000:5.1f} cm3  "
              f"watertight={tm.is_watertight}")
