#!/usr/bin/env python3
"""
Spool wheel hubs for an empty filament spool (53 mm core bore).

Parts (all print flat-face down, no supports):
  spool_servo_hub.stl      - bolts to the STS3215 horn, locks into the spool with an expanding collet
  spool_expander_wedge.stl - conical wedge that spreads the servo-hub fingers (pulled in by 3x M3 screws)
  spool_bearing_hub.stl    - holds a 30x37x4 bearing, spring-finger press fit on the other side of the spool

Coordinates: z = 0 is the outer face of each hub (the face that sits against the
horn / bearing side), +z points into the spool.

Run:  python3 spool_hub.py      (needs: pip install manifold3d trimesh numpy)
"""
import math
import numpy as np
import manifold3d as m3d
import trimesh

SEG = 160  # circle resolution

# ---------------- spool ----------------
SPOOL_BORE = 53.0         # measured inner diameter of the spool core
FIT_CLEAR = 0.20          # radial clearance between relaxed fingers and the bore (slides in easily)

# ---------------- STS3215 horn (same pattern as the XLeRobot omniwheel adapters) ----------------
HORN_HOLE_D = 3.4         # M3 clearance
HORN_HOLE_XY = 4.95       # holes at (+-4.95, +-4.95)  -> 14 mm bolt circle
HORN_CENTER_D = 7.0       # clearance for the horn's center screw / hub
HORN_CBORE_DEPTH = 3.0    # head recess on the inside -> M3x8 horn screws (with 2.5 mm horn spacer)

# ---------------- bearing 30x37x4 (6706-style thin section) ----------------
BRG_OD = 37.0
BRG_W = 4.0
BRG_PROUD = 0.2           # bearing sticks out this much so the frame only touches the inner race
BRG_POCKET_D = 37.40      # pocket diameter between crush ribs
BRG_RIB_TIP_D = 36.80     # ribs crush down to give a press fit on 37.0
BRG_RIBS = 6
BRG_LIP_ID = 35.0         # lip only touches the outer race

# ---------------- common hub body ----------------
FLANGE_D = SPOOL_BORE + 8.0
FLANGE_T = 3.0
R_OUT = SPOOL_BORE / 2 - FIT_CLEAR    # finger outer radius (26.3)
FINGER_L = 16.0
FINGERS = 8
SLOT_W = 1.6
WALL = 2.0                            # finger wall in the flexing zone
R_IN = R_OUT - WALL                   # 24.3

# ---------------- servo hub expander ----------------
PLATE_T = 6.0                         # horn plate thickness
CONE_L = 9.0
CONE_ANGLE = 8.0                      # half angle, deg
CONE_R_TOP = R_IN                                         # at the finger tips
CONE_R_BOT = R_IN - CONE_L * math.tan(math.radians(CONE_ANGLE))   # ~23.04
WEDGE_CLEAR = 0.15                    # radial play before the wedge starts to bite
WEDGE_ID = 28.0                       # big hole -> screwdriver access to the horn screws
EXP_SCREW_R = 19.5
EXP_SCREW_ANG = [90, 210, 330]
CBORE_D, CBORE_DEPTH = 6.3, 3.3       # M3 socket head
NUT_FLATS, NUT_DEPTH = 5.75, 3.2      # M3 nut trap in wedge

# ---------------- bearing hub spring fingers ----------------
BUMP_INTERF = 0.25                    # radial interference of the bump on the bearing-hub fingers


def poly(points):
    return m3d.CrossSection([points])


def revolve(profile):
    return poly(profile).revolve(SEG)


def cyl(d, h, z0=0.0, x=0.0, y=0.0, seg=SEG // 2):
    return m3d.Manifold.cylinder(h, d / 2, d / 2, seg).translate((x, y, z0))


def hex_prism(flats, h, z0, x, y, rot=0.0):
    r = flats / 2 / math.cos(math.pi / 6)
    pts = [(r * math.cos(math.radians(rot + 60 * i)), r * math.sin(math.radians(rot + 60 * i))) for i in range(6)]
    return poly(pts).extrude(h).translate((x, y, z0))


def slots(z0, z1, n=FINGERS, w=SLOT_W, phase=0.0):
    """Radial slots through the finger wall, with round ends at the root."""
    out = []
    length = R_OUT + 2
    for i in range(n):
        a = phase + 360.0 * i / n
        # stadium profile in (width, height), extruded radially
        prof = m3d.CrossSection.batch_hull([
            m3d.CrossSection.circle(w / 2, 24),
            m3d.CrossSection.square((w, z1 - z0 + 1)).translate((-w / 2, 0)),
        ])
        s = prof.extrude(length).rotate((90, 0, 0)).rotate((0, 0, 90)).translate((R_IN - 3, 0, z0))
        out.append(s.rotate((0, 0, a)))
    return m3d.Manifold.batch_boolean(out, m3d.OpType.Add)


def polar(r, a_deg):
    return r * math.cos(math.radians(a_deg)), r * math.sin(math.radians(a_deg))


# =====================================================================
def servo_hub():
    z_root = PLATE_T
    z_tip = PLATE_T + FINGER_L
    z_cone = z_tip - CONE_L
    ch = CONE_R_BOT  # radius where the cone starts
    # body profile (r, z), revolved
    prof = [
        (0, 0), (FLANGE_D / 2 - 0.6, 0), (FLANGE_D / 2, 0.6), (FLANGE_D / 2, FLANGE_T),
        (R_OUT, FLANGE_T),
        (R_OUT, z_tip - 0.8), (R_OUT - 0.8, z_tip),              # lead-in chamfer
        (CONE_R_TOP, z_tip),
        (ch, z_cone),                                           # internal cone
        (R_IN, z_cone - (R_IN - ch)),                           # 45 deg back out to the flexing wall
        (R_IN, z_root + 0.8), (R_IN - 0.8, z_root),             # small root fillet
        (0, z_root),
    ]
    body = revolve(prof)
    body -= slots(z_root + 1.5, z_tip, phase=360 / FINGERS / 2)

    cut = [cyl(HORN_CENTER_D, 50, -1)]
    for sx in (-1, 1):
        for sy in (-1, 1):
            cut.append(cyl(HORN_HOLE_D, 50, -1, sx * HORN_HOLE_XY, sy * HORN_HOLE_XY, 40))
            cut.append(cyl(CBORE_D, HORN_CBORE_DEPTH + 1, PLATE_T - HORN_CBORE_DEPTH,
                           sx * HORN_HOLE_XY, sy * HORN_HOLE_XY, 48))
    for a in EXP_SCREW_ANG:
        x, y = polar(EXP_SCREW_R, a)
        cut.append(cyl(3.4, 50, -1, x, y, 40))
        cut.append(cyl(CBORE_D, CBORE_DEPTH + 1, -1, x, y, 48))
    body -= m3d.Manifold.batch_boolean(cut, m3d.OpType.Add)
    return body


def wedge():
    """Printed with the small end down. In the assembly it sits with z = 0 at the
    servo-hub cone start and is pulled further in by the screws."""
    rb = CONE_R_BOT - WEDGE_CLEAR
    rt = CONE_R_TOP - WEDGE_CLEAR
    prof = [(WEDGE_ID / 2, 0), (rb - 0.3, 0), (rb, 0.3), (rt, CONE_L), (WEDGE_ID / 2, CONE_L)]
    w = revolve(prof)
    cut = []
    for a in EXP_SCREW_ANG:
        x, y = polar(EXP_SCREW_R, a)
        cut.append(cyl(3.4, 20, -1, x, y, 40))
        cut.append(hex_prism(NUT_FLATS, NUT_DEPTH + 1, CONE_L - NUT_DEPTH, x, y, rot=a))
    return w - m3d.Manifold.batch_boolean(cut, m3d.OpType.Add)


def bearing_hub():
    pocket_h = BRG_W - BRG_PROUD
    r_lip = BRG_LIP_ID / 2
    z_ring_top = pocket_h + (R_IN - r_lip)          # 45 deg cone from the lip out to the finger wall
    z_root = z_ring_top
    z_tip = z_root + FINGER_L
    r_bump = R_OUT + FIT_CLEAR + BUMP_INTERF        # 26.75 on a 53 bore
    prof = [
        (BRG_POCKET_D / 2 + 0.6, 0), (FLANGE_D / 2 - 0.6, 0), (FLANGE_D / 2, 0.6), (FLANGE_D / 2, FLANGE_T),
        (R_OUT, FLANGE_T),
        (R_OUT, z_tip - 9.0), (r_bump, z_tip - 7.0),       # spring bump
        (r_bump, z_tip - 3.5), (R_OUT - 0.6, z_tip),       # long lead-in so it slides in
        (R_IN, z_tip),
        (R_IN, z_root),
        (r_lip, pocket_h),                                # 45 deg, self supporting
        (BRG_POCKET_D / 2, pocket_h),                     # lip under the outer race
        (BRG_POCKET_D / 2, 0.6),
    ]
    body = revolve(prof)
    body -= slots(z_root - 1.0, z_tip, phase=360 / FINGERS / 2)

    # crush ribs inside the bearing pocket (half-round, tip at BRG_RIB_TIP_D)
    rib_r = 0.6
    ribs = []
    for i in range(BRG_RIBS):
        a = 360.0 * i / BRG_RIBS
        rc = BRG_RIB_TIP_D / 2 + rib_r
        x, y = polar(rc, a)
        ribs.append(cyl(2 * rib_r, pocket_h - 0.4, 0.9, x, y, 24))
    ribs = m3d.Manifold.batch_boolean(ribs, m3d.OpType.Add)
    ring = revolve([(BRG_POCKET_D / 2 - 1.5, 0), (BRG_POCKET_D / 2 + 0.3, 0),
                    (BRG_POCKET_D / 2 + 0.3, pocket_h + 1), (BRG_POCKET_D / 2 - 1.5, pocket_h + 1)])
    body += ribs ^ ring
    return body


def to_trimesh(man):
    mesh = man.to_mesh()
    return trimesh.Trimesh(vertices=np.asarray(mesh.vert_properties)[:, :3],
                           faces=np.asarray(mesh.tri_verts), process=False)


if __name__ == "__main__":
    import os
    here = os.path.dirname(os.path.abspath(__file__))
    parts = {
        "spool_servo_hub.stl": servo_hub(),
        "spool_expander_wedge.stl": wedge(),
        "spool_bearing_hub.stl": bearing_hub(),
    }
    for name, man in parts.items():
        tm = to_trimesh(man)
        tm.export(os.path.join(here, name))
        ext = tm.extents
        print(f"{name:28s} {ext[0]:6.1f} x {ext[1]:6.1f} x {ext[2]:5.1f} mm  "
              f"vol {tm.volume / 1000:5.1f} cm3  watertight={tm.is_watertight}")
