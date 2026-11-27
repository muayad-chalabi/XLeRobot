#!/usr/bin/env python3
"""Generate the meshes the digital twin needs from the hardware sources (Python, manifold3d).

    python3 variants/twin/build_assets.py   # spool wheel modules, mecanum modules, rack Z axes, trays

The RÅSKOG frame and casters (assets/cart/cart_frame.stl, cart_casters.stl) are fixed assets.

Wheel module meshes are written in the module's own frame (hardware/wheel_module/wheel_module.py):
X = axle (servo side at -X), Y = driving direction, Z = up, origin = wheel centre, millimetres.
  wm_fork.stl      side plates, top plate, shelf clamp           fixed to the cart
  wm_servo.stl     STS3215                                        fixed to the cart
  wm_wheel.stl     spool + hubs + expander wedge + horn spacer    turns with the axle
wheel_module.json gives the dimensions the twin model uses (wheel radius, spool width, shelf height).
"""
import json
import os
import sys

import numpy as np
import trimesh

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
WM_DIR = os.path.join(ROOT, "hardware", "wheel_module")
ASSETS = os.path.join(ROOT, "twin", "assets")
SERVO_STL = os.path.join(ROOT, "teleop", "so101", "assets", "sts3215_03a_v1.stl")
OUT = os.path.join(ROOT, "twin", "assets", "wheel_module")
SHELF_FLOOR_T = 3.0   # RÅSKOG tray floor in the cart model; the clamp sits on top of it

sys.path.insert(0, WM_DIR)
import wheel_module as wm  # noqa: E402
import spool_hub as hub    # noqa: E402


def tm(man):
    return wm.to_trimesh(man)


def trays():
    """RÅSKOG tray, upright and flipped, 0 <= z <= its height (each variant places them)"""
    sys.path.insert(0, os.path.join(ROOT, "hardware", "rack_z"))
    import rack_z
    out = os.path.join(ASSETS, "cart")
    for name, flipped in (("tray_upright", False), ("tray_flipped", True)):
        rack_z.to_trimesh(rack_z.tray(flipped)).export(os.path.join(out, name + ".stl"))
    print(f"trays -> {out}")


def others():
    import subprocess
    hw = os.path.join(ROOT, "hardware")
    subprocess.run([sys.executable, "mecanum_module.py", "--twin", os.path.join(ASSETS, "mecanum_module")],
                   cwd=os.path.join(hw, "mecanum_module"), check=True)
    subprocess.run([sys.executable, "rack_z.py", "--twin", os.path.join(ASSETS, "rack_z")],
                   cwd=os.path.join(hw, "rack_z"), check=True, stdout=subprocess.DEVNULL)
    print(f"rack Z -> {os.path.join(ASSETS, 'rack_z')}")


def main():
    trays()
    others()
    os.makedirs(OUT, exist_ok=True)
    clamp = wm.shelf_clamp().translate((0, 0, SHELF_FLOOR_T - 1.0))   # module assumes a 1 mm shelf
    fork = trimesh.util.concatenate([tm(wm.servo_plate()), tm(wm.bearing_plate()), tm(wm.top_plate()), tm(clamp)])
    fork.export(os.path.join(OUT, "wm_fork.stl"))

    servo = trimesh.load(SERVO_STL)
    servo.apply_scale(1000.0)                       # SO-101 asset is in metres
    tmp = os.path.join(OUT, "_servo_mm.stl")
    servo.export(tmp)
    wm.servo_dummy(tmp).export(os.path.join(OUT, "wm_servo.stl"))
    os.remove(tmp)

    z_cone = hub.PLATE_T + hub.FINGER_L - hub.CONE_L    # wedge seat inside the servo hub
    wheel = trimesh.util.concatenate([
        tm(wm.spool_dummy()),
        tm(wm.hub_to_world(hub.servo_hub(), -1)),
        tm(wm.hub_to_world(hub.wedge().translate((0, 0, z_cone)), -1)),
        tm(wm.hub_to_world(hub.bearing_hub(), +1)),
        tm(wm.horn_spacer()),
    ])
    wheel.export(os.path.join(OUT, "wm_wheel.stl"))

    info = {
        "units": "mm",
        "frame": "X = axle (servo side at -X), Y = driving direction, Z = up, origin = wheel centre",
        "wheel_radius": wm.R,
        "spool_width": wm.SPOOL_W,
        "shelf_underside_z": wm.Z_SHELF,          # above the axle
        "shelf_underside_above_floor": wm.Z_SHELF + wm.R,
        "x_extent": [wm.X_SP_OUT, wm.X_BP_OUT],
        "y_extent": [-wm.LY, wm.LY],
        "bottom_z": wm.BOT_Z,
    }
    with open(os.path.join(OUT, "wheel_module.json"), "w") as f:
        json.dump(info, f, indent=2)
    for name in ("wm_fork", "wm_servo", "wm_wheel"):
        m = trimesh.load(os.path.join(OUT, name + ".stl"))
        print(f"{name:10s} {len(m.faces):7d} faces  bounds {np.round(m.bounds, 1).tolist()}")
    print(f"shelf underside {info['shelf_underside_above_floor']:.1f} mm above the floor -> {OUT}")


if __name__ == "__main__":
    main()
