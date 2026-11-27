# Spool-wheel drive module

A drive wheel for XLeRobot made from an empty filament spool (200 mm flanges, 75 mm wide, 53 mm core).
- One side is driven by an STS3215 servo; the other side runs on a 30 × 37 × 4 bearing.
- The fork bolts under a RÅSKOG tray through its 15 mm hole grid.

![module](wheel_module_preview.png)

```bash
python3 wheel_module.py   # fork parts (wm_*.stl)
python3 spool_hub.py      # hubs (spool_*.stl)
```

Both scripts are parametric; see the constants at the top of each. Each part prints flat, without supports.

| File | Qty per wheel | |
|---|---|---|
| `wm_servo_plate.stl` | 1 | Side plate with the STS3215 pocket (4× M2 into the servo's back) |
| `wm_bearing_plate.stl` | 1 | Side plate with the stub for the bearing's inner race |
| `wm_top_plate.stl` | 1 | Ties both plates together and bolts under the tray |
| `wm_shelf_clamp.stl` | 1 | Optional, on top of the tray to spread the clamp load |
| `wm_horn_spacer.stl` | 1 | 2.5 mm between the horn and the servo hub |
| `spool_servo_hub.stl`, `spool_expander_wedge.stl` | 1 each | Lock into the spool core with an expanding collet |
| `spool_bearing_hub.stl` | 1 | Holds the 30 × 37 × 4 bearing, with a spring-finger fit in the core |

The `XLeRobot 0-3-0 new wheel connector.stl` and `XLRB02-*` files are the upstream XLeRobot omniwheel adapters that the hub pattern was taken from.

## In XLeRobot Lite

- **Layout:** two modules make a differential drive. The axles run along the cart, centred 165 mm either side of the middle, with the servos facing inward (330 mm track). The cart keeps its four casters.
- **Servos:** 7.4 V STS3215, IDs 6 (left) and 5 (right), on the base bus (see [`variants/lite`](../../lite/README.md)).
- **Height:** the shelf underside sits 217 mm above the floor (`Z_SHELF + R`), so the bottom tray goes up 83.5 mm from its stock position.
- **Fit:** `variants/twin/test_twin.py lite` confirms the forks and wheels clear the frame loop, posts and casters.
- **Speed:** on a wheel test bench the servo held about 50 rpm unloaded, but only 21–25 rpm with the robot's weight. That is 0.22–0.26 m/s, which is where the twin caps the drive.
