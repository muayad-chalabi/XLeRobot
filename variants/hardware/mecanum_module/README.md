# Mecanum drive module (XLeRobot Max)

A 100 mm mecanum wheel on a 7.4 V STS3215, carried by a printed L-bracket that bolts under the RÅSKOG bottom tray. Four of them, in upstream's **X layout**, replace LeKiwi, and the cart's casters come off.

```bash
python3 mecanum_module.py
```

That writes the printable STLs.

```bash
python3 mecanum_module.py --twin ../../twin/assets/mecanum_module
```

That also writes the twin's meshes.

| File | Qty (robot) | |
|---|---|---|
| `mm_bracket.stl` | 4 | Servo plate (STS3215 pocket, 4 × M2 into its back, cable windows), top plate with 4 × M3 through the tray's 15 mm grid, two gussets. One piece; print it on the servo plate's outer face. |
| `mm_shelf_clamp.stl` | 4 | 3 mm plate on top of the tray floor that spreads the clamp load |
| upstream `hardware/mecanum/mecanum_wheel_motor_coupling.stl` | 4 | Ø60 × 12.85 mm, horn → wheel hub (upstream's part, unchanged) |

## Layout

- **Module frame:** X = axle, with the servo inboard and the wheel outboard. Origin at the wheel centre.
- **Tray height:** the gap from axle to tray is 83.5 mm with a 100 mm wheel, so the tray underside lands exactly at the **stock 133.5 mm**. Nothing needs re-drilling.
- **On the robot:**
  - Wheel centres sit ±120 mm front / rear and ±165 mm left / right (a 330 mm track, like the Lite's spool wheels).
  - Seen from above, front-left and rear-right take one roller hand, front-right and rear-left the other: an X.
- **Fit:** `variants/twin/test_twin.py max` intersects the brackets, servos and wheels with the cart frame, trays and each other (0 mm³).
- **Wheel IDs and directions:** IDs 7 (FL), 8 (FR), 9 (RL), 10 (RR), as upstream `xlerobot_mecanum`. The left servos turn the other way to the right ones for forward, which reproduces upstream's kinematics matrix.

## Notes

- **The wheel is carried on the servo's output shaft** through the coupling, as in upstream's mecanum build.
  - About a quarter of the robot's weight (~35 N) acts ~55 mm from the servo's output bearing.
  - If your wheels have a through-bore, an outboard bearing plate (as on the spool module) takes that load off the servo.
- **Wheel size:** `WHEEL_D` and `WHEEL_W` are parameters. For another wheel size, change them and `SHELF_ABOVE_FLOOR` (or raise the tray), then re-run.
