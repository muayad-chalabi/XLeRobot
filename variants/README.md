# XLeRobot variants: Lite and Max

This fork adds two canonical variants next to the default XLeRobot. All three share the IKEA RÅSKOG cart, two SO-101 arms, the LeRobot plugin interface and one web control page.

![the three variants](docs/lineup.png)

| | **XLeRobot** (default, upstream) | **XLeRobot Lite** | **XLeRobot Max** |
|---|---|---|---|
| Drive | LeKiwi: 3 × 4" omni wheels, 12 V | 2 × 200 mm spool wheels (differential), **7.4 V** STS3215 | 4 × 100 mm mecanum wheels (X layout), **7.4 V** STS3215 |
| Moves | forward, sideways, turn | forward, turn | forward, sideways, turn |
| Casters | removed (LeKiwi under the cart) | kept (4) | removed |
| Head | 2-servo pan / tilt + camera | none | none |
| Top tray | upright: arms + head | **flipped**: arms + laptop on top | **flipped**: laptop on top |
| Middle tray | stock height | **raised against the top tray**: a closed box for the electronics | same box |
| Bottom tray | stock | raised 83.5 mm (217 mm underside) for the 200 mm wheels | stock (133.5 mm underside) |
| Arms | upright on the top tray | upright on the top tray | **on rack-and-pinion shoulder Z axes**, 478 mm travel each (**7.4 V** Z servos) |
| Arm reach | desk height | desk height | floor to an 80 cm shelf |
| Servos | 17 × 12 V | 12 × 12 V + 2 × 7.4 V | 12 × 12 V + 6 × 7.4 V |
| Buses | 2 (arm + head, arm + base) | 3 (left arm, right arm, base) | 3 (left arm, right arm, base + Z) |
| Approx. cost (US, see BOMs) | ~$660 | **~$560** | **~$770** |
| LeRobot | `--robot.type=xlerobot` | `--robot.type=xlerobot_lite` | `--robot.type=xlerobot_max` |
| Docs | [default/](default/README.md) | [lite/README.md](lite/README.md) · [BOM](lite/BOM.md) | [max/README.md](max/README.md) · [BOM](max/BOM.md) |

**Why these two:**
- **Lite** is the cheapest robot that still drives and has two arms. It needs no omni wheels and no head. The electronics disappear into the box, and the laptop rides on top, connected straight to the buses.
- **Max** reaches from the floor to a shelf, and moves sideways to line the grippers up with a target without turning.

## Web control: all variants, keyboard, gamepad, Joy-Cons

```bash
pip install -r variants/twin/requirements.txt
```

```bash
python3 variants/twin/twin.py --variant lite
```

Open <http://localhost:8900>. The page shows a live 3D digital twin (MuJoCo physics). Switch between XLeRobot / Lite / Max in the top bar.

- **Keyboard:** XLeRobot's keys (`i k u o`, arms `w s a d q e …`, numpad for the right arm), plus `j l` strafe, `< > , .` head, `PgUp PgDn Ins Del Home End` Z axes.
- **Gamepad:** any controller with the browser's standard layout (Xbox, PlayStation, 8BitDo…). Press a button to connect it. **Start** switches between DRIVE and ARMS.
- **Joy-Cons:** read on the computer over Bluetooth (`hid-nintendo`). Each one drives its arm, or the base in DRIVE mode. **Motion control** is switched on and off with a button (Y / D-pad ←) or the checkbox in the page. For now it sets the gripper's **orientation only**, relative to the moment it was switched on, so the arm never jumps.
- **Real robot:** `--real` drives the robot through its buses. The twin mirrors it.
  - Any motor, or a whole bus, may be missing: the rest keeps working, and the twin draws the missing motor red and holds it still.
  - Groups switch between Off / Hold / Follow, with Stop on <kbd>Esc</kbd>.
  - The panel also has arm calibration and Z homing.
  - `--real-sim` shows the same with simulated buses.

The full controls and the real-robot details are in [twin/README.md](twin/README.md).

## LeRobot

The two new robot plugins follow upstream's pattern (`software/plugins`), with upstream's action and observation keys. So datasets, policies and `lerobot-record` / `lerobot-teleoperate` work as for the default robot.

```bash
pip install -e software/plugins/lerobot_robot_xlerobot_lite
```

```bash
pip install -e software/plugins/lerobot_robot_xlerobot_max
```

- `xlerobot_lite`: `left_arm_*.pos`, `right_arm_*.pos`, `x.vel`, `theta.vel` (as `xlerobot_2wheels`, without the head).
- `xlerobot_max`: the same, plus `y.vel` (as `xlerobot_mecanum`, with its wheel IDs 7–10 and its kinematics) and `left_z.pos` / `right_z.pos` in mm.
- `python software/plugins/test_variant_plugins.py` checks both without hardware (lerobot 0.4 and 0.6).

## Layout

```
variants/
  README.md               this page
  default/  lite/  max/   README + BOM per variant
  docs/                   renders (variants/twin/render_variants.py)
  hardware/
    wheel_module/         spool-wheel drive module (Lite)
    mecanum_module/       mecanum drive module (Max), uses upstream's hardware/mecanum coupling
    rack_z/               shoulder Z axes: rack and pinion on 2040 V-slot (Max)
  twin/                   web control + digital twin + real-robot driver (all variants)
  teleop/                 SO-101 model and joy_station's IK / Joy-Con reader (MIT)
software/src/robots/xlerobot_lite, xlerobot_max     lerobot robots
software/plugins/lerobot_robot_xlerobot_{lite,max}  their plugin packages
```

Nothing upstream was changed apart from links to this folder, so the fork merges cleanly with upstream.

## Checks

```bash
python3 variants/twin/test_twin.py
```

That covers all three variants: ground contact, interference of the drive modules / racks / carriages with the cart, keyboard, gamepad and Joy-Con control.

```bash
python3 variants/twin/test_real.py
```

That runs the real-robot driver on simulated buses: missing motors, hot-plug, Follow without a jump, Z homing, watchdog, mecanum wheel directions.

```bash
python software/plugins/test_variant_plugins.py
```

That checks the LeRobot plugins.

## What has not been tested on hardware

- The CAD is generated and checked for fit in the model. The mecanum module and the Max's new tray and clamp heights are not yet verified on a physical build.
- The wheel and Z servo **directions** (`sign` in `twin/config/real_robot.json`, `base_signs` in the plugin configs) follow the mirrored mounting. Check them with the robot on blocks on the first run.
- The masses in the twin are estimates.

## Licenses

- **Everything in this folder:** Apache 2.0, as the rest of XLeRobot.
- **`teleop/joy_station`:** joy_station's IK and Joy-Con reader, MIT; see its `LICENSE` and `NOTICE`.
- **`teleop/so101`:** the SO-101 model from TheRobotStudio.
- **`twin/web/vendor`:** three.js, MIT.
