# XLeRobot Max

A holonomic XLeRobot whose arms ride up and down the cart. Four mecanum wheels let it drive sideways, and each SO-101 sits on its own rack-and-pinion "shoulder" Z axis. That gives 478 mm of travel, so the grippers reach from the floor to an 80 cm shelf. The laptop rides on top, and the electronics are hidden in the box between the top two trays.

![XLeRobot Max](../docs/max.png)

| | |
|---|---|
| ![mecanum modules](../docs/max_mecanum.png) | ![shoulder Z axis](../docs/max_rack.png) |

**Bill of materials:** [BOM.md](BOM.md) (about $770 in the US).

## What changes from XLeRobot

1. **Drive: LeKiwi → four mecanum wheels** (100 mm, **7.4 V STS3215**), in upstream's **X layout**.
   - Each wheel sits on the servo horn through upstream's coupling ([`hardware/mecanum`](../../hardware/mecanum)), carried by a printed L-bracket under the bottom tray: [`hardware/mecanum_module`](../hardware/mecanum_module/README.md).
   - Wheel centres sit ±120 mm front / rear and ±165 mm left / right.
   - The bracket is sized so that the bottom tray stays at its **stock height**, and the **casters come off**.
2. **Head removed.**
3. **Top tray flipped** (rim down), with the **laptop on top**.
4. **Middle tray raised until it touches the top tray.** Together they make a closed **box** for the power station, the bus boards and the cables.
5. **Arms on rack-and-pinion shoulder Z axes:** [`hardware/rack_z`](../hardware/rack_z/README.md).
   - Each SO-101 is bolted on its side to a carriage on a 2040 V-slot extrusion, clamped (not drilled) to the outside of a post pair. Joint 1 then works like a shoulder.
   - A **7.4 V STS3215** drives each carriage through a printed rack and pinion. A 1.25 kgf constant-force spring carries the carriage and arm, so the servo only needs 0.06–0.10 N·m of its 1.91 N·m.
   - The shoulder travels from 257 to 735 mm above the floor.
   - The post clamps sit between the bottom tray and the box (250 / 410 / 570 mm).

## Electronics

| Bus | Motors | Supply |
|---|---|---|
| left arm | IDs 1–6 (normal SO-101 order) | 12 V |
| right arm | IDs 1–6 | 12 V |
| base | mecanum front-left **7**, front-right **8**, rear-left **9**, rear-right **10** (upstream `xlerobot_mecanum` IDs and order); Z racks left **3**, right **1** | **7.4 V** |

- The Z servos run in velocity mode, and the controller counts their turns.
- At start-up Z is not referenced: *Home* drives each carriage down at low torque until it stalls on its bottom cap, which becomes Z = 0. *Z = 0 here* does the same if the carriages already sit there.
- If a carriage moves against its command it stops with a fault: flip its `sign`.

## Software

**Web control** (digital twin, keyboard / gamepad / Joy-Cons, real robot):

```bash
python3 variants/twin/twin.py --variant max --real
```

See [twin/README.md](../twin/README.md).

- **Keyboard:** `j l` strafe, `PgUp PgDn` both Z axes, `Ins Del` left Z, `Home End` right Z.
- **Arm keys:** they move the fingertip in the cart's frame (forward / up / sideways), because a shoulder-mounted arm has no "pan".
- **Joy-Con motion:** twisting the Joy-Con turns the gripper in the arm's plane, and rolling it rolls the wrist. On a side-mounted 5-DOF arm the gripper can only pitch where the arm's plane allows.

**LeRobot:**

```bash
pip install -e software/plugins/lerobot_robot_xlerobot_lite
```

```bash
pip install -e software/plugins/lerobot_robot_xlerobot_max
```

```bash
lerobot-teleoperate --robot.type=xlerobot_max --robot.port1=/dev/ttyACM0 --robot.port2=/dev/ttyACM1 --robot.port3=/dev/ttyACM2 --robot.id=my_max ...
```

- **Keys:** the arms as upstream; `x.vel`, `y.vel` (m/s) and `theta.vel` (deg/s) as upstream `xlerobot_mecanum`, with the same wheel directions; `left_z.pos`, `right_z.pos` in mm.
- **Z = 0:** set at connect (the carriages on their bottom caps), or with `robot.home_z()`. `--robot.z_home_on_connect=true` homes on connect.

## Numbers

| | |
|---|---|
| Speed | 0.3 m/s forward, 0.25 m/s sideways (7.4 V servos at ~45 rpm under load on 100 mm wheels) |
| Z | 478 mm per arm, 85 mm/s at no load (the twin uses 50 mm/s) |
| Gripper reach | the floor beside the cart up to an 80 cm shelf |
| Weight | ~15 kg with the laptop and power station |

## Build order

1. Print the mecanum brackets and the rack parts (see the BOM).
2. Remove the casters. Bolt the four mecanum modules under the stock bottom tray: X layout, servos inboard, wheel centres ±120 / ±165 mm.
3. Flip the top tray. Mount the middle tray directly under it, rims touching.
4. Clamp the extrusions to the two post pairs (250 / 410 / 570 mm), bolt in the racks, and fit the carriages, springs and caps (see [`hardware/rack_z`](../hardware/rack_z/README.md)).
5. Bolt the arms to the carriages, on their side. Put the electronics in the box and the laptop on top.
6. Calibrate the arms. With the robot on blocks:
   - Check each wheel's direction (`i` = all forward, `j` = an X pattern).
   - Home the Z axes and watch that the carriages go down.
