# XLeRobot Lite

Two SO-101 arms and a laptop on top of a RÅSKOG cart. Two 200 mm spool wheels drive it, with everything else hidden in a box between the top two trays. It is the simplest and cheapest XLeRobot that drives.

![XLeRobot Lite](../docs/lite.png)

| | |
|---|---|
| ![spool wheels](../docs/lite_wheels.png) | ![top: arms and laptop, box underneath](../docs/lite_top.png) |

**Bill of materials:** [BOM.md](BOM.md) (about $560 in the US).

## What changes from XLeRobot

1. **Drive: LeKiwi → two spool-wheel modules.**
   - Each wheel is an empty 1 kg filament spool (200 mm flanges, 75 mm wide). It is driven on one side by a **7.4 V STS3215** and runs on a 30 × 37 × 4 bearing on the other.
   - The forks bolt under the bottom tray through its 15 mm hole grid. The servos face inward, axles 165 mm either side of the centre (330 mm track).
   - The cart **keeps its four casters**, and the two wheels make a differential drive.
   - Parametric CAD: [`hardware/wheel_module`](../hardware/wheel_module/README.md).
2. **Bottom tray raised 83.5 mm,** so its underside sits 217 mm above the floor. At that height the wheels and the casters both touch the ground. The posts need new holes at that height, or printed hangers.
3. **Head removed.** Add wrist cameras, or a camera on the laptop.
4. **Top tray flipped** (rim down). Its floor is now a flat top 773.5 mm above the floor, carrying **both arms (front) and the laptop (behind them)**.
5. **Middle tray raised until it touches the top tray.** The two rims meet and make a closed **box** (450 × 350 × 180 mm). The power station, the three bus boards and the cables live inside, out of the arms' way.

## Electronics

| Bus | Motors | Supply |
|---|---|---|
| left arm | IDs 1–6 (normal SO-101 order) | 12 V |
| right arm | IDs 1–6 | 12 V |
| base | left wheel **6**, right wheel **5** | **7.4 V** |

- Three Waveshare bus servo boards, each on its own USB port of the laptop.
- The 7.4 V base supply is a buck converter from the power station's 12 V, so the wheels never see 12 V.
- The bus with IDs 2 and 4 that reads 12 V is an arm. The one that reads 7.4 V is the base.
- Before assembly, set the wheel servos' IDs to 6 and 5 (Feetech's tool, or `lerobot-setup-motors --robot.type=xlerobot_lite`).

## Software

**Web control** (digital twin, keyboard / gamepad / Joy-Cons, real robot):

```bash
python3 variants/twin/twin.py --variant lite --real
```

See [twin/README.md](../twin/README.md).

**LeRobot:**

```bash
pip install -e software/plugins/lerobot_robot_xlerobot_lite
```

```bash
lerobot-teleoperate --robot.type=xlerobot_lite --robot.port1=/dev/ttyACM0 --robot.port2=/dev/ttyACM1 --robot.port3=/dev/ttyACM2 --robot.id=my_lite ...
```

The keys are `left_arm_*.pos`, `right_arm_*.pos`, `x.vel` (m/s) and `theta.vel` (deg/s), as upstream `xlerobot_2wheels` but without the head. Upstream's keyboard / VR teleop scripts work once the head lines are removed.

## Numbers

| | |
|---|---|
| Speed | 0.25 m/s (the servo holds 21–25 rpm under the robot's weight on the test bench) |
| Turning | 1.2 rad/s |
| Arm shoulders | ~0.85 m above the floor, 300 mm apart |
| Weight | ~13 kg with the laptop and power station |

## Build order

1. Print the wheel-module parts (see the BOM) and assemble two modules, each with an STS3215 (ID 6 left, 5 right) and a spool.
2. Re-mount the bottom tray 83.5 mm higher and bolt the modules under it: axles along the cart, 165 mm either side of the centre, servos inward.
3. Flip the top tray and bolt it back at the top. Mount the middle tray directly under it, rims touching.
4. Put the power station, the buck converter and the three bus boards in the box. Route the arm cables up through the gap at the posts, and the wheel cables down.
5. Bolt the arms to the top (front corners, pan axes 110 mm forward of the centre and 150 mm either side). Put the laptop behind them.
6. Calibrate the arms (web page: *Calibrate*, or `lerobot-calibrate`). Then check the wheel directions with the robot on blocks.
