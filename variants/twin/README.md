# Web control and digital twin

One web page drives every XLeRobot variant: XLeRobot (default), [Lite](../lite/README.md) and [Max](../max/README.md).
- It shows a live 3D digital twin (MuJoCo physics), driven from the keyboard, a gamepad or Joy-Cons.
- With `--real` it drives the real robot, and the twin mirrors it.

```bash
pip install -r variants/twin/requirements.txt
```

```bash
python3 variants/twin/twin.py --variant lite
```

```bash
python3 variants/twin/twin.py --variant max --real
```

```bash
python3 variants/twin/twin.py --variant max --real-sim
```

Then open <http://localhost:8900>.
- `--variant` takes `default`, `lite` or `max`. You can also switch in the page's top bar; that rebuilds the twin.
- `--real` drives the real robot (see below); `--real-sim` does the same on simulated buses.
- `--no-joycons` skips Joy-Cons; `--viewer` also opens MuJoCo's own viewer; `--port` changes the port.

## Controls

All three inputs feed the same per-arm rates: forward / back, up / down, pan (Max: sideways), gripper pitch, roll and opening — except the Joy-Con stick, which only gives forward / back and pan; its gripper pitch and roll come from motion control instead, and it has no up / down. Switching between inputs starts from the arm's current pose. The help panel in the page shows the keys for the variant you are running.

### Keyboard

Click the 3D view first.

| Keys | |
|---|---|
| `i` `k` / arrows | drive forward / back |
| `u` `o` | turn |
| `j` `l` | strafe (default, Max) |
| `n` `m` | speed level |
| `w s` · `a d` · `q e` · `z x` · `r f` · `t g` · `c` | left arm: forward/back · up/down · pan (Max: sideways) · pitch · roll · gripper · home |
| numpad `8 2` · `4 6` · `7 9` · `1 3` · `/ *` · `+ −` · `0` | right arm: the same |
| `<` `>` · `,` `.` · `?` | head pan · tilt · centre (default) |
| `PgUp` `PgDn` · `Ins` `Del` · `Home` `End` | Z both arms · left · right (Max) |
| `Esc` | real robot: stop |

### Gamepad (browser Gamepad API)

Any controller the browser maps to the standard layout works (Xbox, PlayStation, 8BitDo …). Press a button with the page focused to connect it. **Start** switches between DRIVE and ARMS; the page also has buttons for it.

| | DRIVE | ARMS |
|---|---|---|
| Left stick | drive; ←→ turn (Lite) or strafe (holonomic) | left arm: ↑↓ forward/back, ←→ pan / sideways |
| Right stick | ←→ turn, ↑↓ head tilt | right arm, the same |
| LB / RB (hold) | Z of that arm only | that stick's ↑↓ moves the arm up / down |
| LT / RT | Z down / up | left / right gripper open-close |
| D-pad | ↑↓ speed level, ←→ head pan | left arm pitch (↑↓) and roll (←→) |
| Y/A, X/B | | right arm pitch, roll |
| Back | | both arms home |

### Joy-Cons

- **Reading them:** they are read on this computer through the kernel's `hid-nintendo` driver (joy_station's reader). Pair them over Bluetooth, and add yourself to the `input` group (`sudo usermod -aG input $USER`, then log in again).
- **Assignment:** the left Joy-Con drives the left arm and the right one the right arm, buttons only — the stick doesn't move the arm, so a drifting stick can't nudge it. L/R do nothing.
- **Driving:** the right Joy-Con's stick drives the base (forward/back, turn), but as a digital switch past a 0.65 dead zone rather than proportionally, so a drifting stick can't creep it either. The left stick is unused.
- **Motion control:** switch it on and off by clicking the stick in, or the checkbox in the page. It is **orientation only**: the gripper's roll, pitch and heading follow how the Joy-Con has turned *since motion was switched on*, so switching it on never makes the arm jump; with it off, the gripper has no pitch/roll input.
  - On the Max's side-mounted arms, the gripper turns within the arm's plane: twist turns it, roll rolls it. Pitch follows where the arm's plane allows.

| | Arm (either Joy-Con) | Base (right stick only) |
|---|---|---|
| D-pad (X/B, Y/A on the right) | ↑↓ forward/back, ←→ pan / sideways | |
| SR / SL | gripper up / down | |
| ZR / ZL | toggle the gripper | |
| Stick click | motion control on/off | |
| Home / Capture | home | |
| Stick | | ↑↓ forward/back, ←→ turn (0.65 dead zone, digital) |
| Plus / Minus | re-calibrate the gyro (lay it flat) | |

## The real robot (`--real`)

`robot.py` talks to the Feetech buses directly: one thread each, ~60 Hz. Station or lerobot must not have them open at the same time. `real.py` couples them to the twin. The buses of each variant are in [`config/real_robot.json`](config/real_robot.json):

| Variant | Buses |
|---|---|
| default | port1: left arm 1–6 + head 7, 8 · port2: right arm 1–6 + LeKiwi 7, 8, 9 (12 V, upstream) |
| lite | left arm 1–6 · right arm 1–6 (12 V) · base: wheels 6 (L), 5 (R) (7.4 V) |
| max | left arm 1–6 · right arm 1–6 (12 V) · base: mecanum 7–10 (FL, FR, RL, RR) + Z racks 3 (L), 1 (R) (7.4 V) |

- **Finding the buses:** USB serial ports are scanned every 2 s. Each bus is matched to the variant's layout by the IDs that answer and the voltage it reads.
  - The two arm buses look the same, so they are taken in serial-number order. If left and right come out swapped, press **swap arms**: that pins them by serial number in `config/real_robot.local.json`.
- **Missing motors:** any motor, or a whole bus, may be missing, and everything else keeps working.
  - The twin holds a missing motor still and draws it red. A present motor it can't show (arm not calibrated, Z not referenced) is drawn amber.
  - Missing motors are pinged every second, so plugging one in later picks it up. It comes up limp, never following by itself.
- **States**, per group (left arm, right arm, head, wheels, Z):
  - **Off:** torque off. The twin mirrors the real arm, so you can move it by hand.
  - **Hold:** torque on, staying where it is.
  - **Follow:** the motors follow the twin. It starts from where they are, so nothing jumps.
  - **Stop** (or <kbd>Esc</kbd>): wheels and Z torque off; following arms and head hold.
- **Calibration** is per bus, stored by serial number in `config/calibration/`.
  - *Calibrate* turns that bus's torque off. Move every joint from end stop to end stop, then *Save*.
  - As in joy_station, each joint's recorded range maps onto its joint limits. Set `"invert": true` for a joint that turns the wrong way. Follow is disabled until a bus is calibrated.
  - Goal positions are rate-limited to `arms.max_speed`.
- **Wheels** run in velocity mode, with the variant's kinematics. They stop when commands stop for 0.5 s. A wheel that is not following stops the twin's base as well.
  - **Calibrating asymmetric driving** (e.g. "backward turns a little", "right turn drifts"): *Calibrate wheels* on the Wheels group opens a panel. Each wheel has a **forward/reverse trim** (0.5–1.5×) applied to its own goal speed in the robot frame (the same "forward"/"backward" the panel's patterns and buttons use), independent of which way it happens to be mounted.
    - **Auto-calibrate** drives each wheel alone, in both directions, and reads its own measured speed back (no watching required): it corrects that wheel's trim until measured matches target, logging each step, and is idempotent (safe to re-run any time, from any starting trim).
    - Or drive a pattern (forward/backward/rotate/strafe, or a single wheel) at a dialled speed yourself and watch each wheel's target next to its measured speed (amber when they don't match), nudging trim by hand.
    - Saved to `config/real_robot.local.json` per variant and applied immediately, live, while a test runs.
- **Z (Max)** runs in velocity mode, with a P loop on the unwrapped encoder count.
  - Z won't follow until it is referenced: *Home* drives each carriage down at low torque until it stalls on its bottom cap; *Z = 0 here* does the same if the carriages already sit there.
  - A carriage that moves against its command stops with a fault: flip its `sign`.
- **First run:** the wheel and Z `sign`s follow the mirrored mounting. Check them with the robot on blocks and the carriages low.
- **Leaving:** Ctrl+C stops the wheels and Z; the arms keep holding whatever they held.

## How it fits together

```
 browser: keys, gamepads ──WebSocket──┐
 Joy-Cons (evdev, joy_station) ───────┤
                                      ▼
   control.py   Teleop, 50 Hz: inputs -> rates -> arm IK (upright: joy_station's SO-101 IK;
                shoulder: shoulder_ik.py), base (vx, vy, w) -> wheel speeds, head, Z targets
   real.py      (with --real) missing motors frozen, limp ones mirrored, targets -> robot.py
                                      ▼
   twin.py      MuJoCo, real time, 2 ms steps; one port serves the page, the scene and the WebSocket
                                      ▼
   web/app.js   three.js view, HUD, controller panels, real-robot panel (40 Hz state)
```

- **`model.py`** builds each variant from the hardware sources:
  - the RÅSKOG frame and casters (`assets/cart`), with the trays placed per variant (upright / flipped);
  - the drive: spool wheels with real contacts (Lite); or, for holonomic bases (default LeKiwi from upstream's meshes, Max mecanum), body-frame velocity servos with frictionless supports, where the wheels spin along but the rollers are not simulated;
  - the arms: SO-101 URDF, upright on the top tray or on the rack carriages; plus the head, the laptop and the electronics box.
  - Each model lists its motors (`meta["motors"]`), so the page and the real-robot driver need no variant-specific code.
- **`build_assets.py`** regenerates the meshes from `hardware/` (spool modules, mecanum modules, rack Z, trays).
- **`render_variants.py`** writes the images in `variants/docs`.

## Checks

```bash
python3 variants/twin/test_twin.py
```

Covers every variant:
- ground contacts carry the weight;
- the drive modules, trays, racks and carriages don't intersect;
- keyboard driving, strafing, arms, head and Z;
- a scripted gamepad (DRIVE / ARMS / gripper);
- a scripted Joy-Con (motion off does nothing, motion on turns the gripper without a jump, DRIVE mode);
- the MJCF export loads.

```bash
python3 variants/twin/test_real.py
```

Runs the driver on simulated buses:
- the default two-bus layout and its head;
- on the Max, missing motors, mirroring, Follow without a jump, Z homing and following, mecanum wheel directions, the watchdog, Stop, unplug / replug and the goal ramp.

## Not modelled

- Mecanum and omni rollers: the twin moves holonomic bases kinematically.
- Wheel slip, motor heating, voltage sag.
- Object interaction: the trays and grippers have no collision geometry.
- The masses (`config/*.json`) are estimates.
