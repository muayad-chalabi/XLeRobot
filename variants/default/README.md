# XLeRobot (default)

The default robot is upstream XLeRobot, unchanged: LeKiwi's three omni wheels under the RÅSKOG cart, the stock trays, two SO-101 arms and the 2-servo head on top. Build it from upstream's docs:

- **Bill of materials:** [`docs/en/source/hardware/getting_started/material.md`](../../docs/en/source/hardware/getting_started/material.md) (about $660 in the US for the basic build).
- **Assembly:** [`assemble.md`](../../docs/en/source/hardware/getting_started/assemble.md); dual-wheel and mecanum options in the same folder.
- **Software:** `--robot.type=xlerobot` ([`software/plugins`](../../software/plugins/README.md)).

![XLeRobot in the twin](../docs/default.png)

## What this fork adds for it

- **The web control page** drives the default robot too: [`variants/twin`](../twin/README.md).

  ```bash
  python3 variants/twin/twin.py --variant default
  ```

  - **Twin:** LeKiwi's base is built from upstream's MuJoCo meshes (`simulation/mujoco/assets`). The 3D twin moves holonomically, with upstream's wheel kinematics.
  - **Keyboard:** `i k j l u o` drive, as upstream's keyboard teleop. The head is on `< >` (pan) and `, .` (tilt), with `?` to centre it, as upstream.
  - **Gamepad:** in DRIVE mode the right stick tilts the head and the D-pad pans it.
  - **Joy-Cons:** they drive the arms (with orientation-only motion control) and the base.
- **The real robot** with `--real`: upstream's two buses.

  | Bus | Motors |
  |---|---|
  | port1 | left arm 1–6, head 7 (pan), 8 (tilt) |
  | port2 | right arm 1–6, LeKiwi 7 (left), 8 (back), 9 (right) |

  The two buses are told apart by their IDs (port2 has a 9). If a motor is missing, the rest still works.

The default robot keeps upstream's numbers: all 17 servos at 12 V, and arms and head on two buses shared with the base.
