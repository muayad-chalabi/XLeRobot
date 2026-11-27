# XLeRobot Lite: bill of materials

Prices are approximate US prices (late 2026) without shipping, taxes or filament. Where a part is the same as in upstream XLeRobot's BOM ([`docs/en/source/hardware/getting_started/material.md`](../../docs/en/source/hardware/getting_started/material.md)), the link is upstream's, and that page has the EU / CN / IN sources.

## Total

| | US |
|---|---|
| **XLeRobot Lite** (your laptop, two wrist cameras) | **~$560** |
| compared with XLeRobot (basic) | ~$660 |
| You save | the 3 omni wheels, 3 servos, the head and its camera; one servo board more |

## Motors and structure

| Part | Qty | Unit (US) | Total | Source / note |
|---|---|---|---|---|
| STS3215 servo, **12 V** (30 kg·cm), arms | 12 | $14 | $168 | [Wowrobo](https://shop.wowrobo.com/products/feetech-sts3215-servo-12v-30kg-high-torque-servo-for-so-arm100) (as upstream) |
| STS3215 servo, **7.4 V** (19.5 kg·cm), wheels | 2 | ~$13 | $26 | the standard SO-101 servo |
| IKEA RÅSKOG utility cart | 1 | $39.99 | $40 | [IKEA](https://www.ikea.com/us/en/p/raskog-utility-cart-black-40582181/#content) |
| Empty 1 kg filament spool (200 mm flanges, 75 mm wide, 53 mm core) | 2 | free | – | any brand with those sizes; measure yours and set `WHEEL_D` / `SPOOL_W` in `wheel_module.py` |
| Bearing 30 × 37 × 4 mm (6706ZZ) | 2 | ~$3 | $6 | as upstream's dual-wheel build |
| M3 screws + nuts set | 1 | $14.99 | $15 | [Amazon](https://a.co/d/4NfBpNS) (as upstream); M3 × 12 under the tray, M2 × 6 into the servos |

## Electronics

| Part | Qty | Unit (US) | Total | Source / note |
|---|---|---|---|---|
| Anker SOLIX C300 power station (or any battery with 2 × 60 W USB-C PD and a 12 V port) | 1 | $179.99 | $180 | [Anker](https://www.ankersolix.com/products/c300-dc) (as upstream) |
| Waveshare bus servo board | **3** | $10.55 | $32 | [Amazon](https://www.amazon.com/Waveshare-Integrates-Control-Circuit-Supports/dp/B0CTMM4LWK/) (as upstream); one per bus |
| USB-C → DC cable, 12 V (PD trigger), arm boards | 2 | $8.99 | $18 | [Amazon](https://www.amazon.com/dp/B0CDBWHXDZ) (as upstream) |
| 12 V → 7.4 V buck converter, ≥ 8 A, + 12 V car-socket plug, base board | 1 | ~$15 | $15 | two 7.4 V STS3215 stall at ~2.7 A each |
| USB-C → USB-A cable 2-pack (boards → laptop) | 2 | $8.99 | $18 | [Amazon](https://a.co/d/0mWsmhG) (as upstream) |
| 4 ft 5264 servo cables | 1 | $21.99 | $22 | [Amazon](https://www.amazon.com/dp/B0D2W47V8V) (as upstream) |
| USB hub (if the laptop has fewer than 3 + camera ports) | 1 | $15.99 | – | [Amazon](https://a.co/d/6tJW8lN), optional |

## Sensors

| Part | Qty | Unit (US) | Total | Source / note |
|---|---|---|---|---|
| Wrist camera | 2 | $12.98 | $26 | [Amazon](https://a.co/d/fXX2odP) (as upstream) |
| Head camera | – | – | – | none: the Lite has no head |

**Sum: ~$566** (≈ $560).

## Printed parts

The spool-wheel modules are in [`hardware/wheel_module`](../hardware/wheel_module/README.md), printed in PETG or PLA, flat, without supports.

| File | Qty |
|---|---|
| `wm_servo_plate.stl` | 2 |
| `wm_bearing_plate.stl` | 2 |
| `wm_top_plate.stl` | 2 |
| `wm_shelf_clamp.stl` | 2 |
| `wm_horn_spacer.stl` | 2 |
| `spool_servo_hub.stl` + `spool_expander_wedge.stl` | 2 each |
| `spool_bearing_hub.stl` | 2 |
| SO-101 follower arms | 2 sets: [SO-ARM100](https://github.com/TheRobotStudio/SO-ARM100) |

The arm-base feet from upstream (`hardware/XLeRobot_0_4_0_extra.stl`) work on the flipped tray, or bolt the SO-101 bases straight through it.

## Not needed (compared with XLeRobot)

- 3 × 4" omni wheels and their hubs (LeKiwi)
- 3 base servos and the 2 head servos (12 V)
- Head camera, neck and gimbal prints
- Raspberry Pi: the laptop on top drives the buses directly
