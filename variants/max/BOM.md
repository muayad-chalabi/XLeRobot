# XLeRobot Max: bill of materials

Prices are approximate US prices (late 2026) without shipping, taxes or filament. Where a part is the same as in upstream XLeRobot's BOM ([`docs/en/source/hardware/getting_started/material.md`](../../docs/en/source/hardware/getting_started/material.md)), the link is upstream's, and that page has the EU / CN / IN sources.

## Total

| | US |
|---|---|
| **XLeRobot Max** (your laptop, two wrist cameras) | **~$770** |
| compared with XLeRobot (basic) | ~$660 |
| Extra | 4 mecanum wheels and 2 Z axes (extrusions, V-wheels, springs, 2 servos); no omni wheels, no head |

## Motors and structure

| Part | Qty | Unit (US) | Total | Source / note |
|---|---|---|---|---|
| STS3215 servo, **12 V** (30 kg·cm), arms | 12 | $14 | $168 | [Wowrobo](https://shop.wowrobo.com/products/feetech-sts3215-servo-12v-30kg-high-torque-servo-for-so-arm100) (as upstream) |
| STS3215 servo, **7.4 V** (19.5 kg·cm): 4 wheels + 2 Z axes | 6 | ~$13 | $78 | the standard SO-101 servo |
| IKEA RÅSKOG utility cart | 1 | $39.99 | $40 | [IKEA](https://www.ikea.com/us/en/p/raskog-utility-cart-black-40582181/#content) |
| Mecanum wheels, 100 mm (4"), set of 4 (2 left-hand + 2 right-hand) | 1 | ~$45 | $45 | upstream's listing: [AliExpress](https://aliexpress.ru/item/1005006950038237.html?gatewayAdapt=glo2rus&sku_id=12000038827781076) |
| 2040 V-slot extrusion, 700 mm | 2 | ~$9 | $18 | |
| Delrin solid V-wheel kit (wheel + 2 × 625ZZ) | 8 | ~$2.50 | $20 | |
| Eccentric spacer 6 mm + 10 mm aluminium spacer | 4 + 8 | | ~$8 | |
| Constant-force spring, 1.25 kgf × 10 mm, ≥ 538 mm extension | 2 | ~$9 | $18 | weigh your carriage + arm and pick the nearest |
| M5 hardware: 12 × M5 × 50 + nyloc (clamps), 44 × M5 × 12 button head + drop-in T-nut, 8 × M5 × 20, 8 × M5 × 35 + nyloc (wheels) | 1 lot | | ~$15 | |
| Heat-set inserts: 8 × M4 (arm bases), 4 × M3 (spring posts) + M4 × 12, M3 × 8 | 1 lot | | ~$8 | |
| M3 screws + nuts set (mecanum brackets: 4 × M3 × 12 each, M2 × 6 into the servos) | 1 | $14.99 | $15 | [Amazon](https://a.co/d/4NfBpNS) (as upstream) |

The full rack hardware list, with every screw, is in [`hardware/rack_z/report.md`](../hardware/rack_z/report.md).

## Electronics

| Part | Qty | Unit (US) | Total | Source / note |
|---|---|---|---|---|
| Anker SOLIX C300 power station (or any battery with 2 × 60 W USB-C PD and a 12 V port) | 1 | $179.99 | $180 | [Anker](https://www.ankersolix.com/products/c300-dc) (as upstream) |
| Waveshare bus servo board | **3** | $10.55 | $32 | [Amazon](https://www.amazon.com/Waveshare-Integrates-Control-Circuit-Supports/dp/B0CTMM4LWK/) (as upstream); one per bus |
| USB-C → DC cable, 12 V (PD trigger), arm boards | 2 | $8.99 | $18 | [Amazon](https://www.amazon.com/dp/B0CDBWHXDZ) (as upstream) |
| 12 V → 7.4 V buck converter, ≥ 15 A, + 12 V car-socket plug, base board | 1 | ~$20 | $20 | six 7.4 V servos; wheels and Z rarely stall together |
| USB-C → USB-A cable 2-pack (boards → laptop) | 2 | $8.99 | $18 | [Amazon](https://a.co/d/0mWsmhG) (as upstream) |
| 4 ft 5264 servo cables (the Z axes need long runs with a service loop) | 2 | $21.99 | $44 | [Amazon](https://www.amazon.com/dp/B0D2W47V8V) (as upstream) |
| USB hub (if the laptop has fewer than 3 + camera ports) | 1 | $15.99 | – | [Amazon](https://a.co/d/6tJW8lN), optional |

## Sensors

| Part | Qty | Unit (US) | Total | Source / note |
|---|---|---|---|---|
| Wrist camera | 2 | $12.98 | $26 | [Amazon](https://a.co/d/fXX2odP) (as upstream) |
| Head camera | – | – | – | none: the Max has no head |

**Sum: ~$772** (≈ $770).

## Printed parts

PETG recommended for the rack parts and brackets. Everything prints flat, without supports, on a 220 × 220 bed.

| File | Qty | From |
|---|---|---|
| `mm_bracket.stl` | 4 | [`hardware/mecanum_module`](../hardware/mecanum_module/README.md) |
| `mm_shelf_clamp.stl` | 4 | same |
| `mecanum_wheel_motor_coupling.stl` | 4 | upstream [`hardware/mecanum`](../../hardware/mecanum) |
| `rz_clamp_front.stl`, `rz_clamp_back.stl` | 6 each | [`hardware/rack_z`](../hardware/rack_z/README.md) |
| `rz_rack.stl` | 8 | same |
| `rz_carriage.stl`, `rz_carriage_mirror.stl` | 1 each | same |
| `rz_pinion.stl`, `rz_spring_post.stl`, `rz_drum.stl`, `rz_bottom_cap.stl` | 2 each | same |
| `rz_top_cap.stl`, `rz_top_cap_mirror.stl` | 1 each | same |
| SO-101 follower arms | 2 sets | [SO-ARM100](https://github.com/TheRobotStudio/SO-ARM100) |

## Not needed (compared with XLeRobot)

- 3 × 4" omni wheels and their hubs (LeKiwi), and the cart's casters
- 3 base servos and the 2 head servos (12 V)
- Head camera, neck and gimbal prints
- Raspberry Pi: the laptop on top drives the buses directly
