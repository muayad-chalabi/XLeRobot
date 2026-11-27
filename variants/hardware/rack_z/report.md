# Shoulder Z axes: rack and pinion on V-slot (one per arm)

Carriage centre 217 → 695 mm above the floor (478 mm); the SO-101's shoulder (joint 1) rides 40 mm above it, so it travels 257 → 735 mm.

## Printed parts

| Part | Qty | Size (mm) | ≈ Mass | Watertight | Overhang > 45° | Longest bridge |
|---|---|---|---|---|---|---|
| `rz_clamp_front.stl` | 6 | 124 × 20 × 40 | 50 g | yes | 0 mm² | 3.0 mm |
| `rz_clamp_back.stl` | 6 | 124 × 16 × 40 | 44 g | yes | 0 mm² | 4.7 mm |
| `rz_rack.stl` | 8 | 170 × 30 × 10 | 30 g | yes | 0 mm² | 0.0 mm |
| `rz_carriage.stl` | 1 | 210 × 134 × 30 | 178 g | yes | 0 mm² | 4.2 mm |
| `rz_carriage_mirror.stl` | 1 | 210 × 134 × 30 | 178 g | yes | 0 mm² | 4.2 mm |
| `rz_pinion.stl` | 2 | 40 × 40 × 15 | 11 g | yes | 0 mm² | 6.3 mm |
| `rz_spring_post.stl` | 2 | 26 × 24 × 5 | 2 g | yes | 0 mm² | 4.5 mm |
| `rz_drum.stl` | 2 | 14 × 14 × 11 | 1 g | yes | 0 mm² | 0.0 mm |
| `rz_top_cap.stl` | 1 | 85 × 42 × 18 | 27 g | yes | 0 mm² | 9.5 mm |
| `rz_top_cap_mirror.stl` | 1 | 85 × 42 × 18 | 27 g | yes | 0 mm² | 9.5 mm |
| `rz_bottom_cap.stl` | 2 | 44 × 42 × 22 | 17 g | yes | 0 mm² | 9.5 mm |

## Loads (per arm)

Moving mass ≈ 1.03 kg (SO-101 0.632 kg, carriage, wheels, servo, spring). Worst moment on the carriage = arm weight at 250 mm + payload at 450 mm (full extension). The arm's own joints are checked in the twin (`variants/twin`).

| | typical, 0.2 kg | maximum, 0.5 kg | limit |
|---|---|---|---|
| Moment on the carriage | 2.43 N·m | 3.76 N·m | |
| Z servo torque with the spring | 0.057 N·m | 0.102 N·m | 1.91 N·m stall |
| Z servo torque without the spring | 0.270 N·m | 0.323 N·m | |
| Load per V-wheel | 9.6 N | 14.8 N | 50 N (SF 3.4) |
| Extrusion stress above the top clamp | 3.5 MPa | 5.4 MPa | ~150 MPa (6063-T5) |
| Extrusion tip deflection (carriage at the top) | 0.111 mm | 0.172 mm | |
| … seen at the gripper | 0.48 mm | 0.74 mm | |
| Pull on an arm insert | 20 N | 31 N | 600 N (SF 19) |
| Carriage plate bending | 1.2 MPa | 1.9 MPa | 30 MPa |
| Clamps vs sliding down the posts | SF 448 | SF 360 | |
| Rack tooth bending (Lewis) | 0.4 MPa | 0.8 MPa | 30 MPa (14 at servo stall) |

- Constant-force spring: **1.25 kgf**, 10 mm wide, ≥ 538 mm extension (balances the carriage and arm with 0.1 kg).
- Pinion module 2, 18 teeth: 4.23 turns over the travel (STS3215 in velocity mode, turns counted by the controller); 85 mm/s at 45 rpm.

## Hardware (both arms)

| Item | Qty |
|---|---|
| 2040 V-slot extrusion, 700 mm | 2 |
| Delrin solid V-wheel kit (wheel + 2x 625ZZ) | 8 |
| Eccentric spacer 6 mm + 10 mm aluminium spacer | 4 + 8 |
| M5 × 35 button head + nyloc nut (wheels) | 8 |
| STS3215 servo, 7.4 V (19.5 kg·cm), velocity mode, 3-pin bus cable | 2 |
| Constant-force spring 1.25 kgf × 10 mm, ≥ 538 mm | 2 |
| M5 × 50 + nyloc nut (post clamps) | 12 |
| M5 × 12 button head + drop-in T-nut (clamps → extrusion 12, racks 32) | 44 |
| M5 × 20 (caps into the extrusion's tapped ends) | 8 |
| M4 heat-set insert (SO-101 base) + M4 × 12 | 8 |
| M3 heat-set insert + M3 × 8 (spring post) | 4 |
| M4 × 25 (spring drum axle) | 2 |
| M3 × 8 (pinion to horn) + M3 × 6 (spring strip end) | 8 + 2 |
| M2 × 6 (servo into its wall) | 8 |
| Zip ties 3 × 150 mm | 10 |

## Checks

- All parts are watertight, fit the bed and print without supports.
