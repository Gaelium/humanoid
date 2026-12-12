# F7c–f · motion after a fault

All simulations start on level ground with two active chains. Values are
worst per group over the two seconds after a fault. Swing covers all
rotary axes. Slip integrates each sample’s larger longitudinal mismatch
from the start. The last column shows minimum support reserve after
settling. These are design screens. The models omit a falling wet payload,
real impacts, tolerances in brake response and electronic transients.

| Group | Pass | Travel mm | Drop mm | Yaw ° | Swing ° | Slip mm | Tip mm |
|---|---:|---:|---:|---:|---:|---:|---:|
| [Wheel torque cut](runs/coast.0000.jsonl) | 0/32 | 448.3 | 28.4 | 36.7 | 105.4 | 0.3 | 64.1 |
| [Lift loss](runs/fall.0000.jsonl) | 0/24 | 64.5 | 631.6 | 0.1 | 105.4 | 0.4 | 63.9 |
| [Joint holding](runs/clamp.0000.jsonl) | 6/16 | 64.5 | 46.0 | 0.0 | 105.3 | 0.3 | 68.6 |
| [Applied proof loads](runs/retention.0000.jsonl) | 9/24 | 64.8 | 30.8 | 0.0 | 105.0 | 0.2 | 59.5 |
| [Wheel settings](runs/wheelhold.0000.jsonl) | 15/24 | 450.9 | 3.0 | 37.5 | 15.2 | 9.8 | 4.4 |
| [First shutdown](runs/braked.0000.jsonl) | 4/16 | 31.7 | 32.2 | 0.0 | 8.6 | 2.6 | 37.9 |
| [Ordered shutdown](runs/sequence.0000.jsonl) | 18/24 | 28.1 | 28.8 | 0.0 | 19.9 | 3.2 | 41.5 |

## Loaded cruise with 30 ms brake engagement

Both wrists receive a downward force equivalent to 600 g, with no payload inertia.
The 2.2 N m pitch holding scenario applies after loss of power. Each row
compares two tire frictions, 0.30 and 0.68. The strong brake represents
a possible static holding torque. Its dynamic behavior is unknown.

| Group | Pass | Travel mm | Drop mm | Yaw ° | Swing ° | Slip mm | Tip mm |
|---|---:|---:|---:|---:|---:|---:|---:|
| [0.08 m/s · Coast](runs/wheelhold.0000.jsonl) | 2/2 | 69.3 | 3.0 | 0.0 | 3.7 | 0.1 | 104.0 |
| [0.08 m/s · 2.2 N m](runs/wheelhold.0000.jsonl) | 2/2 | 5.5 | 3.0 | 0.0 | 3.7 | 0.1 | 104.0 |
| [0.08 m/s · 9.52 N m](runs/wheelhold.0000.jsonl) | 2/2 | 3.2 | 3.0 | 0.0 | 3.7 | 0.4 | 79.9 |
| [0.08 m/s · One brake](runs/wheelhold.0000.jsonl) | 2/2 | 22.7 | 3.0 | 3.7 | 3.7 | 0.1 | 101.0 |
| [0.18 m/s · Coast](runs/wheelhold.0000.jsonl) | 0/2 | 242.4 | 3.0 | 0.0 | 3.7 | 0.2 | 78.3 |
| [0.18 m/s · 2.2 N m](runs/wheelhold.0000.jsonl) | 2/2 | 21.4 | 3.0 | 0.0 | 3.7 | 0.2 | 102.7 |
| [0.18 m/s · 9.52 N m](runs/wheelhold.0000.jsonl) | 2/2 | 10.3 | 3.0 | 0.0 | 5.5 | 3.1 | 40.0 |
| [0.18 m/s · One brake](runs/wheelhold.0000.jsonl) | 0/2 | 104.0 | 3.0 | 17.5 | 5.1 | 0.2 | 94.7 |
| [0.30 m/s · Coast](runs/wheelhold.0000.jsonl) | 0/2 | 450.9 | 3.0 | 0.1 | 3.7 | 0.3 | 4.4 |
| [0.30 m/s · 2.2 N m](runs/wheelhold.0000.jsonl) | 2/2 | 53.3 | 3.0 | 0.0 | 10.4 | 0.3 | 88.8 |
| [0.30 m/s · 9.52 N m](runs/wheelhold.0000.jsonl) | 1/2 | 23.1 | 3.0 | 0.0 | 15.2 | 9.8 | 18.8 |
| [0.30 m/s · One brake](runs/wheelhold.0000.jsonl) | 0/2 | 230.9 | 3.0 | 37.5 | 15.0 | 0.4 | 94.4 |

## Contact force correction

The support column above uses [paired wheel forces](configs/reaction.json).
The original method included non-ground forces on the frame in 8
lift crash cases. All 160 pairs matched on asset digest, outcome
and every other measurement. The original event records remain
available. These corrections do not count as independent trials.

| Original | Paired ID | Earlier mm | Corrected mm |
|---|---|---:|---:|
| fall-0000-c9baf597 | reaction-0032-58cd5e6b | -307.65 | 70.65 |
| fall-0003-4d3afd60 | reaction-0035-6983a6ee | -307.56 | 70.65 |
| fall-0006-95a136c6 | reaction-0038-be253340 | -833.69 | 64.19 |
| fall-0009-f87bd834 | reaction-0041-a59bda02 | -834.83 | 64.18 |
| fall-0012-145f1194 | reaction-0044-c60785da | -310.26 | 73.92 |
| fall-0015-9bb56b2e | reaction-0047-53842b85 | -315.18 | 73.60 |
| fall-0018-15b9416f | reaction-0050-64213038 | -902.06 | 68.09 |
| fall-0021-e49f7af3 | reaction-0053-bef9eb02 | -920.46 | 63.89 |

## Applied gravity force on each wrist

Cruise 0.30 m/s and lowering 0.12 m/s before hard loss. Maximum swing in
degrees for 30 ms engagement. Parentheses identify failures.

| Equivalent kg | 0.8 N m | 1.5 N m | 2.2 N m | 3.0 N m |
|---|---:|---:|---:|---:|
| 0.00 | 10.3 | 10.3 | 10.3 | 10.3 |
| 0.60 | (84.8) | 10.2 | 10.2 | 10.3 |
| 0.90 | (104.7) | (41.4) | 10.0 | 10.0 |

## Local deceleration and passive holding

At 0.18 m/s with 600 g equivalent per wrist. Worst lift drop in millimeters
across the two wheel brakes. Hard loss removes torque at once. Ordered
link loss requests braking and starts reducing speed at 60 ms. Supply
is cut 80 ms later. Parentheses identify a drop above 15 mm.

| Descent m/s | Fault | 30 ms | 45 ms | 70 ms | Pass |
|---|---|---:|---:|---:|---:|
| 0.06 | Hard | 5.9 | 10.7 | (22.0) | 4/6 |
| 0.06 | Link | 5.5 | 6.0 | 6.5 | 6/6 |
| 0.12 | Hard | 9.1 | (15.4) | (28.8) | 2/6 |
| 0.12 | Link | 11.0 | 12.0 | 13.0 | 6/6 |

## Fresh command-gate regressions

The [ordered fault streams](configs/orderedgate.json) and [40 s streams](configs/orderedlong.json)
assert the brake release signal on every simulated tick. A correct
stop is still an interrupted stream. Each availability cell uses new
synthetic loss timings. This does not benchmark a physical radio.

| Set | Gate pass | Unintended restart ticks |
|---|---:|---:|
| orderedgate | 1300/1300 | 0 |
| orderedlong | 400/400 | 0 |

| Loss | Delay | Uninterrupted 40 s | Wilson 95% |
|---|---|---:|---:|
| 2% | 10 ms | 100/100 | 96.3%–100.0% |
| 10% | 10 ms | 100/100 | 96.3%–100.0% |
| 40% | 10 ms | 67/100 | 57.3%–75.4% |
| 2% | 45 ms | 100/100 | 96.3%–100.0% |

[Analysis](../scripts/stop_report.py) and [command comparison](link.md).
