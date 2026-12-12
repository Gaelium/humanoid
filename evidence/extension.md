# F1c–i · adapting the stroke

Prepared starts, development simulation. Every run starts with the tool between open fingers.
Variants of the same maneuver are correlated. These grids do not estimate household reliability.

| Input | Pass / total | Failure flags (overlap) |
|---|---|---|
| [preload](../scenes/preload.json) | 21 / 36 | duty 15, path 10, ground 6 |
| [styles](../scenes/styles.json) | 3 / 12 | path 6, duty 6, tip 4, cable 4, ground 3, traction 3, slip 1, stroke 1 |
| [swiffer](../scenes/swiffer.json) | 0 / 36 | slip 36, path 36, tip 36, duty 36, stroke 36, return 27, traction 24, turn 10, ground 8 |
| [edge](../scenes/edge.json) | 0 / 32 | ground 29, turn 16, tip 10, slip 8, path 8, traction 8, duty 8, stroke 8 |
| [bias](../scenes/bias.json) | 41 / 54 | ground 11, tip 3 |
| [slow](../scenes/slow.json) | 52 / 54 | ground 2, tip 1 |
| [bevel](../scenes/bevel.json) | 15 / 60 | path 36, duty 36, tip 25, slip 24, traction 24, stroke 24, turn 20, ground 13, return 5 |
| [steer](../scenes/steer.json) | 0 / 16 | turn 10, heading 10, reach 8, speed 8, path 4, duty 4, ground 3 |
| [mirror](../scenes/mirror.json) | 2 / 16 | turn 10, heading 10, path 4, reach 4, ground 4, speed 4 |
| [advance](../scenes/advance.json) | 12 / 24 | turn 8, heading 8, path 4, reach 4, ground 4, speed 4 |
| [steercheck](../scenes/steercheck.json) | 18 / 48 | turn 18, heading 18, swivel_stop 18 |
| [geometry](../scenes/geometry.json) | 109 / 135 | duty 24, slip 6 |

## Sensitivity and grip geometry

All stick rows below use a 420 mm grip spread. Each bias cell combines two timesteps,
three contact times and three load settings (2, 10, 15 N). Each geometry cell
combines those three loads and three pad friction estimates at 2 mm bias and 10.05 s.

| Stroke | 0 mm down | 2 mm down | 5 mm down |
|---|---|---|---|
| 6.70 s | 12/18 | 14/18 | 15/18 |
| 10.05 s | 16/18 | 18/18 | 18/18 |

| Upper station | 18 mm | 23 mm | 32 mm | 38 mm | 46 mm |
|---|---|---|---|---|---|
| 0.85 m | 9/9 | 9/9 | 9/9 | 9/9 | 9/9 |
| 0.97 m | 9/9 | 9/9 | 9/9 | 9/9 | 6/9 |
| 1.02 m | 8/9 | 8/9 | 6/9 | 0/9 | 0/9 |

## Mop assistance

F1e uses the ordinary turn. F1i uses extra shaft yaw, reversed hand order, slower motion and
160 mm extra base travel, with stricter speed and stop-clearance criteria. Compare only
within a protocol. A flat trial still has a friction transition.

| Protocol | Surface | Steering | Pass / total |
|---|---|---|---|
| bevel | 4 mm square | free swivel | 0 / 12 |
| bevel | 4 mm square | return spring | 0 / 12 |
| bevel | bevel | return spring | 7 / 12 |
| bevel | flat | free swivel | 0 / 12 |
| bevel | flat | return spring | 8 / 12 |
| steercheck | bevel | free swivel | 0 / 24 |
| steercheck | flat | free swivel | 18 / 24 |

All [records](runs) and [inputs](configs) are grouped by batch name. The 135-case
geometry output uses two shards. [Script](../scripts/extension_report.py).
