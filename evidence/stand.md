# F10 · stand, operate, park and let go

All runs begin and end at the tool station. The user’s actual
tools have not been measured. The upper hand squeezes a physical
spring trigger on the synthetic stick. The mop has no switch.
No suction, water, dirt or cord is simulated. Development grids
include hardware, contact and reference failures.

## Parking and ground support

Success is for the entire motion. Upright stands rest at an
assumed +0.13 rad pitch stop. The rail is a separate fixture.
Heading and first-command slew are in the saved records.

| Motion | Self-standing | Rail | Worst parked yaw ° | Least ground contact | Peak command speed ratio |
|---|---:|---:|---:|---:|---:|
| [Initial vacuum](runs/stand.0000.jsonl) | 2/2 | 2/2 | 0.9 | 99.7% | 0.548 |
| [Initial mop](runs/stand.0000.jsonl) | 0/1 | 0/1 | 11.8 | 89.5% | 0.605 |
| [Pressure reference error](runs/moppark.0000.jsonl) | 0/8 | 0/8 | 12.1 | 93.7% | 12.963 |
| [Corrected reference](runs/trimpark.0000.jsonl) | 0/8 | 1/8 | 12.1 | 93.5% | 0.883 |
| [3 s alignment](runs/yawpark.0000.jsonl) | 0/3 | 1/3 | 10.3 | 98.3% | 1.108 |
| [4.4 s alignment](runs/yawpark.0000.jsonl) | 3/3 | 3/3 | 9.2 | 98.4% | 0.756 |

## Stick on a 4 mm square step

Matched [original cycles](runs/stepstand.0000.jsonl) and [duty audit](configs/activeduty.json).
The first count uses full-cycle RMS. The second also limits working
stroke RMS on every axis. One cell per stand geometry. Worst measured
values shown. Sampled skid normal includes short seam impacts.

| Drag setting N | Cycle | Active | Drift mm | Head error mm | Wrist N m | Tip mm min | Cycle RMS ratio | Active RMS ratio | Skid peak N |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 2 | 2/2 | 2/2 | 2.24 | 10.9 | 3.33 | 84.6 | 0.580 | 0.616 | 119.6 |
| 5 | 2/2 | 2/2 | 2.26 | 14.5 | 3.33 | 68.3 | 0.581 | 0.616 | 135.2 |
| 10 | 2/2 | 2/2 | 2.37 | 26.8 | 3.33 | 81.9 | 0.583 | 0.655 | 150.5 |
| 15 | 2/2 | 2/2 | 2.55 | 39.2 | 3.57 | 75.6 | 0.643 | 0.906 | 122.2 |
| 20 | 2/2 | 0/2 | 3.06 | 59.6 | 4.28 | 70.9 | 0.768 | 1.061 | 153.6 |
| 30 | 0/2 | 0/2 | 6.28 | 104.8 | 5.19 | 47.5 | 0.968 | 1.322 | 140.1 |
| 40 | 0/2 | 0/2 | 8.63 | 112.6 | 6.19 | 25.0 | 1.094 | 1.462 | 159.0 |

## Diameter and switch geometry

The movement grid uses a 420 mm separation. The [shaft set](runs/stickspan.0000.jsonl)
tests 5 and 15 N and friction 0.38 and 0.78. The [switch set](runs/trigger.0000.jsonl)
uses a 32 mm grip and 5 N at three return rates. Center offsets are
along the pole. Trigger on requires at least 2 mm depression.

| Diameter mm | Pass | Max drift mm | Least trigger time on |
|---:|---:|---:|---:|
| 18 | 4/4 | 3.77 | 100.0% |
| 24 | 4/4 | 3.74 | 100.0% |
| 32 | 4/4 | 3.95 | 100.0% |
| 40 | 4/4 | 3.64 | 100.0% |
| 46 | 4/4 | 3.76 | 100.0% |

| Switch offset mm | Pass | Least on | Max travel mm | Max residual mm |
|---:|---:|---:|---:|---:|
| 0 | 3/3 | 100.0% | 3.141 | -0.000 |
| 35 | 3/3 | 100.0% | 3.405 | -0.000 |
| 65 | 3/3 | 100.0% | 3.403 | -0.000 |
| 95 | 0/3 | 0.0% | 0.120 | -0.000 |

## Mop loading and edge shape

The [mop grid](runs/moplevel.0000.jsonl) uses 2, 5, 10 and 15 N.
Every 4 mm abrupt edge jammed. The bevel changes the floor for
40 mm before the edge. The spring condition only changes swivel
stiffness to 2.6 N m/rad. No attachment mechanism was evaluated.
The last row removes steering lead, advance and opposite parking yaw.
Columns at each drag include both stands and use the active gate.

| Surface | No rail | Rail | 2 N | 5 N | 10 N | 15 N |
|---|---:|---:|---:|---:|---:|---:|
| Level | 3/4 | 3/4 | 2/2 | 2/2 | 2/2 | 0/2 |
| Square lip | 0/4 | 0/4 | 0/2 | 0/2 | 0/2 | 0/2 |
| Bevel | 2/4 | 3/4 | 2/2 | 2/2 | 1/2 | 0/2 |
| Bevel + spring | 2/4 | 3/4 | 2/2 | 2/2 | 1/2 | 0/2 |
| Bevel + spring, no lead | 2/4 | 2/4 | 2/2 | 2/2 | 0/2 | 0/2 |

## Interpretation

All 54 paired inputs match in model digest, shared metrics and flags
other than the new active duty gate. The paired integrations describe
the same physical trials. The next provisional limits are 15 N on
the stick, 10 N for a level mop and 5 N on a beveled step across
both storage conditions. These are running-resistance settings on
this motion. Skid friction, transient impact and yaw torque add load.
The user’s tools and long-duty thermal capacity remain untested.

[Plot](figures/stand.svg) · [Analysis](../scripts/stand_report.py) · [Assumptions](../design/stand.md)
