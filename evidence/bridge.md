# Give the wrist room to tilt

The 680 N/m guide and relieved backplate cleared the 60 development
routes on the 104 mm R8 pads. The rigid version stopped ten times
on the same inputs. These are selected cases. Each M/E/A triplet
reuses one physical start. No rate prediction for the home.

![Housing and limit reaction](figures/bridge.svg)

## What the original collision filter concealed

The transverse guide is on a separate link. It could hit the
forearm during the mop and dishwasher motions. The parent-palm
pair itself could overlap without a force response. F28a checks
the working housing from 29 mm onward on the original design
and includes direct contacts on the revised housing. Require 5 mm
gap at 200 Hz. The first 29 or 40 mm of spindle shares the rotary
joint envelope. Verify the axes, stops, gears and cables in CAD
and hardware. This audit does not qualify the joint internals.

| Assembly | Spring N/m | Passed | Housing flags | Collisions | Inhibited | Min gap mm | Max stop N |
|---|---:|---:|---:|---:|---:|---:|---:|
| Original, no audit | 680 | 36/60 | 0 | 24 | 0 | — | 25.46 |
| Original, no audit | 260 | 36/60 | 0 | 24 | 0 | — | 33.01 |
| Original, no audit | Fixed | 51/60 | 0 | 0 | 9 | — | — |
| Original | 680 | 0/60 | 60 | 24 | 0 | -30.346 | 25.46 |
| Original | Fixed | 0/60 | 51 | 0 | 9 | -30.346 | — |
| Original, downward stow | 680 | 0/4 | 4 | 2 | 0 | -30.346 | 24.44 |
| Original, downward stow | Fixed | 0/4 | 4 | 0 | 0 | -30.346 | — |
| Raised | 680 | 24/60 | 36 | 36 | 0 | -0.283 | 33.79 |
| Raised | Fixed | 24/60 | 26 | 26 | 10 | -0.285 | — |
| Pilot, wrong command | 680 | 4/7 | 2 | 2 | 0 | 1.951 | 45.45 |
| Pilot, wrong command | Fixed | 4/7 | 2 | 2 | 0 | 2.113 | — |
| Pilot, corrected | 680 | 7/7 | 0 | 0 | 0 | 7.384 | 24.73 |
| Pilot, corrected | Fixed | 7/7 | 0 | 0 | 0 | 7.390 | — |
| Relieved | 680 | 60/60 | 0 | 0 | 0 | 7.298 | 25.44 |
| Relieved | Fixed | 50/60 | 0 | 0 | 10 | 7.300 | — |

The original unaudited counts reproduce F25e conditions. Do not
promote them to feasibility evidence. The raised version places
the beam 120 mm above its joints and lowers the spare arm in the
kitchen. The stow-only controls still overlapped. On floor tools
the 29 mm spindle let the rear upper corner run into the drop.
On the first stick, the housing gate triggered at 7.695 s, contact
at 8.235 s and drift followed. The relieved plate moves its back
face to 40 mm and lowers its upper corner from 28 to 16 mm while
preserving TCP, mass, slider stroke, paths and trigger settings.

## F28b · controls and corrected comparison

A boolean named relief also invoked one metre of floor compensation.
The first 14 pilot rows remain visible as an invalid comparison.
The fixed key palm_relief separates geometry from the floor.
The corrected 14 are exact pilot duplicates of the larger set.
Neither pilot enters the 60-command comparison. Stop counts include
all interrupted chores due to missing preload. A trigger stop
before the tilt cannot demonstrate later working clearance.

| Route | Fixed | Floating | Min mm | Stop ms | Stop N | Peak impulse N s | Max wrist N m | Max slip mm | Max duty | Min tip mm |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| Stick | 14/24 | 24/24 | 7.298 | 2052.000 | 14.773 | 1.649 | 3.539 | 2.623 | 0.870 | 62.394 |
| Mop level | 6/6 | 6/6 | 7.527 | 2156.000 | 2.792 | 2.693 | 4.606 | 7.111 | 0.551 | 52.434 |
| Mop bevel | 6/6 | 6/6 | 7.483 | 0.000 | 0.000 | 0.000 | 4.543 | 7.360 | 0.555 | 46.781 |
| Scrub | 6/6 | 6/6 | 21.831 | 0.000 | 0.000 | 0.000 | 2.043 | 3.962 | 0.535 | 85.236 |
| Load | 6/6 | 6/6 | 21.837 | 44573.000 | 25.436 | 111.857 | 2.223 | 1.885 | 0.542 | 84.372 |
| Unload | 6/6 | 6/6 | 21.809 | 43836.000 | 24.841 | 104.716 | 2.233 | 2.057 | 0.559 | 87.051 |
| Wash | 6/6 | 6/6 | 21.808 | 0.000 | 0.000 | 0.000 | 1.691 | 2.610 | 0.591 | 88.100 |

Extrema in the last table apply to the spring guide runs. Stop
time sums all samples at nominal stroke or beyond. Impulse
is the full-cycle integral of the absolute limit reaction.
Wrist load is the norm at the cut, while duty is normalized
per actuator including the active stroke on the floor routes.

Smallest gap on clearpalm-0006-7548ad9d at 12.455 s on adrop-apalm.
Highest modeled guide stop load on clearpalm-0031-8e748c23 at 0.030 s.
The opening axis points vertically at the start of both door
motions. Gravity on the 338 g moving parts gives 3.32 N against
2.04 N at full spring travel. Eight of twelve dishwasher runs
reached peak stop load at 30 ms. Check gravity support and
repeat with a second stage of passive springs and finer steps.

[Per-attempt metrics](bridge.csv) · [stationary probes](centering.md) ·
[protocol](../paper/experiments.md). Rebuild with `python -m scripts.bridge_report`.

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [commonhand](configs/commonhand.json) | [1](runs/commonhand.0000.jsonl) · [2](runs/commonhand.0001.jsonl) | 180 | 123 | 0 | 0 |
| [oldpalm](configs/oldpalm.json) | [1](runs/oldpalm.0000.jsonl) · [2](runs/oldpalm.0001.jsonl) | 120 | 0 | 0 | 0 |
| [downpalm](configs/downpalm.json) | [1](runs/downpalm.0000.jsonl) | 8 | 0 | 0 | 0 |
| [highpalm](configs/highpalm.json) | [1](runs/highpalm.0000.jsonl) · [2](runs/highpalm.0001.jsonl) | 120 | 48 | 0 | 0 |
| [clearfirst](configs/clearfirst.json) | [1](runs/clearfirst.0000.jsonl) | 14 | 8 | 0 | 0 |
| [platefirst](configs/platefirst.json) | [1](runs/platefirst.0000.jsonl) | 14 | 14 | 0 | 0 |
| [clearpalm](configs/clearpalm.json) | [1](runs/clearpalm.0000.jsonl) · [2](runs/clearpalm.0001.jsonl) | 120 | 110 | 0 | 0 |
