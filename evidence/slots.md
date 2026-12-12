# F19 · does the sheet stay within reach?

The old pickup target is suspended. No slotted trial met the
3 mm requirement at both hands. Shorter openings reduce sag,
but the final height still changes with the integration rate.
Changing the target on the basis of one run risks putting a
finger through the sheet or into the table.

![Convergence of the unsupported edge](figures/slots.svg)

## What changed

Use Newton's vertex block descent (VBD) thin-shell solver on
Warp. The sheet is 480 by 360 mm with no attachments. It spans
two open-ended slots at ±108 mm. The rigid stationary board
has no folding leaf, pinch load or arm. Most slotted trials start
0.35 mm above nominal support and last 1 s. Solid controls include
a 20 mm drop. Changing the opening also changes the reachable
grip depth. 88 mm is narrower than the 104 mm pads. A 338 mm
rear lip requires a shorter finger and explicit clearance checks.

The thinner proxy is 52.63 g with a 1.5 mm collision radius,
the other 200 g with a 5 mm radius. Membrane prior 1,800 N/m,
bending proxies 0.040 and 0.132 mN m and friction 0.55 are
unmeasured. Area weights preserve mass. Bending stiffness is
scaled inversely with pitch to compensate for the hinge length
factor in the local kernel. The grid and angular model still
affect the effective stiffness. The self-contact search uses
vertex–triangle and edge–edge checks. Table contact uses vertices.
No triangle-interior clearance certificate is implied.

## Numerical checks on the thinner proxy

| Pitch | Rate Hz | Iterations | Sag left / right mm | Peak strain % | Final p95 strain % | GPU s | Flags |
|---|---:|---:|---|---:|---:|---:|---|
| 40 | 600 | 6 | 14.36 / 20.39 | 1.13 | 0.279 | 0.40 | edge |
| 40 | 1200 | 6 | 10.79 / 15.18 | 0.69 | 0.156 | 0.79 | edge |
| 40 | 600 | 12 | 12.12 / 16.95 | 0.83 | 0.196 | 0.70 | edge |
| 40 | 1200 | 12 | 10.00 / 13.90 | 0.60 | 0.134 | 1.42 | edge |
| 20 | 600 | 6 | 22.01 / 21.84 | 2.51 | 0.486 | 0.43 | edge |
| 20 | 1200 | 6 | 15.14 / 15.12 | 1.33 | 0.207 | 0.84 | edge |
| 20 | 600 | 12 | 17.81 / 17.78 | 1.78 | 0.302 | 0.76 | edge |
| 20 | 1200 | 12 | 12.59 / 12.59 | 0.98 | 0.139 | 1.36 | edge |
| 10 | 600 | 6 | 42.74 / 40.42 | 10.01 | 1.008 | 0.56 | edge |
| 10 | 1200 | 6 | 28.28 / 28.29 | 3.93 | 0.362 | 1.04 | edge |
| 10 | 600 | 12 | 33.47 / 33.39 | 5.29 | 0.607 | 0.89 | edge |
| 10 | 1200 | 12 | 20.82 / 20.15 | 2.76 | 0.273 | 1.59 | edge |
| 5 | 600 | 6 | 49.11 / 48.14 | 46.40 | 1.865 | 1.84 | strain edge |
| 5 | 1200 | 6 | 42.12 / 40.45 | 16.84 | 0.795 | 3.49 | edge |
| 5 | 600 | 12 | 45.16 / 46.74 | 29.34 | 1.184 | 2.40 | strain edge |
| 5 | 1200 | 12 | 38.96 / 38.52 | 9.67 | 0.481 | 4.59 | edge |

The comparison below requires a maximum 2 mm change at either
grip and at most one percentage point change in final p95 edge
strain. A numerical fault invalidates the comparison. Matching
two runs can leave both outside the physical tolerance.

| Change | Edge difference mm | p95 strain change pp | Difference gate |
|---|---:|---:|---|
| Original, 10 to 5 mm | 18.368 | 0.2084 | outside |
| Original, 600 to 1,200 Hz | 8.227 | 0.7033 | invalid |
| Short, 10 to 5 mm | 4.585 | 0.0542 | outside |
| Short, 1,200 to 2,400 Hz | 4.383 | 0.0582 | outside |
| Short, 2,400 to 4,800 Hz | 2.818 | 0.0199 | outside |
| Heavy short, 10 to 5 mm | 2.920 | 0.0307 | outside |
| Heavy short, 1,200 to 2,400 Hz | 2.664 | 0.0307 | outside |
| Heavy short, 2,400 to 4,800 Hz | 1.824 | 0.0120 | within |
| Heavy short, reduce gap | 0.000 | 0.0000 | within |
| Heavy original, reduce gap | 0.000 | 0.0003 | within |
| Heavy original, disable self-contact | 0.101 | 0.0026 | within |

## Layer thickness and capacity

At 5 mm pitch a 10 mm layer threshold can put nearby parts
of the undeformed sheet into collision at initialization. Even
on solid support one such case reached 153% strain and vertices
passed through the top by over 5 mm. An 11 mm rest-distance
exclusion for local neighbors removed these false interactions.
This filter could also suppress a very tight crease. Test folds
separately. Increasing the search gap from 4 to 8 mm added many
candidates and exhausted buffers. Counts below are maximum
candidate entries per row. They do not count actual collisions.
All earlier overflows remain invalid.

| Trial with 160 / 224 capacity | Vertex / edge | Sag mm | Peak strain % | Support min mm | Steps/s | Flags |
|---|---:|---:|---:|---:|---:|---|
| 18 mm lip | 74 / 106 | 7.680 | 2.23 | 4.983 | 27.0 | edge |
| 26 mm lip | 80 / 110 | 11.238 | 3.46 | 4.983 | 26.4 | edge |
| Full | 80 / 110 | 31.415 | 10.05 | 4.939 | 24.9 | edge |
| Solid | 56 / 92 | 0.000 | 0.00 | 4.999 | 27.5 | clear |
| Solid, no local exclusion | 78 / 122 | 43.833 | 266.22 | -5.127 | 26.0 | strain support_penetration edge |
| 18 mm at 2,400 Hz | 65 / 98 | 5.016 | 0.90 | 4.995 | 27.6 | edge |
| 18 mm at 4,800 Hz | 62 / 96 | 3.192 | 0.43 | 4.997 | 27.1 | edge |
| 18 mm, 5 mm gap | 44 / 60 | 7.680 | 2.23 | 4.983 | 40.8 | edge |
| Full, 5 mm gap | 49 / 72 | 31.415 | 10.05 | 4.939 | 38.5 | edge |

## Matched CPU and GPU runs

| 475 vertices | Host s | Device s | Host / device | Max grip difference mm |
|---|---:|---:|---:|---:|
| Solid | 53.374 | 0.502 | 106.3× | 0.000000 |
| Slotted | 16.017 | 0.423 | 37.8× | 0.000137 |

Single measurements on each device. JIT and cache effects may
remain after the one-step warm-up. The two matching positions
do not demonstrate whole-mesh equivalence. Setup and wall time
are separate in the [complete matrix](slots.csv).

## Device measurements

75 CUDA trials on NVIDIA GeForce RTX 4070 Laptop GPU, each with device-resident
states, nonzero compute-process allocation and CUDA event timing.
Across 12,007 readings the device averaged 97.9% utilization.
Maxima were 100%, 73 °C, 55.6 W and 692 MiB for the process.
The whole device used up to 1330 MiB. Host worker peak was
786.6 MiB. The driver reported
111 software and 0 hardware thermal samples.
Recorded guard waits totaled 1.0 s.
Process and board peaks are sampled. Utilization includes other clients.
Timing excludes setup and includes synchronization and pacing.
CPU evaluations ran concurrently on this laptop. Rates are
indicative of this workload. [Environment and limits](../accelerated/README.md).

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [vbdpilot](configs/vbdpilot.json) | [1](runs/vbdpilot.0000.jsonl) | 5 | 1 | 1 | 0 |
| [vbdcpu](configs/vbdcpu.json) | [1](runs/vbdcpu.0000.jsonl) | 2 | 1 | 0 | 0 |
| [slotmesh](configs/slotmesh.json) | [1](runs/slotmesh.0000.jsonl) | 20 | 4 | 2 | 0 |
| [slotstock](configs/slotstock.json) | [1](runs/slotstock.0000.jsonl) | 15 | 0 | 2 | 0 |
| [lips](configs/lips.json) | [1](runs/lips.0000.jsonl) | 12 | 0 | 2 | 0 |
| [layers](configs/layers.json) | [1](runs/layers.0000.jsonl) | 10 | 3 | 4 | 0 |
| [liptime](configs/liptime.json) | [1](runs/liptime.0000.jsonl) | 4 | 0 | 2 | 0 |
| [capacity](configs/capacity.json) | [1](runs/capacity.0000.jsonl) | 9 | 1 | 1 | 0 |

[Analysis](../scripts/slot_report.py) · [Solver](../robot/weave.py) · [Fixture](../robot/drop.py) · [Newton tuning notes](https://newton-physics.github.io/newton/stable/concepts/simulation_tuning_vbd.html)

Measure a side-view profile at both pickup points over a mock
notch with a real cloth. Test a shallow opening with a tapered
lower jaw and an explicit capture range. Until these agree,
no prior coarse grasp or folding success is mechanically validated.
