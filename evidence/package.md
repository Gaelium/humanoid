# What fits inside a working gripper?

Ten motions repeated with speed measurement reject the unbounded
jaw motor used for this clearance study. Use these results to
locate interference and compare contact patches only.
All trials are simulated. No motor performance was measured.

![Rim displacement and measured speed](figures/package.svg)

## F30a–c · allow space for the drives

The 151 mm pitch-axis to pad offset leaves room for pitch, roll
and jaw drive envelopes. [Geometry](../robot/package.py) uses
seven motor boxes per wrist, each 45.4 × 38 × 24.8 mm. The pilot
repeats ten commands with both pad profiles. Use the original
251 mm valve approach for the first three rows.

| Assembly | Full R8 | Stepped R8, 18 mm | Minimum housing mm | First interference pairs |
|---|---:|---:|---:|---|
| 120 mm step | 1/10 | 1/10 | -0.29 | alpad ayawcase (4), bpalm byawcase (6), leftmast aupper (2) |
| 180 mm step | 4/10 | 4/10 | 7.11 | ayawcase tube (10), leftmast aupper (2) |
| 120 mm, remote yaw | 9/10 | 8/10 | 6.92 | leftmast aupper (2) |

Raising the housings moved collisions from the palm to the tube.
Moving the yaw motors 240 mm toward the elbow cleared that conflict.
The modeled belt cover is 46 mm wide. The extra reach also
brought the opposite upper arm too close to the lift mast.

| Face | Valve pre-position mm | Mast gap mm | Time s | Outcome |
|---|---:|---:|---:|---|
| round_pair | 251 | -0.029 | 29.710 | fail |
| round_pair | 271 | 8.078 | 29.730 | pass |
| stepped | 251 | -0.029 | 29.710 | fail |
| stepped | 271 | 8.078 | 29.730 | pass |

## F29c · shorten the narrow end

Compare matched unload 24000 in known state using the earlier
arm. Displacements are the tool center relative to the plate,
in plate coordinates at peak drift. Width is the smaller
horizontal span of contacts over 0.05 N across the two pads.
The last columns cover all seven registered starts per shape.

| Projection mm | Span mm | Δx / Δy / Δz mm | Peak s | Worst mm | Pass |
|---:|---:|---|---:|---:|---:|
| 10 | 45.86 | -5.65 / -0.01 / 7.10 | 58.575 | 9.226 | 7/7 |
| 14 | 43.40 | -6.04 / -0.02 / 7.88 | 58.610 | 9.926 | 7/7 |
| 18 | 37.79 | -6.65 / -0.00 / 8.65 | 58.660 | 10.905 | 3/7 |
| 22 | 33.97 | -7.06 / -0.01 / 8.06 | 58.600 | 10.879 | 4/7 |

In all 24 measured plate transfers the broad backing carried the entire
recorded normal impulse at 200 Hz. On the registered rule
10 mm ranks ahead of 14 mm. Retain both for the full arm and
cloth comparisons. The small clearance makes them provisional.

## F30d · remote pair with the full-width pads

All ten pilot repeats match the inputs, asset hashes, flags
and original metrics exactly. Each development start appears
in three modes. A fresh home would require a separate trial.

| Route | Task gates | Housing mm | Slip mm | Tip margin mm | Wrist N m | Arm RMS / limit |
|---|---:|---:|---:|---:|---:|---:|
| Stick | 24/24 | 6.88 | 2.771 | 70.44 | 3.54 | 0.590 |
| Mop level | 6/6 | 7.53 | 6.882 | 55.15 | 4.83 | 0.563 |
| Mop bevel | 6/6 | 7.56 | 7.212 | 56.96 | 4.72 | 0.549 |
| Scrub | 6/6 | 14.44 | 4.226 | 82.58 | 2.11 | 0.535 |
| Load | 6/6 | 10.30 | 2.059 | 83.52 | 2.65 | 0.543 |
| Unload | 6/6 | 10.30 | 2.061 | 86.16 | 2.60 | 0.560 |
| Wash | 6/6 | 10.30 | 2.540 | 87.60 | 1.96 | 0.639 |

The least static containment or box clearance is 1.00 mm.
Fasteners, cable bend radii, tolerance stacks, the belt path,
fabrication and any change in mass need separate checks.

## F32a · motor audit

At 10 mm rack pitch radius the nominal free speed is
47.17 mm/s per side. Demand at the shaft uses
the joint force sum, 82% efficiency and pre-step velocity.
Report the worst hand for each metric. The last column is time
over the 40 mm/s target while motor effort opposes motion
or vanishes. Positive mechanical power excludes braking.

| Source ID | F30d case | Peak mm/s | Peak W | RMS N m | Max travel mm | Over curve ms | Coast ms |
|---|---:|---:|---:|---:|---:|---:|---:|
| jawcheck-0000-e5ba6383 | 0 | 593.33 | 17.08 | 0.77 | 33.95 | 112.00 | 14.00 |
| jawcheck-0001-29c2ff2a | 9 | 618.38 | 18.88 | 0.77 | 33.97 | 126.00 | 22.00 |
| jawcheck-0002-58c2b85d | 15 | 619.63 | 20.13 | 0.77 | 34.03 | 128.00 | 23.00 |
| jawcheck-0003-bcb2706d | 21 | 632.99 | 22.23 | 0.84 | 33.17 | 92.00 | 19.00 |
| jawcheck-0004-2211e5d9 | 27 | 725.43 | 26.93 | 0.61 | 33.64 | 587.00 | 96.00 |
| jawcheck-0005-09500e1a | 33 | 735.72 | 27.31 | 0.59 | 33.64 | 586.00 | 97.00 |
| jawcheck-0006-282759e5 | 39 | 731.36 | 27.15 | 0.84 | 33.65 | 136.00 | 23.00 |
| jawcheck-0007-c91d5b0a | 31 | 707.25 | 26.25 | 0.61 | 33.51 | 558.00 | 101.00 |
| jawcheck-0008-9fca4ea3 | 47 | 588.67 | 17.03 | 0.77 | 33.89 | 116.00 | 9.00 |
| jawcheck-0009-b185451c | 50 | 594.76 | 17.28 | 0.77 | 33.85 | 113.00 | 16.00 |

All ten match the original simulated physics, apart from
the added measurements. All fail speed, free speed and
positive power gates. Retain this as a geometry study.
Earlier force-only hands share the unresolved speed issue.
Next, impose finite voltage and check pickup and release timing.

[Per-attempt data](package.csv) · [Registered comparisons](../paper/experiments.md)
· [Drive assumptions](../design/drives.md). Regenerate with
`python -m scripts.package_report`.

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [packfirst](configs/packfirst.json) | [1](runs/packfirst.0000.jsonl) | 20 | 2 | 0 | 0 |
| [packraise](configs/packraise.json) | [1](runs/packraise.0000.jsonl) | 20 | 8 | 0 | 0 |
| [packremote](configs/packremote.json) | [1](runs/packremote.0000.jsonl) | 22 | 19 | 0 | 0 |
| [tipreach](configs/tipreach.json) | [1](runs/tipreach.0000.jsonl) | 28 | 21 | 0 | 0 |
| [packfull](configs/packfull.json) | [1](runs/packfull.0000.jsonl) | 60 | 60 | 0 | 0 |
| [jawcheck](configs/jawcheck.json) | [1](runs/jawcheck.0000.jsonl) | 10 | 0 | 0 | 0 |
