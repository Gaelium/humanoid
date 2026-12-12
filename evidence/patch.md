# What changes when a hand gets narrower?

F25a, c and d. Rigid tool and dish regressions on both arms.
The full-width R8 nose on two analytical contact shapes cleared
all 45 matched development cases. Reducing the width cost sink
retention. Changing only how we represent the collision face also
changed the result. Keep the 104 mm contact span for now.

![Support and peak slip by pad and task](figures/patch.svg)

## Matched screens

For each route use its original stops, wrist, trajectory and parking
or placement criteria. First two starts of each group and additional
31098 for the stick. Each geometry repeats M, E and A. These are
development starts chosen for coverage and regression detection.
The earlier trigger interlock, original basin and brush rail are
retained as controls. Full-width rows are 104 mm. Cases with
aborts and retries remain in the denominators.

| Skin | Stick | Mop flat | Mop bevel | Pad | Load | Unload | Wash | All | Retries |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| Flat box | 8/9 | 6/6 | 6/6 | 6/6 | 6/6 | 6/6 | 6/6 | 44/45 | 0 |
| Flat mesh | 0/9 | 0/6 | 0/6 | 0/6 | 6/6 | 6/6 | 6/6 | 18/45 | 8 |
| R8 mesh | 0/9 | 0/6 | 0/6 | 0/6 | 6/6 | 6/6 | 6/6 | 18/45 | 9 |
| Flat pair | 8/9 | 6/6 | 6/6 | 6/6 | 6/6 | 6/6 | 6/6 | 44/45 | 0 |
| R8 pair | 9/9 | 6/6 | 6/6 | 6/6 | 6/6 | 6/6 | 6/6 | 45/45 | 0 |
| R8, 72 mm | 9/9 | 6/6 | 6/6 | 6/6 | 6/6 | 6/6 | 0/6 | 39/45 | 2 |
| R8, 44 mm | 9/9 | 6/6 | 6/6 | 6/6 | 0/6 | 0/6 | 0/6 | 27/45 | 6 |
| R8, 20 mm | 8/9 | 6/6 | 6/6 | 6/6 | 0/6 | 0/6 | 0/6 | 26/45 | 6 |

The paired shapes use a 50 mm flat box and a cylinder or short
end box. The mesh sets inertia and appearance. Only the two
primitives respond to contact. The identical outer skin at the
joint can produce redundant contacts. For the shorter R8 geometry
each pad remains 65 g while its inertia tensor changes. Matching
that mass on a narrow part could require ballast. The 38 mm stem
has its own collision identity. A stem strike still fails.

## The contact representation matters

Three M stick controls, seeds 31000, 31001 and 31098. During the
first two seconds after departure include contacts above 0.05 N at
200 Hz. Points, span and normal load are per-pad means over four
jaws, samples and starts. The peak is the largest sampled summed
force on one pad. Slip is over the full transport. Forces exclude
the spring trigger. The flat and round mesh-only controls produced
a single loaded tube point per side. They lost the shaft despite
similar mean normal forces. Repeating those controls for logging
preserved all three event lists and slip numbers per geometry.

| Skin | Points | Span mm | Multi | Mean N | Tip N | Peak N | Initial drift mm | Slip range mm |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Flat box | 2.00 | 104.00 | 100.0% | 34.12 | 0.00 | 44.63 | 0.12 | 2.16–2.39 |
| Flat mesh | 1.00 | 0.00 | 0.0% | 34.05 | 0.00 | 54.34 | 1.71 | 44.59–78.49 |
| R8 mesh | 1.00 | 0.00 | 0.0% | 34.04 | 0.00 | 55.23 | 1.71 | 62.50–79.60 |
| Flat pair | 2.00 | 104.00 | 100.0% | 34.12 | 0.00 | 44.63 | 0.12 | 2.16–2.39 |
| R8 pair | 2.00 | 104.00 | 100.0% | 34.12 | 0.00 | 44.57 | 0.12 | 2.16–2.39 |
| R8, 72 mm | 2.00 | 72.00 | 100.0% | 34.12 | 0.00 | 44.89 | 0.12 | 2.28–2.54 |
| R8, 44 mm | 2.00 | 44.00 | 100.0% | 34.12 | 0.00 | 45.55 | 0.12 | 2.40–2.73 |
| R8, 20 mm | 2.00 | 20.00 | 100.0% | 34.10 | 0.00 | 47.09 | 0.12 | 2.62–2.99 |

## First loss of grip

Roll-up by geometry and route. The onset column gives the earliest
recorded event across failed attempts in each group. Some checks
are made only at the end. An aborted cycle can lack a slip estimate.
Worst metrics are over available observations, including failures.
See [all measured rows](patch.csv) for individual cases and retries.

| Skin | Route | Failed | Earliest event s | Worst slip mm | Worst duty ratio |
|---|---|---:|---|---:|---:|
| Flat box | Stick | 1 | preload_abort 4.620 | 2.403 | 0.568 |
| Flat mesh | Stick | 9 | preload_abort 4.620 | 80.430 | 0.751 |
| Flat mesh | Mop flat | 6 | slip 10.485 | 18.000 | 0.555 |
| Flat mesh | Mop bevel | 6 | slip 10.495 | 19.795 | 0.561 |
| Flat mesh | Pad | 6 | slip 27.165 | 18.091 | 0.535 |
| R8 mesh | Stick | 9 | preload_abort 4.620 | 79.597 | 0.739 |
| R8 mesh | Mop flat | 6 | slip 10.560 | 17.721 | 0.554 |
| R8 mesh | Mop bevel | 6 | slip 10.535 | 20.001 | 0.561 |
| R8 mesh | Pad | 6 | slip 17.410 | 16.663 | 0.535 |
| Flat pair | Stick | 1 | preload_abort 4.620 | 2.403 | 0.568 |
| R8, 72 mm | Wash | 6 | grip 29.170 | 859.948 | 0.603 |
| R8, 44 mm | Load | 6 | collision 50.015 | 681.826 | 0.547 |
| R8, 44 mm | Unload | 6 | collision 43.545 | 807.409 | 0.563 |
| R8, 44 mm | Wash | 6 | collision 2.165 | 578.624 | 0.542 |
| R8, 20 mm | Stick | 1 | preload_abort 4.620 | 3.000 | 0.575 |
| R8, 20 mm | Load | 6 | collision 50.015 | 681.826 | 0.547 |
| R8, 20 mm | Unload | 6 | collision 43.570 | 807.294 | 0.563 |
| R8, 20 mm | Wash | 6 | collision 2.165 | 578.549 | 0.542 |

## Decision and disproof

Retain a wide, cleanable grip while testing a passive rounded nose
against cloth. The acceleration, sliding loss and pad friction remain
assumed. Separate food and floor covers, stationary contacts and
real pressure distribution require measurement. The dishwasher has
manual fittings and the mop and stick use a surveyed passive rail.
The width exercise preserves the span of both opposed jaws.
A narrow cloth roller mounted on a wide stem has different geometry
and needs its own tool and release tests.

Before choosing a drive, press two offcuts of the proposed face
against an unpowered handle at known diameter and preload. Use
a removable imprint layer for the span test only. Remove it for
measuring axial and torsional slip. Compare against the simulated
load and drift. Test a plastic disc over a tray separately, first
dry and later with the intended wet skin. Any repeated early release
blocks transfer. See [mechanical comparison](../design/gripper.md).

Rebuild with `python -m scripts.patch_report`. Source configurations,
attempts, replay commands and all original outcomes follow.

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [nosedrive](configs/nosedrive.json) | [1](runs/nosedrive.0000.jsonl) · [2](runs/nosedrive.0001.jsonl) | 135 | 80 | 6 | 0 |
| [meshdrive](configs/meshdrive.json) | [1](runs/meshdrive.0000.jsonl) | 9 | 3 | 0 | 0 |
| [pairdrive](configs/pairdrive.json) | [1](runs/pairdrive.0000.jsonl) | 90 | 89 | 0 | 0 |
| [nosewidth](configs/nosewidth.json) | [1](runs/nosewidth.0000.jsonl) · [2](runs/nosewidth.0001.jsonl) | 135 | 92 | 0 | 0 |
