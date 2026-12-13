# F36h · the first triangle at the stepped pad

![First crossings and lift errors on matched starts](figures/shoulder.svg)

The first five tested crossings are real intersections in the coarse
mesh model. None of their regular pressure samples detected the intrusion.
Doubling the pressure sampling order removed those events but three starts
then lost tracking or lift. Halving mesh pitch and timestep together passed
all ten starts. The different outcomes prevent a convergence claim.

Each start uses a freely resting cotton proxy on an uninterrupted plane.
The gripper closes from above with two finite-drive opposed fingers. The
test uses M1, Staged and a 44 mm wide central nose projecting 14 mm from
the heel. These are single-hand acquisitions in mechanical reference mode.
The measured drift concerns a material patch, with a 12 mm gate. Passing
also requires a held lift, release, retreat, settling and limited motion
of a second layer where present. This does not establish stack placement.

| Mesh pitch | Order | kHz | Passed /10 | Face incursions | Drift flags | Missing patch |
|---:|---:|---:|---:|---:|---:|---:|
| 10 mm | 2 | 48 |  4 | 5 | 1 | 0 |
| 10 mm | 4 | 48 |  7 | 0 | 3 | 1 |
| 5 mm | 2 | 96 |  10 | 0 | 0 | 0 |

## First encounter on finger 0

Coordinates and depths are in millimetres, local to the finger.
The bound is on the deepest point of the *first flagged triangle at
that instant*. It cannot give a maximum penetration for the entire run.
The sampled depth uses the pressure lattice on the same face. Negative
values indicate exterior points in the bound's sign convention.

| Source | Inset | Opening | Layers | Phase | Time (s) | Triangle bound | Sampled | Axis Y |
|---:|---:|---:|---:|---|---:|---:|---:|---:|
| 24 | 21 | 36 | 1 | closing | 1.499229 | 0.500006–0.500009 | -1.300 | 21.5000 |
| 34 | 31 | 22 | 1 | lift | 2.593938 | 0.500049–0.500049 | -1.259 | 21.5000 |
| 38 | 31 | 22 | 2 | lift | 2.352063 | 0.500071–0.500073 | -1.260 | 21.4999 |
| 44 | 41 | 36 | 2 | lift | 2.201042 | 0.500084–0.500088 | -1.462 | 51.4999 |
| 52 | 61 | 36 | 2 | lift | 2.553104 | 0.500038–0.500042 | -1.480 | 51.5000 |

Three first witnesses are about 0.5 mm inside the central
strip end at Y = 22 mm. Two are about 0.5 mm inside the full
width end at Y = 52 mm. A change confined to the inside corner
would miss the second set. The [clipped-polygon check](../robot/shoulder_depth.py)
confirms every first triangle in its saved floating-point frame.
No threshold decision changed when the new inside-corner scan was
added on these cases. All ten controls reproduce the original assets,
events and measurements exactly after removing the observer.

The [full set](shoulder.csv) includes both openings, all ten starts
and the three numerical settings. See the [per-tip bounds](shoulder_tips.csv)
for legacy counts, sample times and local witness points. Rackinset 32
loses its patch entirely at order 4. Cases 34 and 38 exceed 12 mm
at that order. At the finer mesh the largest drift is
10.33 mm. Retain the initial
crossings and repeat the higher order on the fine mesh. Resolve time
and space separately with a common rate and the same material patch.
Compare rounded ends only with a matching collision test at both ends.

## Device measurements

30 CUDA trials on NVIDIA GeForce RTX 4070 Laptop GPU, each with device-resident
states, nonzero compute-process allocation and CUDA event timing.
Across 14,463 readings the device averaged 94.6% utilization.
Maxima were 100%, 69 °C, 47.2 W and 328 MiB for the process.
The whole device used up to 1218 MiB. Host worker peak was
1645.7 MiB. The driver reported
62 software and 0 hardware thermal samples.
Recorded guard waits totaled 3.2 s.
Process and board peaks are sampled. Utilization includes other clients.
Timing excludes setup and includes synchronization and pacing.
CPU evaluations ran concurrently on this laptop. Rates are
indicative of this workload. [Environment and limits](../accelerated/README.md).


## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [rackinset](configs/rackinset.json) | [1](runs/rackinset.0000.jsonl) | 56 | 28 | 10 | 1 |
| [shoulder](configs/shoulder.json) | [1](runs/shoulder.0000.jsonl) | 30 | 21 | 5 | 1 |

Regenerate with `python -m scripts.shoulder_report`.
