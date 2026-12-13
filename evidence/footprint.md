# F26e · releasing uncertain cloth measurements

![Sensitivity of startup to measurement model](figures/footprint.svg)

## Decision on the measured motion

The 2 mm point allowance recovers the five aborted motions.
It misses the paired accuracy requirement. Over the eight
GPU trajectories completed by both initializations the mean
of free-marker RMSEs changes from 14.155348 to 14.159239 mm
(+0.003891 mm). 5/8 improve. The difference is small
compared with the change across devices. The rule was no
worsening. Keep this initialization for diagnostics only.
Do not refit material parameters on this result.

## Static selection

All 63 changes pass the static checks. All 72 optimizations
including the [exact controls](marker_load.md) reach the 1,500 iteration
cap. Convergence remains unresolved. The prescribed corners
stay exact. Bounds on the free observations apply only at
frame zero. Each component can move by at most the stated
radius divided by √3. These radii are sensitivity assumptions.
The 9 mm Gaussian controls weighted displacements near each
marker. All four Gaussian methods exceed the 2.001 mm limit
on an individual marker in at least one fit.

From the exact fit to the 2 mm point bound, the worst
first-step speed estimate goes from 4.538 to 1.707 m/s, peak strain
from 18.642 to 7.589% and force on a released marker from
2.919 to 1.040 N. That force is the maximum magnitude
over all ten released nodes including gravity. It is distinct
from the force at the node of maximum acceleration.

| Observation | Bound (mm) | Max point shift (mm) | Speed (m/s) | Strain (%) | Largest force (N) |
|---|---:|---:|---:|---:|---:|
| Point | 0 | 0.000 | 4.538 | 18.642 | 2.919 |
| Point | 0.25 | 0.250 | 4.153 | 17.031 | 2.599 |
| Point | 1 | 1.000 | 3.035 | 12.788 | 1.852 |
| Point | 2 | 2.000 | 1.707 | 7.589 | 1.040 |
| Gaussian | 0 | 7.521 | 1.635 | 8.721 | 2.894 |
| Gaussian | 0.25 | 7.079 | 1.480 | 8.455 | 2.566 |
| Gaussian | 1 | 6.369 | 1.060 | 6.885 | 1.760 |
| Gaussian | 2 | 5.923 | 0.550 | 4.343 | 0.815 |

## Five seconds with unchanged time and material

Each initialization hash and common shape check matches a CPU
force estimate. All 13 GPU and one CPU runs finish. Score the
same ten free markers over 541 frames at 120 Hz, after 0.5 s.
A dash marks an earlier speed stop. Report the maximum speed
among free proposals in the first 50 ms and peak reaction
at either driven corner, instantaneous and frame averaged.

| Device | Grid | kHz | Setting | Exact RMSE (mm) | New RMSE (mm) | Startup (m/s) | Peak (N) | Frame (N) |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| cuda:0 | 17x25 | 24 | 3 | 14.1157 | 14.2448 | 2.174 | 0.6107 | 0.5527 |
| cuda:0 | 17x25 | 24 | 7 | 14.1295 | 14.0479 | 2.323 | 0.6876 | 0.6243 |
| cuda:0 | 17x25 | 24 | 11 | 14.0597 | 14.0431 | 2.377 | 0.8265 | 0.6498 |
| cuda:0 | 17x25 | 24 | 15 | 14.1386 | 14.2355 | 2.320 | 0.6235 | 0.5313 |
| cuda:0 | 33x49 | 48 | 3 | 14.2138 | 14.2702 | 3.544 | 0.5524 | 0.5311 |
| cuda:0 | 33x49 | 48 | 7 | 14.1328 | 14.1080 | 3.749 | 0.5981 | 0.5263 |
| cuda:0 | 33x49 | 48 | 11 | — | 14.1729 | 3.999 | 0.8166 | 0.6484 |
| cuda:0 | 33x49 | 48 | 15 | — | 14.1388 | 3.750 | 0.5308 | 0.5051 |
| cuda:0 | 33x49 | 96 | 3 | 14.2345 | 14.2167 | 3.545 | 0.5432 | 0.5207 |
| cuda:0 | 33x49 | 96 | 7 | 14.2182 | 14.1077 | 3.746 | 0.6163 | 0.5459 |
| cuda:0 | 33x49 | 96 | 11 | — | 14.1724 | 4.000 | 0.8165 | 0.6484 |
| cuda:0 | 33x49 | 96 | 15 | — | 14.1236 | 3.744 | 0.5605 | 0.5124 |
| cuda:0 | 65x97 | 96 | 3 | — | 14.1422 | 6.191 | 0.5557 | 0.5305 |
| cpu | 33x49 | 48 | 3 | 14.1610 | 14.2479 | 3.544 | 0.5818 | 0.5304 |

The mean vertical reaction summed over the corners is within
0.527 mN of nominal weight (0.34883 N). Setting 3 GPU
peaks range from 0.5432 to 0.6107 N. Halving the time step alone
on the middle grid changes peak reaction by up to 0.0296 N across
settings. There are no measured corner loads here. Average
weight balance cannot establish peak force convergence.

The finest mesh reaches 14.142 mm overall against 14.329 mm
for the rigid motion. Just 8.95% of point samples fall within
3 mm. The four hem RMSEs in order are 23.65, 12.59, 25.55, 13.53 mm.
Separate offset, amplitude and timing before another fit.

On the 33 × 49 comparison GPU runs at 15,803 steps/s
and CPU at 181.0 (87.3×). RMSE differs by
0.02233 mm and peak force by 0.0294 N.
The fine GPU rate is 4,628 steps/s. No robot grasp,
held-out clip or household cloth qualification is involved.

[72 starts](footprint.csv) · [14 motion pairs](footmotion.csv) ·
[Cotton source and license](cotton.md). Measured trajectories
stay local. Rebuild with `python -m scripts.footprint_report`.

## Device measurements

13 CUDA trials on NVIDIA GeForce RTX 4070 Laptop GPU, each with device-resident
states, nonzero compute-process allocation and CUDA event timing.
Across 3,065 readings the device averaged 98.0% utilization.
Maxima were 100%, 72 °C, 55.3 W and 164 MiB for the process.
The whole device used up to 805 MiB. Host worker peak was
567.0 MiB. The driver reported
35 software and 0 hardware thermal samples.
Recorded guard waits totaled 1.1 s.
Process and board peaks are sampled. Utilization includes other clients.
Timing excludes setup and includes synchronization and pacing.
CPU evaluations ran concurrently on this laptop. Rates are
indicative of this workload. [Environment and limits](../accelerated/README.md).

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [footprint](configs/footprint.json) | [1](runs/footprint.0000.jsonl) | 63 | 63 | 0 | 0 |
| [footmotion](configs/footmotion.json) | [1](runs/footmotion.0000.jsonl) | 13 | 13 | 0 | 1 |
| [footcpu](configs/footcpu.json) | [1](runs/footcpu.0000.jsonl) | 1 | 1 | 0 | 0 |
