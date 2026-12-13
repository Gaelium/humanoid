# F36w · take the 64 mm end to the laundry table

![Height and nearby material shift](figures/widecloth.svg)

**17 of 17 pickups pass their individual checks. None of
the seven mesh-only pairs agree.** The wider end can acquire
and release this flat proxy in simulation. Preserve it for
mechanical tests, withhold qualification and keep the
44 mm end as a control.

## Common starts

One guided 155 mm hand moves down on an uninterrupted
flat table above a 240 × 180 mm rectangular proxy. No
attached nodes or artificial folds. The hand grips in
the center at a 36 or 22 mm opening. The two-layer start
uses 36 mm. Both layers are free and initially aligned.
M provides the pose. The test has a 14 mm projection and
a 64 mm wide contact end, Early M1, 96 kHz, feedback on
bus position A and the existing release. Use 116.33 g
nominal moving mass. This isolates geometry. It does not
load the complete CAD assembly or activate optical sensing.
Compare [the earlier 44 mm end](earlycloth.md) separately.
All 26 rows use the same solver source. Reconstructed digests
include the individual fingertip shape, rest sheet and table.
Identical mesh rows also match full initial position hashes.

## What changed when widening the grip

| Layers | Open (mm) | Grid | Crest, 64 mm | Raised (%) | Nearby shift (mm) | Peak speed, 44 → 64 (mm/s) | Peak force, 44 → 64 (N) |
|---:|---:|---|---:|---:|---:|---:|---:|
| 1 | 36 | 10 mm Q2 | 79.06 | 45.83 | 9.93 | 25.05 → 35.58 | 5.47 → 6.83 |
| 1 | 22 | 10 mm Q2 | 77.08 | 45.83 | 0.08 | 25.77 → 25.53 | 4.06 → 4.53 |
| 2 | 36 | 10 mm Q2 | 80.19 | 45.83 | 9.95 | 24.07 → 24.81 | 6.64 → 6.47 |
| 1 | 36 | 10 mm Q4 | 75.27 | 45.83 | 0.11 | 24.77 → 25.77 | 3.87 → 3.82 |
| 1 | 22 | 10 mm Q4 | 75.16 | 45.83 | 0.12 | 22.13 → 22.77 | 4.51 → 5.47 |
| 2 | 36 | 10 mm Q4 | 78.84 | 45.83 | 10.77 | 25.21 → 24.48 | 5.84 → 6.03 |
| 1 | 36 | 5 mm Q2 | 86.34 | 52.08 | 8.59 | 23.80 → 22.50 | 6.95 → 8.26 |
| 1 | 22 | 5 mm Q2 | 76.94 | 47.92 | 6.53 | 25.62 → 24.46 | 4.13 → 4.47 |
| 2 | 36 | 5 mm Q2 | 87.37 | 56.25 | 7.75 | 22.71 → 22.68 | 7.58 → 8.43 |

The original nearby-point statistic stays below 12 mm.
Crest is the minimum of the highest vertex's elevation over
the 0.30 s hold, in mm. Raised is the smallest modeled mass
fraction at least 25 mm above the initial lower surface of
the moving sheet in that window. Neither metric establishes
a complete lift. Both fingers exceed the load threshold
throughout the hold in all 17 runs. Release leaves at least
102 mm clearance. In seven two-layer runs the lower sheet
receives zero direct finger load, moves at most 0.024 mm in
the plane by center and rises at most 1.944 mm at any point.
Keep this partial lift separate from extracting an item
from a mixed pile.

Only one of three pressure-only pairs agrees, the two-layer
case. Both one-layer starts show sensitivity. For 36 mm at
10 mm Q2, speed changes from 25.05 to 35.58 mm/s with width.
At the same pitch, changing Q2 to Q4 on that wide hand
changes nearby shift from 9.93 to 0.11 mm. A 5 mm Q2
repeat gives 8.59 mm. The 10 mm Q4 and 5 mm Q2 pressure
grids have the same nominal spacing. Zero of 170 comparable
tagged sites are common to both left-finger sets on that
start. Hence a shift difference includes changes in which
material becomes loaded. It cannot isolate friction.

## Test the fitted cartridge at both 36 mm starts

| Layers | Grid | Slide rule | Crest (mm) | Nearby shift (mm) | Rack (mm/s) | Spring (N) |
|---:|---|---|---:|---:|---:|---:|
| 1 | 10 mm Q2 | hard | 79.10 | 9.87 | 34.55 | 6.83 |
| 1 | 10 mm Q2 | slide | 79.10 | 9.89 | 34.34 | 6.70 |
| 2 | 10 mm Q2 | hard | 80.20 | 9.99 | 24.73 | 6.51 |
| 2 | 10 mm Q2 | slide | 80.20 | 9.98 | 24.92 | 6.16 |
| 1 | 5 mm Q2 | hard | 86.31 | 8.59 | 22.55 | 8.08 |
| 1 | 5 mm Q2 | slide | 86.34 | 8.59 | 22.69 | 8.03 |
| 2 | 5 mm Q2 | hard | 87.41 | 7.71 | 22.21 | 8.11 |
| 2 | 5 mm Q2 | slide | 87.34 | 7.76 | 22.57 | 8.16 |

All eight ideal-to-center-pin comparisons and all four
friction-rule contrasts stay within the F36d limits.
The largest friction change in crest height is 0.071 mm
and the largest change in peak finger force is 0.355 N.
All four pin mesh comparisons miss at least the height,
raised mass and speed tolerances. Retain the [unpowered
slide discriminator](../hardware/slide.md) and inspect
the 0.42 mm/s residual speed margin on the ideal case.

## Reproduction

The [observations](widecloth.csv) include the nine controls.
Read the [34 contrasts](widepairs.csv) with the same F36d
limits. Only the three pressure, three mesh, three combined
and four pin mesh changes are numerical refinements. Width,
pin assembly and friction are design comparisons. Review
the [102 tagged sets](widesites.csv) before interpreting
loaded versus nearby shift. Run `python -m scripts.wide_report`.

## Device measurements

17 CUDA trials on NVIDIA GeForce RTX 4070 Laptop GPU, each with device-resident
states, nonzero compute-process allocation and CUDA event timing.
Across 10,781 readings the device averaged 95.0% utilization.
Maxima were 100%, 69 °C, 47.4 W and 360 MiB for the process.
The whole device used up to 1001 MiB. Host worker peak was
634.2 MiB. The driver reported
43 software and 0 hardware thermal samples.
Recorded guard waits totaled 2.4 s.
Process and board peaks are sampled. Utilization includes other clients.
Timing excludes setup and includes synchronization and pacing.
CPU evaluations ran concurrently on this laptop. Rates are
indicative of this workload. [Environment and limits](../accelerated/README.md).

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [widecloth](configs/widecloth.json) | [1](runs/widecloth.0000.jsonl) | 17 | 17 | 0 | 0 |
