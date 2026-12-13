# F26f · error in the measured cotton motion

![Error components and timing test](figures/residual.svg)

The persistent offset accounts for 61.5%–62.0% of
the squared position error for setting 3 across four
integration and mesh combinations. Its component in
the horizontal direction perpendicular to the hanger alone
accounts for 51.5%–52.0%. The lowest row of points contributes
77.4%–78.5% of total squared error. These are overlapping
breakdowns of the same error. Check initial shape, edge
curl and how the corners are supported before changing
the controller or fitting a different material.

## Unchanged score

Use the first five seconds of the training motion only.
Drive two measured upper corners. Starting at 0.50 s,
compare ten other markers at 120 Hz for 541 frames,
without alignment, retiming or fitting. Keep the [2 mm
startup allowance](footprint.md) for diagnosis. The
previous paired accuracy miss stands. No held-out motion
or mechanical grip is assessed here.

Data and method credit goes to Franco Coltraro, Júlia
Borràs, Maria Alberich-Carramiñana and Carme Torras,
[Tracking cloth deformation](https://fcoltraro.github.io/projects/dataset/).
These aggregate deviations use the reoriented A3 cotton
[recording](https://doi.org/10.5281/zenodo.14644526),
[CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/).
Original trajectories remain local. See [the earlier
transfer test](cotton.md) for generalization failures.

All eight pass the individual trajectory gates, including
a smaller error than the rigid initial shape predictor
(14.3293 mm). The required improvement and
proximity to a potential 3 mm grasp are different tests.
Δ compares each measured error with the uninstrumented
CUDA baseline for the same setting, grid and clock.

| Device | Setting | Grid | kHz | RMSE (mm) | p95 (mm) | Within 3 mm | Δ (mm) |
|---|---:|---|---:|---:|---:|---:|---:|
| CPU | 3 | 17 × 25 | 24 | 14.121958 | 29.008 | 10.54% | -0.122799 |
| CUDA | 3 | 17 × 25 | 24 | 14.124369 | 28.259 | 10.68% | -0.120388 |
| CUDA | 3 | 33 × 49 | 48 | 14.254584 | 28.465 | 9.09% | -0.015638 |
| CUDA | 3 | 33 × 49 | 96 | 14.287092 | 28.306 | 9.57% | +0.070377 |
| CUDA | 3 | 65 × 97 | 96 | 14.176833 | 28.246 | 9.02% | +0.034659 |
| CUDA | 7 | 33 × 49 | 48 | 14.107015 | 27.597 | 9.94% | -0.001023 |
| CUDA | 11 | 33 × 49 | 48 | 14.172882 | 27.576 | 10.11% | -0.000001 |
| CUDA | 15 | 33 × 49 | 48 | 14.105428 | 27.676 | 9.82% | -0.033389 |

CPU and GPU differ by 0.002411 mm on the matched small grid.
All seven CUDA reruns have the same input asset digests
and outcomes as F26e. None repeats all measurements
exactly. Maximum absolute RMSE change is 0.120388 mm.
This solver uses floating point parallel accumulation.
Several sources of roundoff are possible. The comparison
does not isolate the cause. The matched CPU run gives
431 steps/s and CUDA gives 21701 steps/s.
Setup, concurrent work and clocks affect these rates.

## Partition of mean squared position error

Move both point sets into the same orthonormal frame
attached to the measured line between supports. Translate
by its midpoint and remove horizontal yaw. Subtract the
initial marker field from both. For each marker and axis,
take the squared difference of time means, the squared
difference of population standard deviations, and twice
the product of those deviations minus twice covariance.
The last component includes motion shape and timing.
Sum over axes and average over markers. Each row column
gives mean squared error within that row. Weights are
0.2 for top, 0.4 for middle and 0.4 for the hem.

| Same order as above | Offset (%) | Amplitude (%) | Covariance term (%) | Top (mm²) | Middle (mm²) | Hem (mm²) | Best offset (frames) | Centered zero → best (mm) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `errorcpu-0000-ec331bc9` | 62.11 | 16.72 | 21.17 | 33.228 | 90.608 | 391.352 | +10 | 9.013 → 8.197 |
| `errordrive-0000-5fa88bf6` | 61.79 | 16.42 | 21.80 | 32.391 | 91.227 | 391.322 | +11 | 9.052 → 8.142 |
| `errordrive-0001-e77a7785` | 61.55 | 17.47 | 20.99 | 45.668 | 91.770 | 393.379 | +11 | 9.171 → 8.227 |
| `errordrive-0002-b9321934` | 61.47 | 16.72 | 21.82 | 45.337 | 91.255 | 396.379 | +11 | 9.192 → 8.277 |
| `errordrive-0003-47cc35c0` | 62.01 | 17.14 | 20.85 | 44.692 | 90.020 | 390.091 | +12 | 9.061 → 8.059 |
| `errordrive-0004-2beda417` | 62.74 | 16.42 | 20.84 | 31.352 | 92.144 | 389.700 | +11 | 8.943 → 8.021 |
| `errordrive-0005-0d82fb19` | 62.44 | 17.09 | 20.47 | 32.584 | 93.084 | 392.800 | +10 | 8.991 → 8.189 |
| `errordrive-0006-b00569cf` | 62.50 | 15.95 | 21.55 | 31.453 | 90.706 | 390.975 | +10 | 8.957 → 8.225 |

Largest residual after rounding in the ledger is
0.0000102 mm² against a 0.0001 mm² closure limit.
Only the offset term exceeds half across all four
setting 3 grids. For the timing diagnostic use the same
493 interior measured frames at all shifts. Subtract
the mean of each signal over its selected interval.
A positive offset samples a later simulated frame. A
shallow minimum around 0.09 s cannot establish a timing
delay, and no shift changes the qualification score.

## Distances between adjacent measured markers

Signed chord excess over nominal marker spacing on a
283 × 412.5 mm rest rectangle. Chords can shorten as
fabric bends. Placement error and marker standoff can
also affect lengths. No strain value follows directly.

| Direction | Initial range | Range after 0.5 s | Mean after 0.5 s |
|---|---:|---:|---:|
| Down | -2.160% to +2.028% | -2.505% to +2.200% | +0.129% |
| Across | -6.319% to +3.014% | -6.969% to +3.400% | -1.217% |

A useful bench comparison would first measure the same
marked specimen flat without pulling, then suspended
motionless from both corners with known clip width.
Compare both face orientations. This separates a repeatable
curl from a motion-dependent oscillation. Record the
unloaded marker spacing before using any chord as a
material dimension.

[Aggregate results](residual.csv) · [timing](residualshift.csv) ·
[chords](residualchord.csv) · `python -m scripts.residual_report`.

## Device measurements

7 CUDA trials on NVIDIA GeForce RTX 4070 Laptop GPU, each with device-resident
states, nonzero compute-process allocation and CUDA event timing.
Across 1,989 readings the device averaged 98.4% utilization.
Maxima were 100%, 71 °C, 55.4 W and 164 MiB for the process.
The whole device used up to 805 MiB. Host worker peak was
572.4 MiB. The driver reported
20 software and 0 hardware thermal samples.
Recorded guard waits totaled 0.6 s.
Process and board peaks are sampled. Utilization includes other clients.
Timing excludes setup and includes synchronization and pacing.
CPU evaluations ran concurrently on this laptop. Rates are
indicative of this workload. [Environment and limits](../accelerated/README.md).

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [errorcpu](configs/errorcpu.json) | [1](runs/errorcpu.0000.jsonl) | 1 | 1 | 0 | 0 |
| [errordrive](configs/errordrive.json) | [1](runs/errordrive.0000.jsonl) | 7 | 7 | 0 | 0 |
