# F26c · initial shape and speed limits on a measured cotton motion

![Paired speed, strain and errors](figures/startup.svg)

Fitting the first shape reduces total energy but increases the
largest local strain in every pair. On the 12 main CUDA pairs it
reduces peak speed in ten, clears six aborted motions and introduces
two new aborts. The finest fitted mesh stops at step 2. Treat the
geometry reconstruction as an open problem.

Repeat the five-second training prefix of the A3 slow hanger shake
from [Coltraro and colleagues](https://fcoltraro.github.io/projects/dataset/).
Use the [prior setup, attribution and terms](cotton.md), with
both supported corners driven at the measured coordinates. For
each fit, fix all 12 markers only during reconstruction. The
remaining ten markers become free in the simulation. Exclude
0.5 s from marker error, and retain the entire interval for guards.
There are no new held-out measurements here.

## Compare initial states

Each row gives bilinear interpolation followed by the fit using
first-frame strain and hinge energy. The speed column uses free
nodes through 50 ms, including rejected proposals. A stop has
no marker error. Step numbers begin at zero. The observer checks
the exact first offending step. The host polls every 50 ms.

| Grid, clock | Setting | Energy (mJ) | Strain (%) | Speed (m/s) | Stop step | RMS (mm) |
|---|---:|---:|---:|---:|---:|---:|
| 17 × 25, 24 kHz | 3 | 156.51 / 11.55 | 6.32 / 7.26 | 9.204 / 6.049 | — / — | 14.192 / 14.116 |
| 17 × 25, 24 kHz | 7 | 156.55 / 12.17 | 6.32 / 7.21 | 9.204 / 6.129 | — / — | 14.179 / 14.130 |
| 17 × 25, 24 kHz | 11 | 156.69 / 15.31 | 6.32 / 7.11 | 10.360 / 6.094 | 393 / — | — / 14.060 |
| 17 × 25, 24 kHz | 15 | 220.55 / 13.29 | 6.32 / 6.37 | 14.938 / 6.371 | 5 / — | — / 14.139 |
| 33 × 49, 48 kHz | 3 | 156.02 / 9.52 | 6.32 / 11.35 | 14.587 / 9.869 | 233 / — | — / 14.214 |
| 33 × 49, 48 kHz | 7 | 156.08 / 10.46 | 6.32 / 11.40 | 14.444 / 9.932 | 234 / — | — / 14.133 |
| 33 × 49, 48 kHz | 11 | 156.34 / 13.32 | 6.32 / 11.45 | 9.566 / 12.153 | — / 5 | 14.179 / — |
| 33 × 49, 48 kHz | 15 | 219.90 / 11.10 | 6.32 / 9.68 | 22.066 / 12.018 | 3 / 4 | — / — |
| 33 × 49, 96 kHz | 3 | 156.02 / 9.52 | 6.32 / 11.35 | 11.440 / 9.890 | 466 / — | — / 14.235 |
| 33 × 49, 96 kHz | 7 | 156.08 / 10.46 | 6.32 / 11.40 | 12.007 / 9.943 | 469 / — | — / 14.218 |
| 33 × 49, 96 kHz | 11 | 156.34 / 13.32 | 6.32 / 11.45 | 9.521 / 11.148 | — / 11 | 14.210 / — |
| 33 × 49, 96 kHz | 15 | 219.90 / 11.10 | 6.32 / 9.68 | 15.802 / 11.061 | 6 / 9 | — / — |
| 33 × 49, 48 kHz CPU | 3 | 156.02 / 9.52 | 6.32 / 11.35 | 14.587 / 9.869 | 233 / — | — / 14.161 |
| 65 × 97, 96 kHz | 3 | 155.91 / 8.38 | 6.32 / 18.64 | 9.370 / 12.927 | — / 2 | 14.323 / — |

All 14 fitted shapes meet the ordering, energy and anchor checks.
All 14 optimizations reach 1,500 iterations. None demonstrates
convergence. Unconstrained residuals reach 0.00891 N,
displacement from interpolation 16.736 mm.
The minimum projected normal is 0.514 and the
minimum adjacent-normal dot product is 0.511.
Saved anchor displacement rounds to zero. The residual excludes
the reactions at the ten temporary anchors that are released.
Fitting exact targets at a shrinking physical support area can
concentrate strain. Measure those forces and local masses separately.
Changing measurement support or allowing marker error requires
another controlled experiment.

All 14 stops are finite proposals reaching the 10 m/s guard.
There are no observed arithmetic or accumulation errors.
The first rejected steps range from 0.0208 to
16.3750 ms. The measured driver reaches only
0.1937 m/s. Keep earlier scores and
generic solver flags as recorded. All four repeated coarse controls
match the earlier pass decisions. The two completed repetitions
differ slightly in marker errors at stored precision.

## Accuracy of completed starts

The 14 complete simulations each score 541 frames. The ranges
below exclude the 14 speed aborts. They mix grids and a CPU
repeat of the same motion. Treat them as sensitivity bounds.

| Quantity | Minimum | Maximum |
|---|---:|---:|
| Marker RMS (mm) | 14.0597 | 14.3234 |
| 95th percentile (mm) | 27.6880 | 28.9222 |
| Largest error (mm) | 49.1439 | 54.1688 |
| Fraction within 3 mm | 0.0878 | 0.1170 |
| Mean total vertical reaction (N) | 0.3483 | 0.3487 |
| Largest single support frame mean vector norm (N) | 0.5002 | 1.3285 |
| Single support peak (N) | 0.6702 | 2.5923 |
| Peak absolute strain | 0.0637 | 0.2157 |
| Travel in search window (mm) | 0.4727 | 1.8310 |
| Vertex–face load (N) | 0.0000 | 0.0335 |
| Edge–edge load (N) | 0.0000 | 0.0000 |

Completed runs stay within the 4.5 mm search margin. The 15 mm
RMS and 30 mm tail gates admit errors far larger than local
cloth contact tolerances. No material validation for picking or
separation follows from this training motion.

## Matched compute controls

The CPU controls use identical asset hashes and settings except
for device. Both bilinear starts trigger at step 233. For the
completed pair, CUDA obtains 15295 steps/s and CPU
289 steps/s, a 52.9× ratio for these two runs.
The RMS errors differ by 0.0528 mm.
These are synchronized time measurements under concurrent load,
with setup kept separate. The [table](startup.csv) includes
timing, load and guard fields. Regenerate with
`python -m scripts.startup_report`.

## Device measurements

26 CUDA trials on NVIDIA GeForce RTX 4070 Laptop GPU, each with device-resident
states, nonzero compute-process allocation and CUDA event timing.
Across 2,797 readings the device averaged 96.9% utilization.
Maxima were 100%, 72 °C, 55.6 W and 164 MiB for the process.
The whole device used up to 805 MiB. Host worker peak was
535.5 MiB. The driver reported
51 software and 0 hardware thermal samples.
Recorded guard waits totaled 1.7 s.
Process and board peaks are sampled. Utilization includes other clients.
Timing excludes setup and includes synchronization and pacing.
CPU evaluations ran concurrently on this laptop. Rates are
indicative of this workload. [Environment and limits](../accelerated/README.md).


## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [hanginit](configs/hanginit.json) | [1](runs/hanginit.0000.jsonl) | 24 | 12 | 12 | 0 |
| [initcpu](configs/initcpu.json) | [1](runs/initcpu.0000.jsonl) | 2 | 1 | 1 | 0 |
| [initfine](configs/initfine.json) | [1](runs/initfine.0000.jsonl) | 2 | 1 | 1 | 0 |
