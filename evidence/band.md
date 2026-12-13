# F36f · sensitivity to where the hand closes

![All placements, with pre-lift shape and travel](figures/band.svg)

No registered position passes its neighborhood on this flat table.
A 22 mm opening passes 27/40 new attempts. Single-sheet pickup
passes 12/20 and
separation of two coincident free layers passes 15/20.
Reuse 12 controls from [the earlier screen](inset.md) without
adding them to those counts. All use accurate state, guided wrists,
an unmarked 240 × 180 mm coupon and a continuous plane. No slots,
panels, local pleats or prepared grasp points.

## Neighborhood requirement

| Center (mm) | −10 | −5 | 0 | +5 | +10 | Eligible |
|---:|---:|---:|---:|---:|---:|---|
| 61 | 0/4 | 4/4 | 4/4 | 1/4 | 0/4 | No |
| 71 | 4/4 | 1/4 | 0/4 | 4/4 | 4/4 | No |
| 81 | 0/4 | 4/4 | 4/4 | 2/4 | 4/4 | No |

The columns move the hand relative to the free edge, in mm.
Each cell combines M1 and M6 on a single layer and on two.
The 91 and 101 mm sites have successful ±10 mm samples but
lack full intermediate coverage. Neither was a registered center.
Do not select a new center after observing its outcomes.

## Distinguish a pinch from a lift

Face denotes the fabric intersection flag. Both adds more than
12 mm of travel at the initial patch. Drift alone is labeled
separately. These nine new geometry flags remain failures.
Individual first triangles have yet to be checked on these starts.
Lost denotes no sustained contact, lift or patch. These four cases
include both motors on a single sheet at 66 and 86 mm. They had
contact on both sides throughout the last 50 ms before lift but
only 5.31–5.60 mm of ridge height.
The lowest ridge on the other 36 was 12.99 mm.
This association depends on the discretization. It is unsafe to
infer retention from an initial load alone.

| Distance | Passes | Highest ridge | Max travel | Max loaded path | Least raised | Lower rise | Lower drift |
|---:|---:|---:|---:|---:|---:|---:|---:|
| 41 | 2/4 | 17.606 | 13.378 | 1.117 | 39.58% | 0.597 | 0.041 |
| 51 | 0/4 | 19.748 | 14.897 | 1.675 | 43.75% | 0.661 | 0.087 |
| 56 | 4/4 | 15.771 | 0.171 | 0.594 | 45.83% | 1.016 | 0.123 |
| 61 | 4/4 | 17.908 | 5.352 | 0.674 | 45.83% | 0.800 | 0.072 |
| 66 | 1/4 | 13.069 | 0.104 | 0.574 | 0.00% | 0.522 | 0.086 |
| 71 | 0/4 | 19.730 | 11.148 | 0.742 | 45.83% | 0.843 | 0.092 |
| 76 | 4/4 | 15.568 | 0.188 | 0.536 | 45.83% | 0.453 | 0.061 |
| 81 | 4/4 | 17.922 | 0.160 | 0.556 | 45.83% | 1.251 | 0.087 |
| 86 | 2/4 | 13.408 | 0.089 | 0.445 | 0.00% | 0.681 | 0.110 |
| 91 | 4/4 | 19.630 | 11.576 | 0.576 | 45.83% | 0.703 | 0.067 |
| 101 | 4/4 | 17.982 | 0.142 | 0.472 | 45.83% | 1.521 | 0.127 |
| 111 | 4/4 | 19.613 | 11.471 | 0.573 | 45.83% | 2.555 | 0.155 |
| 120 | 4/4 | 16.425 | 0.144 | 0.605 | 45.83% | 1.280 | 0.007 |

Lengths are in mm. Travel tracks the maximum 90th percentile
motion of nearby vertices in the hand frame from 2.08 to 3.35 s.
Loaded path integrates the pressure-weighted relative speed while
force is at least 0.05 N. The two measures can differ considerably.
The travel maximum excludes missing patches. Raised is the minimum
fraction of upper mass at least 25 mm above its initial low point
during hold. Lower figures apply to double layers only.

## What to change

On the four placements from 81 through 111 mm spaced 10 mm apart,
the patch travels under 0.2, over 11, under 0.2 and over 11 mm
respectively. The triangulation repeats every 20 mm. F36o reverses
its diagonals at fixed material and hand coordinates. F36p changes
the resolution. Keep free length and boundary effects separate.
Even a real central pinch would need a new carry and fold reference.

## Drive and contact limits

Peak values over the 40 new trials use the 116.333 g slides and
the original Staged drive. No shaft or slide gate trips.

| Shaft mm/s | Slide mm/s | Float mm | Spring mm | Spring N | Shaft N m | Max RMS N m | Pad kPa |
|---:|---:|---:|---:|---:|---:|---:|---:|
| 26.743 | 31.420 | 1.131 | 1.342 | 7.569 | 1.200 | 0.344 | 23.084 |

The slide rate is half the differential speed. Absolute finger
speed projected on the closing axis reaches 40.705 mm/s,
including common motion. Both single-layer misses at 86 mm exceed
40 mm/s on this additional measurement. Keep them flagged.
The largest modeled motor limiting interval totals 161.44 ms.
No physical load, material or wet-friction calibration here.

[Every start](band.csv) and [all five placements per center](band_neighbors.csv).
Regenerate with `python -m scripts.band_report`.

## Device measurements

40 CUDA trials on NVIDIA GeForce RTX 4070 Laptop GPU, each with device-resident
states, nonzero compute-process allocation and CUDA event timing.
Across 11,188 readings the device averaged 93.7% utilization.
Maxima were 100%, 63 °C, 33.0 W and 264 MiB for the process.
The whole device used up to 905 MiB. Host worker peak was
543.1 MiB. The driver reported
100 software and 0 hardware thermal samples.
Recorded guard waits totaled 3.1 s.
Process and board peaks are sampled. Utilization includes other clients.
Timing excludes setup and includes synchronization and pacing.
CPU evaluations ran concurrently on this laptop. Rates are
indicative of this workload. [Environment and limits](../accelerated/README.md).


## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [rackband](configs/rackband.json) | [1](runs/rackband.0000.jsonl) | 40 | 27 | 9 | 0 |
