# Which layers came off the table?

F43c · A guided mechanical lift and return on a continuous surface.
The load-bearing contact is simulated. There are no cloth pins,
surface slots, lift constraints or state resets. Both cuts start
flat and accurately aligned. The full arm dynamics, perception
and unstructured piles are outside this comparison.

**1 of 16 passes all checks.** The sewn pants at 48 mm inset and
6 mm approach lift both ankle regions. At least 30.5% of each panel
is raised 25 mm or more during the hold. The lowest side's hem p10 is
60.97 mm above the initial surface. The article still touches
the table. This is a local grasp, return and verified withdrawal.
It cannot establish full pickup, placement on another surface or a fold.

![Two-hand grip and release measurements](figures/cutlift.svg)

For sewn items the target includes both panels. For separation
only the top chart is targeted and the lower chart must stay down.
The height curves use the lowest crest across targeted sides and
panels. The shaded interval marks the 300 ms dwell. The shaded
lower-left region in B meets both travel and slide speed limits.
Crosses in C denote zero mass above threshold. A clear hand in D
can follow a failed lift. These counts are independent conditions.

## What held and what failed

All eight approaches 1 mm from the free edge lose opposing contact
before dwell. None lift. Two loose cases have no material patch at
the measurement time. Their displacement entries are missing rather
than zero. All 16 use the corrected 2 s return after the previous
[1.4 s reference rejections](stitch.md). No earlier result is replaced.

| Case | Pattern | Layers | Height mm | Hold | Crest mm | Tracked mm | Slide mm/s | Seam Δ mm | Result |
|---:|---|---|---:|---:|---:|---:|---:|---:|---|
| 8 | tee | Sewn | 6 | 100% | 76.10 | 2.38 | 23.51 | 1.582 | seam_gap |
| 9 | tee | Loose | 6 | 100% | 79.89 | 1.76 | 46.75 | — | jaw_speed slider_speed |
| 10 | pants | Sewn | 6 | 100% | 78.64 | 6.73 | 23.74 | 0.634 | Pass |
| 11 | pants | Loose | 6 | 100% | 77.22 | 8.17 | 58.13 | — | jaw_speed slider_speed |
| 12 | tee | Sewn | 3 | 0% | -0.35 | 72.04 | 24.65 | 1.025 | dwell lost_fold lift slide |
| 13 | tee | Loose | 3 | 100% | 83.03 | 16.15 | 31.16 | — | slide |
| 14 | pants | Sewn | 3 | 0% | -0.35 | 75.56 | 24.65 | 0.744 | dwell lost_fold lift slide |
| 15 | pants | Loose | 3 | 100% | 82.85 | 15.42 | 31.26 | — | slide |

All rows above start 48 mm into the material. The approach is the
commanded contact height with the spring preload treated separately.
The actual jaw motion comes from the simulated drive and contact.

- 6 starts acquire and retain at least 90% opposing contact
  during hold and return. 4 of those also stay within 12 mm of
  tracked motion. The metric includes deformation of the patch.
- The sewn tee carries both sides, but exceeds the assumed 1.50 mm
  seam limit by 0.082 mm. At 3 mm neither sewn cut lifts.
- 4 loose starts locally separate the upper chart. The lower chart
  rises at most 1.40 mm and its center moves at most
  0.126 mm horizontally. No lower tip channel
  reaches 0.05 N during their dwell. None passes all checks.
- Both loose 6 mm cases exceed 40 mm/s for 10.00 to
  11.12 ms per moving pair, peaking at
  2031.1–2086.0 ms.
  The 3 mm cases avoid overspeed and exceed the tracked material
  limit. Test passive slide damping before changing the arm policy.
- The end withdraws at least 109.86 mm in all starts. Peak
  contact during the final half-second is 0.0000 N. The
  largest projection difference between raster sizes is 0.00146.

The 400 × 280 mm pants and 320 × 400 mm tee are idealized
two-chart patterns. The spring law and contact thickness are
hypotheses. Keep convergence, constitutive calibration and performance
in new homes separate. F43d holds the same four 6 mm deeper starts
under independent changes to mesh, clock, phase, pressure integration
and seam stiffness. Retain the edge losses as controls.

## Reproduce

```bash
source scripts/env.sh
bash scripts/gpu-run.sh replay garmentslow-0010-b57ab326
bash scripts/gpu-run.sh replay garmentslow-0011-fa71f120
python -m scripts.cut_report
```

[Runs](cutlift.csv) · [Each hand](cutsides.csv) · [Trial generator](../scripts/garment_trials.py) ·
[Contact scoring](../robot/garment.py) · [Refinement plan](../scripts/cut_checks.py)

Median throughput 6,300 steps/s. Total timed motion
1159.4 s plus 252.8 s of setup.

## Device measurements

16 CUDA trials on NVIDIA GeForce RTX 4070 Laptop GPU, each with device-resident
states, nonzero compute-process allocation and CUDA event timing.
Across 11,478 readings the device averaged 88.6% utilization.
Maxima were 98%, 66 °C, 39.4 W and 232 MiB for the process.
The whole device used up to 873 MiB. Host worker peak was
1642.1 MiB. The driver reported
39 software and 0 hardware thermal samples.
Recorded guard waits totaled 1.7 s.
Process and board peaks are sampled. Utilization includes other clients.
Timing excludes setup and includes synchronization and pacing.
CPU evaluations ran concurrently on this laptop. Rates are
indicative of this workload. [Environment and limits](../accelerated/README.md).

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [garmentlift](configs/garmentlift.json) | [1](runs/garmentlift.0000.jsonl) | 16 | 0 | 0 | 0 |
| [garmentslow](configs/garmentslow.json) | [1](runs/garmentslow.0000.jsonl) | 16 | 1 | 0 | 0 |
