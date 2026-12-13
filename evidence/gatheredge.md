# F36r · carrying the loose edge

![Finger gap and actual held height against speed](figures/gatheredge.svg)

**Six original passes in 21 attempts. No powered transfer clears
the tighter target.** All ten Staged starts lose the grip.
All ten Early starts lift the cloth. Each of these ten still
misses 15 mm median alignment. Only at 18 mm/s do both Early
drives also pass the original tests within the 36 mm/s reserve.
Keep these two grasps to investigate placement.

## Timing of the grip

Start with a single flat 240 × 320 mm proxy and a free edge on
a continuous table. The 155 mm palms have 44 mm wide stepped
ends, 208 mm between contact centers. The solver uses a 10 mm
mesh, order two contact quadrature and 48 kHz integration.
Both arms follow a checked reference with 117.33 mm reach
reserve and at most 71.53% of modeled joint rate. No captured
nodes, raised edge, fixtures, retries or interventions. M has
scene state. The guided wrists do not establish control accuracy.
The two clocks differ. Staged uses local updates. Early includes
the three-bus jaw schedule. Do not isolate a spring effect until
the registered F42c cross is complete.

For M1 at 18 mm/s, all four pads first reach 0.05 N at 1.500
and 1.498 s respectively. At 1.60 s both local ridges on the
first hand are about 3.9 mm high. Just before lifting at 1.87 s
their gaps are 3.66 and 3.48 mm. By 2.40 s Staged carries
no load. Early has at least 3.25 N over the last 50 ms at
that hand and raises the median local hem by 24.85 mm.
Initial contact timing alone cannot explain the lift.

| Drive | Cap (mm/s) | First contact, all (s) | Min lift (mm) | Peak speed (mm/s) | Median / p90 pairing (mm) | Placed edge ΔX (mm) | Result |
|---|---:|---:|---:|---:|---:|---:|---|
| Guide | — | 1.261 | 72.70 | 36.29 | 13.16 / 15.27 | 13.04 | Pass |
| Staged M1 | 15 | 1.608 | -0.35 | 29.47 | 130.00 / 220.00 | — | Grip lost |
| Staged M6 | 15 | 1.605 | -0.35 | 29.74 | 130.00 / 220.00 | — | Grip lost |
| Staged M1 | 18 | 1.500 | -0.35 | 29.68 | 130.00 / 220.00 | — | Grip lost |
| Staged M6 | 18 | 1.499 | -0.35 | 30.24 | 130.00 / 220.00 | — | Grip lost |
| Staged M1 | 21 | 1.424 | -0.35 | 30.35 | 130.00 / 220.00 | — | Grip lost |
| Staged M6 | 21 | 1.423 | -0.35 | 30.40 | 130.00 / 220.00 | — | Grip lost |
| Staged M1 | 24 | 1.375 | -0.35 | 30.64 | 130.00 / 220.00 | — | Grip lost |
| Staged M6 | 24 | 1.375 | -0.35 | 30.38 | 130.00 / 220.00 | — | Grip lost |
| Staged M1 | 27 | 1.355 | -0.35 | 30.47 | 130.00 / 220.00 | — | Grip lost |
| Staged M6 | 27 | 1.352 | -0.35 | 30.10 | 130.00 / 220.00 | — | Grip lost |
| Early M1 | 15 | 1.612 | 73.74 | 31.03 | 29.43 / 30.58 | 29.16 | Face |
| Early M6 | 15 | 1.614 | 73.76 | 31.07 | 32.10 / 32.84 | 31.99 | Pass |
| Early M1 | 18 | 1.498 | 73.72 | 34.61 | 30.33 / 30.95 | 30.20 | Pass |
| Early M6 | 18 | 1.498 | 73.73 | 34.60 | 28.60 / 29.37 | 28.34 | Pass |
| Early M1 | 21 | 1.423 | 73.71 | 38.05 | 29.92 / 31.10 | 29.70 | Face |
| Early M6 | 21 | 1.422 | 73.71 | 38.05 | 28.68 / 29.99 | 28.46 | Pass |
| Early M1 | 24 | 1.370 | 73.66 | 40.08 | 32.44 / 32.99 | 32.32 | Speed |
| Early M6 | 24 | 1.369 | 73.70 | 40.57 | 28.80 / 30.71 | 28.61 | Speed + Face |
| Early M1 | 27 | 1.333 | 73.67 | 38.81 | 29.49 / 30.32 | 29.26 | Pass |
| Early M6 | 27 | 1.333 | 73.71 | 38.64 | 28.73 / 30.63 | 28.54 | Face |

ΔX is the difference of the two mean hem X positions. A
positive value means the transported edge has gone past the
stationary one. At 18 mm/s Early, the two errors are +30.20
and +28.34 mm. Final ridges reach 23.73 and 22.83 mm.
F42b shortens the stroke while keeping the lift and release.
The tighter test requires an original pass, median ≤15 mm,
p90 ≤30 mm and stationary-half movement ≤15 mm. The two
powered drives must both clear these and 36 mm/s.

The guide passes geometry with 13.16 mm median, yet reaches
36.29 mm/s without a motor model. Zero end loads across the
powered cases and ≥101.73 mm retreat do not establish safe
release. Four cases cross the 0.5 mm face threshold between
8.820 and 9.015 s. Independent bounds on the first affected
face exceed it in all four. Retain them as numerical failures
despite the small excess. Both 24 mm/s cases exceed the
original 40 mm/s carriage limit. The generic jaw speed and
slider speed flags here both respond to slide motion. Separate
shaft speeds and torque limits are in the data. Maximum
powered RMS is 0.268 N m. The torque command can saturate.
No real continuous rating or thermal operation is inferred.

## Replay limitation

Compared with [F36i](twohands.md), assets, reference inputs
apart from the passive probe, outcomes and events match on
all three starts. Only the guide repeats the complete trace
and all common metrics. M1 changes 35 of 82 fields and M6
changes 36. Median pairing changes by +0.000234 and
+0.000120 mm. The code revisions differ. Preserve these
failed equality checks. F42c tests logging alone on one source.

Negative held heights indicate preloaded material settling
relative to its initial position. The [readings](gatherwindows.csv)
use two hands at eleven times. Each band selects cloth along
the hand width. Its local edge statistic includes the hem even
outside the gap. Ridge height uses only points between finger
centers. Count zero gives no ridge reading. The contact window
uses the weaker of both forces at each step over 50 ms.
The [outcomes](gatheredge.csv), [contact audit](gatherfaces.csv)
and [control changes](gathercontrols.csv) are regenerated by
`python -m scripts.gather_report`.

## Device measurements

21 CUDA trials on NVIDIA GeForce RTX 4070 Laptop GPU, each with device-resident
states, nonzero compute-process allocation and CUDA event timing.
Across 9,644 readings the device averaged 88.5% utilization.
Maxima were 98%, 62 °C, 31.4 W and 232 MiB for the process.
The whole device used up to 873 MiB. Host worker peak was
1639.9 MiB. The driver reported
50 software and 0 hardware thermal samples.
Recorded guard waits totaled 1.3 s.
Process and board peaks are sampled. Utilization includes other clients.
Timing excludes setup and includes synchronization and pacing.
CPU evaluations ran concurrently on this laptop. Rates are
indicative of this workload. [Environment and limits](../accelerated/README.md).

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [gatheredge](configs/gatheredge.json) | [1](runs/gatheredge.0000.jsonl) | 21 | 6 | 4 | 0 |
