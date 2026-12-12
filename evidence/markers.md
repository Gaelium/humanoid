# Held-out fabric motion

Neither material cleared the 15 mm RMSE and 30 mm p95 gates on any of three
held-out motions. The primary model lost to a rigid rotation and translation
of the initial shape on all three. The secondary beat that predictor only on
fast twist, by 0.26 mm. Both remain unsuitable for predicting a 3 mm grip.
These are three trajectories of one measured stiff cotton sheet. The two
fits share those trajectories. Frames are correlated observations.

![Marker errors](figures/markers.svg)

Use the [reference archive and attribution](../accelerated/README.md),
[registered scoring](../paper/experiments.md), [full results](markers.csv)
and [paired resolution changes](resolution.csv). Rebuild all analysis
with `python -m scripts.material_report`. No raw marker coordinates in Git.

## Measurement

Each simulation uses the first measured shape then just two prescribed
top corners from Coltraro et al. at 120 Hz. The nominal rectangle spans
the observed marker field, 283 × 412.5 mm. No gripper is tested here.
Ten remaining markers are compared from 0.5 s without alignment or delay.
Euclidean errors are in millimeters. The final bin can be shorter than
0.25 s. The full score uses every eligible frame directly. The dotted
15 mm line is a reference for the complete trajectory criterion.

| Trial | Fit N/m | Frames | Rigid | RMSE | p95 | Worst | Lower row RMSE | Within 3 mm |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| 0 · shake fast | 1800 | 1811 | 51.06 | 70.45 | 156.75 | 194.29 | 102.15 | 2.5% |
| 1 · twist fast | 1800 | 1821 | 26.96 | 28.25 | 61.03 | 170.96 | 40.47 | 3.7% |
| 2 · twist slow | 1800 | 1760 | 11.08 | 17.04 | 36.44 | 81.17 | 23.75 | 7.2% |
| 3 · shake fast | 5400 | 1811 | 51.06 | 67.00 | 149.39 | 184.80 | 97.23 | 3.1% |
| 4 · twist fast | 5400 | 1821 | 26.96 | 26.70 | 57.81 | 157.88 | 38.40 | 5.3% |
| 5 · twist slow | 5400 | 1760 | 11.08 | 16.32 | 34.15 | 78.56 | 22.77 | 8.1% |

## Qualification before transfer

Slow shake, first five seconds only. Enabling quadratic drag took initial
RMSE from 27.74 to 24.73 mm. Eight of 24 material candidates violated
the peak strain gate. Among stable rows the lowest two RMSEs were 22.57
and 24.34 mm, cases 21 and 23. Both used bending rigidity 0.64 mN m
and drag coefficient 0.75 N s²/m⁴. Both missed the accuracy gate.

At 960 Hz and 16 iterations the primary material gave 16.69, 24.75 and
79.51 mm RMSE on 17 × 25, 33 × 49 and 65 × 97. The latter two violated
the strain gate. At 33 × 49 both materials required 1,920 Hz to meet
the strain limit with 16 iterations. Doubling iterations there changed
primary RMSE from 21.30 to 18.64 mm and p95 from 46.21 to 38.97 mm.
Both changes exceed the 2 mm agreement gate. Neither removing self-contact
nor doubling search distance changed this conclusion. The six transfer
checks preserve the registered 16 iterations. None was used for tuning.

Model uncertainty includes imprecise clamp footprints, effective free
lengths, marker mass, transverse bending and air loading. Numerical error
alone is sufficient to block mechanical claims from marker prediction.

## Device measurements

60 CUDA trials on NVIDIA GeForce RTX 4070 Laptop GPU, each with device-resident
states, nonzero compute-process allocation and CUDA event timing.
Across 5,118 readings the device averaged 95.3% utilization.
Maxima were 100%, 69 °C, 55.2 W and 800 MiB for the process.
The whole device used up to 1423 MiB. Host worker peak was
1115.2 MiB. The driver reported
102 software and 0 hardware thermal samples.
Recorded guard waits totaled 4.8 s.
Process and board peaks are sampled. Utilization includes other clients.
Timing excludes setup and includes synchronization and pacing.
CPU evaluations ran concurrently on this laptop. Rates are
indicative of this workload. [Environment and limits](../accelerated/README.md).

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [hangerpilot](configs/hangerpilot.json) | [1](runs/hangerpilot.0000.jsonl) | 2 | 0 | 0 | 0 |
| [hangertune](configs/hangertune.json) | [1](runs/hangertune.0000.jsonl) | 24 | 0 | 8 | 0 |
| [hangergrid](configs/hangergrid.json) | [1](runs/hangergrid.0000.jsonl) | 20 | 0 | 10 | 0 |
| [hangerstep](configs/hangerstep.json) | [1](runs/hangerstep.0000.jsonl) | 8 | 0 | 0 | 0 |
| [motioncheck](configs/motioncheck.json) | [1](runs/motioncheck.0000.jsonl) | 6 | 0 | 0 | 0 |
