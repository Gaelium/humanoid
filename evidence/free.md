# Two empty hands to a free half-fold

**F24a–b • Known geometry, finite guided fingers, dry level plane.**
Of 12 original and 16 follow-up settings, one passed the basic
screen. None also met the alignment and loaded speed targets.
These are selected development comparisons. A hit rate across
different designs has no reliability interpretation.

![Measured near and far end positions and under-hand sections](figures/free.svg)

## How the stationary side moved

Both empty hands approach a flat, unmarked rectangle at the same time.
The first comparison spans 240 × 320 and 360 × 480 mm.
There is no constraint on the far edge. At 1 mm inset and no inward
feed, the locked cylinders displaced the far half a median
49.5 and 43.5 mm, respectively.
The larger sheet also missed the basic fold and ordering gates.
At 32 mm inset, the smaller sheet with driven rollers looked aligned
from above (2.9 mm median). Both hands still held fabric.
Mean lifted edge height was 107.6 mm at the end, with
0.125 N peak remaining contact in the last half second.
Projected coverage was only 25.6%. Count it as trapped.

## Lift and release on the smaller sheet

Each group starts from the same flush edge. Change one motion per
row. Feed 56 mm toward the other end during the 68 mm lift,
then narrow the final opening from 48 to 14 mm, then shorten
the landing. Errors, drift and gap are in mm. Speed is the actual
peak relative to the center of each closing pair in mm/s.
All rows including numerical failures are shown. Use the measurement
file for contact loads, dwell, carry, slip and retreat.

| Tip | Change | Median | p90 | Far drift | Across | Above | Speed | Flags |
|---|---|---:|---:|---:|---:|---:|---:|---|
| fixed | Vertical lift | 97.84 | 98.10 | 49.43 | 100.0% | 30.6% | 44.2 | alignment · anchor · ordering · area |
| fixed | Feed during lift | 35.64 | 36.11 | 9.52 | 100.0% | 100.0% | 44.2 | Basic pass |
| fixed | Also release at 14 mm | 53.56 | 53.72 | 9.32 | 100.0% | 63.1% | 44.2 | alignment · ordering |
| fixed | Also land 24 mm short | 18.03 | 18.44 | 9.03 | 83.3% | 100.0% | 44.2 | incomplete |
| broad | Vertical lift | 94.58 | 94.67 | 51.11 | 100.0% | 31.8% | 47.8 | face_into_hand · alignment · anchor · ordering · area |
| broad | Feed during lift | 30.76 | 31.36 | 12.06 | 100.0% | 100.0% | 47.8 | face_into_hand |
| broad | Also release at 14 mm | 44.74 | 44.89 | 11.75 | 100.0% | 79.3% | 47.8 | face_into_hand · ordering |
| broad | Also land 24 mm short | 21.86 | 23.67 | 11.75 | 100.0% | 100.0% | 47.8 | face_into_hand |
| round | Vertical lift | 98.86 | 99.20 | 42.57 | 100.0% | 31.3% | 55.0 | alignment · ordering · area |
| round | Feed during lift | 58.38 | 58.55 | 3.15 | 100.0% | 62.4% | 55.0 | alignment · ordering |
| round | Also release at 14 mm | 59.28 | 59.48 | 3.16 | 100.0% | 54.3% | 55.0 | alignment · ordering |
| round | Also land 24 mm short | 32.37 | 33.46 | 3.05 | 75.0% | 100.0% | 55.0 | incomplete |
| flex | Vertical lift | 85.67 | 88.72 | 49.76 | 100.0% | 31.6% | 54.8 | face_into_hand · slide · alignment · anchor · ordering · area · finger_penetration |
| flex | Feed during lift | 37.47 | 42.39 | 7.30 | 100.0% | 86.1% | 54.8 | face_into_hand · slide · finger_penetration |
| flex | Also release at 14 mm | 5.74 | 7.99 | 0.89 | 100.0% | 100.0% | 54.8 | face_into_hand · slide · finger_penetration |
| flex | Also land 24 mm short | 22.12 | 24.18 | 2.14 | 91.7% | 100.0% | 54.8 | stale · face_into_hand · slide · finger_penetration |

The locked 18 mm cylinder pass had 11.981 mm
initial material patch motion against a 12 mm limit. The numerical
margin is too small for a physical tolerance claim. Its
commanded peak closing rate was 36.27 mm/s per jaw
and the actual peak was 44.22 against a 40 mm/s target.
No row met both the 15/30/15 mm useful alignment and speed gates
with a basic pass. A small projection error alone is insufficient.
The apparent 5.7 mm result with flex tips includes penetration and slide.

The 104 mm wide R8 nose held its initial patch within 0.1 mm
in the inward-feed trial with full opening. Under the near hand,
the edge rose from 29.6 mm to
46.6 mm after nominal release.
The last contact occurred at 9.37 s, well after retraction
began at 8.86 s. The hem moved past its target. Test reflected
inertia, damping and a withdrawing palm that holds one jaw
near its placement point during opening.

## CPU comparison and repeated recordings

- barecpu-0000-1cf1e675 on cpu ran 10.98 s in 1204.27 s plus 19.73 s setup. 437.6 steps/s, peak jaw speed 47.768 mm/s, minimum transport contact 100.00%, projection 66.802%, fold median 94.604 mm, p90 94.679 mm. face_into_hand · alignment · anchor · ordering · area.
- barehalf-0000-02ef25a1 on cuda:0 ran 10.98 s in 45.33 s plus 32.48 s setup. 11626.6 steps/s, peak jaw speed 47.768 mm/s, minimum transport contact 100.00%, projection 66.802%, fold median 94.615 mm, p90 94.697 mm. face_into_hand · alignment · anchor · ordering · area.

Matched 48 kHz broad-pad control. The GPU stepped 26.6× faster.
Fold median differed by 0.01045 mm.
The contact artifact on both devices prevents a mechanical conclusion.

Original real-time recordings from separate repeat attempts. Both
the guide and the cloth continue to integrate during acquisition,
transfer, opening, withdrawal and settling. The closer view follows
one hand. Compare the [manifests](barefilm.json) before substituting footage.

| Repeat | Source | Same flags | Δ median mm | Δ area pp | Within all bounds |
|---|---|---|---:|---:|---|
| barefilm-0000-76add170 | barehalf-0000-02ef25a1 | True | 0.034 | 0.000 | True |
| barefilm-0001-83c918cf | barehalf-0005-e8f0d883 | True | 0.104 | 0.029 | True |
| barefilm-0002-424f61ff | barefeed-0001-1df2e750 | True | 0.177 | 0.026 | True |
| barefilm-0003-3bb0e9eb | barefeed-0003-319c3f4a | True | 0.038 | 0.029 | True |
| barefilm-0004-bcded520 | barefeed-0009-466e6c52 | True | 0.068 | 0.058 | True |

For the separate [Newton edge repeats](edgefilm.json), 6/6 event lists agreed.
4/6 passed the numerical repeat screen. The fixed cylinder's slide changed by 7.47 mm.
The mixed drive's strain peak changed by 1.33 percentage points.
Keep the individual recordings and measurements separate.

## Scope and replay

Constant wrist attitude and ideal palm translation. The arm inverse
and speed checks exclude some infeasible requests. They omit
coupled link deflection, collision and base motion. The sheet uses
10 mm triangles, 5 mm pressure sampling, assumed friction and bending,
and a free edge in a known pose. A flat start cannot establish spreading
or stacked handling. The two pressure faces also need a bench test.
See [grip comparisons](grip.md) and [protocol](../paper/experiments.md).

Use the replay command in each source record in the [pinned environment](../accelerated/README.md).
Rebuild this file, [full measurements](free.csv) and figure with
`python -m scripts.free_report`.

## Device measurements

33 CUDA trials on NVIDIA GeForce RTX 4070 Laptop GPU, each with device-resident
states, nonzero compute-process allocation and CUDA event timing.
Across 16,500 readings the device averaged 85.0% utilization.
Maxima were 99%, 62 °C, 37.2 W and 1184 MiB for the process.
The whole device used up to 1807 MiB. Host worker peak was
795.0 MiB. The driver reported
87 software and 0 hardware thermal samples.
Recorded guard waits totaled 2.2 s.
Process and board peaks are sampled. Utilization includes other clients.
Timing excludes setup and includes synchronization and pacing.
CPU evaluations ran concurrently on this laptop. Rates are
indicative of this workload. [Environment and limits](../accelerated/README.md).

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [barehalf](configs/barehalf.json) | [1](runs/barehalf.0000.jsonl) | 12 | 0 | 2 | 0 |
| [barecpu](configs/barecpu.json) | [1](runs/barecpu.0000.jsonl) | 1 | 0 | 1 | 0 |
| [barefeed](configs/barefeed.json) | [1](runs/barefeed.0000.jsonl) | 16 | 1 | 8 | 0 |
| [barefilm](configs/barefilm.json) | [1](runs/barefilm.0000.jsonl) | 5 | 1 | 1 | 0 |
| [edgefilm](configs/edgefilm.json) | [1](runs/edgefilm.0000.jsonl) | 6 | 3 | 0 | 0 |
