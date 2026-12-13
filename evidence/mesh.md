# Is the motorized pickup numerically repeatable?

![Height, patch drift, retained mass, effort, speed and lower lift by case](figures/mesh.svg)

## F36d · 11 matched starts at four resolutions

Cases passing all four motion screens were 16, 17, 22, 38, 40, 41, 46.
Cases also clearing every adjacent numerical comparison were none.
Passing the lift at several resolutions is insufficient to
establish where the cloth sits in the pinch or what load the
transmission will carry. The four settings share initial geometry,
one or two free pieces on a continuous surface, the actuator
model, 109 g slides, drive timing, 0.78 hand friction, the
material proxy and the guided wrist path. The contact search
is refreshed every five steps, so doubling the step rate also
doubles refresh frequency. The original case numbers refer to
[the motorized pinch test](bite.md). No prepared grasp point.

Q2 and Q4 change face pressure sampling. The last adjacent
comparison halves the mesh edge length and returns to Q2
for similar nominal pressure sample spacing. The final table
row also compares the two meshes at Q2 and 96 kHz directly.
The additional comparison is diagnostic. It does not replace
the registered sequence. Each trial uses a 240 × 180 mm proxy.
Upper material height is the least observed peak in the hold
interval. A missing patch has no drift estimate.

| Comparison | Same flags | Agreement | Both pass | Both plus agreement | Disagreements |
|---|---:|---:|---:|---:|---|
| Clock | 11/11 | 10/11 | 7/11 | 6/11 | lower lift ×1 |
| Pressure samples | 10/11 | 2/11 | 7/11 | 0/11 | drift ×6, speed ×5, closing ×7, spring ×7, vertical ×1, gates ×1, height ×3, mass ×3, hold ×1 |
| Mesh and samples | 10/11 | 1/11 | 8/11 | 0/11 | gates ×1, speed ×2, height ×6, mass ×4, drift ×8, closing ×7, spring ×7, vertical ×2, lower lift ×2 |
| Mesh only | 9/11 | 1/11 | 7/11 | 0/11 | gates ×2, drift ×7, speed ×5, closing ×5, spring ×5, height ×2, mass ×1, hold ×1, lower lift ×1, vertical ×2 |

Agreement requires the same pass and event set. Thresholds
are 5 mm held height, 5 percentage points raised mass and
bilateral hold, 2 mm patch drift and lower-piece rise and
drift, 2 mm/s peak slide speed and the larger of 0.5 N or
20% of the preceding load for peak closing, vertical and
spring forces. Two missing patches can agree on other signals.
A failed control cannot qualify. A patch disappearing counts
against drift. Both pass also checks each finger at 40 mm/s.
Counts of issues overlap. [All 44 paths](mesh.csv) and
[44 comparisons](mesh_pairs.csv) retain all events.

## What changed under the same command?

| Original | Tip | Motor | Pieces | Gap mm | Height, mm | Drift, mm | Slide speed, mm/s |
|---:|---|---|---:|---:|---|---|---|
| 4 | Step | M1 | 1 | 36 | -0.35 / -0.35 / -0.35 / -0.35 | 70.88 / 70.96 / — / — | 30.07 / 30.07 / 26.73 / 40.59 |
| 28 | Step | M1 | 2 | 36 | -0.39 / -0.39 / -0.39 / -0.44 | — / — / — / — | 24.58 / 24.58 / 24.59 / 24.60 |
| 13 | Full | M1 | 1 | 36 | -0.35 / -0.35 / -0.35 / -0.35 | — / — / — / — | 24.57 / 24.57 / 24.99 / 27.26 |
| 16 | Step | M1 | 1 | 36 | 80.66 / 80.65 / 76.95 / 82.33 | 8.60 / 8.60 / 0.17 / 7.61 | 23.27 / 23.27 / 21.53 / 21.28 |
| 17 | Step | M6 | 1 | 36 | 80.66 / 80.66 / 76.96 / 82.32 | 8.57 / 8.55 / 0.17 / 7.61 | 23.24 / 23.25 / 21.34 / 21.31 |
| 22 | Step | M1 | 1 | 22 | 77.41 / 77.41 / 76.61 / 77.26 | 0.14 / 0.14 / 0.16 / 6.38 | 23.68 / 23.76 / 21.64 / 21.80 |
| 37 | Full | M1 | 2 | 36 | -0.55 / -0.55 / 75.04 / 82.12 | — / — / 0.12 / 7.80 | 24.98 / 24.93 / 21.68 / 21.49 |
| 38 | Full | M6 | 2 | 36 | 75.50 / 75.49 / 75.09 / 82.13 | 0.08 / 0.08 / 0.12 / 7.81 | 24.57 / 24.58 / 21.37 / 21.41 |
| 40 | Step | M1 | 2 | 36 | 86.71 / 86.71 / 79.25 / 86.01 | 0.53 / 0.53 / 9.96 / 7.67 | 21.48 / 21.47 / 22.02 / 21.25 |
| 41 | Step | M6 | 2 | 36 | 86.70 / 86.70 / 79.21 / 86.01 | 0.53 / 0.53 / 9.98 / 7.68 | 21.30 / 21.31 / 21.33 / 21.07 |
| 46 | Step | M1 | 2 | 22 | 77.29 / 77.29 / 77.00 / 79.70 | 0.14 / 0.14 / 0.18 / 9.19 | 23.75 / 23.74 / 21.55 / 21.28 |

Columns with four values follow the order in the figure.
Only cases 4 and 28 approach at the edge. Negative height
can occur under slight compression relative to the starting
height. The drift estimate tracks a material neighborhood
selected at contact. Its membership can change with resolution.
Check measured relative sliding and patch identity separately
before labeling every drift change as physical slip.

### Full-width, two pieces, M1 at 36 mm (case 37)

| Setting | Result | Height mm | Held % | Lower rise mm | Peak closing N | Contact P kPa |
|---|---|---:|---:|---:|---:|---:|
| 48 kHz · 10 mm · Q2 | contact lift slide | -0.55 | 0.0 | 0.484 | 6.549 | 6.15 |
| 96 kHz · 10 mm · Q2 | contact lift slide | -0.55 | 0.0 | 0.589 | 6.549 | 6.11 |
| 96 kHz · 10 mm · Q4 | pass | 75.04 | 100.0 | 2.557 | 3.520 | 13.60 |
| 96 kHz · 5 mm · Q2 | pass | 82.12 | 100.0 | 0.212 | 7.389 | 21.79 |

Changing quadrature alone rescues the full-width center in
this selected trial. The same method at finer resolution also
changes the estimate of how far the cloth travels inside the
fingers. At the edge, case 4 exceeds 40 mm/s on the 5 mm mesh.
Repeat with an independently verified contact search, inspect
the first triangle entering each pad and bound the load against
measured cotton before recommending a finger geometry.

### Exploratory check of case 40

The original patch uses vertices within 2 mm of either pad
beyond the cloth radius at 2.08 s. Drift is the largest sampled
90th percentile of their displacement relative to the moving
finger midpoint. The independent contact path integrates the
magnitude of local tangential speed weighted by instantaneous
normal force on each loaded pad between 2.08 and 3.35 s.
The final column is the smaller fraction of hold force at
samples with normal force above 0.1 mN during 2.06–2.10 s.
This is a comparison within each run. Material IDs need to be
matched across meshes before attributing the difference.

| Setting | Patch vertices | Drift mm | Left path mm | Right path mm | Original fraction |
|---|---:|---:|---:|---:|---:|
| 48 kHz · 10 mm · Q2 | 21 | 0.529 | 0.194 | 0.194 | 0.9920 |
| 96 kHz · 10 mm · Q2 | 21 | 0.530 | 0.194 | 0.194 | 0.9920 |
| 96 kHz · 10 mm · Q4 | 29 | 9.963 | 0.513 | 0.510 | 1.0000 |
| 96 kHz · 5 mm · Q2 | 143 | 7.671 | 0.063 | 0.065 | 1.0000 |

### Timing by resolution

| Setting | Pass | Numerical flags | Positions per layer | Median steps/s | Median sim s/s | Peak process MiB |
|---|---:|---:|---:|---:|---:|---:|
| 48 kHz · 10 mm · Q2 | 7/11 | 0/11 | 475 | 7874 | 0.1640 | 200 |
| 96 kHz · 10 mm · Q2 | 7/11 | 0/11 | 475 | 8008 | 0.0834 | 328 |
| 96 kHz · 10 mm · Q4 | 8/11 | 0/11 | 475 | 7621 | 0.0794 | 328 |
| 96 kHz · 5 mm · Q2 | 8/11 | 0/11 | 1813 | 5716 | 0.0595 | 296 |

Device totals below cover the 33 new trials. The first
row of timings reuses the original 11 starts. Regenerate
with `python -m scripts.mesh_report`.

## Device measurements

33 CUDA trials on NVIDIA GeForce RTX 4070 Laptop GPU, each with device-resident
states, nonzero compute-process allocation and CUDA event timing.
Across 20,829 readings the device averaged 96.0% utilization.
Maxima were 100%, 69 °C, 47.7 W and 328 MiB for the process.
The whole device used up to 969 MiB. Host worker peak was
676.7 MiB. The driver reported
91 software and 0 hardware thermal samples.
Recorded guard waits totaled 5.1 s.
Process and board peaks are sampled. Utilization includes other clients.
Timing excludes setup and includes synchronization and pacing.
CPU evaluations ran concurrently on this laptop. Rates are
indicative of this workload. [Environment and limits](../accelerated/README.md).

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [rackmesh](configs/rackmesh.json) | [1](runs/rackmesh.0000.jsonl) | 33 | 23 | 0 | 5 |
