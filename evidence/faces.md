# Support contact between vertices

6/6 solid controls and 2/20 slotted trials met the gates. Both slotted passes
vanished at the next refinement. At 5 mm no slot passed. The nominal
3 mm height requirement remains unresolved even before closing a hand.
These are paired deterministic checks, with no household success estimate.

![Intersection and droop](figures/faces.svg)

[Input, endpoint, stability and timing table](faces.csv) ·
[Prescription](../paper/experiments.md) · [Earlier trials](slots.md)

Positive inset means the triangle intersects the board. The separating-axis
test shrinks all six box faces equally and evaluates every integration step.
Its negative is a gap in the box infinity norm. It omits layer thickness.
In case 2 the closest node stayed 1.48 mm outside while a face entered
2.56 mm. Adding contact against faces and edges removed every positive
inset in this group. Normal clearance of the full thickness is a separate issue.
The two extra face failures are included even when the height also failed.

| Case pair | Mass g | Slot | Pitch mm | Peak inset, nodes / full mm | Final, nodes / full mm | Drop, nodes / full mm |
|---|---:|---|---:|---:|---:|---:|
| 0–1 | 52.6 | solid | 20 | -1.49 / -1.47 | -1.50 / -1.50 | 0.00 / 0.00 |
| 2–3 | 52.6 | deep | 20 | 2.56 / -1.11 | 2.33 / -1.23 | 12.59 / 8.25 |
| 4–5 | 52.6 | short | 20 | 0.01 / -1.30 | -0.32 / -1.36 | 3.79 / 1.92 |
| 6–7 | 52.6 | solid | 10 | -1.50 / -1.49 | -1.50 / -1.50 | 0.00 / 0.00 |
| 8–9 | 52.6 | deep | 10 | 2.17 / -1.06 | 2.01 / -1.06 | 20.82 / 18.73 |
| 10–11 | 52.6 | short | 10 | 0.05 / -1.19 | -0.24 / -1.27 | 6.30 / 4.26 |
| 12–13 | 52.6 | solid | 5 | -1.50 / -1.50 | -1.50 / -1.50 | 0.00 / -0.00 |
| 14–15 | 52.6 | deep | 5 | 0.48 / -1.01 | 0.33 / -1.01 | 38.96 / 38.80 |
| 16–17 | 52.6 | short | 5 | 0.28 / -1.14 | -0.15 / -1.21 | 10.88 / 8.96 |
| 18–19 | 200.0 | deep | 10 | -1.42 / -3.53 | -1.84 / -3.61 | 19.01 / 16.17 |
| 20–21 | 200.0 | short | 10 | -3.01 / -4.24 | -3.66 / -4.48 | 4.77 / 2.67 |
| 22–23 | 200.0 | deep | 5 | -2.91 / -3.51 | -3.06 / -3.53 | 31.41 / 30.47 |
| 24–25 | 200.0 | short | 5 | -3.54 / -3.71 | -3.65 / -4.06 | 7.68 / 6.98 |

At 5 mm the full contact change moved the deep, light edge by less than
0.2 mm compared with node contact. The same surface method changed
from 18.73 to 38.80 mm drop between 10 and 5 mm. Geometry alone does
not fix integration error. Both finger support openings remain assisted
controls. See [recorded F19f views](slotfilm.json) for the original issue.
No F19g videos are used. Rebuild with `python -m scripts.face_report`.

## Device measurements

26 CUDA trials on NVIDIA GeForce RTX 4070 Laptop GPU, each with device-resident
states, nonzero compute-process allocation and CUDA event timing.
Across 1,821 readings the device averaged 95.1% utilization.
Maxima were 100%, 66 °C, 55.4 W and 764 MiB for the process.
The whole device used up to 1387 MiB. Host worker peak was
799.0 MiB. The driver reported
29 software and 0 hardware thermal samples.
Recorded guard waits totaled 1.2 s.
Process and board peaks are sampled. Utilization includes other clients.
Timing excludes setup and includes synchronization and pacing.
CPU evaluations ran concurrently on this laptop. Rates are
indicative of this workload. [Environment and limits](../accelerated/README.md).

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [facecheck](configs/facecheck.json) | [1](runs/facecheck.0000.jsonl) | 26 | 8 | 2 | 0 |
