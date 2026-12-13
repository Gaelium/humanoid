# F36v · keep the pressure spacing fixed across the two meshes

![Drift measurement and loaded points](figures/densepick.svg)

## The exact controls failed

Both unchanged controls matched assets, commands, environment
and flags. Neither reproduced all saved samples. Code hashes
changed from `b8b5a62f4ae1` to `fd6a60a38e8a`.
The stepped width moved from a kernel constant to an input
among other changes. The discrepancy has no isolated cause
yet. The comparisons with older runs below are diagnostic.
See F36y in [the protocol](../paper/experiments.md).

| Original → control | First different curve sample (s) | Node drift (mm) | Peak jaw (N) | Numeric agreement |
|---|---:|---:|---:|---|
| `midcloth-0007-30946803` → `densepick-0000-0a4835ac` | 1.01 | 0.472705 → 0.472685 | 6.789691 → 6.793339 | Yes |
| `midcloth-0018-c12ebb84` → `densepick-0001-c52560d2` | 1.41 | 10.236879 → 10.541471 | 6.185422 → 6.345283 | Yes |

The ten runs on the newer source all pass the pickup,
hold and release checks on an uninterrupted table. Two
are repeats and eight are dense trials. The four dense
mesh pairs use that same source on both sides and fail
the full numeric agreement tests in all four cases.
Matching pressure sites alone does not resolve drift.

## Same pressure grid on both meshes

The dry sample measures 240 × 180 mm. Start above one flat
piece or two aligned pieces. The 155 mm palm follows a
reference from above. A delayed M1 drive in slot A closes
the paired slides through the ideal Middle spring. No
material attachment or prepared pinch point. Full uses
the broad rounded end. Step uses the 44 mm end. Case
labels include the initial jaw opening in mm.

Each 10 mm triangle edge in the cloth grid has twelve
pressure subdivisions along the grid axes. The 5 mm grid
has six. Both cover the same 289 × 217 sites per layer
with different inertial nodes, basis functions, tributary
areas and contact histories. Keep integration at 96 kHz.
Report the least mass raised 25 mm, maximum spring load
per jaw, pressure and maximum rise of the bottom piece.

| Start | Grid | Raised (%) | Spring (N) | Pressure (kPa) | Lower rise (mm) |
|---|---|---:|---:|---:|---:|
| One · step 36 | 10 mm Q12 | 45.83 | 3.793 | 26.80 | — |
| One · step 36 | 5 mm Q6 | 49.00 | 6.492 | 42.44 | — |
| One · step 22 | 10 mm Q12 | 45.83 | 4.861 | 31.50 | — |
| One · step 22 | 5 mm Q6 | 47.92 | 3.929 | 30.08 | — |
| Two · full 36 | 10 mm Q12 | 45.83 | 3.957 | 28.16 | 3.243 |
| Two · full 36 | 5 mm Q6 | 47.92 | 7.265 | 21.62 | 0.043 |
| Two · step 36 | 10 mm Q12 | 45.83 | 5.003 | 28.07 | 1.930 |
| Two · step 36 | 5 mm Q6 | 52.08 | 7.389 | 35.42 | 0.403 |

Peak direct finger load on the lower sheet is 0.000000 N.
Maximum lower center drift is 0.0041 mm. Minimum opening
after release across dense trials is 102.001 mm.

## Where the grip moved

Track three populations for 128 frames from 2.08 s.
Nodes are upper vertices initially near either finger.
Sites use the same distance test on a 2.5 mm material
grid on both meshes. Both measure displacement relative
to the midpoint. Loaded uses each finger frame separately,
tracking locations that exceed 0.1 mN normal reaction at
least once from 2.06 to 2.10 s. Values are the maximum
across frames of the 90th percentile displacement. These
are distinct diagnostics. The node gate stays in force.

| Start | Grid | Nodes (mm) | Sites (mm) | Left / right tags | Loaded left / right (mm) |
|---|---|---:|---:|---:|---:|
| One · step 36 | 10 mm Q12 | 0.240 | 0.562 | 329 / 329 | 0.296 / 0.296 |
| One · step 36 | 5 mm Q6 | 8.788 | 9.258 | 417 / 417 | 0.258 / 0.258 |
| One · step 22 | 10 mm Q12 | 0.244 | 1.228 | 311 / 311 | 0.440 / 0.440 |
| One · step 22 | 5 mm Q6 | 7.845 | 7.408 | 335 / 335 | 0.887 / 0.887 |
| Two · full 36 | 10 mm Q12 | 0.108 | 1.636 | 633 / 633 | 0.490 / 0.490 |
| Two · full 36 | 5 mm Q6 | 5.543 | 5.521 | 1028 / 1032 | 0.475 / 0.493 |
| Two · step 36 | 10 mm Q12 | 0.219 | 8.164 | 384 / 384 | 0.244 / 0.244 |
| Two · step 36 | 5 mm Q6 | 7.063 | 7.173 | 590 / 590 | 2.142 / 2.159 |

Count tags at equal rest coordinates on the original
flat piece. Never round a sparse location to a different
neighbor. The common lattice for two pressures uses the
least common multiple of their integer strides. For shared
points only, compute each point’s largest displacement
during the hold, then the 90th percentile across points.

| Start | Left common / union | Right common / union | Shared left change (mm) | Failed agreement checks |
|---|---:|---:|---:|---|
| One · step 36 | 103 / 643 | 103 / 643 | -0.069 | height / drift / closing / spring |
| One · step 22 | 291 / 355 | 291 / 355 | -0.184 | drift / vertical |
| Two · full 36 | 506 / 1155 | 506 / 1159 | -0.402 | drift / lower lift / closing / vertical / spring |
| Two · step 36 | 77 / 897 | 77 / 897 | -0.087 | height / mass / drift / closing / spring |

For the two-piece step on the coarse grid, nodes give
0.219 mm but nearby sites give 8.164 mm. On the finer grid
those measures are 7.063 and 7.173 mm. Agreement on the
surviving tags omits most of the load-bearing population.
The force threshold is fixed per site. Smaller tributary
areas therefore make the pressure threshold stricter.
Bounds use the largest and smallest tributary areas over
the entire sheet. They include boundary points.

## Numerical cost and comparisons

Mean step rates and process memory for original Q2 and Q4
come from the 12 [previous Middle A starts](midcloth.md).
They span another source revision and different competing
work. The repeat controls are excluded from timing means.
Only the last two rows share the new solver build.

| Grid | Sites per layer | Effective cutoff (Pa) | Steps/s | Mean run (s) | Peak process (MiB) |
|---|---:|---:|---:|---:|---:|
| 10 mm Q2 | 1,813 | 3–12 | 10,444 | 55.3 | 296.0 |
| 10 mm Q4 | 7,081 | 12–48 | 10,361 | 56.1 | 328.0 |
| 5 mm Q2 | 7,081 | 12–48 | 7,014 | 80.8 | 328.0 |
| 10 mm Q12 | 62,713 | 108–432 | 8,732 | 67.3 | 328.0 |
| 5 mm Q6 | 62,713 | 108–432 | 6,379 | 89.5 | 328.0 |

Use the unchanged [F36d numeric limits](mesh.md).
A passing contrast allows small changes in load and
displacement. It does not require identical measurements.

| Before → after | Same code | Both pass | Agree | Largest node drift change (mm) |
|---|---|---:|---:|---:|
| 10 mm Q2 → 10 mm Q12 | No | 4/4 | 0/4 | 8.654 |
| 10 mm Q4 → 10 mm Q12 | No | 4/4 | 1/4 | 10.018 |
| 5 mm Q2 → 5 mm Q6 | No | 4/4 | 3/4 | 2.270 |
| 10 mm Q12 → 5 mm Q6 | Yes | 4/4 | 0/4 | 8.548 |

Keep this grip unqualified. Recheck on a common revision
and retain a comparison with the same pressure threshold
on corresponding material sites. Separate a change in the
selected region from movement during the hold.

[All starts](densepick.csv) · [differences](densepairs.csv) ·
[material coordinates](densesites.csv) · `python -m scripts.dense_report`.

## Device measurements

10 CUDA trials on NVIDIA GeForce RTX 4070 Laptop GPU, each with device-resident
states, nonzero compute-process allocation and CUDA event timing.
Across 7,649 readings the device averaged 96.7% utilization.
Maxima were 100%, 69 °C, 49.6 W and 328 MiB for the process.
The whole device used up to 969 MiB. Host worker peak was
1632.7 MiB. The driver reported
25 software and 0 hardware thermal samples.
Recorded guard waits totaled 1.8 s.
Process and board peaks are sampled. Utilization includes other clients.
Timing excludes setup and includes synchronization and pacing.
CPU evaluations ran concurrently on this laptop. Rates are
indicative of this workload. [Environment and limits](../accelerated/README.md).

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [densepick](configs/densepick.json) | [1](runs/densepick.0000.jsonl) | 10 | 10 | 0 | 2 |
