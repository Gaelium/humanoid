# Did the grip slide or did the cloth change shape?

![Upper material in rest coordinates and shared-site excursions](figures/sites.svg)

## F36g · same commands and forces, new observations

All 12 CUDA repeats reproduce the earlier asset digest, events,
outcome and every earlier metric. Interpolating back to the
original vertices reproduces the drift score within 1 µm.
11/12 meet the original motion gates. These are repeats
of selected controls in [F36d](mesh.md), with guided wrists
and freely driven fingers. The 12 mm single-lift gate and
2 mm comparison tolerance remain unchanged. There is still
no fully converged passing case in that comparison.

## Three distinct motion measures

Case 40 with two loose layers illustrates the problem.
The vertex score changes from 0.53 to 9.96 to 7.67 mm.
At the initially loaded sites the corresponding larger
pad-relative values are 0.65, 0.18, 0.40 mm.
The second setting and the first share only two initially
loaded sites per pad. Their individual excursions can still
differ greatly. Low motion across most of a patch can hide
local departures from the hand. Increasing the number of
samples also changes which material is under compression.

| Case | Grid | Vertex n | Vertex mm | Near n | Near mm | Left n | Right n | Left mm | Right mm | Δ opening mm |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 16 | 10 mm Q2 | 31 | 8.60 | 381 | 6.66 | 13 | 13 | 4.12 | 4.15 | 0.545 |
| 16 | 10 mm Q4 | 5 | 0.17 | 227 | 8.58 | 38 | 38 | 0.25 | 0.25 | 0.356 |
| 16 | 5 mm Q2 | 115 | 7.61 | 483 | 7.92 | 48 | 48 | 3.04 | 3.04 | 0.006 |
| 22 | 10 mm Q2 | 5 | 0.14 | 257 | 7.70 | 18 | 18 | 0.14 | 0.14 | 0.022 |
| 22 | 10 mm Q4 | 5 | 0.16 | 207 | 8.57 | 38 | 38 | 0.26 | 0.26 | 0.367 |
| 22 | 5 mm Q2 | 73 | 6.38 | 307 | 7.96 | 48 | 48 | 0.87 | 0.87 | 0.143 |
| 37 | 10 mm Q2 | 0 | — | 0 | — | 0 | 0 | — | — | 1.957 |
| 37 | 10 mm Q4 | 11 | 0.12 | 391 | 4.63 | 45 | 45 | 0.18 | 0.18 | 0.879 |
| 37 | 5 mm Q2 | 197 | 7.80 | 837 | 8.81 | 86 | 86 | 0.06 | 0.06 | 0.001 |
| 40 | 10 mm Q2 | 21 | 0.53 | 579 | 5.63 | 20 | 20 | 0.65 | 0.65 | 0.108 |
| 40 | 10 mm Q4 | 29 | 9.96 | 357 | 8.18 | 59 | 59 | 0.18 | 0.18 | 0.027 |
| 40 | 5 mm Q2 | 143 | 7.67 | 577 | 7.96 | 94 | 94 | 0.40 | 0.40 | 0.008 |

Vertex and Near use distance from a finger below the shell
radius plus 2 mm at 2.08 s. Near uses the same 2.5 mm resting
lattice on all meshes. Left and Right use first-loaded upper
material in the corresponding moving pad frame. An upper site
is marked if its normal reaction exceeds 0.1 mN at any step
strictly between 2.06 and 2.10 s. The reference instant
falls inside this window. A mark can include brief contact.
Lengths are maxima of simultaneous P90 excursions at 100 Hz
through 3.35 s, relative to the hand midpoint for the first
two sets. Δ opening uses the greatest change in the separation
vector. Dashes indicate an absent patch. Case 37 on the first
grid misses the grip, lift and drift checks.

## Same material locations

8 of 24 left or right comparisons have no shared loaded
location. For example, in case 16 the two pressure orders on
the coarse mesh give disjoint initially loaded sets even
on common quadrature coordinates. Nearby points overlap.
An overlap of zero at discrete sites cannot establish that
the underlying continuous areas are disjoint.

| Case | First | Second | Near J | Left J | Right J | Shared L / R | Left P90 mm | Right P90 mm |
|---|---|---|---:|---:|---:|---|---|---|
| 16 | 10 mm Q2 | 10 mm Q4 | 0.60 | 0.00 | 0.00 | 0 / 0 | — / — | — / — |
| 16 | 10 mm Q2 | 5 mm Q2 | 0.79 | 0.69 | 0.69 | 9 / 9 | 0.31 / 0.10 | 0.31 / 0.10 |
| 16 | 10 mm Q4 | 5 mm Q2 | 0.47 | 0.00 | 0.00 | 0 / 0 | — / — | — / — |
| 22 | 10 mm Q2 | 10 mm Q4 | 0.81 | 0.50 | 0.50 | 9 / 9 | 0.14 / 0.25 | 0.14 / 0.25 |
| 22 | 10 mm Q2 | 5 mm Q2 | 0.84 | 0.50 | 0.50 | 9 / 9 | 0.14 / 0.16 | 0.14 / 0.16 |
| 22 | 10 mm Q4 | 5 mm Q2 | 0.67 | 0.28 | 0.28 | 19 / 19 | 0.20 / 0.21 | 0.20 / 0.21 |
| 37 | 10 mm Q2 | 10 mm Q4 | 0.00 | 0.00 | 0.00 | 0 / 0 | — / — | — / — |
| 37 | 10 mm Q2 | 5 mm Q2 | 0.00 | 0.00 | 0.00 | 0 / 0 | — / — | — / — |
| 37 | 10 mm Q4 | 5 mm Q2 | 0.46 | 0.02 | 0.02 | 2 / 2 | 0.67 / 0.08 | 0.67 / 0.08 |
| 40 | 10 mm Q2 | 10 mm Q4 | 0.51 | 0.05 | 0.05 | 2 / 2 | 0.10 / 4.57 | 0.10 / 4.49 |
| 40 | 10 mm Q2 | 5 mm Q2 | 0.86 | 0.38 | 0.38 | 11 / 11 | 0.64 / 0.16 | 0.64 / 0.16 |
| 40 | 10 mm Q4 | 5 mm Q2 | 0.61 | 0.14 | 0.14 | 19 / 19 | 0.11 / 0.01 | 0.11 / 0.01 |

J is intersection size divided by union size after restricting
both sets to the same eligible lattice. Initial pressure
points are spaced 5 mm in 10 mm Q2 and 2.5 mm otherwise.
The common displacement uses P90 of individual maxima
rounded to µm at each site, before and after refinement.
Two shared locations make this especially sensitive to the
larger value. [All intersections and counts](sites_pairs.csv)
include the nearby points and leave empty unions unscored.

## Load history

Across the 23 passing 96 kHz starts out of 33 in F36d,
the largest load-weighted tangential path was 0.938 mm.
Only 17.6% of the final-window left normal impulse is
on initially loaded sites in case 37 with 10 mm Q4. That
hand meets the original gates even though the material
supporting the load changes. Track load redistribution in
the two-hand experiment and measure the pressure footprint
in a bench pinch before assigning a pad friction value.

Paths integrate instantaneous normal-force weighted
tangential speed over 2.08–3.35 s for pad loads ≥0.05 N.
The capped fraction uses impulse near the Coulomb bound.
The initial-site share uses 3.05–3.35 s. A zero share with
no load carries no evidence about retention. These quantities
cannot replace the original drift score or distinguish shear
in real fabric from motion at its surface.

[All 33 earlier holds by pad](sites_load.csv) · [12 observed holds](sites.csv).
Rebuild the configuration with `python -m scripts.patch_trials`,
run `bash scripts/gpu-run.sh batch patchcloth --workers 1`
and rebuild this report with `python -m scripts.sites_report`.

## Device measurements

12 CUDA trials on NVIDIA GeForce RTX 4070 Laptop GPU, each with device-resident
states, nonzero compute-process allocation and CUDA event timing.
Across 7,524 readings the device averaged 96.3% utilization.
Maxima were 100%, 68 °C, 46.9 W and 360 MiB for the process.
The whole device used up to 1001 MiB. Host worker peak was
1641.7 MiB. The driver reported
30 software and 0 hardware thermal samples.
Recorded guard waits totaled 1.8 s.
Process and board peaks are sampled. Utilization includes other clients.
Timing excludes setup and includes synchronization and pacing.
CPU evaluations ran concurrently on this laptop. Rates are
indicative of this workload. [Environment and limits](../accelerated/README.md).

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [rackmesh](configs/rackmesh.json) | [1](runs/rackmesh.0000.jsonl) | 33 | 23 | 0 | 5 |
| [patchcloth](configs/patchcloth.json) | [1](runs/patchcloth.0000.jsonl) | 12 | 11 | 0 | 0 |
