# Force and contact metrology

VBD failed all ten F21a proxy screens. On the same assumed modulus
the independent Warp shell passed all 64 numerical checks and 24/64
overall. That includes eight ballistic controls without a physical
material target. Only 16/56 material comparisons passed. Refinements
share the same targets and are not independent experiments.

![Extension, tilt and drape](figures/coupons.svg)

[All settings and outputs](coupons.csv) · [Methods](../paper/experiments.md) ·
[Reference, attribution and download](../accelerated/README.md).
Rebuild with `python -m scripts.material_report`. These static and
sliding controls are separate from [motion prediction](markers.md).

## How much does the boundary condition matter?

Each end sees 4.903325 N under a smooth ramp. Whole-edge and
40 mm clamps bracket missing fixture dimensions. Bias uses opposing
40 mm corners. The nominal A3 sheet is 297 × 420 mm. The targets come
from the published stiff cotton. No robot or household measurements.

| Direction | Width | Target % | VBD % | VBD speed p95 m/s | Shell range % | Shell worst p95 m/s |
|---|---|---:|---:|---:|---:|---:|
| short | full | 0.8 | 0.961 | 0.83150 | 0.649–0.649 | 0.00002 |
| short | 40 mm | 0.8 | 3.140 | 0.04249 | 2.586–2.749 | 0.00002 |
| long | full | 0.6 | 1.752 | 0.21263 | 0.917–0.917 | 0.00002 |
| long | 40 mm | 0.6 | 2.811 | 0.05539 | 2.119–2.232 | 0.00002 |
| bias | 40 mm | 1.0 | 3.367 | 0.09060 | 2.058–2.132 | 0.00598 |

The VBD short extension looks close but the specimen was moving.
The cause of the residual motion is unresolved. The independent solver
matched the full-width F/(Ew) values at both resolutions, both rates
per resolution and both bending settings. Its worst centroid movement
under balanced forces was below 0.0003 mm. Its largest 100 ms free-fall
error was 0.021 mm. Both full-width predictions satisfy numerical
theory at 1,800 N/m. Only the short one satisfies the physical strain gate.
The long and bias extensions are too large. A clamp width change alone
more than doubled short extension. Measure the actual clamp widths
before interpreting effective moduli as material properties.

## Incline and drape

The measured paper value of 0.68 is an input to one control. The 0.55
row tests a transferred estimate. The onset uses the first sustained
20 mm/s during a 45° ramp in 3 s. The analytic dry-friction trajectory
integrates the excess acceleration after loss of static equilibrium.
The same detector reports 0.5932 and 0.7245 respectively, reflecting
the time to reach threshold. The shell reproduced these values and stayed
within 0.074 mm of the predicted trajectory. VBD onset was 0.7947 and
0.9716. Neither value is a measurement of fingertip friction.

The three disk areas were 20.0%, 33.3% and 55.5% of the sheet.
VBD free-area ratios were 0.681, 0.554 and 0.804 against 0.437. Only
the largest plate had final p95 speed under 50 mm/s. Changing projection
pitch by a factor of two altered the ratios by at most 0.003. The
experimental disk, marker mass and clamp dimensions are unresolved.
F23a does not include drape or moving hands.

## Independent integration

The shell uses constant-strain triangles, separate material directions,
length changes, a dot-product shear strain, and signed dihedral springs
scaled by edge length divided by mean opposite altitude. The springs
recover the constant-curvature strip energy apart from the free end
half-cells. Elastic gradients, resultant force and torque are checked
in the isolated CPU tests. Symplectic Euler updates velocity before
double-precision position. Internal loads and velocities are float32.
A distributed shear spring stores slip under the friction bound. The
normal and shear terms include damping. No vertex is pinned in F23a.

## CPU and GPU

| Control | CPU seconds | CUDA seconds | Ratio | CPU steps/s | CUDA steps/s | Maximum metric change |
|---|---:|---:|---:|---:|---:|---:|
| gravity | 0.536 | 0.062 | 8.6× | 4,480 | 38,628 | ballistic_mm 0.000000 |
| pull | 7.946 | 0.545 | 14.6× | 4,530 | 66,008 | strain_mean 0.000000 |
| tilt | 13.946 | 0.949 | 14.7× | 5,163 | 75,893 | travel_error_mm 0.000080 |

Each matched run used 425 nodes and 24 kHz. CPU worker peak was 303.8 MiB. Each ratio is
a single timed pair, excluding JIT and graph creation. The control
difference is measured on the displayed metric at stored precision.
The following device totals include F21a and F23a GPU runs.

## Device measurements

74 CUDA trials on NVIDIA GeForce RTX 4070 Laptop GPU, each with device-resident
states, nonzero compute-process allocation and CUDA event timing.
Across 1,181 readings the device averaged 91.2% utilization.
Maxima were 100%, 63 °C, 36.5 W and 824 MiB for the process.
The whole device used up to 1446 MiB. Host worker peak was
1145.3 MiB. The driver reported
38 software and 0 hardware thermal samples.
Recorded guard waits totaled 0.8 s.
Process and board peaks are sampled. Utilization includes other clients.
Timing excludes setup and includes synchronization and pacing.
CPU evaluations ran concurrently on this laptop. Rates are
indicative of this workload. [Environment and limits](../accelerated/README.md).

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [fabriclab](configs/fabriclab.json) | [1](runs/fabriclab.0000.jsonl) | 10 | 0 | 0 | 0 |
| [shellcpu](configs/shellcpu.json) | [1](runs/shellcpu.0000.jsonl) | 3 | 3 | 0 | 0 |
| [shellgrid](configs/shellgrid.json) | [1](runs/shellgrid.0000.jsonl) | 64 | 24 | 0 | 0 |
