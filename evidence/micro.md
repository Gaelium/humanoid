# G3a · Refinement at the hand

The six guided attempts passed the acquisition, hold and release checks. The three motion measures met the registered local agreement rule in each pair. Peak jaw force changed by more than 10% in both edge mesh comparisons. Do not size the drive or choose an end radius from this result.

![Paired changes](figures/micro.svg)

These are two distinct idealized starts. A single strip of material at the edge and two initially aligned layers at the center share a 4 mm background, fixed table and the same finite gripper model. The hand has prescribed guides with compliant, driven contact. The mobile robot, clutter, tubular clothing and actual textiles remain separate tests.

[All metrics and device samples summarized by run](micro.csv). Vertex and face counts are per layer. Area is the raised mass fraction for uniform areal density. Held height is the lowest maximum height during the scored hold. 1 mm is a local material spacing, not a full uniform grid.

| Run | Layers | mm | kHz | Vertices | Faces | Lift, mm | Raised, % | Drift, mm | Jaw peak, N | Steps/s | Wall, s |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| micropick-0000-8d82162b | 1 | 4 | 240 | 2806 | 5400 | 74.486 | 29.17 | 4.316 | 4.467 | 12,718 | 105.68 |
| micropick-0001-2c61aa85 | 1 | 2 | 240 | 3508 | 6783 | 74.925 | 29.69 | 6.319 | 5.104 | 8,432 | 159.39 |
| micropick-0005-a7f1a243 | 1 | 2 | 768 | 3508 | 6783 | 74.925 | 29.69 | 6.319 | 5.104 | 6,811 | 631.41 |
| micropick-0004-30866929 | 1 | 1 | 768 | 6332 | 12387 | 74.979 | 29.17 | 6.029 | 4.531 | 2,556 | 1682.49 |
| micropick-0002-f6e831c6 | 2 | 4 | 240 | 2806 | 5400 | 85.401 | 51.67 | 9.368 | 7.947 | 7,224 | 186.04 |
| micropick-0003-be031317 | 2 | 2 | 240 | 4189 | 8166 | 87.525 | 55.00 | 8.494 | 8.763 | 4,170 | 322.27 |

## Matched changes

Each line changes one parameter. Report signed differences, second minus first. Require matching decisions and no more than 5 mm in held height or patch drift and 5 percentage points of raised area. Inspect ridge height just before lift. The load percentages use the first condition as the denominator.

| Pair | Lift, mm | Raised, pp | Drift, mm | Ridge, mm | Peak force, % | Motion rule |
|---|---:|---:|---:|---:|---:|---|
| Edge 4 → 2 mm | +0.4391 | +0.518 | +2.0023 | -0.2395 | +14.277 | met |
| Center 4 → 2 mm | +2.1235 | +3.333 | -0.8742 | +1.3018 | +10.265 | met |
| Edge 240 → 768 kHz | +0.0001 | +0.000 | -0.0001 | -0.0001 | -0.005 | met |
| Edge 2 → 1 mm | +0.0538 | -0.518 | -0.2896 | -0.1351 | -11.228 | met |

The 2 mm edge clock pair uses exactly the same rest mesh. Matching the finer clock, the edge comparison reached 74.979 vs 74.925 mm with 6.029 vs 6.319 mm of drift (1 and 2 mm). Contact load on each side and the pre-lift ridge already differ before the transport. At the center the lower sheet rose 1.456 vs 0.608 mm at 4 and 2 mm. Neither case recorded lower contact during hold. This gives two scales at the center. Wrinkle spectrum, fold shape, point stresses and multilayer acquisition from a real pile remain unvalidated.

Use the [material comparison](cotton.md), [earlier convergence failures](mesh.md) and [unpowered comparison](../hardware/surface.md) when interpreting this result. The 1,800 N/m stretching and 40 µN m bending terms are isotropic assumptions. This is static refinement with shared vertices. It does not adapt during a fold.

## Device measurements

6 CUDA trials on NVIDIA GeForce RTX 4070 Laptop GPU, each with device-resident
states, nonzero compute-process allocation and CUDA event timing.
Across 30,443 readings the device averaged 84.7% utilization.
Maxima were 100%, 72 °C, 55.4 W and 776 MiB for the process.
The whole device used up to 1725 MiB. Host worker peak was
1638.3 MiB. The driver reported
3778 software and 0 hardware thermal samples.
Recorded guard waits totaled 468.4 s.
Process and board peaks are sampled. Utilization includes other clients.
Timing excludes setup and includes synchronization and pacing.
CPU evaluations ran concurrently on this laptop. Rates are
indicative of this workload. [Environment and limits](../accelerated/README.md).


Timing includes any pacing and other work on the laptop. Repeated starts after host interruptions retained the earlier rows. Reproduce the report with `python -m scripts.micro_report`. The 1 mm replay is `bash scripts/gpu-run.sh replay micropick-0004-30866929`.

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [micropick](configs/micropick.json) | [1](runs/micropick.0000.jsonl) | 6 | 6 | 0 | 2 |
