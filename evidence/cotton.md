# Cotton ground truth and shell resolution

![Cotton marker transfer and material sensitivity](figures/cotton.svg)

**3/15 passed.** The model beat translation and yaw of the initial
shape on 12/15 new movements. No movement put every free point
within 3 mm. This is a fabric model check using controlled driving
points. No robot hand, grasp geometry or household test is involved.

## Reference

Franco Coltraro, Júlia Borràs, Maria Alberich-Carramiñana and
Carme Torras, [tracking cloth deformation](https://fcoltraro.github.io/projects/dataset/),
[measurement archive](https://doi.org/10.5281/zenodo.14644526),
[CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/).
The [local setup](../accelerated/README.md) verifies the unmodified
archive. We report aggregate simulation errors after reordering
coordinates and measuring distances on the authors’ cotton samples.
Source tracks stay local. Only the first slow A3 hanger prefix
selected the parameters in this study. Three test motions also
appeared in the prior [Newton VBD comparison](markers.md).
These are transfers to other movements of measured specimens,
with no blind sample of garment properties.

## F23d · the clamp matters

The axes use the full-edge 4.903325 N readings to set the two
moduli to 1459.323 and 2751.585 N/m. The measured strains for
the short, long and bias pulls are 0.8%, 0.6% and 1.0%. The
full-edge comparisons are identification checks. The 40 mm
edge loading is an alternative interpretation of the test.
The ±0.2 percentage point band is fixed. All 40 integrations
passed the numerical checks. See the [prior coupon method](coupons.md)
and [40 outputs](biaspull.csv). The table gives predicted strain,
in percent, at each grid and shear rigidity.

| Grid | Shear N/m | Short full | Long full | Short 40 | Long 40 | Bias 40 |
|---|---:|---:|---:|---:|---:|---:|
| 17x25 | 100 | 0.800 | 0.600 | 4.348 | 2.295 | 5.825 |
| 17x25 | 400 | 0.800 | 0.600 | 3.263 | 1.737 | 2.397 |
| 17x25 | 800 | 0.800 | 0.600 | 2.877 | 1.539 | 1.687 |
| 17x25 | 1600 | 0.800 | 0.600 | 2.610 | 1.403 | 1.290 |
| 33x49 | 100 | 0.800 | 0.600 | 4.612 | 2.444 | 5.948 |
| 33x49 | 400 | 0.800 | 0.600 | 3.462 | 1.835 | 2.472 |
| 33x49 | 800 | 0.800 | 0.600 | 3.064 | 1.624 | 1.749 |
| 33x49 | 1600 | 0.800 | 0.600 | 2.793 | 1.480 | 1.344 |

Full-edge checks passed 16/16.
Localized pulls passed 0/24.
A full-edge fit cannot resolve grip width, clamp geometry or
bias behavior. The smallest bias error remains outside the
band. Measure the actual clamped width and extension between
fiducials before selecting an orthotropic material.

## F26a · independent shell

Drive only the measured two upper markers at 120 Hz with
linear interpolation. Start with a bilinear interpolation of
the original marker field, gravity, self-contact and elastic
triangles. Only free points enter the placement error. After
0.5 s, require free RMS ≤15 mm, 95th percentile ≤30 mm,
free RMS below rigid motion and ≤0.1 mm at the two driven
corners. The first search reserve was 2.5 mm. The maximum
displacement before refit reached 1.831 mm, which exceeds
half the reserve. Retain the invalid pair. Use the wider
4.5 mm search with five integration steps between updates.

| Search mm | Backend | Steps/s | Sim s/s | Setup s | Timed s | Host MiB | RMS mm |
|---|---|---:|---:|---:|---:|---:|---:|
| 2.5 | cpu | 1465 | 0.061 | 8.19 | 81.923 | 311.1 | 16.239 |
| 2.5 | cuda:0 | 23442 | 0.977 | 10.81 | 5.119 | 527.2 | 16.090 |
| 4.5 | cpu | 601 | 0.025 | 9.49 | 199.788 | 311.2 | 16.239 |
| 4.5 | cuda:0 | 23354 | 0.973 | 1.40 | 5.138 | 384.9 | 16.083 |

The adequate search ran 38.9 times as many steps per second
on CUDA in the single paired example. Host and board activity
vary. This is no general speed ratio. Floating-point force
accumulation and trajectory differences leave 0.155 mm
between free RMS readings. Both miss the same gates.

Among 24 combinations on the first 5 s, 8 were numerically
usable and 2/24 passed. Every directional fit and the
stiffest isotropic bend stopped. The original solver flag
combines a speed guard and invalid arithmetic. The first saved
observation for each stop is at 0.05 s. Distinguish these
causes on new runs. Do not rank any stop as a successful fit.

The selected configuration is hangwide-0003-4f6c8233. Its RMS was
14.099 mm compared with 14.329 mm for rigid motion.
It uses 1800 N/m, a 0.04 mN m hinge parameter, 1 N s/m³
linear normal drag and no quadratic drag. The runner-up
uses a 0.16 mN m hinge parameter. The ordinary grasp tests
use a different air model. No calibration transfers silently.

| Fit | Grid | kHz | Diagonal | Self | RMS mm | Tail mm | Event |
|---|---|---:|---|---|---:|---:|---|
| 3 | 17x25 | 24 | alternate | on | 14.099 | 28.643 | pass |
| 7 | 17x25 | 24 | alternate | on | 14.187 | 28.928 | pass |
| 3 | 17x25 | 48 | alternate | on | 14.195 | 28.233 | pass |
| 3 | 33x49 | 48 | alternate | on | — | — | solver clock |
| 7 | 17x25 | 48 | alternate | on | 14.182 | 28.512 | pass |
| 7 | 33x49 | 48 | alternate | on | — | — | solver clock |
| 3 | 65x97 | 96 | alternate | on | 14.259 | 27.388 | pass |
| 3 | 33x49 | 48 | forward | on | — | — | solver clock |
| 3 | 17x25 | 24 | alternate | off | 14.221 | 28.543 | pass |

Both fixed-grid time refinements meet the 3 mm RMS and
5 mm tail change limits. The 33 × 49 runs stopped.
A completed 65 × 97 test cannot establish convergence over
this gap. It reached 0.0335 N in vertex to face contact.
Omitting self-collision at 17 × 25 changed free RMS by 0.122 mm
even though no comparable contact force was recorded on that
grid. Floating-point replay variation needs its own test.

## F26b · transfer to other movements

A3 uses 283 × 412.5 mm, 17 × 25 vertices and ten free
markers. A2 uses 408 × 551 mm, 25 × 33 and eighteen free
markers. All run at 24 kHz. Prefixes and material parameters
were frozen before scoring the fifteen tests. The A2 slow
hand twist uses frame zero through frame 1381. Missing readings
after this omit 682 intervals. No values are imputed.

| Size, movement, driver | Scored frames | Rigid mm | RMS mm | Tail mm | Within 3 mm | Miss |
|---|---:|---:|---:|---:|---:|---|
| A3 shake fast hanger | 1811 | 51.06 | 32.57 | 75.62 | 7.42% | rmse tail |
| A3 twist fast hanger | 1821 | 26.96 | 15.39 | 30.96 | 8.61% | rmse tail |
| A3 twist slow hanger | 1760 | 11.08 | 12.61 | 26.92 | 13.64% | rigid_better |
| A3 shake fast hands | 1814 | 48.25 | 29.63 | 68.43 | 9.55% | rmse tail |
| A3 twist fast hands | 1789 | 25.80 | 14.05 | 29.99 | 10.34% | pass |
| A3 twist slow hands | 1848 | 8.98 | 12.44 | 26.75 | 16.62% | rigid_better |
| A3 shake slow hands | 1755 | 13.68 | 14.31 | 31.65 | 9.06% | rigid_better tail |
| A2 shake fast hanger | 1720 | 83.89 | 48.52 | 108.80 | 1.53% | rmse tail |
| A2 twist fast hanger | 1869 | 34.17 | 19.91 | 40.91 | 1.65% | rmse tail |
| A2 twist slow hanger | 2469 | 15.01 | 10.12 | 20.21 | 4.08% | pass |
| A2 shake slow hanger | 1802 | 35.18 | 22.77 | 48.07 | 2.40% | rmse tail |
| A2 shake fast hands | 1989 | 72.68 | 42.51 | 97.57 | 1.93% | rmse tail |
| A2 twist fast hands | 2067 | 30.94 | 17.59 | 36.02 | 2.48% | rmse tail |
| A2 twist slow hands | 1322 | 20.42 | 10.46 | 21.28 | 5.51% | pass |
| A2 shake slow hands | 1802 | 26.80 | 18.98 | 37.53 | 2.43% | rmse tail |

Peak instantaneous driver reaction 2.781 N, maximum
norm of the frame average 1.643 N. Linear interpolation
changes commanded velocity at frame knots. Neither figure
estimates the pressure of a robot grip. The driven position
error stayed below 0.000001 mm at stored precision.
Peak vertex-face and edge-edge forces 0.000 and 0.000 N.
These transfers do not exercise strong self-contact.

| A3 hanger | Rigid mm | VBD 1 mm | VBD 2 mm | Shell mm |
|---|---:|---:|---:|---:|
| shake fast | 51.060 | 70.448 | 67.004 | 32.574 |
| twist fast | 26.963 | 28.248 | 26.704 | 15.393 |
| twist slow | 11.085 | 17.040 | 16.319 | 12.608 |

All three common RMS errors decrease from both earlier
models. None qualifies. The solvers use different meshes,
contact models, fitted parameters and clocks. Compare these
implementations on the matched files only.

[All 49 solver records](cotton.csv) · [Three matched starts](cotton_pairs.csv).
Regenerate from the compact records with `python -m scripts.cotton_report`.
For replays use the licensed local download. The two CPU
controls run in the isolated Warp environment.

## Device measurements

87 CUDA trials on NVIDIA GeForce RTX 4070 Laptop GPU, each with device-resident
states, nonzero compute-process allocation and CUDA event timing.
Across 4,524 readings the device averaged 93.3% utilization.
Maxima were 100%, 67 °C, 56.0 W and 164 MiB for the process.
The whole device used up to 805 MiB. Host worker peak was
528.4 MiB. The driver reported
101 software and 0 hardware thermal samples.
Recorded guard waits totaled 2.0 s.
Process and board peaks are sampled. Utilization includes other clients.
Timing excludes setup and includes synchronization and pacing.
CPU evaluations ran concurrently on this laptop. Rates are
indicative of this workload. [Environment and limits](../accelerated/README.md).


## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [biaspull](configs/biaspull.json) | [1](runs/biaspull.0000.jsonl) | 40 | 16 | 0 | 0 |
| [hangcpu](configs/hangcpu.json) | [1](runs/hangcpu.0000.jsonl) | 1 | 0 | 1 | 0 |
| [hangbase](configs/hangbase.json) | [1](runs/hangbase.0000.jsonl) | 1 | 0 | 1 | 0 |
| [hangproof](configs/hangproof.json) | [1](runs/hangproof.0000.jsonl) | 1 | 0 | 0 | 0 |
| [hangwide](configs/hangwide.json) | [1](runs/hangwide.0000.jsonl) | 24 | 2 | 16 | 0 |
| [hangstep](configs/hangstep.json) | [1](runs/hangstep.0000.jsonl) | 7 | 4 | 3 | 0 |
| [hangtest](configs/hangtest.json) | [1](runs/hangtest.0000.jsonl) | 15 | 3 | 0 | 0 |
| [motioncheck](configs/motioncheck.json) | [1](runs/motioncheck.0000.jsonl) | 6 | 0 | 0 | 0 |
