# F36l · spring transfer to the longer cloth hand

![Pickup, loaded sites and power](figures/midcloth.svg)

The Middle spring clears all fourteen individual checks. The
original Staged spring clears eleven of twelve on the same arm.
None of the twelve Middle grid pairs meets the complete numerical
agreement test. Keep the positive results as guided pickup trials.
They cannot establish reliable separation or a hardware advantage.

The [stop check](seat.md) passed 48/48 for Middle on CUDA.
Here the shaft drives both slides on an unbroken, flat, dry surface.
Every shot uses the M1 motor, 96 kHz and the same four original
starts. Prior uses 109 g slides and local updates. Staged A
changes to 116.33 g slides, 155 mm reach and the shared link.
Middle A changes the spring and its matching inverse. Middle B
delays the jaw read by 250 µs on the 10 mm Q4 case only. Both
slots apply at 750 µs and log 5,600 transactions. No opening,
timing, aperture, force or slip gate was relaxed.

## Changing one setting and checking numerical agreement

Each numerical comparison reuses the [F36d limits](mesh.md).
Grid comparisons include pressure sampling alone, mesh alone
and refinement with a simultaneous sampling change. Agreement
is a diagnostic for the other contrasts, where behavior may
change intentionally. All failures remain in both groups.

| Comparison | Same events | All differences in band | Both pass and agree |
|---|---:|---:|---:|
| Prior across grids | 10/12 | 0/12 | 0/12 |
| Staged A across grids | 10/12 | 0/12 | 0/12 |
| Middle A across grids | 12/12 | 0/12 | 0/12 |
| Reach and clock | 12/12 | 12/12 | 11/12 |
| Spring | 11/12 | 4/12 | 4/12 |
| Slot | 4/4 | 4/4 | 4/4 |

## Middle A, all four starts

| Start | Grid | Near (mm) | Loaded L / R (mm) | Hold L / R (N) | Mass raised (%) | Lower rise (mm) | Spring (N) |
|---|---|---:|---:|---:|---:|---:|---:|
| One · step 36 | 10 mm Q2 | 8.894 | 4.233 / 4.127 | 5.326 / 5.337 | 47.38 | — | 5.75 |
| One · step 36 | 10 mm Q4 | 0.203 | 0.223 / 0.223 | 4.565 / 4.565 | 45.83 | — | 5.01 |
| One · step 36 | 5 mm Q2 | 7.596 | 1.575 / 1.575 | 6.613 / 6.613 | 52.08 | — | 7.07 |
| One · step 22 | 10 mm Q2 | 0.136 | 0.131 / 0.132 | 3.476 / 3.476 | 45.83 | — | 4.20 |
| One · step 22 | 10 mm Q4 | 0.201 | 0.231 / 0.231 | 3.577 / 3.577 | 45.83 | — | 4.19 |
| One · step 22 | 5 mm Q2 | 6.297 | 0.866 / 0.868 | 3.566 / 3.569 | 47.92 | — | 4.76 |
| Two · full 36 | 10 mm Q2 | 0.055 | 0.057 / 0.057 | 5.738 / 5.737 | 45.83 | 2.421 | 6.88 |
| Two · full 36 | 10 mm Q4 | 0.085 | 0.136 / 0.136 | 3.700 / 3.700 | 45.83 | 2.746 | 4.63 |
| Two · full 36 | 5 mm Q2 | 7.814 | 0.057 / 0.057 | 7.496 / 7.496 | 47.92 | 0.122 | 7.85 |
| Two · step 36 | 10 mm Q2 | 0.473 | 0.573 / 0.573 | 6.294 / 6.294 | 54.17 | 2.648 | 6.79 |
| Two · step 36 | 10 mm Q4 | 10.237 | 0.151 / 0.151 | 5.788 / 5.786 | 46.60 | 1.651 | 6.19 |
| Two · step 36 | 5 mm Q2 | 7.682 | 0.383 / 0.384 | 7.369 / 7.369 | 56.25 | 1.059 | 7.79 |

One or two denotes layers. Step has a 14 mm cutback. Full
is the broad face. Numbers after the face are opening in mm.
Near is the original patch drift gate. Loaded follows initially
loaded material relative to that pad in [reference coordinates](sites.md).
Both are the largest simultaneous p90 excursion in the lift window.

Cases 4 and 5 share the coarse two-layer full-face start.
Staged A has no acquired patch, no sustained contact and zero
raised mass. Middle A acquires it. Across all the Middle two-layer
tests the lower piece rises by at most 2.754 mm
and moves 0.036 mm at its center. No finger
force is recorded on that piece. There are only two flat layers.
Pile separation and selection of a particular garment remain open.

The stepped two-layer setting changes from 0.473 to 10.237 mm
near-patch drift with denser sampling on the same mesh. At Q4
the initially loaded left material moves only 0.151 mm in the
pad frame. Even the identity of those loaded points changes.
The coarser and denser rules load 20 and 18 left-side points
on their common 5 mm lattice, with **no overlap**. The contact
comparison has missing support. Do not report this as zero slip.
Keep the original 2 mm comparison and 12 mm trial limits.

Next separate the pressure quadrature from the mesh pattern
and check the central ridge under diagonal shifts. Retain the
old [materials and bending limitations](cotton.md) and both motors.
No claim of arm tracking or wet grip transfer follows from these lifts.

[40 rows](midcloth.csv), [64 comparisons](midcloth_pairs.csv) and
[192 matched sets](midcloth_sites.csv) include the twelve prior
observations and all 28 new attempts. Reproduce with
`python -m scripts.midcloth_report`.

## Device measurements

28 CUDA trials on NVIDIA GeForce RTX 4070 Laptop GPU, each with device-resident
states, nonzero compute-process allocation and CUDA event timing.
Across 17,485 readings the device averaged 95.8% utilization.
Maxima were 100%, 71 °C, 48.6 W and 328 MiB for the process.
The whole device used up to 969 MiB. Host worker peak was
1642.8 MiB. The driver reported
81 software and 0 hardware thermal samples.
Recorded guard waits totaled 4.3 s.
Process and board peaks are sampled. Utilization includes other clients.
Timing excludes setup and includes synchronization and pacing.
CPU evaluations ran concurrently on this laptop. Rates are
indicative of this workload. [Environment and limits](../accelerated/README.md).

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [midcloth](configs/midcloth.json) | [1](runs/midcloth.0000.jsonl) | 28 | 27 | 0 | 0 |
| [patchcloth](configs/patchcloth.json) | [1](runs/patchcloth.0000.jsonl) | 12 | 11 | 0 | 0 |
