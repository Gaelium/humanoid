# Withdrawing as the fingers open

A backward palm motion improved one coarse-mesh fold. Refinement
changed pickup itself. Neither contact shape cleared the required
numerical checks. These are development simulations on a bare level
plane with an initially flat sheet and accurate state. No attachment,
slot, panel, prepared edge or programmed cloth motion. The wrist
requests pass a kinematic check. The rig has individual guides and
a lightweight opening drive. The [motor study](pendulum.md) rules
out transferring these results directly to the selected motor.

![Edge separation and sensitivity of mismatch](figures/placement.svg)

## F24c · position while releasing

Compare bareplace 6 and 8. Moving the hand 18 mm backward as
the fingers opened reduced median mismatch from 41.2 to 5.6 mm.
Both exceeded 40 mm/s by 2.09 mm/s for 5.125 ms per pair
during the earlier pickup, peaking at 1.3938 s. The move could
improve release geometry while leaving acquisition unchanged.
Of 22 settings, seven passed the basic screen. Six of those
also passed the tighter limits. All six used the locked cylinder.

Every input, timing and flag appears in the [per-attempt data](placement.csv).
A positive value for short means placing the lifted edge short
of the far end. Back is commanded withdrawal during release.
The first case of each shape had no added reflected mass.
The next ten per shape added 40 g per side.

| Case | Tip | Damping N s/m | Gap mm | Short mm | Height mm | Back mm | Peak mm/s | Drift mm | Fold mm | First flag |
|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| 0 | round | 31 | 14 | 24 | 18 | 0 | 54.97 | 0.07 | 32.4 | jaw_speed |
| 1 | round | 31 | 14 | 24 | 18 | 0 | 53.39 | 0.07 | 32.6 | jaw_speed |
| 2 | round | 58 | 14 | 24 | 18 | 0 | 42.09 | 0.07 | 32.1 | jaw_speed |
| 3 | round | 58 | 14 | 12 | 18 | 0 | 42.09 | 0.07 | 44.2 | jaw_speed |
| 4 | round | 58 | 14 | -0 | 18 | 0 | 42.09 | 0.07 | 59.9 | jaw_speed |
| 5 | round | 58 | 48 | 24 | 18 | 0 | 42.09 | 0.07 | 23.1 | jaw_speed |
| 6 | round | 58 | 48 | 12 | 18 | 0 | 42.09 | 0.07 | 41.2 | jaw_speed |
| 7 | round | 58 | 48 | -0 | 18 | 0 | 42.09 | 0.07 | 56.4 | jaw_speed |
| 8 | round | 58 | 48 | 12 | 18 | 18 | 42.09 | 0.07 | 5.6 | jaw_speed |
| 9 | round | 58 | 48 | 12 | 9 | 0 | 42.09 | 0.07 | 10.0 | jaw_speed |
| 10 | round | 58 | 48 | 12 | 9 | 18 | 42.09 | 0.07 | 13.4 | jaw_speed |
| 11 | fixed | 31 | 14 | 24 | 18 | 0 | 44.22 | 11.98 | 18.1 | jaw_speed |
| 12 | fixed | 31 | 14 | 24 | 18 | 0 | 43.60 | 12.01 | 17.8 | jaw_speed |
| 13 | fixed | 58 | 14 | 24 | 18 | 0 | 37.01 | 11.99 | 18.1 | incomplete |
| 14 | fixed | 58 | 14 | 12 | 18 | 0 | 37.01 | 11.99 | 3.0 | tight |
| 15 | fixed | 58 | 14 | -0 | 18 | 0 | 37.01 | 11.98 | 53.8 | alignment |
| 16 | fixed | 58 | 48 | 24 | 18 | 0 | 37.01 | 11.99 | 8.8 | tight |
| 17 | fixed | 58 | 48 | 12 | 18 | 0 | 37.01 | 11.99 | 5.9 | tight |
| 18 | fixed | 58 | 48 | -0 | 18 | 0 | 37.01 | 11.99 | 35.9 | basic |
| 19 | fixed | 58 | 48 | 12 | 18 | 18 | 37.01 | 11.99 | 5.0 | tight |
| 20 | fixed | 58 | 48 | 12 | 9 | 0 | 37.01 | 11.98 | 9.1 | tight |
| 21 | fixed | 58 | 48 | 12 | 9 | 18 | 37.01 | 11.99 | 10.2 | tight |

## F24d · higher damping behind the wide contact

All three nominal settings met the tighter screen. Perturbations
at 88 N s/m show how little this establishes. None of seven also
met the tighter criteria. Holding the mesh fixed and changing
only the intended position by 2.5 mm could lose the grasp. The
larger sheet failed at the original grip geometry.

| Change or damping N s/m | Peak mm/s | Dwell % | Fold mm | p90 mm | Stationary mm | First flag |
|---|---:|---:|---:|---:|---:|---|
| 72 | 38.63 | 100.0 | 5.32 | 5.52 | 3.31 | tight |
| 88 | 36.30 | 100.0 | 4.76 | 5.08 | 3.33 | tight |
| 110 | 36.29 | 100.0 | 5.61 | 6.00 | 3.36 | tight |
| Inset −1.5 mm | 36.30 | 100.0 | 15.65 | 18.48 | 5.30 | basic |
| Inset +3.5 mm | 36.29 | 0.0 | 130.00 | 220.00 | 6.57 | dwell |
| Layer μ .18 | 36.29 | 100.0 | 130.00 | 220.00 | 1.58 | alignment |
| Layer μ .60 | 36.35 | 100.0 | 47.89 | 48.06 | 3.10 | alignment |
| Table μ .18 | 36.30 | 100.0 | 2.94 | 5.97 | 18.82 | basic |
| Table μ .60 | 37.11 | 100.0 | 34.85 | 35.28 | 4.93 | basic |
| Larger sheet | 36.29 | 100.0 | 74.13 | 74.31 | 6.36 | alignment |

## F24e · refinement rejects both candidates

Both reference controls ran on a 10 mm mesh at 48 kHz, with
pressure sampled at 5 mm. The first two rows below change only
time step. Order 4 adds pressure samples at 2.5 mm without
moving material nodes. A 5 mm mesh at order 1 provides the same
nominal pressure pitch as the original at twice the resolution
in each material direction. Order 2 on that mesh again uses a
2.5 mm pressure pitch. Forward and reverse diagonals preserve
the coarser mesh with order 2. All twelve use 96 kHz. Eight
passed the basic gates, three also met the accuracy and speed
limits. Compare each with its own original control. Last column
includes any change over 3 mm in median or far-half drift,
5 mm in p90, 2 percentage points in coverage or 20% in peak
drive effort. Gates include 15/30/15 mm and 40 mm/s.

| Case | Tip | Pitch mm | Order | Diagonal | Fold mm | p90 mm | Drift mm | Peak N | Steps/s | MiB | First flag | Outside tolerance |
|---:|---|---:|---:|---|---:|---:|---:|---:|---:|---:|---|---|
| 0 | fixed | 10 | 2 | alternate | 2.92 | 3.38 | 9.09 | 4.82 | 10896 | 294 | tight | none |
| 1 | round | 10 | 2 | alternate | 7.77 | 10.22 | 3.20 | 6.69 | 12370 | 462 | tight | none |
| 2 | fixed | 10 | 4 | alternate | 0.43 | 3.05 | 9.56 | 4.57 | 10638 | 630 | slide | gates |
| 3 | round | 10 | 4 | alternate | 130.00 | 220.00 | 9.36 | 2.50 | 16270 | 798 | dwell | median, p90, far, area, force, gates |
| 4 | fixed | 5 | 1 | alternate | 37.66 | 37.97 | 7.54 | 5.53 | 7682 | 964 | basic | median, p90, area, gates |
| 5 | round | 5 | 1 | alternate | 3.19 | 6.66 | 7.93 | 8.00 | 8404 | 356 | tight | far |
| 6 | fixed | 5 | 2 | alternate | 35.97 | 36.25 | 7.19 | 5.57 | 7668 | 516 | slide | median, p90, area, gates |
| 7 | round | 5 | 2 | alternate | 125.00 | 220.00 | 16.39 | 8.00 | 11260 | 676 | jaw_speed | median, p90, far, area, gates |
| 8 | fixed | 10 | 2 | forward | 15.88 | 22.32 | 8.86 | 5.10 | 11944 | 836 | basic | median, p90, area, gates |
| 9 | round | 10 | 2 | forward | 19.06 | 35.40 | 2.30 | 6.41 | 12173 | 964 | basic | median, p90, area, gates |
| 10 | fixed | 10 | 2 | reverse | 15.72 | 21.88 | 8.86 | 5.10 | 12125 | 1132 | basic | median, p90, area, gates |
| 11 | round | 10 | 2 | reverse | 19.49 | 36.46 | 2.28 | 6.41 | 12433 | 1300 | basic | median, p90, area, gates |

The 5 mm order 2 R8 result lost both contacts, and the drive
peaked at 83.63 mm/s. The matching locked drive exceeded the
12 mm pickup drift gate. Changing only pressure sampling on
the 10 mm mesh also lost R8. Test edge pressure, mesh and
finite shaft dynamics separately before revising the controller.
The wider R8 backing remains important for [wet tools](series.md).

## Three continuous repeat recordings

The original selected simulations had no video. These are fresh,
continuous recorded runs, each 11 s at real-time playback, 20 fps.
All three met repeat tolerances including the failed overspeed.
None matched every metric exactly. The coarse results cannot be
used as evidence of mesh independence.

| Recording | Original | Decision | Median change mm | p90 change mm | Peak speed change mm/s |
|---|---|---|---:|---:|---:|
| `placefilm-0000-e26a4fbe` | `bareplace-0014-b38fa800` | pass | 0.237 | 0.316 | 0.000 |
| `placefilm-0001-79b368cb` | `barerate-0000-56d7acf3` | pass | 0.053 | 0.083 | 0.000 |
| `placefilm-0002-76542f9b` | `bareplace-0008-69c3c88e` | fail | 0.156 | 0.136 | 0.000 |

[Local media manifest](placefilm.json) · [Methods](../paper/experiments.md).
Regenerate with `python -m scripts.placement_report`.

## Device measurements

47 CUDA trials on NVIDIA GeForce RTX 4070 Laptop GPU, each with device-resident
states, nonzero compute-process allocation and CUDA event timing.
Across 27,668 readings the device averaged 92.4% utilization.
Maxima were 100%, 69 °C, 46.4 W and 1776 MiB for the process.
The whole device used up to 2399 MiB. Host worker peak was
1010.6 MiB. The driver reported
118 software and 0 hardware thermal samples.
Recorded guard waits totaled 3.2 s.
Process and board peaks are sampled. Utilization includes other clients.
Timing excludes setup and includes synchronization and pacing.
CPU evaluations ran concurrently on this laptop. Rates are
indicative of this workload. [Environment and limits](../accelerated/README.md).

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [bareplace](configs/bareplace.json) | [1](runs/bareplace.0000.jsonl) | 22 | 7 | 0 | 0 |
| [barerate](configs/barerate.json) | [1](runs/barerate.0000.jsonl) | 10 | 6 | 0 | 0 |
| [barestep](configs/barestep.json) | [1](runs/barestep.0000.jsonl) | 12 | 8 | 0 | 0 |
| [placefilm](configs/placefilm.json) | [1](runs/placefilm.0000.jsonl) | 3 | 2 | 0 | 0 |
