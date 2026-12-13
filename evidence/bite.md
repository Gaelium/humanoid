# Where to land a flat pinch

![Effect of actuation and timing on pickup](figures/bite.svg)

## F36b · actuated pinches on an intact surface

At the center, the stepped fingers held in all eight tests
with a sampled motor, the full-width version in three.
One millimeter inside the edge, the same drives missed all
sixteen. A second piece underneath helped the full width
form a ridge in these synthetic starts. Isolate substrate
friction and overhang before assuming the same on real cloth.

[All 72 paths](bite.csv) include every gate, pre-lift readings
where available, angular effort, separation and GPU timing.
Each piece is 240 × 180 mm, 13.16 g, 10 mm mesh pitch, free
on a continuous plane. The second piece begins directly under
the first. The wrist follows a guided approach and lift.
Contact alone carries the fabric. Use the coarse solution for
development until the mesh, time step and material checks agree.

Each entry counts the two openings, 36 and 22 mm, under the
original gates. F marks full width, S the 14 mm shoulder with
44 mm forward span and a 104 mm heel. Direct is the former
independent-slide comparator with 40 g reflected into opening.
M1 and M6 use 109 g slides, a 120 g carrier, transverse float,
a common rack and the sampled spring drive. Several mechanical
features change together. Only M1 versus M6 isolates the plant.

| Pieces | Site | Pad | Direct | M1 | M6 | Worst half-gap rate mm/s | Worst effort N |
|---:|---|---|---:|---:|---:|---:|---:|
| 1 | Edge | Full | 0/2 | 0/2 | 0/2 | 51.33 | 6.40 |
| 1 | Edge | Step | 1/2 | 0/2 | 0/2 | 37.12 | 5.83 |
| 1 | Center | Full | 0/2 | 0/2 | 0/2 | 41.44 | 7.31 |
| 1 | Center | Step | 1/2 | 2/2 | 2/2 | 56.98 | 5.37 |
| 2 | Edge | Full | 0/2 | 0/2 | 0/2 | 33.03 | 6.17 |
| 2 | Edge | Step | 0/2 | 0/2 | 0/2 | 33.03 | 6.34 |
| 2 | Center | Full | 2/2 | 1/2 | 2/2 | 39.33 | 6.55 |
| 2 | Center | Step | 2/2 | 2/2 | 2/2 | 33.12 | 8.00 |

### Audit of speed and acquisition

The historical half-gap and motor tests admit 17/48.
A second check caps either finger along the grasp axis at
40 mm/s, including shared translation. This admits 16/48.
Direct case 3 moved one pad at 43.85 mm/s
while changing the half-gap at 37.12 mm/s.
Exclude this edge pick from hardware comparisons. Direct case
15 retained the piece but failed the original speed check.
For a floating guide, an individual finger rate includes carrier
motion. Treat it separately from speed in the transmission.

The dwell requires ≥90% bilateral load at 0.05 N, ≥40 mm
peak height throughout and ≥5% of the mass up by 25 mm.
The tracked patch must exist and drift at most 12 mm.
An absent patch has no drift value. A 40 mm final clearance,
unloaded retreat and settling are also required. Passing
these conditions only establishes a partial lift of the piece.

| Case | Motor | Pieces | Start mm | Held mm | Mass up % | Drift mm | Lower rise / drift mm | Mean load L / R N | Shaft mm/s |
|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|
| 16 | M1 | 1 | 36 | 80.66 | 47.7 | 8.595 | — | 4.99 / 4.99 | 25.63 |
| 17 | M6 | 1 | 36 | 80.66 | 47.7 | 8.565 | — | 4.99 / 4.99 | 25.29 |
| 22 | M1 | 1 | 22 | 77.41 | 45.8 | 0.137 | — | 2.71 / 2.71 | 26.57 |
| 23 | M6 | 1 | 22 | 77.41 | 45.8 | 0.138 | — | 2.75 / 2.75 | 25.95 |
| 40 | M1 | 2 | 36 | 86.71 | 54.2 | 0.529 | 1.68 / 0.027 | 6.22 / 6.22 | 25.81 |
| 41 | M6 | 2 | 36 | 86.70 | 54.2 | 0.529 | 3.29 / 0.049 | 6.22 / 6.22 | 25.33 |
| 46 | M1 | 2 | 22 | 77.29 | 45.8 | 0.143 | 1.17 / 0.004 | 2.72 / 2.72 | 26.58 |
| 47 | M6 | 2 | 22 | 77.30 | 45.8 | 0.144 | 0.98 / 0.005 | 2.74 / 2.74 | 25.95 |

In the 7 motorized double-layer passes the largest
lower rise was 3.292 mm and
center drift 0.049 mm.
Peak measured finger force on that layer was 0.000 N.
Keep a distinction between locally raising the top layer and
sorting a mixed pile. The drive also develops much more than
the 2.3 N request in several holds. Test force and surface
damage on coupons before using garments.

## F36c · does more closing time help?

At 1.61 s the original single-layer stepped edge motion
had 12.99 mm between faces on M1 against
3.53 mm on the direct control.
Keep the eight M1 starts at 36 mm. The first schedule is
the old 1 s close and 5.60 s total. Then compare a 1.4 s
stationary pause and a 2.4 s close without that pause.
Both take 7.65 s with a 1.65 s opening. All eight repeats
reproduce the old scores, sampled curves and flags exactly.
Rows below include them. They add no independent starts.

| Start | Pieces | Site | Pad | Schedule | Pre-contact % | Gap mm | Ridge mm | Half rate mm/s | Held mm | Drift mm | Pass |
|---:|---:|---|---|---|---:|---:|---:|---:|---:|---:|---|
| 1 | 1 | Edge | Full | Original | 100.0 | 7.37 | 3.17 | 25.59 | -0.35 | — | no |
| 1 | 1 | Edge | Full | Dwell | 100.0 | 3.30 | 2.99 | 32.84 | -0.35 | — | no |
| 1 | 1 | Edge | Full | Slow | 100.0 | 3.50 | 3.05 | 31.90 | -0.35 | — | no |
| 4 | 1 | Edge | Step | Original | 85.4 | 5.96 | 3.42 | 30.07 | -0.35 | 70.88 | no |
| 4 | 1 | Edge | Step | Dwell | 100.0 | 3.54 | 4.40 | 30.07 | -0.35 | 71.33 | no |
| 4 | 1 | Edge | Step | Slow | 100.0 | 3.54 | 4.35 | 23.59 | -0.35 | 71.23 | no |
| 13 | 1 | Center | Full | Original | 100.0 | 11.53 | -0.35 | 24.57 | -0.35 | — | no |
| 13 | 1 | Center | Full | Dwell | 100.0 | 3.36 | 3.62 | 31.73 | -0.35 | — | no |
| 13 | 1 | Center | Full | Slow | 100.0 | 3.52 | 3.70 | 31.73 | -0.35 | — | no |
| 16 | 1 | Center | Step | Original | 100.0 | 7.26 | 18.68 | 23.27 | 80.66 | 8.60 | yes |
| 16 | 1 | Center | Step | Dwell | 100.0 | 2.56 | 19.62 | 23.31 | 78.52 | 10.41 | yes |
| 16 | 1 | Center | Step | Slow | 100.0 | 2.56 | 17.44 | 23.33 | 78.61 | 10.65 | yes |
| 25 | 2 | Edge | Full | Original | 0.0 | 5.15 | -0.44 | 24.59 | -0.40 | — | no |
| 25 | 2 | Edge | Full | Dwell | 100.0 | 0.46 | -0.41 | 22.55 | -0.36 | — | no |
| 25 | 2 | Edge | Full | Slow | 100.0 | 0.46 | -0.39 | 22.59 | -0.36 | — | no |
| 28 | 2 | Edge | Step | Original | 0.0 | 5.19 | -0.41 | 24.58 | -0.39 | — | no |
| 28 | 2 | Edge | Step | Dwell | 100.0 | 0.46 | -0.36 | 22.62 | -0.36 | — | no |
| 28 | 2 | Edge | Step | Slow | 100.0 | 0.46 | -0.36 | 22.68 | -0.36 | — | no |
| 37 | 2 | Center | Full | Original | 100.0 | 9.62 | 7.13 | 24.98 | -0.55 | — | no |
| 37 | 2 | Center | Full | Dwell | 100.0 | 2.95 | 9.40 | 24.23 | 76.50 | 0.04 | yes |
| 37 | 2 | Center | Full | Slow | 100.0 | 3.12 | 9.32 | 24.24 | 76.51 | 0.04 | yes |
| 40 | 2 | Center | Step | Original | 100.0 | 6.95 | 19.40 | 21.48 | 86.71 | 0.53 | yes |
| 40 | 2 | Center | Step | Dwell | 100.0 | 5.00 | 19.72 | 22.48 | 86.71 | 0.51 | yes |
| 40 | 2 | Center | Step | Slow | 100.0 | 5.01 | 19.72 | 22.32 | 86.74 | 0.49 | yes |

Pre-contact is the fraction with ≥0.05 N at both sides
during the last 50 ms before lift. Ridge height is relative
to the original top-layer low point. Negative values can
occur after settling. The 0.46 mm empty gap on starts 25
and 28 is near the stop despite measured pre-contact.

The two longer schedules recover only start 37, a two-layer
center pick. They each pass 3/8 against 2/8 originally.
Start 4 develops about 4.4 mm of ridge and then loses it.
The corresponding center pick 16 retains the ridge but
slips farther after either timing change. The slower motion
offers no edge benefit here. Keep the shorter schedule as
a control. Move both fingertips onto the material and test the
new stem mass across insets before attempting a fold.

Replay and regenerate via the recipes in the run records and
`python -m scripts.bite_report`. The staged comparisons
remain numerical and use no camera or full arm dynamics.

## Device measurements

72 CUDA trials on NVIDIA GeForce RTX 4070 Laptop GPU, each with device-resident
states, nonzero compute-process allocation and CUDA event timing.
Across 20,841 readings the device averaged 94.1% utilization.
Maxima were 100%, 61 °C, 31.8 W and 328 MiB for the process.
The whole device used up to 969 MiB. Host worker peak was
640.0 MiB. The driver reported
142 software and 0 hardware thermal samples.
Recorded guard waits totaled 4.2 s.
Process and board peaks are sampled. Utilization includes other clients.
Timing excludes setup and includes synchronization and pacing.
CPU evaluations ran concurrently on this laptop. Rates are
indicative of this workload. [Environment and limits](../accelerated/README.md).

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [rackpick](configs/rackpick.json) | [1](runs/rackpick.0000.jsonl) | 48 | 17 | 0 | 1 |
| [rackdelay](configs/rackdelay.json) | [1](runs/rackdelay.0000.jsonl) | 24 | 8 | 0 | 0 |
