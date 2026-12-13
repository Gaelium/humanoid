# F35c · round off the transverse edges

![Contacts on the three grids](figures/filletload.svg)

Four of 21 unassisted spreading starts met all gates. None of
the seven rounded profiles on their assigned drops passes both
denser settings. No roller meets the two-drop criterion.

## Geometry and execution

A sphere swept over a rectangular core rounds the R8 pad. A
sphere swept along an axis makes the R9 locked drum. The full
width stays fixed in the first comparison. The next variant
restores the straight length of the narrow controls. This tests
a stationary drum on each side. There is no driven winding motion.
Do not pool R8 and R9 stiffnesses for a ranking.

All seven starts on each grid use their original feasible commands
and unbroken table. Each completed motion exactly reproduces its
control's initial drop metrics. Pressure and geometry checks use
the same two-step search interval. The grids are 10 mm at 48 kHz
with pressure orders 2 and 4, then 5 mm at 96 kHz with order 2.
Q denotes pressure sampling order. Each row is one attempt.

| Case | Shape and drop | Width / straight (mm) | Grid | Drift original → new (mm) | Peak (kPa) | Min carry | Final area | Retreat (mm) | Flags |
|---:|---|---:|---|---:|---:|---:|---:|---:|---|
| 0 | R8 wide | 104 / 88 | 10 mm · Q2 | 20.42 → 33.42 | 61.8 | 1.00 | 1.0000 | 121.02 | slide |
| 1 | R8 narrow | 44 / 28 | 10 mm · Q2 | 14.01 → 16.00 | 42.4 | 1.00 | 1.0000 | 121.00 | slide |
| 2 | R8 extended | 60 / 44 | 10 mm · Q2 | 14.01 → 27.42 | 50.3 | 1.00 | 0.9999 | 121.00 | slide |
| 3 | Lock 5 | 44 / 26 | 10 mm · Q2 | 13.95 → 9.19 | 79.3 | 1.00 | 0.9999 | 121.06 | jaw_speed |
| 4 | Lock 5 ext. | 62 / 44 | 10 mm · Q2 | 13.95 → 8.94 | 69.1 | 1.00 | 0.9999 | 121.04 | pass |
| 5 | Lock 1 | 44 / 26 | 10 mm · Q2 | 8.56 → 12.04 | 68.2 | 1.00 | 0.9998 | 121.03 | slide |
| 6 | Lock 1 ext. | 62 / 44 | 10 mm · Q2 | 8.56 → – | – | – | – | – | solver clock |
| 7 | R8 wide | 104 / 88 | 10 mm · Q4 | 24.75 → 26.32 | 69.5 | 1.00 | 0.9999 | 121.04 | slide |
| 8 | R8 narrow | 44 / 28 | 10 mm · Q4 | 90.39 → 92.49 | 44.5 | 0.00 | 0.6797 | 121.72 | dwell lost_fold lift slide covered gain span ridge |
| 9 | R8 extended | 60 / 44 | 10 mm · Q4 | 90.39 → 87.50 | 47.4 | 0.00 | 0.8134 | 121.00 | dwell lost_fold slide covered span ridge |
| 10 | Lock 5 | 44 / 26 | 10 mm · Q4 | 12.17 → 12.81 | 86.6 | 1.00 | 1.0000 | 121.02 | slide |
| 11 | Lock 5 ext. | 62 / 44 | 10 mm · Q4 | 12.17 → 24.17 | 72.6 | 1.00 | 0.9999 | 121.05 | slide |
| 12 | Lock 1 | 44 / 26 | 10 mm · Q4 | 13.94 → 9.85 | 89.3 | 1.00 | 0.9998 | 121.04 | pass |
| 13 | Lock 1 ext. | 62 / 44 | 10 mm · Q4 | 13.94 → 13.92 | 76.9 | 1.00 | 0.9999 | 121.05 | slide |
| 14 | R8 wide | 104 / 88 | 5 mm · Q2 | – → – | – | – | – | – | solver clock |
| 15 | R8 narrow | 44 / 28 | 5 mm · Q2 | 15.13 → 7.33 | 64.8 | 1.00 | 0.9999 | 121.00 | input |
| 16 | R8 extended | 60 / 44 | 5 mm · Q2 | 15.13 → – | – | – | – | – | solver clock |
| 17 | Lock 5 | 44 / 26 | 5 mm · Q2 | 12.80 → 7.75 | 46.0 | 1.00 | 0.9999 | 121.00 | pass |
| 18 | Lock 5 ext. | 62 / 44 | 5 mm · Q2 | 12.80 → 11.66 | 62.9 | 1.00 | 0.9998 | 121.00 | pass |
| 19 | Lock 1 | 44 / 26 | 5 mm · Q2 | 9.58 → 10.03 | 61.1 | 1.00 | 0.9998 | 121.00 | input |
| 20 | Lock 1 ext. | 62 / 44 | 5 mm · Q2 | 9.58 → 10.75 | 55.1 | 1.00 | 0.9999 | 121.00 | input |

No crossing was detected in the 72 tip records from 18 completed
motions. This checks mid-surface intrusion beyond 0.5 mm at the
search steps. It cannot exclude contact errors between samples.
The [original trials](intrusion.md) include nine triangle and tip
pairs over the same 12 distinct grid and start combinations.
The arrested motions have no final clearance certificate.

Every completed motion ends at zero hand reaction, even the two
that lose a fold at the higher pressure order. On drop 1 the
44 mm locked tip drifts 12.04, 9.85 and 10.03 mm. The finest
run fails the input gate. On drop 5 the same 44 mm tip passes
only at the finest setting. Enlarging to 62 mm gives a coarse
and fine pass, but drift reaches 24.17 mm at order four.
Changing pressure sampling can reverse a design choice.

## Where the solver stopped

| Case | Step time (s) | Vertex | Before → proposed (m/s) | Internal (N) | Self (N) | Hand (N) |
|---:|---:|---:|---:|---:|---:|---:|
| 6 | 5.227812 | 37 | 9.803 → 10.373 | 0.55682 | 0.00000 | 0.00000 |
| 14 | 5.267135 | 184 | 9.571 → 10.058 | 0.64478 | 0.26943 | 0.00000 |
| 16 | 5.508219 | 255 | 9.810 → 10.212 | 0.19706 | 0.00000 | 0.00000 |

All three rejected updates were finite. Reconstructed force
increments reproduce the vector proposal within 0.00001 m/s.
No direct hand load acted on the rejected vertex at that instant.
Case 14 also had self contact. The last force sample cannot
locate the origin of a propagating disturbance. Retain the speed
guard. Test longer free settling on the matching control drops
and improve material integration before promoting a profile.

[Paired data](filletload.csv) · [Tip records](fillet_tips.csv) ·
[Independent geometry checks](../tests/test_fillet.py) ·
[Protocol](../paper/experiments.md). Regenerate with
`python -m scripts.fillet_report`.

## Device measurements

21 CUDA trials on NVIDIA GeForce RTX 4070 Laptop GPU, each with device-resident
states, nonzero compute-process allocation and CUDA event timing.
Across 40,788 readings the device averaged 96.8% utilization.
Maxima were 100%, 70 °C, 48.0 W and 396 MiB for the process.
The whole device used up to 1286 MiB. Host worker peak was
1649.6 MiB. The driver reported
56 software and 0 hardware thermal samples.
Recorded guard waits totaled 2.8 s.
Process and board peaks are sampled. Utilization includes other clients.
Timing excludes setup and includes synchronization and pacing.
CPU evaluations ran concurrently on this laptop. Rates are
indicative of this workload. [Environment and limits](../accelerated/README.md).

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [filletload](configs/filletload.json) | [1](runs/filletload.0000.jsonl) | 21 | 4 | 3 | 0 |
