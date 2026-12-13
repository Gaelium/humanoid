# F35e · wait before approaching loose fabric

![Speed, drift, pressure and spread](figures/spreadwait.svg)

Three of eight guided trials pass after 3 s, up from
zero of eight at 2 s. The 44 mm locked cylinders on
drop 1 are the only combination that passes both grids.
The same fingers still slide too far on drop 5. Large
pressure changes preclude a converged contact claim.

## Where the extra second goes

Let a 240 × 320 mm proxy fall freely onto the same bare
table. The reference then descends for 1.8 s, gathers
the unmarked cloth, lifts, spreads, lowers, opens and
retreats. The trial lasts 15.78 s. Both wrists follow
known-state commands with direct sliding fingers. There
is no actuation of the cylinders or simulated rack drive
in this comparison. R8 gives the pad radius. Its labels
give width. Lock 1 and Lock 5 refer to the starting drop
with 18 mm diameter fixed cylinders, 950 N/m suspension
and assumed friction 1.10. Both R8 tests use drop 1.
Geometry, suspension and friction differ between families.

All eight original asset hashes and reference checks match.
The shifted requests agree over the full 200 Hz motion.
All seven completed original drops reproduce their recorded
2 s state. The original wide R8 fine trial stopped at the
velocity guard, leaving no completed drop record to compare.
The early contact monitor covers the first 2 s and reads
zero. The reference stays aloft for the extra second,
but these runs lack a continuous force log over that second.
Add it on the powered trials. The 101 sampled speeds cover
the delay at 10 ms intervals. All last 11 samples pass
0.050 m/s, with little slack on the fine grid.

| Grid and drop | Speed at 2 s | At 3 s | Last 100 ms max (m/s) | Start cover |
|---|---:|---:|---:|---:|
| 10 mm Q4, 1 | 0.013884 | 0.002757 | 0.030866 | 57.88% |
| 10 mm Q4, 5 | 0.003121 | 0.003722 | 0.004078 | 57.91% |
| 5 mm Q2, 1 | 0.054620 | 0.007894 | 0.049326 | 56.05% |
| 5 mm Q2, 5 | 0.025300 | 0.011756 | 0.041527 | 55.11% |

## Outcomes on every reference

10 mm uses order four pressure at 48 kHz. 5 mm uses
order two at 96 kHz. This changes three numerical settings.
Maximum patch drift must stay within 12 mm. Both hands
must keep hold. Pressure is the modeled local maximum.
Flags below retain numerical and task failures together.

| Tip | Pitch | Old → new drift (mm) | Peak pressure (kPa) | Max strain | Final cover | Result at 3 s |
|---|---:|---:|---:|---:|---:|---|
| R8 · 104 | 10 | 24.75 → 29.61 | 105.18 | 15.74% | 99.99% | face_into_hand finger_penetration slide |
| R8 · 44 | 10 | 90.39 → 89.11 | 43.56 | 4.23% | 87.02% | dwell lost_fold lift slide covered span ridge |
| Lock · 5 | 10 | 12.17 → 14.16 | 79.28 | 11.09% | 99.99% | slide |
| Lock · 1 | 10 | 13.94 → 9.88 | 88.27 | 8.34% | 99.99% | pass |
| R8 · 104 | 5 | stop → 42.26 | 133.37 | 23.86% | 99.99% | face_into_hand finger_penetration slide |
| R8 · 44 | 5 | 15.13 → 10.12 | 53.16 | 8.08% | 99.99% | pass |
| Lock · 5 | 5 | 12.80 → 15.53 | 71.50 | 17.75% | 99.99% | slide |
| Lock · 1 | 5 | 9.58 → 5.57 | 42.78 | 5.96% | 99.99% | pass |

The wide R8 at 5 mm now finishes but reaches 42.26 mm
drift and reports intrusion. Final cover alone would have
missed both failures. No new velocity guard fired. The
signed per-vertex velocity prediction is checked against
the recorded internal, gravity and table, self-contact
and hand forces in all eight new attempts.

The successful locked pair retains both contacts through
the lift and carry checks with no detected face intrusions,
zero final grip and over 121 mm retreat. Drift differs by
4.309 mm. Peak pressure changes by 45.49 kPa.
Test these same starts with both slide laws, finite drive
authority and actual feedback delays. No garment, separation
or general tool-hand qualification follows from this spread.

[All attempts](spreadwait.csv) · [Four fingertips](waitfaces.csv) ·
[Original grids](faces.md) · [Protocol](../paper/experiments.md).
Rebuild with `python -m scripts.settle_report`.

## Device measurements

8 CUDA trials on NVIDIA GeForce RTX 4070 Laptop GPU, each with device-resident
states, nonzero compute-process allocation and CUDA event timing.
Across 22,911 readings the device averaged 97.1% utilization.
Maxima were 100%, 70 °C, 47.1 W and 396 MiB for the process.
The whole device used up to 1037 MiB. Host worker peak was
1646.7 MiB. The driver reported
22 software and 0 hardware thermal samples.
Recorded guard waits totaled 1.3 s.
Process and board peaks are sampled. Utilization includes other clients.
Timing excludes setup and includes synchronization and pacing.
CPU evaluations ran concurrently on this laptop. Rates are
indicative of this workload. [Environment and limits](../accelerated/README.md).

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [spreadwait](configs/spreadwait.json) | [1](runs/spreadwait.0000.jsonl) | 8 | 3 | 2 | 2 |
