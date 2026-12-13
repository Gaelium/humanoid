# Spreading and contact at the end of a finger

![Contact audit](figures/intrusion.svg)

**0 of 16** passed all criteria. **15** finished.
At the original settings three trials had a cloth triangle
cross the fingertip surface between pressure samples. Two locked rollers cleared the
geometry test with denser contact. Both still exceeded the
12 mm pickup drift limit. This does not qualify a roller.

## F35b · four preserved loose drops

The first four instrumented starts reproduced every previous
metric, state digest, event and asset hash. Moving from a
neighbor search every five steps to every two left all four
sampled states unchanged throughout, including the first
crossing observations. It reduced travel during a search
interval in case 2 from 0.916 to
0.369 mm, clearing the 0.9 mm gate. The
excess jaw speed and the penetration remained.

The original and faster search use 10 mm spacing, 48 kHz
and order two pressure quadrature. Order four keeps the faster
search and adds contact sites. Fine mesh uses 5 mm, 96 kHz
and order two with that search period in steps. It changes
both time and spatial resolution. This last pair of grids
has nominal pressure spacing 2.5 mm. All use two guided hands
and signed force sums, free cloth and a bare table.

| Case | Change | Hand and original start | Drift mm | Carry fraction | kPa | Search mm | Pairs | Flags |
|---|---|---|---:|---:|---:|---:|---:|---|
| 0 | Original | R8 2 | 20.42 | 1.00 | 54.9 | 0.399 | 0 | slide |
| 1 | Original | R8 3 | 14.01 | 0.48 | 45.8 | 0.348 | 2 | face_into_hand lost_fold slide |
| 2 | Original | Locked 10 | 13.95 | 1.00 | 81.9 | 0.916 | 1 | stale jaw_speed face_into_hand slide |
| 3 | Original | Locked 4 | 8.56 | 1.00 | 85.9 | 0.424 | 2 | face_into_hand |
| 4 | Faster search | R8 2 | 20.42 | 1.00 | 54.9 | 0.160 | 0 | slide |
| 5 | Faster search | R8 3 | 14.01 | 0.48 | 45.8 | 0.139 | 2 | face_into_hand lost_fold slide |
| 6 | Faster search | Locked 10 | 13.95 | 1.00 | 81.9 | 0.369 | 1 | jaw_speed face_into_hand slide |
| 7 | Faster search | Locked 4 | 8.56 | 1.00 | 85.9 | 0.170 | 2 | face_into_hand |
| 8 | Order 4 | R8 2 | 24.75 | 1.00 | 113.1 | 0.214 | 4 | face_into_hand finger_penetration slide |
| 9 | Order 4 | R8 3 | 90.39 | 0.00 | 43.2 | 0.092 | 0 | dwell lost_fold lift slide covered span ridge |
| 10 | Order 4 | Locked 10 | 12.17 | 1.00 | 78.9 | 0.274 | 0 | slide |
| 11 | Order 4 | Locked 4 | 13.94 | 1.00 | 89.1 | 0.107 | 0 | slide |
| 12 | Fine mesh | R8 2 | — | — | — | — | — | solver clock |
| 13 | Fine mesh | R8 3 | 15.13 | 1.00 | 52.7 | 0.193 | 0 | slide input |
| 14 | Fine mesh | Locked 10 | 12.80 | 1.00 | 70.8 | 0.140 | 0 | slide |
| 15 | Fine mesh | Locked 4 | 9.58 | 1.00 | 43.3 | 0.075 | 0 | input |

R8 on start 2 is 104 mm wide. Start 3 uses a 44 mm R8.
Locked starts 10 and 4 are 44 mm wide and use drops 5 and 1.
Drift is the higher peak 90th percentile of the two hands' patch motion
during pickup through hold. The carry fraction is the smaller
of the two hands' contact fractions during transfer. The [run table](intrusion.csv)
separates later patch motion, end forces, coverage and retreat.
Case 9 lost one grip. In case 12 the solver guard stopped the
fine run by 5.36 s. Its old generic flag can also
indicate excess speed. It has no late scores or complete face
audit. Cases 13 and 15 share the same 95th percentile speed
0.05462 m/s at 2 s, above 0.05 m/s.
Case 15 stayed at 9.584 mm drift and passed
all gates except the unsettled input. Repeat with one more
second in free settling. Preserve the same speed limit.

## A face can enter even when each measured pressure is admissible

At every step test the entire cloth triangle against the
finger eroded by 0.5 mm. Independently bound the greatest
inward slack on the first offending triangle per tip in
double precision, using the saved local coordinates. Evaluate
a point on that triangle for the lower bound. Enclose the
convex body with planes and use a weighted sum of their
slacks for the upper bound. Add tangents until their
difference is at most 0.000011 mm. Allow another 0.0000015 mm
at classification for coordinate and result rounding. These
are mathematical bounds on the saved input. They do not give
the accuracy of the contact law or physical surface.

| Case | Tip | Face | First ms | Local y mm | Lower mm | Upper mm | Sample mm | Point ms | Check |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| 1 | 2 | 6 | 8207.1458 | 21.499988 | 0.500012 | 0.500012 | -1.274727 | — | inside |
| 2 | 2 | 9 | 5150.2500 | 21.499799 | 0.500195 | 0.500201 | -0.840490 | — | inside |
| 3 | 2 | 6 | 8473.7917 | 21.499918 | 0.500082 | 0.500082 | -1.001523 | — | inside |
| 5 | 2 | 6 | 8207.1458 | 21.499988 | 0.500012 | 0.500012 | -1.274727 | — | inside |
| 6 | 2 | 9 | 5150.2500 | 21.499799 | 0.500195 | 0.500201 | -0.840490 | — | inside |
| 7 | 2 | 6 | 8473.7917 | 21.499918 | 0.500082 | 0.500082 | -1.001523 | — | inside |
| 8 | 0 | 50 | 5047.7917 | -51.499462 | 0.500538 | 0.500538 | 0.380504 | 5054.7083 | inside |

7 of 7 recorded first entries are confirmed
beyond 0.5 mm by the independent lower bound. Negative slack
only means outside. Sample is the greatest inward slack at
the pressure quadrature sites on the same triangle at that
step, regardless of whether any force was active there.
Point ms marks the first time any sample crossed the threshold
on that tip, including other faces. The first three entries
were near the axial cap at 21.5 mm. In case 8 order four gives
a new entry at the wider cap. The first violating sample is
6.917 ms later.

The [tip table](intrusion_tips.csv) includes clear tips.
The two order-four roller pickups drifted 12.174
and 13.938 mm. Fine case 14 drifted
12.804 mm despite 99.98%
final coverage. Keep the flat end caps for comparison, round
their edges, and compare at restored and reduced contact
length. Diagnose the solver stop separately.

Rebuild with `python -m scripts.face_trials` and
`python -m scripts.intrusion_report`. Use the 16 scored
faceaudit rows. Sumrepeat supplies four controls.


## Device measurements

16 CUDA trials on NVIDIA GeForce RTX 4070 Laptop GPU, each with device-resident
states, nonzero compute-process allocation and CUDA event timing.
Across 25,843 readings the device averaged 96.5% utilization.
Maxima were 100%, 69 °C, 48.3 W and 392 MiB for the process.
The whole device used up to 1154 MiB. Host worker peak was
1267.9 MiB. The driver reported
39 software and 0 hardware thermal samples.
Recorded guard waits totaled 1.8 s.
Process and board peaks are sampled. Utilization includes other clients.
Timing excludes setup and includes synchronization and pacing.
CPU evaluations ran concurrently on this laptop. Rates are
indicative of this workload. [Environment and limits](../accelerated/README.md).


## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [sumrepeat](configs/sumrepeat.json) | [1](runs/sumrepeat.0000.jsonl) | 24 | 1 | 17 | 2 |
| [faceaudit](configs/faceaudit.json) | [1](runs/faceaudit.0000.jsonl) | 16 | 0 | 8 | 0 |
