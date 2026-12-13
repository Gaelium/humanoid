# F36q · same spring at a stop and in a guided lift

![Height, displacement, pressure and load](figures/early_pick.svg)

All 16 Early lifts clear the individual checks. None
of the four pressure-only refinements or four mesh-only
refinements meets the full agreement rule. The paired
slot changes agree 4/4. Retain the success and the
failed convergence checks together.

## What was moved

One 240 × 180 mm rectangular dry piece starts flat,
alone or on another flat piece. The table is continuous.
The two fingers begin clear and gather from above at a
known center. The palm follows a prescribed motion. The
M1 model drives the paired slides through the idealized
Early spring, 100 µm encoder and delayed updates. This
is the 155 mm hand with the earlier 44 mm stepped tip or
the full rounded control. No slot, fastener, pre-lifted
corner, particle attachment or perception model. A and
B here denote serial read order, independent of autonomy.

Measure each run through holding, opening and retreat.
The mass column uses the minimum share of the top piece
at least 25 mm above its initial low point during the hold.
The first displacement score tracks the 90th percentile
motion of nodes within 2 mm of contact at 2.08 s relative
to the finger midpoint. Nodes need not carry load. The
last column gives peak vertical rise of the lower piece.

| Start | Grid | Slot | Mass (%) | Drift (mm) | Peak spring (N) | Pressure (kPa) | Lower rise (mm) |
|---|---|---|---:|---:|---:|---:|---:|
| One · step 36 | 10 mm Q2 | A | 47.38 | 8.904 | 5.463 | 25.10 | — |
| One · step 22 | 10 mm Q2 | A | 45.83 | 0.136 | 4.058 | 11.43 | — |
| Two · full 36 | 10 mm Q2 | A | 45.83 | 0.054 | 6.252 | 10.31 | 2.440 |
| Two · step 36 | 10 mm Q2 | A | 54.17 | 0.511 | 6.638 | 27.45 | 0.817 |
| One · step 36 | 10 mm Q4 | A | 45.83 | 0.192 | 3.872 | 18.31 | — |
| One · step 36 | 10 mm Q4 | B | 45.83 | 0.192 | 3.872 | 18.30 | — |
| One · step 22 | 10 mm Q4 | A | 45.83 | 0.175 | 4.507 | 22.24 | — |
| One · step 22 | 10 mm Q4 | B | 45.83 | 0.175 | 4.499 | 22.22 | — |
| Two · full 36 | 10 mm Q4 | A | 45.83 | 0.074 | 4.609 | 13.98 | 2.722 |
| Two · full 36 | 10 mm Q4 | B | 45.83 | 0.075 | 4.586 | 13.99 | 2.697 |
| Two · step 36 | 10 mm Q4 | A | 46.14 | 10.552 | 5.838 | 27.50 | 0.889 |
| Two · step 36 | 10 mm Q4 | B | 46.60 | 10.275 | 5.893 | 27.50 | 0.320 |
| One · step 36 | 5 mm Q2 | A | 52.08 | 7.608 | 6.950 | 37.27 | — |
| One · step 22 | 5 mm Q2 | A | 47.92 | 6.315 | 4.127 | 23.83 | — |
| Two · full 36 | 5 mm Q2 | A | 47.92 | 7.806 | 7.560 | 22.18 | 0.152 |
| Two · step 36 | 5 mm Q2 | A | 56.25 | 7.664 | 7.581 | 24.76 | 0.490 |

All eight two-piece runs report a peak lower finger load
of 0.000000 N or less. Peak lower rise is 2.722 mm and
center drift is at most 0.0593 mm. Minimum final gap is
102.000 mm. Peak slide and shaft speeds are 26.447 and
27.464 mm/s, and maximum deflection is 1.356 mm.
These aligned pairs test separation only on the prepared
dry stack. Mixed laundry, wrinkles, folds and regrasp after
lifting require separate tests.

## Same locations and different load distributions

Use the earlier [numeric criteria](mesh.md) and separately
compare matched rest-material coordinates. The first four
comparisons stay on one source revision. Middle includes
the later slot. Staged and Middle are **cross-revision**
comparisons with Early as the second member. Their changes
cannot be attributed to the spring alone. F36v repeated
two Middle controls and found drift differences of
0.000020 and 0.304592 mm across solver revisions. See
the [same-source check plan](../paper/experiments.md) in F36y.

| Change | Both pass | All numeric checks | Largest drift Δ (mm) | Spring Δ (N) | Common / union of loaded sites |
|---|---:|---:|---:|---:|---:|
| Samples | 4/4 | 0/4 | 10.041 | 1.643 | 25.2% |
| Mesh | 4/4 | 0/4 | 7.752 | 1.487 | 49.5% |
| Both | 4/4 | 0/4 | 7.732 | 3.078 | 11.4% |
| Slot | 4/4 | 4/4 | 0.277 | 0.055 | 100.0% |
| Middle | 16/16 | 14/16 | 0.315 | 1.140 | 99.9% |
| Staged | 11/12 | 5/12 | 0.609 | 1.082 | 82.8% |

On the two-piece full pad, halving grid spacing raises
nearby drift from 0.054 to 7.806 mm. Left loaded sets
share 21 of 42 sites in the union. The 90th percentile
displacement on those shared sites changes by just
−0.043 mm. Agreement on survivors cannot recover missing
contacts. On the two-piece stepped pad, denser pressure
sampling at fixed mesh raises drift from 0.511 to 10.552 mm.
Use the separate dense pressure study to test that change.
Do not choose hardware from a single grip image.

## Stop and device control

All 48 Early stops repeat the CPU decisions. Both native
and Warp results meet the same stop and tracking tests.
Maximum native versus Warp trajectory discrepancy is 0.1020 mm.
The CPU to CUDA difference in mean Warp reaction is at most
0.000001 N in saved metrics. The coordinate error bound
from the sampled traces reaches 0.2717 mm. Compared
with the matching Middle runs, Early changes mean load by up
to 0.2724 N in native and 0.2288 N in Warp.
These stops use 2.3 and 20 N, with both motor fits and
the original shifted seat positions. See [the pin transfer](pinport.md)
for unresolved lighter and heavier force commands.

[48 stop comparisons](earlycuda.csv) · [44 pickups](earlycloth.csv) ·
[44 contrasts](earlypairs.csv) · [132 material sets](earlysites.csv).
Rebuild with `python -m scripts.early_pick`.

The following device summary covers lifts only. Stop timing,
memory and peak power are listed individually in the stop CSV.

## Device measurements

16 CUDA trials on NVIDIA GeForce RTX 4070 Laptop GPU, each with device-resident
states, nonzero compute-process allocation and CUDA event timing.
Across 9,843 readings the device averaged 96.5% utilization.
Maxima were 100%, 68 °C, 46.9 W and 328 MiB for the process.
The whole device used up to 969 MiB. Host worker peak was
1636.4 MiB. The driver reported
42 software and 0 hardware thermal samples.
Recorded guard waits totaled 2.2 s.
Process and board peaks are sampled. Utilization includes other clients.
Timing excludes setup and includes synchronization and pacing.
CPU evaluations ran concurrently on this laptop. Rates are
indicative of this workload. [Environment and limits](../accelerated/README.md).

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [earlycuda](configs/earlycuda.json) | [1](runs/earlycuda.0000.jsonl) | 48 | 48 | 0 | 0 |
| [earlycloth](configs/earlycloth.json) | [1](runs/earlycloth.0000.jsonl) | 16 | 16 | 0 | 0 |
