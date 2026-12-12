# A flat finish can hide a failed grasp

[All scored trials](spread.csv) · [Recorded repeats](spreadfilm.json) · [Protocol](../paper/experiments.md)

![Free drop, reverse pull and sensitivity](figures/spread.svg)

## F27a–b · make the cloth need spreading

All 12 unrestrained waves flattened to at least 99.90%
projected coverage without any hand. They fail the nonflat start
requirement. The matched CPU and GPU case (seed 55000, 1.30 rad)
finished at 100.000% and 100.000%.
The 48 kHz solver ran at 870 steps/s on
CPU and 19249 steps/s on CUDA
(22.1× in this single pair).
Agreement on a flat endpoint is a weak check of transient dynamics.

Dropping a full-width overfold made both orientations available
without a table fixture. The softer bending prior remained exploratory.
The two unskewed 25 mm starts used for manipulation were selected
on this screen. All drops had 2 s to settle.

| Bending (mN m) | Valid starts | Coverage range (%) | Highest speed p95 (mm/s) |
|---:|---:|---:|---:|
| 0.04 | 5/8 | 39.98–64.93 | 83.06 |
| 0.01 | 8/8 | 37.55–57.51 | 39.73 |

## F27c · how much of the spread came from the hands?

6/8 active trials reached 90% coverage.
Only 1 passed the full grip, lift, slide, contact, speed,
withdrawal and settling gates and gained at least 20 points against
both the 2 s reading and the suspended control. The winner used
a locked 9 mm radius cylinder pair at each wrist on the reverse drop.
Its suspended control stayed folded. Neither lift-only case passes.
All completed runs measured at most 0.001 N of hand contact in
the first 2 s. No pose, velocity, or contact history was reset.

Coverage and difference from the paired untouched endpoint are in
percent and percentage points. Motion is the worse hand's early
pickup displacement in mm relative to the grasp center. An absent
patch makes displacement undefined. The slide check still fails.

| Run | Drop | Hand | Start | Final | vs hover | Motion | Gate failures |
|---|---|---|---:|---:|---:|---:|---|
| 0 | First | Hover | 57.80 | 57.79 | 0.00 | — | pass |
| 1 | First | Lift only | 57.51 | 62.89 | 5.10 | 30.05 | slide covered gain span ridge |
| 2 | First | Full R8 | 58.68 | 99.93 | 42.13 | 28.63 | jaw_speed face_into_hand finger_penetration slide |
| 3 | First | Short R8 | 57.34 | 99.98 | 42.18 | 12.37 | slide |
| 4 | First | Locked | 57.56 | 99.99 | 42.20 | 10.22 | face_into_hand |
| 5 | First | Powered | — | — | — | — | solver clock |
| 6 | Reverse | Hover | 56.11 | 56.11 | 0.00 | — | pass |
| 7 | Reverse | Lift only | 57.89 | 66.78 | 10.68 | 31.50 | face_into_hand slide covered gain span ridge |
| 8 | Reverse | Full R8 | 57.09 | 99.94 | 43.83 | 27.16 | jaw_speed face_into_hand finger_penetration slide |
| 9 | Reverse | Short R8 | 57.10 | 84.80 | 28.70 | 40.15 | lost_fold slide covered span ridge |
| 10 | Reverse | Locked | 56.30 | 99.99 | 43.88 | 7.51 | pass |
| 11 | Reverse | Powered | 57.03 | 99.94 | 43.83 | 18.13 | face_into_hand lost_fold finger_penetration slide |

## F27d · agreement under refinement

At 96 kHz use the baseline pressure samples, then denser pressure
on the same 10 mm material and finally baseline pressure order on
a 5 mm mesh. Every change is measured against the original 48 kHz
run. No active hand passed the full four-setting comparison.
Of 15 active refinements, 9 reached 90% area and
2 passed all checks. Five of the six suspended controls passed.

First orientation, 5 mm mesh. The speed p95 at 2 s was 53.87–55.52
mm/s across the four trials. All exceed 50 mm/s, including
the suspended control. Two later flat placements failed only
this input check. Leave them failed. The sheet continued to evolve.
A stopped powered roller run and its half-step counterpart both
ended at 5.33 s, during closure.
The two denser alternatives ran to completion but violated contact checks.

| Case | Source | Change | Final area % | vs hover | Motion mm | Peak jaw N | Run flags | Disagreements |
|---:|---:|---|---:|---:|---:|---:|---|---|
| 0 | 0 | 96 kHz | 56.62 | 0.00 | — | 1.85 | pass | within |
| 1 | 3 | 96 kHz | 84.97 | 28.35 | — | 5.00 | dwell lost_fold slide covered span ridge | gates cover patch span |
| 2 | 4 | 96 kHz | 99.99 | 43.37 | 14.79 | 4.47 | slide | gates drop motion |
| 3 | 5 | 96 kHz | — | — | — | — | solver clock | source stopped |
| 4 | 6 | 96 kHz | 50.69 | 0.00 | — | 1.85 | pass | drop cover span |
| 5 | 9 | 96 kHz | 99.98 | 49.29 | 0.13 | 5.05 | pass | gates drop cover motion span |
| 6 | 10 | 96 kHz | 99.92 | 49.23 | 12.11 | 4.48 | slide | gates drop motion |
| 7 | 0 | Order 4 | 59.32 | 0.00 | — | 1.85 | pass | span |
| 8 | 3 | Order 4 | 67.16 | 7.84 | 92.53 | 5.02 | dwell lost_fold lift slide covered gain span ridge | gates cover motion span |
| 9 | 4 | Order 4 | 89.61 | 30.28 | 94.38 | 4.44 | dwell lost_fold slide covered span ridge | gates drop cover motion span |
| 10 | 5 | Order 4 | 99.97 | 40.65 | 11.25 | 4.46 | jaw_speed face_into_hand finger_penetration | source stopped |
| 11 | 6 | Order 4 | 51.03 | 0.00 | — | 1.85 | pass | drop cover span |
| 12 | 9 | Order 4 | 58.47 | 7.44 | 81.14 | 5.02 | dwell lost_fold slide covered gain span ridge | gates drop cover motion span |
| 13 | 10 | Order 4 | 58.71 | 7.67 | 82.33 | 4.30 | dwell lost_fold slide covered gain span ridge | gates drop cover motion span load |
| 14 | 0 | 5 mm | 56.02 | 0.00 | — | 1.85 | input | gates span |
| 15 | 3 | 5 mm | 99.99 | 43.97 | 10.33 | 4.04 | input | gates motion |
| 16 | 4 | 5 mm | 100.00 | 43.98 | 5.67 | 5.34 | input | gates motion |
| 17 | 5 | 5 mm | 100.00 | 43.98 | 14.73 | 4.16 | face_into_hand slide input | source stopped |
| 18 | 6 | 5 mm | 55.11 | 0.00 | — | 1.85 | pass | within |
| 19 | 9 | 5 mm | 99.99 | 44.88 | 10.92 | 4.02 | pass | gates cover motion span load |
| 20 | 10 | 5 mm | 99.99 | 44.88 | 12.33 | 5.24 | slide | gates motion |

The gates column flags any pair with a failure. Drop and cover denote
differences above 2 percentage points. Span is a difference over
5 mm at either hem. Motion is a change over 2 mm at either
grasp. Load is a difference above 20% of the source peak.
The two winning refinements use the 44 mm R8 on the reverse
drop, with a failed baseline and a failed denser-contact case.

### Recorded repeats

No recording met all prespecified replay tolerances. Three event
lists differ. The one with identical flags changed early motion
by more than 2 mm. The opposing locked failure became a pass.
These are four new simulated attempts, with the failures retained.
Do not replace original results with the captured repeats.

| Recorded ID | Source | Gate flags match | Motion Δ mm | Final area Δ points | Passes replay check |
|---|---|---|---:|---:|---|
| spreadfilm-0000-c64483f0 | spreadgrip-0002-91026a6d | False | 15.502 | 0.000 | False |
| spreadfilm-0001-b733ead5 | spreadgrip-0003-b363b2dc | False | 0.370 | 0.009 | False |
| spreadfilm-0002-d3a61577 | spreadgrip-0010-0fb63355 | True | 2.468 | 0.011 | False |
| spreadfilm-0003-2fefa351 | spreadgrip-0004-60a1dbaf | False | 1.581 | 0.007 | False |

Each hand trial drops the material from the same nominal start
as its control. Floating-point reductions can change the material
state before first touch. F35 varies only summation order sensitivity
on the four filmed starts. Follow with separate tests of self-contact,
settling and the physical transmission. These trials still use guided
wrists and a 40 g differential inertia per slide. The soft material
and estimated friction are uncalibrated. A designed overfold leaves
mixed piles and arbitrary garment shapes open.

The CSV retains both corner distances and projected spans, start
and end height and speed, each hand's tracked displacements, forces,
contact measures, initial conditions and run IDs. For a free drop,
the start columns hold the final 2 s state before any grasp. Rows
with integration stops have missing endpoints. See area_history
for free falls and spread_history at 250 ms intervals for hand runs.

## Device measurements

65 CUDA trials on NVIDIA GeForce RTX 4070 Laptop GPU, each with device-resident
states, nonzero compute-process allocation and CUDA event timing.
Across 52,241 readings the device averaged 92.7% utilization.
Maxima were 100%, 69 °C, 47.0 W and 3176 MiB for the process.
The whole device used up to 3802 MiB. Host worker peak was
1245.1 MiB. The driver reported
110 software and 0 hardware thermal samples.
Recorded guard waits totaled 3.8 s.
Process and board peaks are sampled. Utilization includes other clients.
Timing excludes setup and includes synchronization and pacing.
CPU evaluations ran concurrently on this laptop. Rates are
indicative of this workload. [Environment and limits](../accelerated/README.md).

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [wrinkle](configs/wrinkle.json) | [1](runs/wrinkle.0000.jsonl) | 12 | 0 | 0 | 0 |
| [wrinklecpu](configs/wrinklecpu.json) | [1](runs/wrinklecpu.0000.jsonl) | 1 | 0 | 0 | 0 |
| [benddrop](configs/benddrop.json) | [1](runs/benddrop.0000.jsonl) | 16 | 13 | 0 | 0 |
| [spreadgrip](configs/spreadgrip.json) | [1](runs/spreadgrip.0000.jsonl) | 12 | 3 | 6 | 0 |
| [spreadstep](configs/spreadstep.json) | [1](runs/spreadstep.0000.jsonl) | 21 | 7 | 3 | 1 |
| [spreadfilm](configs/spreadfilm.json) | [1](runs/spreadfilm.0000.jsonl) | 4 | 2 | 2 | 0 |

Regenerate with `python -m scripts.spread_report`.
