# The same spread can fail the same way three times

[24 scored runs](repeat.csv) · [Eight triples](repeat_sets.csv) · [Earlier films](spread.md)

![Three repetitions per setting](figures/repeat.svg)

## F35a · four starts from the spread protocol

Three attempts per sum and start. All 24 reached the original
clock. We hashed 1,478 snapshots of material positions and
jaw poses at 100 Hz. The score comparison separately includes
all logged task measurements except the hash itself. Flags
include both event order and the pass or fail judgement.
Unobserved steps, driver versions and other devices remain
outside this check. The four starts were selected because
the previous recorded repeats disagreed.

| F27 case | Sum | Paths | Distinct flags | Distinct scores | Exact triple | Pair tolerance | Task passes |
|---|---|---:|---:|---:|---|---:|---:|
| 2 | float | 3 | 2 | 3 | no | 1/3 | 0/3 |
| 2 | fixed | 1 | 1 | 1 | yes | 3/3 | 0/3 |
| 3 | float | 3 | 3 | 3 | no | 0/3 | 1/3 |
| 3 | fixed | 1 | 1 | 1 | yes | 3/3 | 0/3 |
| 10 | float | 3 | 2 | 3 | no | 1/3 | 0/3 |
| 10 | fixed | 1 | 1 | 1 | yes | 3/3 | 0/3 |
| 4 | float | 3 | 1 | 3 | no | 3/3 | 0/3 |
| 4 | fixed | 1 | 1 | 1 | yes | 3/3 | 0/3 |

Exact means identical hashes, scores and flags for all three.
The pair tolerance uses the earlier [F27d protocol](../paper/experiments.md)
on every pair of repeats of that condition, including the
second against the third. Keep starts 2 and 3 on the R8 pad
separate. The other two use the locked cylinder.

## Physical and computational cost

Ranges include all outcomes. Device load, cooling and other
workers differ across runs. Memory is sampled peak process
allocation. Power is the maximum sampled board draw.

| Sum | Steps/s median | MiB | W | Max drift mm | Opposed effort N | Pad depth mm | Self depth mm |
|---|---:|---:|---:|---|---|---|---|
| float | 10,187 | 264 | 31.7 | 6.76–83.76 | 5.04–6.43 | 0.84–2.11 | 0.46–0.69 |
| fixed | 10,262 | 296 | 31.8 | 8.56–20.42 | 5.05–6.42 | 0.92–1.72 | 0.46–0.69 |

The fixed-point path accumulates signed contributions in
units of 2⁻³² N or N m. Both use the same tie rule, FP32
local forces, double positions, original guided hand and
surface checks. The one clean FP32 task result did not
repeat. None of the four repeatable trajectories cleared
the task. Keep the fixed accumulator for diagnostics.

## Where the four deterministic trajectories fail

| Start | Drift mm | Contact N | Pair mm/s | Travel mm | Flags on all three |
|---|---:|---:|---:|---:|---|
| 2 | 20.420 | 7.769 | 36.854 | 0.399 | slide |
| 3 | 14.010 | 5.589 | 36.289 | 0.348 | face_into_hand lost_fold slide |
| 10 | 13.946 | 5.436 | 43.944 | 0.916 | stale jaw_speed face_into_hand slide |
| 4 | 8.562 | 5.478 | 36.289 | 0.424 | face_into_hand |

Travel measures motion between neighbor updates. The 0.916 mm
reading exceeds half the 1.8 mm search padding. A face crossing
also fails at subthreshold pressure-sample depth. Inspect the
first crossing separately from indentation. Shorten the search
interval, refine contact sampling and separate those events
before changing grip force. Do not change the rejection gates.

## Comparisons with the four earlier films

Compare each new run only with the previous filmed trial of
its own start. The code revision and tie rule can differ. These
cross-version pairs do not enter the repeatability count.
See the CSV for all differences and source IDs.

| Film | FP32 within | Fixed within | Max drift change mm |
|---|---:|---:|---:|
| spreadfilm-0000-c64483f0 | 0/3 | 0/3 | 15.132 |
| spreadfilm-0001-b733ead5 | 0/3 | 0/3 | 70.463 |
| spreadfilm-0002-d3a61577 | 0/3 | 0/3 | 80.419 |
| spreadfilm-0003-2fefa351 | 0/3 | 0/3 | 3.243 |

## Device measurements

24 CUDA trials on NVIDIA GeForce RTX 4070 Laptop GPU, each with device-resident
states, nonzero compute-process allocation and CUDA event timing.
Across 16,714 readings the device averaged 93.4% utilization.
Maxima were 99%, 62 °C, 31.8 W and 296 MiB for the process.
The whole device used up to 940 MiB. Host worker peak was
884.4 MiB. The driver reported
66 software and 0 hardware thermal samples.
Recorded guard waits totaled 1.6 s.
Process and board peaks are sampled. Utilization includes other clients.
Timing excludes setup and includes synchronization and pacing.
CPU evaluations ran concurrently on this laptop. Rates are
indicative of this workload. [Environment and limits](../accelerated/README.md).


Two process interruptions are retained. The previous films
have their own ledger. Rebuild with `python -m scripts.repeat_report`.

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [sumrepeat](configs/sumrepeat.json) | [1](runs/sumrepeat.0000.jsonl) | 24 | 1 | 17 | 2 |
