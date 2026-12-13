# F35h · lifting and spreading a freely dropped sheet

One of two starts passes both resolutions and both slide
friction settings. The other misses by 0.100016 mm in
one condition. All eight spreads finish above 99.98%
projected coverage. A visible flat finish alone misses
that failure. These are paired development trials with
known wrist motion and a specialist contact surface.

![Shift under both hands and projection over time](figures/drumload.svg)

## What changed

The 240 × 320 mm sheet drops onto an uninterrupted table.
Both hands remain above it for 3 s and descend over 1.8 s.
The two drop shapes have the same seed and different initial
shapes. In each pair the saved drop geometry metrics and all
101 speed observations from 2 to 3 s agree exactly with the
guided control. Both force windows record 0 N. All eight
meet the final 100 ms of the rest test with a worst 95th
percentile speed of 49.326 mm/s against 50. None is a pile.

Compare the locked cylinders of F35e with the same radius
(9 mm), span (44 mm), μ = 1.10, support (950 N/m),
damping (88 N·s/m) and commands on M1. The latter uses
116.33 g slides, Early springs, centered pins and two local
jaw command slots. Hard and slide bracket uncertain slide
friction, with the rotor treatment held fixed. The full
hand mass and packaging of these cylinders are unverified.
The 10 mm mesh uses fourth-order pressure sampling at
48 kHz, the 5 mm mesh second order at 96 kHz. These are
joint sensitivity changes. They cannot isolate mesh error.

| Motor case | Start | Pitch (mm) | Friction | Guided shift | Motor A | Motor B | Peak pressure (kPa) | Slide peak (mm/s) | Gain (pp) | Result |
|---:|---:|---:|---|---:|---:|---:|---:|---:|---:|---|
| 0 | 1 | 10 | hard | 9.88 | 6.76 | 0.30 | 61.28 | 23.17 | 42.12 | Pass |
| 1 | 1 | 10 | slide | 9.88 | 8.62 | 0.30 | 56.75 | 24.89 | 42.12 | Pass |
| 2 | 5 | 10 | hard | 14.16 | 5.14 | 5.74 | 62.48 | 23.09 | 42.09 | Pass |
| 3 | 5 | 10 | slide | 14.16 | 4.16 | 7.02 | 57.33 | 25.15 | 42.09 | Pass |
| 4 | 1 | 5 | hard | 5.57 | 7.09 | 9.03 | 42.83 | 36.75 | 43.95 | Pass |
| 5 | 1 | 5 | slide | 5.57 | 7.26 | 8.89 | 42.84 | 36.21 | 43.95 | Pass |
| 6 | 5 | 5 | hard | 15.53 | 11.82 | 9.65 | 53.71 | 36.27 | 44.88 | Pass |
| 7 | 5 | 5 | slide | 15.53 | 12.10 | 9.46 | 55.05 | 35.88 | 44.88 | slide |

## Why the last attempt fails

Shifts are in mm. At 2.08 s after descent, keep the original
material points within the contact radius plus 2 mm of either
finger in each pair. Measure their displacement relative to
the pair midpoint through 3.35 s. Take the 90th percentile at
each sample, then the maximum. Patch membership ranges from
4 to 49 vertices, which makes coarse comparisons sensitive to
sampling. Guided shift is the larger of the two hands. The
12 mm rule applies to lift. Later shape change is recorded
separately as carry motion in the [table](drumload.csv).

On start 5 at 5 mm, the two motor hypotheses give 11.824
and 12.100 mm. Both hands retain the minimum opposing force
throughout the scored hold and carry windows on every run.
Minimum high point on either side during hold is 74.50 mm.
No recorded triangle intrusion, residual force or retreat
failure. The smallest final separation exceeds 121 mm. The
shift flag includes elastic deformation and rolling of the
sheet around a stationary contact. F35i measures tangential
motion relative to each original finger on both this package
and the shared 64 mm tip. No physical friction, durability,
dish or tool qualification for these cylinders.

## A 67.4 s record of the guided controls

The [cut list](waitfilm.json) identifies independent
recordings, each including the entire drop through retreat.
Every state digest, event list and complete measurement map
matches its original control despite a different source
revision. The recorded passes are repeats, excluded from
the eight powered attempts. The area trace holds the last
quarter-second sample or an extra phase checkpoint. The
12 mm lift verdict first appears at 8.15 s.

| Cut (s) | Recorded attempt | Original attempt | Pitch (mm) | Shift (mm) | Decision |
|---|---|---|---:|---:|---|
| 5.0–20.8 | waitfilm-0000-3f56b985 | spreadwait-0002-5d26dc08 | 10 | 14.159 | fail |
| 25.8–41.6 | waitfilm-0001-d89b7485 | spreadwait-0003-a0296e48 | 10 | 9.881 | pass |
| 46.6–62.4 | waitfilm-0002-8c361dea | spreadwait-0007-a91401a9 | 5 | 5.572 | pass |

The local file is `.local/free-drop.mp4`. All three
takes use guided fingers. The powered results are tabulated
above. The last card is a comparison, without footage of a
powered pickup. No cloth constraints or edited-out failures.

## Reproduction

Use the [isolated setup](../accelerated/README.md). The
published configs pin the historical simulation sources. For
independent repeats use the replay commands in the records.
For example, the failure can be run with

```bash
bash scripts/gpu-run.sh replay drumload-0007-9338f54d
```

With the exact local captures and their traces, run
`python -m scripts.drop_cut` to regenerate the cut. With
the manifest and compact records, run `python -m
scripts.drum_report` to regenerate the plot, table and text.
Do not overwrite an earlier take on a digest mismatch.

## Device measurements

8 CUDA trials on NVIDIA GeForce RTX 4070 Laptop GPU, each with device-resident
states, nonzero compute-process allocation and CUDA event timing.
Across 23,789 readings the device averaged 96.7% utilization.
Maxima were 100%, 71 °C, 47.7 W and 396 MiB for the process.
The whole device used up to 1037 MiB. Host worker peak was
1232.1 MiB. The driver reported
22 software and 0 hardware thermal samples.
Recorded guard waits totaled 1.4 s.
Process and board peaks are sampled. Utilization includes other clients.
Timing excludes setup and includes synchronization and pacing.
CPU evaluations ran concurrently on this laptop. Rates are
indicative of this workload. [Environment and limits](../accelerated/README.md).

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [spreadwait](configs/spreadwait.json) | [1](runs/spreadwait.0000.jsonl) | 8 | 3 | 2 | 2 |
| [drumload](configs/drumload.json) | [1](runs/drumload.0000.jsonl) | 8 | 7 | 0 | 1 |
| [waitfilm](configs/waitfilm.json) | [1](runs/waitfilm.0000.jsonl) | 3 | 2 | 0 | 0 |
