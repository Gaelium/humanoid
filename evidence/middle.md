# F38j · the spring that improved light loads regressed on the vacuum

![Assisted chores under the Middle spring](figures/middle.svg)

Change the idealized spring and the matched inverse command together.
Hold drive, clocks, effective mass, reach, stepping and household starts
at their [prior values](serial.md). Middle passes 210/240 at 4 kHz and
77/80 on the 8 kHz mechanical subset. At 4 kHz every failure is a
late trigger. At 8 kHz the three failures are wet rack grips. These
are paired development cases with assisted starts and no held-out homes.

| Task | kHz | Staged | Middle | New misses | Cleared | Max drift (mm) | Spring (N) | Deflection (mm) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Stick | 4 | 96/96 | 66/96 | 30 | 0 | 3.460 | 35.150 | 2.597 |
| Stick | 8 | 32/32 | 32/32 | 0 | 0 | 3.426 | 35.149 | 2.597 |
| Level | 4 | 24/24 | 24/24 | 0 | 0 | 6.718 | 34.926 | 2.589 |
| Level | 8 | 8/8 | 8/8 | 0 | 0 | 6.669 | 34.925 | 2.589 |
| Bevel | 4 | 24/24 | 24/24 | 0 | 0 | 7.306 | 34.925 | 2.589 |
| Bevel | 8 | 8/8 | 8/8 | 0 | 0 | 6.659 | 34.904 | 2.588 |
| Counter | 4 | 24/24 | 24/24 | 0 | 0 | 4.518 | 35.291 | 2.601 |
| Counter | 8 | 8/8 | 8/8 | 0 | 0 | 3.628 | 35.301 | 2.602 |
| Load | 4 | 24/24 | 24/24 | 0 | 0 | 9.740 | 35.775 | 2.617 |
| Load | 8 | 7/8 | 6/8 | 1 | 0 | 10.967 | 35.781 | 2.618 |
| Unload | 4 | 24/24 | 24/24 | 0 | 0 | 8.239 | 35.948 | 2.623 |
| Unload | 8 | 8/8 | 7/8 | 1 | 0 | 10.346 | 35.849 | 2.620 |
| Sink | 4 | 24/24 | 24/24 | 0 | 0 | 5.681 | 35.263 | 2.600 |
| Sink | 8 | 8/8 | 8/8 | 0 | 0 | 5.593 | 35.256 | 2.600 |

Each row pairs identical ordinals, motor assumptions and modes at one
rate. The [table](middle.csv) includes source IDs, clocks, press, tracking,
guide, current, load and motion fields. Level and Bevel use the Swiffer.
M uses the known scene and reference, E adds execution uncertainty and
A includes the observation path. The 8 kHz subset contains M only.

## Motion and drive margins

| Task | Shaft mm/s | Slider mm/s | Wrist N m | Reserve N m | Duty ratio | Base margin mm | Wheel slip mm |
|---|---:|---:|---:|---:|---:|---:|---:|
| Stick | 26.118 | 21.751 | 4.959 | 0.059 | 0.640 | 69.063 | 0.291 |
| Level | 26.137 | 21.742 | 5.292 | 1.008 | 0.524 | 58.373 | 0.264 |
| Bevel | 26.110 | 21.736 | 4.958 | 1.029 | 0.530 | 59.680 | 0.245 |
| Counter | 25.983 | 21.684 | 2.045 | 1.936 | 0.537 | 82.691 | 0.203 |
| Load | 25.908 | 23.074 | 2.747 | 2.393 | 0.542 | 82.687 | 0.507 |
| Unload | 25.931 | 22.227 | 2.793 | 2.394 | 0.558 | 85.574 | 0.456 |
| Sink | 25.940 | 21.702 | 2.272 | 2.568 | 0.632 | 87.100 | 0.194 |

Use the worst value of each metric over both grids. The extrema
can come from different starts. Duty ratio uses the existing motion
envelope. Base margin is the simulated tip margin. None of the sampled
drives exceeds its gate. The peak spring reaction is
35.9477 N per jaw on midrack-0042-85a7ce93, only 0.0523 N below the gate.
That reserve is much smaller than the [modeled force errors](cell.md).

## Changed limits

- M has 0 late travel failures in 32 with peak 1.526 mm.
- E has 14 late travel failures in 32 with peak 2.153 mm.
- A has 16 late travel failures in 32 with peak 1.993 mm.

Four of the misses also exceed the sampled switch limit. They
share seed 41095 and E mode with all four face and motor combinations.
The [traced releases](trigger.md) hold the feedback delay fixed.

| Ordinal | Task | Motor | Pad | Staged (mm) | Middle (mm) | Middle at 4 kHz (mm) |
|---:|---|---|---|---:|---:|---:|
| 110 | Load | M1 | Step | 1.654 | 10.967 | 9.676 |
| 111 | Load | M6 | Step | 10.904 | 10.826 | 6.044 |
| 134 | Unload | M1 | Step | 2.152 | 10.346 | 5.283 |

All three are the 220 mm disc on the stepped face with 28 mm aim.
Case 111 already failed at that rate. Cases 110 and 134 newly fail.
The [delay comparison](clock.md) keeps the original spring on 111
and the paired unload. Do not select a clock from the contact outcome.

## Replays

Maximum slip increase matched wirefine-0038-b959f5d6 and midfine-0038-6fecebd8. Maximum late travel
increase matched wiretools-0128-25836ff4 and midtools-0142-44ec49df. All four frozen-source CPU repeats
reproduced every original asset hash, outcome, event list and metric.
See [local replay checksums and commands](middle_repeat.json). No
repeat is added to the 320 paired starts.

Regenerate with `python -m scripts.middle_report`. The [comparison code](../scripts/middle_report.py)
requires the full F38h controls including fourteen reused motions.
The source rows below count attempts, including interruptions separately.

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [midrack](configs/midrack.json) | [1](runs/midrack.0000.jsonl) · [2](runs/midrack.0001.jsonl) · [3](runs/midrack.0002.jsonl) · [4](runs/midrack.0003.jsonl) · [5](runs/midrack.0004.jsonl) | 48 | 48 | 0 | 0 |
| [midwash](configs/midwash.json) | [1](runs/midwash.0000.jsonl) · [2](runs/midwash.0001.jsonl) | 24 | 24 | 0 | 3 |
| [midtools](configs/midtools.json) | [1](runs/midtools.0000.jsonl) · [2](runs/midtools.0001.jsonl) · [3](runs/midtools.0002.jsonl) · [4](runs/midtools.0003.jsonl) · [5](runs/midtools.0004.jsonl) · [6](runs/midtools.0005.jsonl) | 168 | 138 | 0 | 17 |
| [midfine](configs/midfine.json) | [1](runs/midfine.0000.jsonl) · [2](runs/midfine.0001.jsonl) · [3](runs/midfine.0002.jsonl) · [4](runs/midfine.0003.jsonl) | 72 | 69 | 0 | 0 |
| [midfinewash](configs/midfinewash.json) | [1](runs/midfinewash.0000.jsonl) | 8 | 8 | 0 | 3 |
