# When the object moves after the first image

G9 development trial, simulation only. One block, one spoon and one
empty cup, each with a known category, on an open counter. The same two-arm
mobile robot with short ends on both hands starts at stow. A lateral
load acts on a free object for 120 ms, beginning at 0.42 s or 2.23 s.
The unforced starts use the same wait. Motion begins at 3.5 s.
Force pulses and starts repeat deliberately. These are nine paired
conditions, not independent draws from a population of homes.

![Elapsed time, object shift and excess support loads](figures/recovery.svg)

## A second look helps only while its information is current

| Input | Early | Late | Still | First pass | Final | Warnings | Retries | Median sim, s |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Reference | 3/3 | 3/3 | 3/3 | 9/9 | 9/9 | 0 | 0 | 23.11 |
| Known scene | 3/3 | 3/3 | 3/3 | 9/9 | 9/9 | 0 | 0 | 23.11 |
| One view | 0/3 | 0/3 | 3/3 | 3/9 | 3/9 | 6 | 0 | 23.10 |
| Timed view | 3/3 | 0/3 | 3/3 | 6/9 | 6/9 | 3 | 0 | 23.10 |
| Stop + retry | 2/3 | 2/3 | 3/3 | 3/9 | 7/9 | 6 | 6 | 44.11 |

M and E plan from measured post-load geometry. Their complete
reference commands match. E and the three A policies start motion
from identical full states within each condition. A uses a category
hint and simulated onboard depth. The first images match. The timed
view comes at 1.75 s. The grip response starts with the same motion
as the single view, opens on warning, undoes the empty approach and
takes another image from stow. State hashes link retreat and restart.
The delayed channels are 20 ms each for drive and hand readout.
Warnings have authority only for the last policy. M has no delayed
warning channel. Columns include failed attempts and failed retries.
Interventions 0. Planning and sensing took
0.08–6.87 s of wall time across all policies, outside the
simulation clock. Computation latency in a changing scene remains untested.

## Six stops, four credited recoveries

| Move | Shift Y, mm | First alarm, s | Open at, s | Back out, s | Min gap, mm | Tip reserve, mm | Peak extra, N | End error, mm | Time, s | Credit |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| block early | -92.3 | 13.715 | 13.720 | 11.33 | 27.67 | 79.1 | 0.9 | 1.36 | 44.65 | yes |
| block late | -92.3 | 13.715 | 13.720 | 11.33 | 27.67 | 79.1 | 0.9 | 1.36 | 44.65 | yes |
| spoon early | -88.9 | 14.025 | 14.030 | 11.64 | 6.43 | 78.0 | 2.6 | 0.39 | 45.34 | yes |
| spoon late | -88.9 | 14.025 | 14.030 | 11.64 | 6.43 | 78.0 | 2.6 | 0.39 | 45.34 | yes |
| cup early | -87.8 | 13.375 | 13.380 | 11.23 | 62.11 | 0.0 | 161.8 | 2.18 | 44.11 | no |
| cup late | -87.8 | 13.375 | 13.380 | 11.23 | 62.11 | 0.0 | 148.9 | 1.59 | 44.11 | no |

All six first warnings were narrow openings. The measured minimum
includes overtravel after the open request. The successful withdrawals
and pickups do not erase earlier physical limit violations. For the
early cup, the 30 mm support criterion first failed at 11.970 s.
The command to close began at 12.530 s. The gap triggered opening
at 13.380 s, after the approach had already loaded the cup.
Peak slider speed reached 47.0 mm/s. The final cup error was
2.18 mm. The trial still fails. Low support margin measures
loss of reserve in the filtered wheel reactions. It does not establish
that the chassis overturned. Force is sampled table load above static
weight at 200 Hz. It is neither a skin force nor a calibrated impact.

9 of 11 failures included a sustained collision.
All involved the single view or the timed view. The two pads can hit
one another if closed on air. A small negative calculated gap represents
soft contact in the solver. Test a pre-descent visual check before
changing finger shape. Retain an independent physical travel and load
limit. A safe physical recovery is unresolved.

The 8 mm motion monitor covers approach, entry to withdrawal and
retreat. It omits the interior of the aborted closing interval.
Neither the state checks nor these simulated sensors authorize use
around people or fragile objects. No household reliability estimate.

## Audit and replay

[All requests](recovery.csv) · [All closures](recovery_openings.csv) ·
[Source movies](retryfilm.json) · [Predeclared comparison](../paper/experiments.md)

The open command is a width. Closing uses a force request, so
the minimum gap is a measured outcome. Plant opening and the delayed
reading cover different intervals. The opening table preserves both.

| Original | Parent | Object | Load | Policy | Frames | Result |
|---|---|---|---|---|---:|---|
| `retryfilm-0000-cee3a0ba` | `bumpblock-0001-6fb36d84` | block | early | E | 463 | pass |
| `retryfilm-0001-d92b81d5` | `bumpblock-0002-73ea5410` | block | early | stale | 462 | fail |
| `retryfilm-0002-026fa1c2` | `bumpblock-0003-caf5c91c` | block | early | look | 462 | pass |
| `retryfilm-0003-c6d7fcb5` | `bumpblock-0004-326afeda` | block | early | recover | 893 | pass |
| `retryfilm-0004-d99e7dd7` | `bumpseek-0003-31ade1c6` | block | late | look | 462 | fail |
| `retryfilm-0005-c0c195e0` | `bumpseek-0004-8bfed797` | block | late | recover | 893 | pass |
| `retryfilm-0006-e687a994` | `bumpseek-0017-88e5adc7` | spoon | late | stale | 469 | fail |
| `retryfilm-0007-2c4294a6` | `bumpseek-0019-64f72431` | spoon | late | recover | 907 | pass |
| `retryfilm-0008-d8a4a3ac` | `bumpseek-0027-d5cfe3bb` | cup | early | stale | 460 | fail |
| `retryfilm-0009-56aa6813` | `bumpseek-0028-4ecb808d` | cup | early | look | 460 | pass |
| `retryfilm-0010-a18d8232` | `bumpseek-0029-c071635c` | cup | early | recover | 883 | fail |
| `retryfilm-0011-efa372f3` | `bumpseek-0039-e25e8ffe` | cup | still | recover | 460 | pass |

```sh
source scripts/env.sh
python -m robot.run replay bumpseek-0029-c071635c
python -m scripts.recovery_report
```

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [bumpblock](configs/bumpblock.json) | [1](runs/bumpblock.0000.jsonl) | 5 | 4 | 0 | 0 |
| [bumpseek](configs/bumpseek.json) | [1](runs/bumpseek.0000.jsonl) | 40 | 30 | 0 | 0 |
| [retryfilm](configs/retryfilm.json) | [1](runs/retryfilm.0000.jsonl) | 12 | 7 | 0 | 0 |
