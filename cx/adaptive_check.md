# cxpace04 · Timing evidence and recovery checks

The active cxrooms02 guard remains unmodified. The new policy
[registration](ADAPTIVE.md) is at
`9e8932531113ab4a1b418a05d45938f5e07e5481`. Its minute 182
freeze and [design-prefix replay](results/cxpace04_design.json)
precede the reserved interval. The first 178 minutes include
45 entering at 1:2 and 133 at 1:7. The temperature-only rule
would enter a faster stage on 123 of those latter minutes.
Drops occurred at 46, 119 and 178. Each of the first two had
a 5, 10 and 15 minute ramp back up. All six rises had five
minutes of follow-up without another high. Those windows
were used to design the rule. No speed gain was measured here.

## Why measure elapsed time

The [native qualification](results/cxpace02_native.json)
had identical results, frame counts and tape hashes for each
task across eight observations. This table includes all of
those runs, with one drawer and one cup per pair. It includes
the later 1:2 drawer that hit 87 °C and took 170.12 s. The
1:1 comparison failed. Leave the recorded decisions unchanged.

| Work / rest | Pairs | Mean elapsed seconds per pair | Mean worker CPU seconds per pair |
|---|---:|---:|---:|
| 1:7 | 1 | 257.39 | 28.26 |
| 1:5 | 2 | 195.97 | 27.96 |
| 1:3 | 2 | 136.77 | 27.95 |
| 1:2 | 2 | 170.45 | 28.34 |
| 1:1, rejected | 1 | 92.09 | 28.59 |

To reproduce, group the original `primary.rows` by ratio
and divide sums of `wall_s` and `cpu_s` by the number of pairs.
Each level includes observations from different adjacent
comparisons. The two pairs at 1:2 took 112.16 and 228.73 s.
Both the thermal rests and their uncertainty matter. With
these few observations there is no reliable ordering between
1:2 and 1:3 for long production work. The 1.51× pooled
timing ratio of 1:7 to 1:2 does not predict a recovery gain.

## Replay and independent checks

Use the original Python environment. The first command below
checks the finite-state rule, missing samples, chronological
accounting, actual unsuspended time, reaction to a sampled
high, binary reconstruction, original debt, aborted sensor
and counter reads and paired timing. It injects only synthetic
inputs into the original supervisory function with a mock
child. No host process is signaled.

```bash
python -B -s -m unittest tests.test_cx_adaptive tests.test_cx_adaptive_meter
python -B -s -m cx.adaptive_replay design
python -B -s -m cx.adaptive_replay forward
```

The replay commands need the existing local registration and
original launch. Do not run freeze again. The forward reader
requires 450 complete minutes and checks the training prefix.
The reader never controls a worker. A failed or incomplete
forward test does not qualify the timing trial.

## Bounded numerical validation

After the room job releases the lock and the forward test passes,
commit the forward report before the live timing experiment.
Recheck workers, storage, device availability and throttle
counters as for the original qualification. In the native
environment use these arguments for the single-use launch
and a separately guarded readback.

```bash
taskset -c 22 python -m robot.storage --gb 1.1 taskset -c 28 nice -n 15 python -B -s -m cx.adaptive_live run
taskset -c 22 python -m robot.storage --gb .6 taskset -c 28 nice -n 15 python -B -s -m cx.adaptive_live report
```

The [launcher](adaptive_live.py) fixes all fourteen choices,
verifies tracked sources and uses both project locks. It calls
the existing `cool.supervise` and all-core throttle watchdog.
The [observer](adaptive_meter.py) changes only the ratio offered
to the existing pacer. Its binary samples use the same observations
as the existing supervisor, including the worker readback and
off-lane scheduler counters. The 3 s window minimum uses time
with the process group unsuspended. It cannot distinguish time
runnable from actual scheduled CPU time. Keep worker CPU time
separate. Record each action from entry through numerical
comparison, including state capture. Tape decompression and
the independent readback are outside that interval. Preserve
the full supervised elapsed time too.

A failed or interrupted trial is retained in its original directory.
Do not remove files to rerun it. There is no automatic path
from a successful trial to deployment. This experiment neither
changes controls in flight nor grants faster device settings.
