# cxpace01 · Guarded pacing measurements

[Protocol, promotion and thermal controls](PACING.md).
The independent units for each step are two work types in reversed
time order. These are local timings, not independent estimates of
household success or a population confidence interval.

## Device, 1:7 → 1:5

**Pass at 1:5.** The [first four matched observations](results/cxpace01_cloth_04.json)
took 381.02 s at 1:7 and 279.70 s at 1:5 during the measured work.
Throughput increased 36.2%. This is a 26.6% reduction in elapsed
time. It includes rigid replay, all thermal rests during the
solve, contact computation and verification. It excludes setup,
private copies, deliberate idle controls and process startup.

| Load | Work/rest | Work s | Idle median °C | Package p95 / max °C | Worker max °C | GPU max °C | Peak activity |
|---|---:|---:|---:|---:|---:|---:|---:|
| deep8 | 1:7 | 197.47 | 51 | 58 / 82 | 59 | 44 | 66% |
| deep8 | 1:5 | 141.35 | 51 | 58 / 80 | 61 | 44 | 56% |
| both8 | 1:5 | 138.35 | 51 | 59 / 77 | 60 | 45 | 53% |
| both8 | 1:7 | 183.55 | 51 | 58 / 83 | 61 | 44 | 54% |

Each run matched 9,482 restored exchanges and the recomputed
200-exchange loaded block through Grip, including its exact
checkpoint chain. Each used 192 MiB peak device allocation.
At least 7,206 MiB remained free. The mean increase in package
p95 relative to idle was 0.5 °C greater in the faster runs.
Mean off-lane load changed by −0.016 CPU. No temperature or
throttling termination. Peak utilization covers the whole GPU.
No full-carry throughput or new garment score follows.

The first CPU control includes an independently anticipated
pulse at 15:51:56 UTC. Retain all pauses in the primary score.
Report a secondary sensitivity subtracting the known 60 s
hold and the eight-second lead from this control alone.
This intentionally overcorrects if some of the time was
already owed to other rests. Never use that calculation to
reverse a failed promotion.

## Native, 1:7 → 1:5

**Do not promote from this series.** On the [registered score](results/cxpace01_cpu_04.json)
the 1:7 cup control reached 85 °C just 0.256 s after a run
decision, when CPU 28 was at 45 °C. Work and background
effects cannot be separated at this resolution. The low worker
reading alone cannot exempt that sample.

| Setting | Timed drawer s | Timed cup s | Timed total s | Entire supervised runs s |
|---|---:|---:|---:|---:|
| 1:7 | 187.02 | 188.22 | 375.24 | 645.09 |
| 1:5 | 81.85 | 99.24 | 181.08 | 641.26 |

Both exact outcomes survived. The nominal 2.07× ratio includes
an anticipated 88 °C pulse during drawer control at 15:51:56 UTC
after 8.183 s rest. Removing the declared 68 s gives 1.70×.
Subtracting an additional 60 s for the cup high as a separate
diagnostic gives 1.37×. Neither is a new measured success.

[All four complete traces](results/cxpace01_cpu_full_exposure.json)
show the 15 s idle operation lasted 100.84 to 352.09 s.
It included a separate 93 °C spike during the 1:5 drawer control
period before solving. CPU 28 was 49 °C with 2.59 other CPUs
busy, after 3.671 s of requested rest. Nine of 14 high samples
on that launch followed ≥2 s of rest. The previously scored
central 10 s of idle missed this event. Wall time from initial
supervisor samples to exit differed by only 0.6% in aggregate.
Keep the higher workload speed and the poor overall result
separate. Use the [one registered replication](PACING_REPEAT.md)
with a deadline and veto over the entire trace.

A later partial check on a separate garment setup at 16:21:56.782
UTC showed no ≥76 °C log entry in the predicted interval. The
extra hold still ran from 16:21:48.516 through 16:22:02.823.
Do not assume that every forecast recurs.

## Device, 1:5 → 1:3

**Reject 1:3 and keep 1:5.** Both loaded blocks still matched
the reference. The [complete eight-run audit](results/cxpace01_cloth_full.json)
shows 251.66 s vs 226.19 s in aggregate, an 11.3% gain for
the faster schedule. The two outcomes diverged.

| Block | 1:5 s | 1:3 s | Speedup | Package p95 °C at 1:3 | Worker / GPU peak °C at 1:3 |
|---|---:|---:|---:|---:|---:|
| deep8 | 126.70 | 140.36 | 0.90× | 59 | 61 / 46 |
| both8 | 124.96 | 85.82 | 1.46× | 60 | 61 / 46 |

On deep8 the package reached 85 °C in a runnable interval.
The worker was at 48 °C, but those samples cannot determine the
heat source. This triggered the full 60 s pause. Elapsed time
rose 10.8%. Both the exposure and per-case timing gates failed.
Including initialization, idle and shutdown for these two
blocks gives 329.48 vs 288.97 s. Keep the failed promotion.
Do not run 1:2 or 1:1 on this ladder.

Use `cx.native_repeat device` to read and recheck the eight
complete local traces. Test the accepted 1:5 setting on long
R8 continuations with `--qualified`. Publish the resulting
effective rate separately from these loaded replay numbers.

## Native replication, 1:7 → 1:5 after Firefox was closed

**Pass this step.** The [four verified repeats](results/cxpace02_first.json)
have idle intervals from 15.023 to 15.199 s. Timed work fell from
257.39 to 203.28 s, 1.266× throughput. Complete supervised times
fell from 297.01 to 241.63 s, 1.229×. Drawer speedup was 1.296×,
cup 1.242×. Each gained 1 °C in package p95 relative to its idle
median. All complete job peaks were ≤82 °C and worker peaks
≤61 °C, with no throttle increments.

The [operator's environmental change](THERMAL_CHANGE.md) and
the idle control correction are both relevant. Compare ratios
inside this repetition. The earlier series remains a failed gate
and cannot establish the contribution of Firefox by itself.
