# cxcloth09 · Full-stack pile pickup

## CPU controls and the radius artifact

**The original contact sites can make different end radii appear
identical.** The [CPU kernel controls](results/cxcloth09_kernel.json)
placed a barrel above the fifth longitudinal vertex row of the
nominal cuff. Both radii give the same integrated load with original
sites. The native kernel and an independent per-site force evaluation
agree within tolerance for each stencil. The discrepancy arises when
choosing where to sample.

| Rule | R2 normal sum, N | R8 normal sum, N | Largest scalar discrepancy with production kernel, µN |
|---|---:|---:|---:|
| Original | 0.632933 | 0.632933 | 8.47 |
| Stagger12 | 0.376102 | 0.599015 | 11.02 |

The table uses double precision per-site evaluations. The barrel
travels along its axis, so the relative normal velocity is zero on
the loaded arc. Take distances in mm, effective radius r = R + 2,
indentation d = 0.1, and distance x across the axis. The pointwise
penalty is proportional to

    max(0, r − √((r−d)² + x²)).

At x = 0 it equals d for either end. Everywhere else inside the band
it strictly increases with r because the radial derivative is
1 − (r−d)/√((r−d)² + x²) > 0. The available half-width
√(2rd−d²) rises from 0.889 to 1.411 mm. Both values fall below the
1.988 mm spacing of consecutive original sample rows. Only the
central row receives any load. The active patch remains within the
constant-width cuff and the barrel span. The continuum normal sum
must therefore be higher on R8. This geometric deduction is a
post-analysis check. The result supplies no preferred physical radius.

All four [synthetic cases](kernel_control.py) passed two successive
shear updates and complete separation. Across those observations
the largest vertex component error was 0.732 µN and maximum force
balance residual norm was 0.017 µN, rounding up. The normal tolerance
includes both absolute and relative terms. The CPU controls used
native MuJoCo 4.1.0 for machine setup and Warp CPU for the production
hand kernels with CUDA hidden.

The [setup checks](results/cxcloth09_setup.json) verified all ten
prescribed paths with no reference refusals. All retain 172.47 mm
minimum reference reach margin and 0.736 peak speed ratio. Original
and staggered rules use 41,883 and 48,153 sites respectively, with
4,429 and 10,699 on the top. Their fixed accumulation bounds are
4,532,436 and 4,570,056, both below 2²³. The 56 mm hand focus adds
6,270 sites while preserving all 10,644 vertices, original robot
assets, shape-function areas and lower-layer sites.

## First supervised GPU profile

The [protocol](protocol09.md) and [worker](coupled_study.py) were
registered at `a6c252bcae003f52e130a5f53edf540d1354ad5f`.
[Two R2 blocks](results/cxcloth09_nodes2_profile.json) ran at
`8d9b6704d011e6a3a38c56d5d3a6454b9cc4efe2` on the RTX 4070
Laptop GPU. All 282 exchanges matched the archived reaction bytes.
The 16,920 shell substeps covered 70.5 ms of settling after the
rigid approach, ending before finger contact. This checks the
clock, graph, persistence and unloaded control. It cannot validate
the loaded response or establish a transfer rate for a full attempt.

The outer supervisor recorded 54.70 s elapsed, 15.04 s rest,
97% peak GPU activity, 192 MiB peak process allocation, 7,043 MiB
minimum free, 53.84 W peak device power and peak temperatures of
56 °C GPU and 90 °C CPU package. Inside the worker, shell setup
including compilation took 24.25 s and the instrumented interval
took 26.76 s, including 4.04 s of device guard waits. These times
overlap the supervisor rests. No hardware thermal flags occurred.
The inner meter observed 90 software thermal samples and paced 144
groups. The first two local blocks occupied about 2.3 MiB, including
the pre-contact camera geometry.

Follow the [registered commands](protocol09.md#execution-and-resumption)
with the existing host journals. Keep all full state, continuous
render geometry, input records and thermal logs local. The CPU
setup and kernel invocations took 7.39 and 13.48 s under the outer
guard. The original pile pickups still fail. Setup and profiling
do not count as new attempts.

## First resumption and CPU thermal stop

The first continuation began at 02:41 UTC on the same revision. It
replayed the 282 active controls and produced thirteen more linked
blocks. The supervisor aborted on a 95 °C CPU package sample after
114.75 s elapsed, including 47.35 s of rests. Peak GPU temperature
was 59 °C with 98% peak activity, 192 MiB peak worker allocation and
7,043 MiB minimum free. The failed invocation has its own retained
start and telemetry. Files 0000 through 0014 cover the planned
prefix through tick 40,400 at 10.10 s. A subsequent resumption
must authenticate them and reconstruct the rigid state. No loaded
result or pickup score follows from these early blocks.

## R2 control through first Lift · 16 December 2026 UTC

**The original top contact failed to engage the outboard finger.**
The [Grip record](results/cxcloth09_nodes2_grip.json) reproduces all
9,682 historical exchange reductions through tick 47,200 byte for
byte. No top acquisition sample passed. The pads met at 11.44450 s
and the monitor recorded collision at 11.44 s. Grip is an early
diagnostic. This adds no full attempt or household success.

### Execution and verification

Only the first of [four supervised invocations](results/cxcloth09_nodes2_jobs.csv)
exited cleanly. Preserve the three CPU thermal aborts as failed jobs.
The first two invocations ran at `8d9b670`. The last two used the
process-local CUDA blocking wait at
`b41dca15cc72dff7d7474d3377df9b6a6921ee39`. The worker's registered
physics and input digests stayed fixed. The last invocation saved its
terminal diagnostic at 03:03:56.075 UTC and printed the result. At
03:03:57.386 UTC the supervisor aborted on 94 °C CPU package
temperature. A complete saved measurement can coexist with a failed
job. Keep both outcomes.

| Invocation | New saved exchanges | Last tick | Blocks so far | Elapsed s | Rest s | CPU / GPU peak °C | Exit |
|---|---:|---:|---:|---:|---:|---:|---:|
| Profile | 282 | 37,800 | 2 | 54.699 | 15.040 | 90 / 56 | 0 |
| Resume | 2,600 | 40,400 | 15 | 114.751 | 47.345 | 95 / 59 | −9 |
| Blocking resume | 5,200 | 45,600 | 41 | 166.385 | 42.406 | 95 / 58 | −9 |
| Blocking resume | 1,600 | 47,200 | 49 | 69.352 | 18.171 | 94 / 58 | −9 |

The campaign consumed 405.187 s across those invocations, including
122.962 s of supervisor rests. This includes replay and recovery
overhead and excludes time between jobs. Each saved exchange appears
once. The intermediate block counts follow from the next verified
restart offset. Peak GPU allocation was 192 MiB and minimum free
memory 7,043 MiB.

A separate [CPU audit](coupled_audit.py) reopened the original
journal and required the [cxcloth05](results/cxcloth05_0.json)
immutable input hashes. It compared the complete reaction bytes
directly, checked all 49 linked blocks and shell clocks, and verified
the accumulated 580,920 substeps. At each boundary it matched the
stored world coordinates to the shell state and each reported force
to its original channel. It checked 485 coverage samples by count,
450 observer records by clock and load, and recomputed motion and
closure summaries. It matched 296 film time slots and 13 frame
geometries coinciding with full state saves. The terminal rigid
digest matched the last saved state digest. This check does not
regenerate the rigid dynamics or every substep velocity field.

The [audit passed](results/cxcloth09_nodes2_audit.json) in 1.54 s
including 0.05 s rest, with 71 °C CPU peak. It ran on the working
tree at `9f50c0d` with the audited file digest in the summary. The
supervisor exit code is an independent record. Recheck the numerical
artifact in the original runtime with CUDA hidden.

```bash
source scripts/gpu-env.sh
taskset -c 28 nice -n 10 "$GPU_PYTHON" -m cx.cool unittest tests.test_cxcloth_coupled_audit
taskset -c 28 nice -n 10 "$GPU_PYTHON" -m cx.cool cxcloth.coupled_audit nodes2
```

### Failure mechanism

In the pre-impact window, the inboard reaction dropped to at most
10⁻¹² N on 2,894/4,978 exchanges. It exceeded 1 mN on 1,808
exchanges and peaked at 36.18 mN. The outboard and lower articles
gave zero measured normal load throughout Grip. Neither the 4 kHz
check over the last 480 exchanges nor the 24 original acquisition
samples showed bilateral load of at least 50 mN.

The 200 Hz probe found 6.296 mm of inboard relative travel, including
6.291 mm along closure. This integrates only 415 ms of adjacent
matched observations, covering 99.76% of sampled normal impulse.
The [original rigid travel](results05.md) includes unloaded motion,
so it is longer. The opposing pad's relative travel is unresolved.
Peak outward motion of the median free edge was 0.00353 mm, and
the mass-weighted body excursion was below 0.00044 mm. Neither
direction reached 4 mm for 20 ms. Maximum rise over the front 16 mm
was 0.00341 mm or less. These observations favor intermittent
sliding over an almost stationary top. The sampled unrefined
region remained at least 22.26 mm clear. The [independent area
test](results11.md) checks whether any cloth entered the pinch.

## R2 matched pressure sites · 16 December 2026 UTC

**Stagger12 passed the continuity gate under two-way feedback.
The acquisition still failed.** The number of complete dropouts
fell by 2,882 of 2,894, a 99.59% reduction against a required
75%. Both runs recorded the same single collision event at 11.44 s
and a positive 22.26 mm minimum sampled clearance to the unrefined
region. The first mapped pad collision moved one tick later, from
45,778 to 45,779. Neither run registered an outboard top or lower
load in Grip. Both failed all 24 required acquisition observations.

| R2 diagnostic | [Original nodes](results/cxcloth09_nodes2_grip.json) | [Stagger12](results/cxcloth09_stagger2_grip.json) |
|---|---:|---:|
| Complete inboard dropouts, first 4,978 ticks | 2,894 | 12 |
| Inboard >1 mN, same interval | 1,808 | 4,764 |
| Peak inboard normal, same interval, mN | 36.18 | 11.62 |
| Inboard normal impulse, same interval, mN·s | 6.836 | 10.771 |
| Inboard >1 mN, full 6,400 Grip ticks | 1,808 | 6,186 |
| Inboard normal impulse in Grip, mN·s | 6.836 | 14.719 |
| Matched probe impulse | 99.76% | 99.88% |
| Matched adjacent intervals, ms | 415 | 1,540 |
| Relative travel on these intervals, mm | 6.296 | 18.057 |
| Outward median edge excursion, mm | 0.00353 | 0.000782 |
| Bilateral ≥50 mN, final 480 ticks | 0 | 0 |

The runs share identical input scene, article mesh, initial state
and trajectory digests. Only the hand contact sites changed. Reaction
reductions first differed at 10.203 s. Stagger12 yields a smaller
peak normal force while resolving a larger impulse. Its inboard pad
now exceeds 1 mN in all 1,422 ticks after the fixed comparison window.
The additional measured relative travel includes many more loaded
intervals. Comparing the two totals as a change in a single point's
slip would be misleading. In the staggered run, 18.000 mm of the
18.057 mm measured relative travel lay along closure. Neither the
edge nor the body showed sustained movement by one thickness.

The [shape](results11.md) and [signed force](results12.md)
checks show why persistent loading is insufficient. The sampled cuff
remained below the pinch and the top was still being pressed downward
during the last 120 ms. Use stagger12 for the next paired aim and
depth diagnostics. Preserve both original and modified controls.
The result gives no credit for selecting a radius or transferring
the hand to measured textiles. These time samples come from one
matched development scene.

The [first invocation](results/cxcloth09_stagger2_jobs.csv) at
`9f50c0d` saved 42 blocks through tick 45,800 before a CPU thermal
abort at 97 °C. A verified restart at `af8a540` restored 8,282
exchanges, produced the remaining 1,400 and exited cleanly. The
49-block chain covers 580,920 shell steps. In total, the supervisor
measured 311.572 s including 75.231 s of rests, GPU peak 59 °C,
192 MiB peak allocation and at least 7,044 MiB free. Startup, cache,
resumptions and machine temperatures differed between runs. These
are operating costs, with no matched speed claim. The jobs were
`bash cx/gpu.sh cloth-block-stagger2-grip` and the same command with
`-resume` after the stop, subject to the [original guards](protocol09.md).
