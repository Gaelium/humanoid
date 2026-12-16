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

## A resolved pinch at first Lift · 16 December 2026 UTC

**The inward target and the extra 0.25 mm of closure together produced
a raised patch and cleared the machine checks through the first Lift
sample.** Neither change on its own did so. The 2 mm hand, pile,
dynamics and evaluator are unchanged. Read this as a matched interaction
on one development stack. None of the five Grip runs counts as
completing a task.

| R2 path | Outboard peak N | Both ≥50 mN / 6,400 | Acquisition / 24 | First interference tick | Peak front rise mm | Raised + loaded frames / 40 |
|---|---:|---:|---:|---:|---:|---:|
| [Nodes](results/cxcloth09_nodes2_grip.json) | 0 | 0 | 0 | 45,778 | 0.003 | 0 |
| [Stagger](results/cxcloth09_stagger2_grip.json) | 0 | 0 | 0 | 45,779 | 0.001 | 0 |
| [Aim](results/cxcloth09_aim2_grip.json) | 0.011 | 0 | 0 | 45,779 | 0.001 | 0 |
| [Deep](results/cxcloth09_deep2_grip.json) | 0.625 | 3,810 | 24 | 45,820 | 0.400 | 0 |
| [Both](results/cxcloth09_both2_grip.json) | 2.335 | 4,410 | 24 | None | 6.118 | 18 |

The inward aim at 0.85 mm compression first reaches the other jaw.
Its peak is still well below 50 mN. At 1.10 mm compression both
aims maintain bilateral loads for all 480 exchanges before Lift.
Yet the 1 mm target pushes the body 8.93 mm outward with no
qualifying patch and a collision. Moving the target 4.5 mm farther
in at the same depth still shifts the body 8.74 mm. Now the edge
moves 6.66 mm and some of the fabric rises. Both probes have 100%
impulse coverage with 1,825 and 1,110 ms of paired intervals in the
combined case. The first Lift opening of 7.911 mm contains 327.09 mm²
of qualifying material. The 18 positive frames are consecutive.

The [area reader](protocol11.md) and [force reader](protocol12.md)
agree with the recorded scores and link to identical block chains
and reaction digests. Read their complete outputs for
[aim area](results/cxcloth11_aim2.json), [deep area](results/cxcloth11_deep2.json),
[combined area](results/cxcloth11_both2.json), [aim force](results/cxcloth12_aim2.json),
[deep force](results/cxcloth12_deep2.json) and
[combined force](results/cxcloth12_both2.json). In the combined
case all 480 late exchanges resolve simultaneous opposed forces and
downward net hand action above 1 mN. Vertical impulse on the article
over those 120 ms lies in [−259.30, −257.88] mN·s with the registered
perturbation. The raised patch is consistent with gathering material
against the support. It gives no guarantee of carrying the unsupported
article. Lower pad load remained zero. Sampled coverage margin was
at least 17.77 mm. Dynamic slip, mesh sensitivity and physical transfer
remain separate questions.

### Reproduction and scheduler costs

Use [the registered order and guards](protocol09.md). Replace CELL
with aim2, deep2 and both2 in turn for
`bash cx/gpu.sh cloth-block-CELL-grip`. After the worker releases
the locks run the guarded host modules `cxcloth.gather CELL` and
`cxcloth.support CELL` with the 4.1 environment. The first area
read for both2 hit the CPU abort and was repeated in a fresh directory.
The [joined comparison](results/cxcloth09_R2.csv) can be checked with
`python -B -m cxcloth.panel 2` and
`python -B -m unittest tests.test_cxcloth_panel` from the native
environment. It rejects mixed reports, windows and sources.

| Worker and log | Revision | Wall s | Rest s | CPU / GPU peak °C | Peak board activity | Process MiB | Free MiB minimum |
|---|---|---:|---:|---:|---:|---:|---:|
| [aim2](results/cxcloth09_aim2_jobs.csv) | ef8b01d | 324.365 | 102.398 | 95 / 60 | 93% | 166 | 7,069 |
| [deep2](results/cxcloth09_deep2_jobs.csv) | 8633341 | 317.878 | 92.170 | 93 / 60 | 91% | 192 | 7,043 |
| [both2](results/cxcloth09_both2_jobs.csv) | 99b7e7e | 331.246 | 102.446 | 95 / 60 | 93% | 192 | 7,043 |

Each worker exited zero after 9,682 exchanges, 580,920 Warp substeps
and 49 complete blocks. The 95 °C readings were isolated package peaks
with the worker already suspended. See [thermal policy](../cx/GPU.md).
The aim2 shell wrapper separately returned **127** after completion.
Changing its script during the run shifted the unread file tail.
Bash tried a truncated command and reopened the text log. The original
terminal measurements and raw time series were retained. The maximum
unrounded monitoring interval is unavailable in the summary. Independent
replay and both reader checks passed. Revision 8633341 binds the whole
launcher in a single block. Leave it unchanged during a run.

## Combined R2 path · full task

**One simulated acquisition, lift, hold, release and retreat passed
the inherited evaluator.** This is the same stack and the same Grip as
above. There are no pins or external supports added to the cloth.
The [full report](results/cxcloth09_both2_full.json) records no monitor
events. This result needs a complete matched control, mesh and material
checks, sensor-driven acquisition and physical validation.

| Quantity | Observed | Requirement |
|---|---:|---:|
| Height throughout Hold, mm | 73.54 | ≥40 |
| Minimum mass fraction ≥25 mm higher | 31.72% | ≥5% |
| Bilateral duty through carry and Hold | 306/306 and 70/70 | ≥90% |
| Tracked slip, mm | 8.51 | ≤12 |
| Lower jaw load in Hold, N | 0 | <0.05 |
| Lower lift and drag, mm | 0.574 and 0.184 | <8 and <10 |
| End opening and retreat, mm | 35.85 and 85.08 | ≥30 and ≥40 |
| Final jaw load, N | 0 | ≤0.001 |
| Settling speed, m/s | 0.000009 | ≤0.05 |
| Jaw indentation, mm | 0.663 | ≤1.0 |
| Sampled omitted-site separation, mm | 5.748 | positive |

The [independent audit](results/cxcloth09_both2_audit.json) follows
all 172 signed blocks, including the private terminal tail, and checks
all 34,201 exchanges and the unchanged Grip prefix. It reconstructs
acquisition and carry pressures, verifies the 70 stored dwell
measurements and recomputes height and mass from all seven available
Hold mesh snapshots. All 6,120 carry exchanges exceeded the bilateral
threshold. The weaker pad never fell below 1.256 N. The maximum
lower reaction was zero. Slip and the final-motion scalars rely on
the inherited observer. The full mesh is saved at fewer instants than
its 200 Hz evaluation. The check does not recreate every transient
from geometry alone. The archived control covers 33,482 exchanges.
Only that overlap can be compared byte for byte. The remaining 719
are checked against the final control hashes on the original path.

The [continuation log](results/cxcloth09_both2_full_jobs.csv)
retains two CPU package stops at 97 and 94 °C. Resume from blocks
67 and 108 restored 13,282 and 21,482 exchanges respectively.
The three continuations cost 902.666 s including 316.577 s of rests.
With Grip the cell took 1,233.912 s of supervised work and 2,052,060
Warp steps. GPU peak was 61 °C and at least 7,033 MiB remained free.
Reproduce after Grip with `bash cx/gpu.sh cloth-block-both2-full-resume`
and the guarded 4.1 host module `cxcloth.carry both2`.

The [continuous NVIDIA replays](results/cxcloth09_both2_deep2_egl.json)
preserve 449 frames through the complete combined path and 296 through
the failed deep closure. Recreate with `cloth-view-both2-full` and
`cloth-view-deep2-grip` via [the launcher](../cx/GPU.md). Both
1280 × 720, 25 Hz clips decoded completely and matched their motion
records. Do not infer whole-stack separation, folded laundry or a
hardware choice from this partial lift on a supported garment.

### Matched original controller and sites

The [original full control](results/cxcloth09_nodes2_full.json)
failed collision, acquisition, paired duty, lift and slip, exactly
as in the archive. Minimum Hold height rounded to zero and recorded
relative travel reached 67.47 mm. The article remained on the stack.
The [independent reader](results/cxcloth09_nodes2_full_audit.json)
checked the same 34,201 exchanges and 172 blocks. All **33,482**
historical reactions matched byte for byte. Initial and final
rigid hashes, event list, event times and interfering pair matched.
No uncertainty interval is meaningful for this single matched stack.

Use `bash cx/gpu.sh cloth-block-nodes2-full-resume` after Grip
and `cxcloth.carry nodes2` under the CPU guard. The
[continuation](results/cxcloth09_nodes2_full_jobs.csv)
took 601.860 s including 104.352 s of rests. GPU peak 62 °C,
CPU package 92 °C, at least 7,298 MiB free. Board activity peaked
at 97%. No abort. The contact rules and the aiming and depth
commands change together between nodes2 and both2. The next
[quadrature test](protocol14.md) keeps the improved path fixed.

## Full R2 controls · 16 December 2026 UTC

Each of the five completed trials passed an independent
[journal readback](carry.py) through all 34,201 exchanges.
The [machine table](results/cxcloth09_r2.csv) connects each row to
its report, source, clock, hashes and GPU continuation logs. Clocks
below count observations within **one** known scene.

| Motion and sites | Acquired / 24 | Both pads during carry / 6,120 | Both pads at hold / 1,400 | Slip mm | Task |
|---|---:|---:|---:|---:|---|
| [Original](results/cxcloth09_nodes2_full_audit.json) | 0 | 0 | 0 | 67.47 | Fail |
| [Stagger only](results/cxcloth09_stagger2_full_audit.json) | 0 | 0 | 0 | 67.47 | Fail |
| [Inward aim](results/cxcloth09_aim2_full_audit.json) | 0 | 0 | 0 | 67.47 | Fail |
| [Extra depth](results/cxcloth09_deep2_full_audit.json) | 24 | 551 | 0 | 67.73 | Fail |
| [Both](results/cxcloth09_both2_audit.json) | 24 | 6,120 | 1,400 | 8.51 | Pass |

More integration sites reduced closure dropouts from 2,894 to 12 but
left the pad collision and zero carried mass. Aim alone also failed.
With the extra 0.25 mm depth alone the pads collided at 11.45 s,
the load persisted bilaterally in only 9.0% of carry exchanges and
no material cleared the required height at hold. It passed every
sampled acquisition check. Failure detection should continue during
the lift. A single pressure decision at closure cannot certify success.
Adding inward aim at the same depth avoided that contact and retained
31.72% of the article mass over 25 mm. All five runs recorded zero
lower-layer pad force. No averaging over this factorial design
estimates a household success rate.

The three new full continuations took 565.871, 642.946 and 644.354 s
including 71.786, 135.755 and 130.720 s of rests respectively.
Each resumed 9,682 exchanges and evaluated another 24,519 on the
RTX 4070 Laptop. Peak board activity was 94–95%, allocation 192 MiB,
at least 7,272 MiB free, CPU package peak 90 °C and GPU peak 62 °C.
No new thermal interruptions. The [full control film audit](results/cxcloth09_nodes2_full_film.json)
decoded all 449 frames at 25 Hz and reproduced the saved trace
and video hashes. Keep its continuous film local.

Use the guarded `cloth-block-CELL-full-resume` then the modern CPU
`cxcloth.carry CELL` on each completed cell. Rebuild the portable
table with the following command.

```bash
python -B -m cxcloth.pile_table nodes2 stagger2 aim2 deep2 both2
```

[Three further CPU controls](results/cxcloth14_setup.json) matched
the combined motion hash, retained all lower pressure sites and
passed the scalar checks for 41,883, 48,153 and 55,713 sites. Their
largest vertex force discrepancy was under 0.121 µN. Follow the
[fixed pressure sensitivity protocol](protocol14.md) before treating
the pickup as robust to contact integration. A physical textile
comparison and a complete garment task remain open.

## R8 original control · 16 December 2026 UTC

The [R8 native reference](results/cxcloth09_nodes8_grip.json)
at `4972401309831da89c02c25f6b072961eb8baccc` matched every one
of the 9,682 archived exchanges through first Lift. The separate
[CPU audit](results/cxcloth09_nodes8_audit.json) verified 49
blocks, 580,920 shell steps and 24 acquisition samples. It caught
no bilateral acquisition. Mapped pad interference recurred at
tick 45,778. Inboard pressure vanished on 2,117 of 4,978 samples,
compared with 2,894 on R2. Integrated inboard load increased
from 6.836 to 11.122 mN s. The opposing side still had zero
pressure throughout. Do not credit retrieval or a hardware
improvement. Assess the other cells on the same radius.

Reproduce with `bash cx/gpu.sh cloth-block-nodes8-grip --paced`
and the guarded modern `cxcloth.coupled_audit nodes8`.
The [device log](results/cxcloth09_nodes8_jobs.csv) records
1,198.668 s including 926.565 s suspended, 75% peak activity,
166 MiB worker memory, 7,329 MiB minimum free and 48 °C GPU.
The supervisor reached 83 °C CPU and the concurrent sparse
observer recorded [86 °C](../cx/results/cxthermal09_nodes8.json)
between supervisor samples. Both remained below the CPU abort.

## Matched acquisition across both radii · 16 December 2026 UTC

**Advance both deeper R8 settings to full trials.** Both had
24/24 original acquisition samples above the bilateral criterion
and no early monitor event. R2 depth alone had the same sampled
acquisition but a rigid collision. This is still a simulated
nominal pile. No physical radius choice follows.

| Pressure and motion | R2 minimum paired load, N | R8 minimum paired load, N | R2 collision | R8 collision |
|---|---:|---:|---|---|
| Original sites, historical path | 0 | 0 | Yes | Yes |
| Stagger12, historical path | 0 | 0 | Yes | Yes |
| Stagger12, aim only | 0.0094 | 0.0131 | Yes | Yes |
| Stagger12, deeper only | 0.4793 | 2.0341 | Yes | No |
| Stagger12, both changes | 2.2966 | 2.5738 | No | No |

Minimum is across 480 exchanges over 120 ms before Lift, using
the weaker contact at each tick. As a secondary diagnostic, shifting
the 200 Hz phase over all 20 possible offsets never changed any
acquisition decision. All four deeper cases had 480/480,
all six others 0/480. The maximum lower-layer normal load
in Grip was zero for every case. The simulated cloth still needs
physical calibration and the 200 Hz geometry checks do not rule
out unsampled penetration.

Replacing original pressure sites on R8 removed every complete
inboard dropout, 2,117→0 over 4,978 exchanges. Inboard impulse
rose from 11.122 to 15.441 mN s. Both original and staggered
controls lacked opposite contact and retained the same monitored
collision. Changing aim alone recovered outboard contact yet
remained below the 50 mN paired load requirement. The larger
radius and deeper input together improved the early result even
without changed aim. Retain both settings until release is tested.

[The readback](grip_compare.py) verified 490 linked blocks and
2,960 continuous display samples, individual contact observations
and closing samples. See [all cell results](results/cxcloth09_grip_compare.csv)
and [digest bindings](results/cxcloth09_grip_compare.json).
Original R8 ran at `4972401309831da89c02c25f6b072961eb8baccc`,
the other four at `19e6717102773ca8e3fad40c5caa53d89bca3da3`.
The registered dynamics and thermal guards were unchanged.
Use `bash cx/gpu.sh cloth-block-CELL-grip --paced` in the
registered order, then the guarded modern CPU module
`cxcloth.grip_compare` once both radii are available. The five
R8 pilots used 6,000.612 s, of which 4,635.046 were suspended.
Peak GPU temperature 50 °C, activity 80%, worker memory 192 MiB,
at least 7,329 MiB free. CPU package peak 84 °C in the guard.
No interruption, purchase or task credit.

### R8 unmodified full sequence · 16 December 2026 UTC

[The original sites](results/cxcloth09_nodes8_full.json) reproduce
the archived failure. The [independent reader](results/cxcloth09_nodes8_full_audit.json)
matched the 33,482 shared exchanges exactly and verified the 719
later exchanges. Neither pad maintained a paired 50 mN grip for
any of the 6,120 carry or 1,400 hold intervals. The score retains
the pad collision, acquisition, pairing, lift and slip failures.
Measured slip in simulation was 67.47 mm. This is one failed
motion on the original pile. Neither exchange count is a number
of independent trials.

[Both continuation attempts](results/cxcloth09_nodes8_full_jobs.csv)
are part of this result. The first 24,200 additional exchanges were
saved at `204e202259ae5223a5d2f8aa10a83536624a6a00` before a
[thermal shutdown](../cx/GPU.md#strict-recovery-after-the-1208-stop--cxthermal12).
The final 319 were added at `eab9f49c7ffcfe6b92d5fce86f5dc668bf34f4b3`
with `bash cx/gpu.sh cloth-block-nodes8-full-resume --light`.
The session verified all original inputs and the checkpoint
chain. Peak CPU 82 °C, GPU 46 °C, activity 69%, worker memory
166 MiB, minimum 7,330 MiB free during recovery. The measured GPU
job took 361.394 s including 318.092 s of rest. Its independent
CPU audit took 27.71 s, including 24.45 s of rest.

Reproduce the numerical comparison with the guarded modern
`cxcloth.carry nodes8` reader. With the complete private journal,
run `cxcloth.run_records nodes8` to bind each continuation to its
actual replay length, original guard readings and measurements.
The [exporter](run_records.py) reads the next replay length for
an interrupted attempt. It does not infer the saved checkpoint
from a file timestamp. Check the public artifacts independently
with `python -B -m cxcloth.pile_table nodes8`.

### Replay of the complete failed pickup

The [continuous film receipt](results/cxcloth09_nodes8_full_film.json)
links the same exchange chain, reaction loads and geometry
to 449 decoded frames at 1280 × 720, 25 fps, through 17.92 s
of simulated motion. Display duration is 17.96 s including
the final frame. The replay retains the pad collision and the
failed carry. It is a visualization of the numerical evidence.
No additional pickup was scored.

Run `bash cx/gpu.sh cloth-view-nodes8-full --light` for the
guarded NVIDIA replay and use the independent `cx.film_audit`
reader on the resulting local file. The RTX 4070 Laptop renderer
took 462.276 s including 418.268 s suspended. Peak activity was
72%, process memory 41.15 MiB and minimum free 7,376 MiB.
Peak CPU and GPU readings were 86 and 43 °C. The independent
reader took 11.94 s with 10.47 s suspended and peaked at 67 °C.
Keep the video local.

### Deeper R8 grip through the full task · 16 December 2026 UTC

**A firm initial grasp still lost the sock.** At the original
1 mm aim, replacing the pressure sampling with Stagger12 and
adding 0.25 mm depth gave 24/24 paired acquisition samples
(480/480 exchange checks). The original R8 control had 0/24.
In the [paired progression](results/cxcloth09_r8_progress.csv)
the deeper motion retained bilateral pressure on 862/6,120
carry exchanges and **0/1,400** during Hold. The original had
zero in both stages. Neither pickup passed. Slip increased
from 67.47 to 72.59 mm. The pads collided at 12.02 s. Peak
lower-article contact load was zero, the scored raised fraction
was zero and the response retained the pair, lift and slip
failures. Pressure at the end of closure does not validate a
portable grasp. Preserve the combined aim and compression R2
motion for the [new patterns](results15.md).

The [terminal record](results/cxcloth09_deep8_full.json) and
[independent audit](results/cxcloth09_deep8_full_audit.json)
reconcile 34,201 reactions, 2,052,060 Warp shell steps,
172 blocks, all 70 hold samples and seven mesh checks.
Minimum numerical coverage margin 10.18 mm. The stopped
[launch](results/cxcloth09_deep8_full_jobs.csv) saved 18,800
new exchanges beyond Grip. The recovery at
`24c222c35e853715419ac2eb099f4386a8456d9e` restored 28,482
and advanced 5,719 more. The result is one failed trial.
The [continuation cost](../cx/results/cxproduction_deep8.json)
includes both launches and replay, 7,158.758 s with 87.99%
suspended, 12,330 new exchanges per supervised hour.

The recovery ran 2,366.534 s under fixed 1:7. Peak GPU 48 °C,
device activity 80%, worker allocation 166 MiB, minimum free
7,325 MiB. The highest one-minute package p95 was 59 °C,
but a runnable 91 °C sample and a second high within two
seconds of requested rest failed the [screen](../cx/SUSTAINED.md).
No counter changed in recovery. Defer the faster device
experiment and retain the original light guard for new garments.
No higher-rate claim follows from the restart.

For reproduction use the registered R8 launcher on a fresh
prefix and `cxcloth.carry deep8` under the modern CPU guard.
Then check `cxcloth.run_records deep8`, `cx.sustained report deep8`
and `cxcloth.pile_table nodes8 deep8` under the native guard.
Never relaunch a completed cell.

The [film receipt](results/cxcloth09_deep8_full_film.json)
verifies 449 decoded 1280 × 720 frames at 25 fps. Replay
runs continuously to the final 17.92 s sample and includes
the missed lift. Render with `bash cx/gpu.sh cloth-view-deep8-full --light`.
The RTX 4070 Laptop GPU replay took 399.51 s, 355.443 s
suspended, 41.15 MiB allocated, minimum free 7,454 MiB, GPU
peak 42 °C and package peak 80 °C. The independent 12.68 s
CPU decode confirmed the exact trace and frame count.
Keep the actual recording local.
