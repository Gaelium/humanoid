# Independent household trials after the CPU interruption

The [17 December interruption](POSTBOOT.md) closed the last launch.
Preserve the three earlier long-cuff starts and all 172 room outcomes.
The original controls and safety limits apply. The new work is local
on the owner machine. Start only after a separate ten-minute observation,
a check of both development trees and stable hardware counters. Check
the relevant locks again before every launch. Never reuse a failed
clock or combine minutes from different clocks.

## What to run and what counts

* Verify actual arithmetic and EGL on the installed RTX 4070 using
  [the registered light probe](epoch_probe.py). Keep CUDA hidden in all
  other processes except the separately supervised device job.
* Resume only the unfinished D mug, under a new native clock with a
  one-request limit. Verify a fresh launch, the original request and
  every earlier hash. If it passes the short checks, a separate bounded
  trial follows in the original order. Plan 17 further requests, reaching
  the end of a scene group. Require the entire sustained screen, including
  setup and the final samples. The count does not grant admission.
* Check the numerical long-cuff prefix and then continue the Grip
  control from tick 41,801 in isolation. Authenticate the first fresh
  exchange through the final milestone, with elapsed duration and full
  launch peaks. Count neither reconstruction nor cool admission toward
  sustained duration. If Grip is shorter than 30 minutes, another
  registered stage must qualify independently before any concurrent work.
  All four full motions still need their own verified results.
* Keep [the integrated comparison](ISOLATED_JOIN.md) first among new
  control experiments. Retain the earlier k/s/i records. The first
  three new tests isolate the direction estimate from planning reuse
  and compare the two wrist designs. Preserve every safety warning,
  failed selection, non-execution and interrupted start. No hardware
  selection or physical authorization follows.

## Frame and score verification

Use the [original reader](../cxcloth/transfer.py) with the original
[table checks](../cxcloth/transfer_table.py). The isolated wrapper calls
only the CPU readback, retains the earlier numerical rules and binds
the result to the supervised device job. First verify the named device
record with `cx.verify_epoch cx.device_evidence` in the masked modern
environment as specified in [the host protocol](POSTBOOT.md). Then run

```bash
bash cx/cloth_review.sh "$physics" "$trace"
```

The supervisor checks the original drawer audit qualification,
requires all three exclusive locks, a fresh five-minute cool interval,
a one-second maximum sampling gap, unchanged throttle counters, 1:7
pacing, and a 1,200 second ceiling. It records every transition.
The single CPU reader rechecks the device evidence and role of each
attempt. It verifies every frame, all prior blocks and the independently
reconstructed scores. After inspecting the result, preserve the
original numerical report, CPU audit and ordered jobs under the
registered names in `cxcloth/results`. Keep all raw recordings local.
Obtain the panel from `cxcloth.transfer_table.panel` only once all four
stage records agree. Never convert a grip to a completed transfer.

## Reading integrated progress

From the original checkout, use the guarded command below, substituting
`watch` for `view` only for the separate recovery panel.

```bash
(
  source .local/cx-env.sh
  taskset -c 22 python -B -s -m robot.storage --gb .8 \
    taskset -c 28 nice -n 15 python -B -s -m cx.join_progress view
)
```

Rebuild all outcomes through the independent paired readers. Each
condition must use the same physical machine and initial image across
the baseline and integrated controllers. Report changed event labels
for review even when both controls failed. A new event, interference,
silent error or strict loss holds advancement. Verify complete numerical
agreement for the designated planning controls before crediting
acceleration. Do not combine the two studies or timing regimes.
Keep the original [G8](JOIN.md) and [G9](JOIN_RECOVERY.md) gates.
For G9 show the disturbed median separately on the nominal and side
cases. A reduction of at least 10% on either segment is a reason for
further review only. State exactly which segment improved. Exclude
still cases from the timing criterion and retain them in the outcome
comparison. No aggregate decision until the entire panel is complete.
Leave hardware selection to the registered crossed comparison.

## 17 December UTC · Isolated CPU result and change of priority

The D mug continuation reached 173/300. Its 135.53 seconds of work
peaked at 68 °C package and 61 °C worker, with two complete minutes.
The next guard preserved three more results, then stopped after
670.36 s at 85 °C package while resting, with a worker reading of
50 °C. A separate file search coincided with the last excursion.
Counter checks showed no increase. Neither trial qualifies. Leave the
interrupted D start on the changed layout and article in place.

Hold the remaining room benchmarks. After the fresh passive screen,
prioritize the isolated garment continuation, batched GPU dynamics,
contact and planning. Report only process-specific activity as worker
utilization. Keep the registered G8 and G9 actions distinct from
GPU predictions. They require the original native qualification.
The CPU and GPU must independently qualify before any overlap.

## Isolated grip continuation · 17 December UTC

A package cutoff during rest stopped the first continuation at 87 °C.
Both CPU lanes were at 47 °C and the GPU at 45 °C. The subsequent
ten-minute idle screen passed with 2,400 samples and no counter
change. The [stop reader](garment_stop.py) kept the abort in the
measurements, checked both clocks, the header, all 42 chained blocks
and the original 22-block prefix. The 20 added blocks survived.
Never combine this interval with the following 7.53 minutes to claim
thermal qualification. Neither run qualified.

| Long control | Saved new exchanges | Shell substeps | New work s | Guard s | With cool entry s | Fresh steps/s | Guard steps/s | With cool entry steps/s |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Stopped after tick 45,800 | 4,000 | 240,000 | 1,258.13 | 1,384.36 | 1,684.42 | 190.76 | 173.36 | 142.48 |
| From tick 45,801 through 47,200 | 1,400 | 84,000 | 451.58 | 606.12 | 906.31 | 186.01 | 138.59 | 92.68 |

The stopped rate includes exposure up to shutdown. Only whole saved
blocks enter its numerator. Replays and cool admission count only in
the longer intervals. During new work, [worker SM readings](gpu_usage.py)
averaged 3.14% and 3.04% in 680 and 218 returned samples. Peaks were
5% and 6%, with gaps up to 10.20 s and 7.80 s respectively. These
are sparse process measurements. Omitted periods are unmeasured.
Peak worker allocations were 166 and 192 MiB. Whole-device counters
remain in the guard logs for thermal and memory protection. The
second guard peaked at 77 °C package, 57 °C CPU lanes and 46 °C GPU
with ≥7,265 MiB free. All seven complete minutes had positive process
activity, and all pre-existing minute screens passed.

## Owner's 4.5 GHz P-core limit · 18 December UTC

The owner capped all eight P-cores. Readback on logical CPUs 0–15
showed 4,500,000 kHz, previously 5,600,000 on 12 and 5,800,000 on
four. The 16 E-core ceilings stayed at 4,100,000 kHz. The owner left
GPU settings unchanged. These are policy limits. The harness reads
the settings and has no power or frequency write path.

| Observation | Before | Capped |
|---|---:|---:|
| 600 s idle package peaks, °C | 77, 81, 80, 80 | 66 |
| Time at ≥70 °C per idle trace, s | 0.45–1.11 | 0 |
| Last matched CUDA and EGL probe, package peak °C | 74 | 58 |
| Same probe, GPU peak °C | 42 | 42 |
| Same probe, wall s | 36.035 | 35.829 |

The fresh 600.01 s trace included 2,399 readings with median 49 °C
and sample p95 50 °C. Idle time above the threshold uses the previous
sample through the next reading. The probe verified 4,194,304 values.
No hardware counter advanced. These observations support a change in
thermal stability. Workload, background activity and time of day limit
attribution. The probe alone does not measure sustained simulation.

### Isolated GPU qualification

Short control, full motion, starting at tick 47,201 after 9,682
restored exchanges. The worker completed 24,519 new exchanges and
1,471,140 new shell substeps. At the original 1:7 wall and CPU budgets,
these took 6,012.87 s (244.67/s). The full guard took 6,192.98 s
(237.55/s) and the total including admission was 6,493.17 s (226.57/s).
Each exchange couples the rigid robot with 60 shell substeps. Replayed
states are excluded from the counts.

All 100 complete minutes, the final rolling five and the overall screen
passed. Across 115,951 guard polls, longest gap 0.1182 s, package
p95 55 °C, peak 75 °C, maximum lane 60 °C, GPU peak 50 °C, minimum
free VRAM 7,274 MiB. Measured feeder CPU time was 1.78% of guard time.
There were 3,690 PID readings during new work with a mean reported
3.62% SM, 7% peak, maximum gap 10.80 s, and peak allocation 166 MiB.
Every tested minute had direct process activity. No desktop activity
enters those figures. The higher rate than the earlier Long grip
comes from different geometry and phases. A cap-only speedup cannot
be inferred from them. The native CPU qualification remains open.

### Progressive wall pacing for isolated full motions

Only after a sustained pass and its matching independent frame audit
can the named audit be supplied as the fourth argument of
`cx/isolated_device.sh`. Begin every motion at 1:7. Preserve all
locks, admission, counter, clock, thermal, memory, service and sharing
limits and the independent measured CPU 1:7 budget. Apply the existing
[garment ladder](garment_rule.py) to **wall rest only**. Require five
consecutive cool loaded minutes for each move to 1:5, 1:3, 1:2 and 1:1.
The [isolated check](device_pacing.py) also requires new exchanges,
process memory, adequate run time, the quiet-window limits and unchanged
frequency ceilings. Keep the original fallback and repeated-drop delay.

Save and reconstruct every complete minute and all wall changes. Report
the measured rates between consecutive solver checkpoints. Separate spans
that cross a change. Keep the qualification receipt for the original
trial distinct from each subsequent trial's results. None of these
changes allow a concurrent CPU simulation.

### First faster transfer · Short revised motion

All 35 complete minutes of fresh work, the last rolling five and the
whole screen passed. The reader reconstructed all 38 guard windows
including startup. The package peaked at 78 °C (p95 58 °C), lanes
at 62 °C and GPU at 53 °C. Minimum free VRAM was 7,280 MiB and the
longest poll interval 82 ms. Feeder CPU usage was 4.59% of guard time.
During the fresh trajectory, 1,974 worker samples averaged 9.85% SM
with 19% peak, a maximum 6.80 s gap and 166 MiB maximum allocation.
Every full minute had process activity. Counters stayed unchanged.

| Wall run to rest | New exchanges | Elapsed s | Shell substeps/s |
|---|---:|---:|---:|
| 1 to 7 | 1,200 | 312.08 | 230.71 |
| 1 to 5 | 1,400 | 241.59 | 347.69 |
| 1 to 3 | 2,600 | 275.99 | 565.24 |
| 1 to 2 | 18,719 | 1,225.78 | 916.26 |
| Spans crossing a change | 600 | 86.56 | 415.87 |

The 1,471,140 new shell substeps took 2,142.01 s (686.80/s),
2,317.54 s with startup (634.78/s), and 2,617.61 s including
cool admission (562.02/s). The faster settings raised useful
throughput without a thermal stop. The median package temperature
at the end was 57 °C, above the 55 °C promotion threshold. No
manual promotion to 1 to 1. The two Short runs have the same mesh
and step count but different contact and pacing histories. Their
rate ratio measures the observed workload change only. The CPU
qualification and all concurrent jobs remain on hold.

### Long revised motion · 18 December UTC

The third isolated full motion passed 37 complete minutes, the final
rolling five and the overall screen. The 45,089 guard readings showed
79 °C peak package, 57 °C p95, 61 °C maximum lane temperature, GPU
54 °C and 7,270 MiB minimum free. Maximum sample gap was 83.4 ms.
Feeder CPU took 4.39% of guard time. The 2,121 fresh-work samples
of the worker averaged 9.97% SM, peak 24%, with up to 6.80 seconds
between readings and a peak allocation of 166 MiB. Hardware counters
did not change.

| Run to rest | New coupled exchanges | Seconds | Shell substeps/s |
|---|---:|---:|---:|
| 1 to 7 | 800 | 256.59 | 187.07 |
| 1 to 5 | 1,600 | 279.15 | 343.90 |
| 1 to 3 | 2,200 | 265.19 | 497.76 |
| 1 to 2 | 19,319 | 1,315.82 | 880.93 |
| Spans crossing a change | 600 | 111.31 | 323.41 |

The 1,471,140 new steps took 2,228.05 s (660.28/s), 2,405.38 s
with setup (611.60/s), or 2,705.41 s with admission (543.78/s).
The independent [motion audit](../cxcloth/results/cxcloth15_long1_full_audit.json)
took 95.49 s after its own admission and matched 449 frames. Even
with both pads loaded at the beginning of lift, the gripper had
already collided and lost the article during the lift.

### Long original control · 18 December UTC

All 37 complete minutes of new work, the final five and the whole
interval passed. With a measured CPU share of 4.40%, this guard
recorded 44,988 samples at gaps up to 88.7 ms. CPU package p95
was 58 °C, peak 79 °C, maximum lane 61 °C. GPU peak 54 °C,
7,257 MiB minimum free, peak process allocation 192 MiB including
startup. The 2,132 worker observations during new work averaged
10.24% SM, peak 25%, maximum gap 11.60 s. No counter increase.

| Run to rest | New coupled exchanges | Seconds | Shell substeps/s |
|---|---:|---:|---:|
| 1 to 7 | 800 | 262.09 | 183.14 |
| 1 to 5 | 1,600 | 275.81 | 348.07 |
| 1 to 3 | 2,200 | 262.64 | 502.60 |
| 1 to 2 | 19,319 | 1,311.53 | 883.80 |
| Spans crossing a change | 600 | 113.13 | 318.21 |

The 1,471,140 new steps took 2,225.20 s (661.13/s), 2,400.79 s
with setup (612.77/s), or 2,700.85 s with admission (544.69/s).
The Long motions each held the faster level for 19,319 complete
checkpoint exchanges. That similarity helps assess sustainable
throughput on these two motions, without isolating the effect
of the hardware limit. The 55 °C promotion median still applies.

### Total computational work

Four independent post-Grip continuations each passed the sustained
gate. They total 98,076 new exchanges and 5,884,560 new shell
substeps. Across the four clocks the summed fresh time was
12,608.13 s (466.73/s), guarded time 13,316.69 s (441.89/s),
and time with admission 14,517.05 s (405.36/s). Separate CPU
audits and unrelated work between runs are excluded. Across 9,917
returned fresh-work PID readings the sample mean was 7.64% SM,
peak 25%. Sampling density depends on activity. This is neither
a wall-weighted occupation estimate nor a continuous four-hour
trial. Temperatures and process headroom support the guarded
pacing improvement on these motions. No concurrent trial follows.

## One bounded native qualification · 18 December UTC

The owner authorized one isolated test after the device passes.
Fourteen contiguous native room requests measured whether the original
3.3.7 reference could sustain the load required by the integrated
controls. Substitution by the accelerated solver would remove that
reference. The existing 1:7 CPU guard, all stops and one-worker
exclusion applied. The prior 176 result hashes and the interrupted D
bowl request matched. The run ended at **190/300**. The remaining
110 requests stay on hold.

The [independent verifier](epoch_read.py) confirmed 3,768.79 s of
exposure between requests starting and finishing, 454.18 s of
process time, and 62 full minutes. No minute or final window failed.
The guard spanned 3,778.70 s with 3,315.82 s suspended. Its 73,586
samples showed 58 °C p95, 71 °C peak package and 61 °C peak worker,
88.25 ms maximum gap and unchanged throttle counts. The preceding
uncapped guard had stopped at 85 °C after only three saved requests.
The exposure and cases differ. Capping coincided with improved
thermal stability and a completed sustained test.

The original ledger recorded credit for all five plate requests,
four of five spoon requests and none of the four remaining bowl
requests. The failures include two refusals, two belt-case impacts
with the upper unit and one finger-neighbor collision. These are
three selected conditions, with multiple controllers on each. They
provide no estimate of general household success. Keep the [G8 and
G9 schedule](ISOLATED_JOIN.md) separate. Both individual qualifications
passed on the same boot. The integrated and accelerated tests still
require exclusive use.
