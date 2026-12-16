# cxpace01 · Recover sustained throughput on the shared laptop

## Question and controls

The temporary 1:7 work/rest cap limits the child to ≤12.5% before
additional rests. During the first minutes of cxbrake03 even 12.5%
was unattainable. Separate the effects of computer activity, worker
load and pacing on useful work per hour. No hardware or system
changes. No changes to the experimental physics, action outcomes
or safety stops. All timing data remain development observations.

Run two independent ladders. A pass on either cannot promote the
other. Pin the worker to logical CPU 28 as before. Use one job,
one supervisor and the existing locks. Preserve CPU and GPU
guards, including poll and launch checks, 60 s quiet periods,
the temporary pulse window, the background load reader, package
maintenance checks, all throttling counters and all GPU limits.
Any actual abort ends that sequence until review.

| Ladder | First workload | Second workload | Unit of work |
|---|---|---|---|
| Native | cxrooms02 B drawer/room | cxrooms02 B cup/same | Full delayed action including planning |
| Device | cxcloth09 deep8 | cxcloth09 both8 | Rigid replay and 200 new two-way grip exchanges |

The native test must reproduce the entire earlier result from
the frozen Fable controller including the reset and final state.
Only run identifiers, batch and timers may differ. Keep a new
local motion tape. Never add timing repeats to the task denominator.

For each Warp test, copy the first 48 authenticated checkpoints
to a private trial directory. Replay from the start as in the
original blocking-wait supervisor. Recompute block 49 with real
hand feedback, including the last 12,000 shell steps through Grip.
Match the complete reaction and checkpoint hashes, rigid state,
material measurements and events with the published records.
Never write to the original folder. This is a loaded numerical
control. Long carry, generalization and fabric fidelity remain
separate scientific questions.

## Schedule before opening trials

Use one fresh process per workload. Start at 1:7. Compare in order
against 1:5, then 1:3, then 1:2, then 1:1. Each step compares
the preceding accepted ratio with its immediate successor.
Use current–candidate on the first task and candidate–current
on the second. No skipping a level or choosing the faster repeat.
Deliberately reverse the time ordering across the two workloads.

After loading inputs, the child sleeps for 15 s with guards active.
Measure idle seconds 3 through 13 before every replay. Include all
interruptions during the timed replay and all elapsed time before
the result returns. Report child CPU seconds and measured wall
time separately. Measure package and worker temperatures, CPU
load on lanes outside the assigned workers and GPU use where
applicable. Idle gives local context, not a randomized estimate
of the heat from individual programs. Mark ≥85 °C during idle
or after at least two continuous seconds of supervisor-requested
rest separately. Preserve every sample in the thermal decisions.
The remaining hot samples are potentially work-associated.
Scheduling decisions cannot identify the source of heat alone.

## Promotion

Require the following in each complete four-run comparison.

* Every timing control must finish, with identical numerical
  results and no limit termination or throttle increment.
* At least 1.10× aggregate speedup for the same work, and no
  individual elapsed-time increase over 10%. Use elapsed time
  from immediately before the solve through verification.
  Report each speedup. Two cases do not support a population CI.
* Package p95 during each solve ≤70 °C, worker peak <76 °C,
  no work-associated package reading ≥85 °C, and no package
  reading ≥90 °C in either idle or timed work. Device runs
  also require GPU peak <74 °C, ≥2,048 MiB free, observed
  device activity and worker allocation.
* For each pair require idle medians within 5 °C. Across both
  pairs require mean off-lane load within 0.5 logical CPU and
  mean increase in p95 over the local idle median no more
  than 4 °C above the control. Report individual changes too.

Keep failed steps and their reasons. Do not advance on an
inconclusive comparison. Review contamination before any new
study. Separately review sustained work on the accepted setting
before claiming sustained speedup. Only the native room panel
and coupled cloth continuation can use that ladder's measured
setting. Keep timing comparisons such as cxfast01 at their
registered cap. Revert to 1:7 for a running production job on
sustained elevated readings or an unassigned high temperature.
A relief in pacing never permits a higher thermal limit.

### Launch and evidence

For each native timing control use the same outer storage guard,
one CPU and light-mode environment as the other native jobs,
with `cx.cool --ladder cx.pace_work cpu`. For a device timing
control use `bash cx/gpu.sh cloth-pace --ladder`. The latter
uses the GPU lease, NVML, blocking synchronization and the
same two pinned guard and worker cores as the cloth study.
Each launch can only run the next unmatched row. Read
`cx.pace_trial cpu` or `cx.pace_trial cloth` for the results.
The local cxpace01 directory retains input markers, numerical
checks, logs, trace hashes and independent control receipts.
A failed or incomplete launch is never silently skipped.

After measurement `--qualified` selects the last fully verified
ratio for that mode. The production guard returns to 1:7 for
the rest of that job on worker temperature ≥76 °C, a possible
work-associated package reading ≥85 °C, GPU ≥74 °C, or a
60 s interval with package p95 >70 °C. It reports elapsed
minute statistics locally. Ordinary holds and mandatory aborts
remain independent. Only enable the qualified setting after
reviewing the measurement report.
