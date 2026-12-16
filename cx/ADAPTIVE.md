# cxpace04 · Can cool periods support recovery without changing the running comparison?

## Freeze before the next four hours

Keep the current [public motion comparison](ROOMS.md), its original
cxpace02 supervisor and every result intact. No signal, process
injection, new concurrent simulation, replacement job, host setting
or driver change. An immutable running supervisor cannot adopt a
new rule while executing. Work exclusively from the minute lines
it already emits. No additional observer or device polling.

The first 178 complete minutes are design data. Minutes 1–45
at 1:2 preceded an automatic rollback. After the first high in
minute 46, two additional high minutes (119, 178) occurred under
1:7. The worker stayed at or below 68 °C during those 133 minutes.
The [Firefox comparison](THERMAL_CHANGE.md) motivated a new look.
It cannot identify the source of these later events.

Reserve complete minutes **211 through 450** of the same
uninterrupted native launch as a forward test of the rule.
Carry state through minutes 179–210 but do not score them in
either period. Freeze code and inputs before minute 211.
Use exactly the specified prefix of the log, record its SHA-256
and reject truncation or a changed prefix. No live feedback.
If the job stops earlier keep the incomplete result and the cause.
Never splice together restarts to reach 240 minutes. This is
thermal validation only and uses no household holdout.

## Native recovery rule

Retain the earlier [qualification](PACING_REPEAT.md) and original
controls. The only native stages are 1:7, 1:5, 1:3, 1:2 in
that order. The 1:1 step failed. Never recover above a completed
successful stage or infer a device qualification from a CPU result.
Use the same CPU, nice value, host limits, work/rest debt accounting
and single-worker lock. Nothing here can send a signal or bypass
a hold. Only the existing supervisor can run or suspend the child.

- Immediately fall to 1:7 on **any** package reading ≥85 °C,
  worker ≥76 °C or a complete minute with package p95 >70 °C.
  Include fully suspended highs. The existing 60 s quiet time,
  all original warm and cooling waits, service and background
  holds and counter checks remain independent. Treat ≥90 °C
  anywhere as a permanent 1:7 veto for this launch. Invalid
  samples, any throttle increment or the native 94 °C abort
  terminate the trial. Never restart to remove a veto.
- At least **five consecutive complete cool minutes per step**.
  Require ≥1,000 samples in each 60 s window, package median
  ≤55 °C, p95 ≤65 °C, peak ≤82 °C, worker peak ≤68 °C and
  mean off-lane load ≤1.25 logical CPUs. Any other minute
  clears the streak. No idle time credit on a live trial.
  Require ≥3 s of actual unsuspended intervals per minute there.
  At most one adjacent step per five minutes. Any existing
  suspension debt is paid at its original rate.
- Two actual falls from faster stages within 30 windows trigger
  30 additional windows at 1:7 before the next five-minute test.
  Highs within a single spell already at 1:7 prevent promotion
  but cannot count as repeated failed recoveries.
- These are conservative trial choices. Across the original
  twelve passing cxpace02 observations package p95 was ≤63 °C,
  peak ≤82 °C and worker peak ≤65 °C. The off-lane allowance
  uses about 0.75 CPU plus the prior 0.5 matching tolerance.
  Five minutes substantially exceeds both the mandatory quiet
  period and the duration of either single-motion timing control.
  Worker and package limits remain independent.

## What a replay can test

Apply state changes only **after** each complete minute. Count
opportunities only from the following minute. For a hot minute
report the incoming stage plus the fall. Never attribute the
entire interval to a physically executed higher rate. The old
lines contain peaks, counts, background load and percentiles
but no continuous worker runtime. Report the temperature rule
alone as a replay, without the added live runtime gate. Neither
extra completed work nor temperatures at hypothetical faster
rates can be inferred from this calculation.

Tabulate opportunities by stage, cool and high minutes, immediate
rollbacks, permanent vetoes, and how often a rise is followed
by a hot minute within five minutes. Mark rises without five
subsequent minutes as censored. Count the longest consecutive
run at the qualified ceiling free of hot minutes. A candidate
for a separate **live timing trial** needs the complete 240
forward minutes, no permanent veto, at least 120 opportunities
faster than 1:7, one unbroken cool-enough span of 20 minutes
at 1:2 without rollback, and at most two rises followed by a
high in five minutes. These thresholds are operational choices
to reject little benefit or rapid cycling. A pass cannot promote
a production setting.

## Physical and numerical check before any subsequent adoption

After the public job releases its lease, use only a separately
registered timing trial with the authenticated CPU-only native
drawer and cup controls. Start at 1:7 with a synthetic fallback
state, without creating a heat event. Run seven consecutive
drawer/cup pairs. Keep each replay and tape independently.
Compare only complete actions fully inside a single rate.
Require exact existing controller result, state, tape and frame
digests for all actions. Include every pause and all mixed-rate
actions in total run cost. Speed is the ratio of summed mean
per-task wall times at 1:7 to those at 1:2. Require both tasks
at both endpoints, at least 1.10× overall, and neither task
more than 10% slower. Require complete maintained protection,
no high minute in a recovered stage, no throttle or package
veto and no interrupted attempt. Retain all infeasible or failed
records. No extra attempts to fill missing strata.

This timing trial can follow the active benchmark and must
not preempt it. A changed schedule cannot be introduced into
the registered controller latency experiment, the GPU garment
tests or any historical run. The shared device lock, ≥1,332 MiB
free threshold, 85 °C GPU termination and all existing device
guards remain unchanged.
