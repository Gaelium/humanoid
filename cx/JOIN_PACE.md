# cxtwin03 · Use measured companion throughput on integrated actions

The room reference stays on its original CPU and light guard. Only
the separate CPU 26 worker is eligible. The single companion lock
still excludes every GPU workload during an action. Keep the original
simulator, admission and feedback clocks. This study can change
elapsed time only. No extra trial, credit, task or planner option.

Use an unmodified [cxtwin02](TWIN_RATE.md) timing series, including
an incomplete or failed step. Publish its terminal receipt, including
the control and tape hashes. Require the highest **contiguous** passed
tier, capped at 1:2. If a subsequent tier fails, retain its negative
result and use only the previously qualified pace. A stopped job or
a failure of the temperature, throttle or interference criteria
requires inspection and a fresh cool period. If the first tier fails,
continue with the original CPU guard, 1:7.

Each action starts at or below the qualified pace after the same five
cool minutes, with the original thermal stops, worker and supervisor
core checks, hardware throttling, storage, load guard and exclusive
lease. Reduce to 1:7 for the rest of that action on a single package
sample ≥83 °C or local core ≥70 °C. On a warning, require five new
complete cool minutes before using the improved pace again. On a
failed performance check below, use only the slower guard pending
review. Never adjust a running native benchmark.

Keep an admission record per job, including the qualified evidence,
source and ratio. Read the independent 20 Hz thermal samples after
each action. Require the same register, controller, scene and score
verification as [single-view](JOIN.md) or [recovery](JOIN_RECOVERY.md).
For ongoing throughput qualification use cxtwin02 temperature limits
and primary comparison. Compare each execution over ≥60 s individually
for a primary duty loss >2 percentage points. Shorter executions still
count in the aggregate and retain every thermal gate. They can sample
only a fraction of a load or rest window. Report raw elapsed time
including any penalties, per-planner process time and time spent
simulating separately. Do not compare timing across different clocks
as a controlled speedup.

Run `bash cx/join_pace.sh view 0 k` or `bash cx/join_pace.sh
watch 0 k` with the existing index and key scheme. Use the original
readers for all task evidence and `python -B -s -m cx.join_pace
report join0k-ID` for the resource check. Keep all failed starts.
A failed run has an independent upper bound on its end time after
the guard returns and before the next job. It never has a success
receipt. Any change in eligibility affects only subsequent launches.
