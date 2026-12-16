# cxreach02 · Test the remaining five difficult requests

The [nine-request screening comparison](reach_results.md) found
full decision agreement. Early grouped rejection at the host was
faster overall than V, and the additional per-grasp remote GPU calls
did not meet their deployment rule. External CUDA work continues
on the large geometry and cloth batches. No GPU context in this
native G7 planner comparison.

The last five ordered [cxplan01](PLAN.md) requests are historical
refusals. Before running, require every B and V record, matching
scene assets, all original controller fields and the registered
identity gates. The historical E stage selects the cases. Changing
the newly measured B planning decision is a control discrepancy. Use
the existing [reach implementation](reach_bench.py) and N exactly
once for each of the last five in their original order. Fix the same
physical model, delays, random state, search budgets, grasp order,
reach and clearance tests. No action is attempted. No timeouts,
case substitutions or repeated timing selection.

Reconstruct the control and trial fingerprints at every start.
Write a marker before each job, commit each record without overwrite
and retain failed starts. Resume only after reviewing any failure.
Reject a missing marker, changed source, unequal counters, program,
refusal, witness or random state. Verify N reaches the same raw
clearance and cache counts as V. Compare B without the new cache
fields. The protocol stops on disagreement while preserving that row.

Report per-request host CPU and elapsed times, full planner calls,
skips, peak process memory and elapsed costs of all attempts. Reuse
the [task-family bootstrap](plan_bench.py) with 20,000 draws and the
same stream. Show regressions and compare summed times against both
B and V. Later timing windows and few families limit comparisons.
A change of host conditions, thermal holds or controller work can
alter timing. No inference to completed tasks or generalization.

Only if all decisions and diagnostics agree across prior and new
screens, total host CPU here improves ≥5% over V and total wall
here is no worse than V, advance N to a separate integrated
experiment. Retain B and V. An integrated test still requires
matched physical tasks and feedback. Any plan taking over 120 s
remains a latency concern irrespective of relative improvement.

Use a single native worker with [unchanged controls](GPU.md).
Complete `cx.launch cxplan01 --resume --panel full` and verify with
`cx.evaluate cxplan01 --full` first. Run `cx.reach_follow run`,
or `cx.reach_follow resume` only after an interruption. Use
`cx.reach_follow report` to recheck its source and records.
