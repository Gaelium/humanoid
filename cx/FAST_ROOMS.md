# cxfast01 · Do faster searches preserve delayed execution in different rooms?

## Decision and scope

The [planning-only test](PLAN_RESULTS.md) admitted V but rejected
the extra grouped filter N. The public-room pilot showed an execution
advantage for Fable on a drawer, sink and scrubber, with no net
improvement from replacing its original machine with flatmixed.
A more practical search must retain the physical outcomes, including
refusals. Test the unchanged [V implementation](motion.py) without
any new task-specific tuning. The controller receives a known
static scene. This study cannot demonstrate autonomous recognition
or safe actuation after a real planning delay.

Use all seven PickPlace families from cxplan01 on all four
[cxrooms02](ROOMS.md) public cells, on the original and the flatmixed
machine. This gives 28 requests and 56 delayed-mode comparisons.
Use that panel's order, checking both planned and refused motions.
Freeze selection before reading any results beyond its registered
four-request pilot. No final evaluation or Fable reserve is involved.

| Historical control | New policy label | Machine |
|---|---|---|
| B | V | Original |
| D | W | Fable flatmixed |

The hardware mapping is experimental. Neither column nominates
a build candidate. All original controller results remain available.
B and D use the reviewed frozen Fable source
`9824e719022a6a34198d291a9e92998af14a4aaa`.
V and W substitute only the existing single-arm search acceleration
in the same skill. Use the original planner in any unsupported
case and mark it explicitly. Never carry a collision or IK cache
across requests. No change to constraints, contact thresholds,
transport delays, effort, seeds, rejection ordering or budget.

## Evidence before promotion

Recheck the frozen cxrooms02 launch, complete ledger and committed
summary. Require one worker and no interventions. Compare each
matched row after removing only batch, run, policy label and wall
timers. This retains scene and reset identities, logical check and
candidate counts, search outcome, path, usage, assets, exact
physical metrics, contact, events, first failure, stage, credit
and final state. Preserve all mismatches. Record a continuous
20 Hz state tape for every attempted new execution through the
frozen executor's capture boundary. Recheck frame timing and
digest before reporting. Keep the tapes private.

Report the entire matrix and per-machine plan wall sums, medians,
95th percentiles, paired family resampling and per-case regressions.
Use the same paired timing calculation as cxplan01. Record elapsed
job time, total process CPU, memory peaks, repeated starts and
host guard costs separately. The original control clocks and new
ones run at different times. Timing excludes tape compression from
the plan stage. Do not attribute differences in total execution wall
time to the planner because capture adds instrumentation.

Advance per machine only with full V coverage, no mismatches in
any of the 28 comparisons, ≥1.10× summed plan wall speedup and
no >1 s increase on any accepted plan. Preserve all findings if
these gates fail. Flag any plan exceeding 120 s. A faster refusal
still scores zero. Independent of the speed gate, practical
deployment needs new observation after planning and confirmation
of a stationary base and unchanged workspace. No hardware command,
held-out comparison or fresh-scene autonomy claim is part of this
test.

## Matched retiming and source binding

The new, additive [lower-load work limit](GPU.md) changes elapsed
time even when the simulation clock is fixed. Keep the original
elapsed gate above. Add one paired B or D planning-only run in
the same session as each new execution. Alternate its order by
request within each machine. Use the same original implicit budget,
timing boundary from skill creation through return, fresh objects
and command digest. Exclude the additional control from the new
execution's timer. Separately report the same-session ratios, plus
the original reference times. Require the same speed and per-plan
gates on these matched times too. This addition was declared during
the first extension of cxrooms02, before its complete results or
any accelerated dynamics were examined. Never select a faster repeat.

Use the native 3.3.7 guard with `--paced` on both members of each
new pair. Retain the 449c76e cxrooms02 control, 407abf0 planner
results, new source hashes and all start markers. With both verified
public summaries and the matching local ledgers, run
`cx.fast_rooms run`, `cx.fast_rooms resume` after interruption only,
and `cx.fast_rooms report`. Start with `run --limit 4` to audit
record linkage and tape continuity before the larger continuation.
The prefix is included once in the full report. Keep all tapes local.

## Thermal amendment before launch · 16 December 2026

Use the stricter `--light` option for both members of every new
pair, including the pilot. At registration there were 50 of 300
control records and no cxfast01 ledger. The original `--paced`
limit has since been tightened in response to unrelated host
loads. Preserve the two elapsed time gates above exactly. Changes
in host duty cycle can invalidate a practical speed claim even
if the total computation decreases.

For diagnosis, also tabulate the existing process CPU clocks
for both planners, using the same family resampling, percentiles
and regression lists. Show the wall time minus process CPU for
each planner in aggregate. This includes thermal rests, ordinary
descheduling and other waits. Cross-check with the guard log
before interpreting differences. Keep CPU time descriptive.
It cannot override a failed gate. Report delayed accepted plans
over 120 s even if they are numerically unchanged.
