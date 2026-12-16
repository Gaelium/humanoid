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
