# Isolated integrated transfers after the reboot

This is a change to the execution schedule, with no change to registered
controllers, geometry, scoring, scene lists or failure handling. The
old public worker ended. An integrated trial can run as the **sole**
CPU workload after the [isolated CPU test](POSTBOOT.md) has passed.
It needs no GPU worker or live room worker. It cannot establish GPU
qualification, any concurrent qualification or a faster pace.

Keep [cxjoin01](JOIN.md), [cxjoin02](JOIN_RECOVERY.md) and
[cxjoin03](INTERACTIONS.md) separate. Retain the first verified table
k, s, i triplet and its failed observer start. Run 0u, then 0m and 0f,
then 1–3 k,s,i,u,m,f and 4–7 k,s,i. Check one group before advancing
to the next. Use the registered watch and interaction order next.
Only a missing observation may be made. No reruns of terminal actions.
Review each stop and its preserved evidence before explicit resumption.

## Exclusion and evidence

* Reserve space across both development trees. Acquire exclusive CPU,
  companion and accelerator locks for the whole isolated series. Pin the
  observer to CPU 24 and its only child to CPU 26 at nice 15. Require
  the CPU-only CUDA mask and single-thread environment. Verify owner,
  descriptor, boot, process birth, command, affinity, and actual clock
  file while live. Fail closed on lost ownership or sampling gaps.
* Measure five preceding cool minutes on the same clock before **each**
  request. Quiet observations may supply admission only. Retain 1:7
  work to rest, host-load and service holds, per-lane sensors, global
  pause and all hardware counters. Stop at package ≥85 °C, worker or
  supervisor ≥76 °C, changed counters, timeout or guard failure.
  Check the original 1,800 s ceiling for each integrated action.
* Preserve the original frozen payload checks, per-request files and
  independent numerical readers. Retain tapes of failures and successes.
  A scheduling change is never a task credit. No synthetic primary
  reference or concatenation across clocks. Separate wall times for
  historical overlap and new isolation. Report individual CPU times
  and exact numerical comparisons before discussing speed.
* Verify the planner inputs, candidates, full commands, trajectories,
  monitor events, contact data, final state and tape digests for
  u versus i. Preserve any discrepancy as a veto. Assess the paired
  hardware changes on all their prescribed cases. No promotion on
  partial results. Keep the original hand and cost baseline provisional.

## Commands on one clock at a time

Use the verified native room directory name as `room` and the current
group from [the ordered list](isolated_join.py). Begin at `stem`, then
`wrist`, then `view1` through `view7`. Start watch only after the complete
G8 panel. The same individual actions and numerical readers are shared
with the original protocol. An isolated start has a schedule field and
its own clock digest. Never use the ended public-a activation for it.

```bash
bash cx/isolated_join.sh "$room" "$group"
(
  source .local/cx-env.sh
  taskset -c 22 python -B -s -m robot.storage --gb .8 \
    taskset -c 28 nice -n 15 python -B -s -m cx.verify_epoch cx.join_evidence view
)
```

The last command invokes the registered G8 reader before reconciling
the complete paired observation. For G9 use `cx.join_evidence watch`.
The same guard accepts `cx.join_read`, `cx.join_watch_read`,
`cx.interactions report` and `cx.spoon_trial report "$key"` directly.
Keep the private records and all tapes local. The public summary has
hashes, outcomes, safety warnings and costs. Process and elapsed ratios
are separate. A clock change excludes the affected elapsed ratio. A
changed observation, state, command, path, safety event or tape blocks
speed credit. The G8 donor's sim_s field is a wall timer for execution,
while G9 sim_s is simulated motion time and enters the comparison.
