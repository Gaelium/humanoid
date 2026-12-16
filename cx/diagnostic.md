# Crossed control checks · 16 December 2026 UTC

**The planner recovered all three selected furniture collisions on
flatmixed.** Matching pass counts obscures two other results. A and C
each earned five delayed credits but swapped six decisions. The single
committed Fable controller matched 16/16 historical gate outcomes across
two modes, yet two final states and two path hashes changed.

These eight cases were selected for failures and baseline checks in the
[registration](PROTOCOL.md). Do not extrapolate to other rooms or add
the eight to the full panel a second time. No held-out observations
were used. There were zero human task interventions.

## Per-request delayed results

Here “touch” indicates a benchmark credit with disallowed contact sampled
by the inherited monitor. A recorded collision event requires persistence
for at least 20 ms. A screen failure is retained even where the simulation
subsequently runs. “Action” and “load” use the original scoring hierarchy.

| Request | Task | A | C | B | D |
|---|---|---|---|---|---|
| 12420001 | Cup | pass | pass | pass | pass |
| 12420002 | Cup | screen | pass | pass | pass |
| 12420008 | Bowl | load | pass | pass | pass |
| 12420141 | Handoff | action | pass | pass | pass |
| 12421835 | Cupboard | touch | screen | pass | pass |
| 12420030 | Drawer | pass | screen | pass | pass |
| 12420335 | Cupboard | touch | screen | pass | pass |
| 12421157 | Palm brush | pass | pass | action | pass |

- **A and C.** The [16 original controller trials](results/cxcontrol01.json)
  reproduce eight path hashes per configuration. All A initial and final
  state hashes agree. Historical C has no final hashes. Its eight asset
  digests, event lists, event times and clearances match. Three C screen
  losses on furniture correspond to three first contacts between yaw case
  and side wall. In A the two credited cupboards show the B-side upper
  arm touching the opposite wall. The cup screen pinpoints a forearm,
  while the first disallowed contact is the belt case. Keep both witnesses.
- **B and D.** The [32 new executions](results/cxg701_diagnostic.json)
  match the room and start hashes. B and D each pass all eight in mechanical
  mode. With delay, B reproduces the palm brush slider speed and deep
  contact failures, while D passes. Neither shows an unauthorized sampled
  touch. D gained one and lost zero vs B, +12.5 percentage points
  (descriptive simultaneous interval −42.0 to +57.5). The uncertainty and
  packaging gap keep D experimental.
- **One source vs historical.** For B, all asset digests, all 16 decisions,
  all raw event times and 14 of 16 final hashes agree. For the bowl, the
  support excess changes from 0.976 to 1.569 N in M and from 1.394 to
  4.522 N in E. Both still clear 10 N. Grasp name, route, shift, nominal
  force, duration and search count match. The committed bimanual module
  changes article yaw handling, candidate generation and grip easing
  on contact relative to the original study. Run separate ablations
  before assigning cause. The agreement in credit on these cases cannot
  establish a full single-source reproduction.

## Computation and reproduction

| Config | Jobs | Sum CPU s | Plan median / p95 / max s | Median commanded duration s |
|---|---:|---:|---:|---:|
| A | 8 E | 161.83 | 0.375 / 0.782 / 0.851 | 22.495 |
| C | 8 E | 159.97 | 0.403 / 0.649 / 0.655 | 22.245 |
| B | 8 paired M+E | 537.44 | 0.526 / 1.333 / 1.614 | 19.930 |
| D | 8 paired M+E | 537.47 | 0.765 / 3.589 / 4.661 | 20.175 |

The inherited method times command generation. B and D time skill
creation and search once, then reuse the plan for each mode. The first
batch used two then four CPU workers. The second used eight. Frequency
varied during parallel computation. Durations are simulated reference
times. The worker wall and CPU figures in the linked files include
preflight and scoring and give no matched speedup. The largest observed
peak worker RSS was 239,172 KiB.

The A/C revision is `4a02ae108f165380ff9f608938c2328e75c747b6`.
B/D used `a06323704a6eeb9090725a38a6910d6ba5cc612a`. The controller
archive digest is identical across these commits. Run the diagnostic
commands in the registration first. From this analysis revision use
the following on the local results. The optional observations argument
reads allowlisted historical JSON only. Omit it to compare to committed
tables without the local C control or fine-grained Fable timing and paths.
Expect wall times and content digests to differ across independent runs.

```sh
python -m cx.evaluate cxcontrol01 --observations "$DEVELOPMENT_RUNS"
python -m cx.evaluate cxg701 --observations "$DEVELOPMENT_RUNS"
python -m unittest tests.test_cx_evaluate tests.test_cx_comparison
```

## Four admitted recovery requests

The [recovery summary](results/cxrecover01_diagnostic.json) comes
from `480932442cfe99ade92f6fa56311e5fc28017c57` with the unchanged
controller archive. All 40 sessions have a single start and one terminal
record. All initial states, assets, image sequences, plan hashes,
attempts, end hashes, event lists and decisions agree with fxrecover07
and fxrecover08. Execution times in the simulator agree. The policies
start from the same stale observation. No intervention, copy or
force-triggered recovery was used.

| Criterion | Retry | Watch | Gained | Lost |
|---|---:|---:|---:|---:|
| Correct decision with disturbance | 11/16 | 15/16 | 4 | 0 |
| Silent failure with disturbance, lower is better | 5/16 | 0/16 | 5 | 0 |
| Placement with article present after disturbance | 7/12 | 11/12 | 4 | 0 |
| Delivered with article present after disturbance | 7/12 | 10/12 | 3 | 0 |
| Adapted strict with disturbance | 7/16 | 8/16 | 1 | 0 |
| Declared removal | 4/4 | 4/4 | 0 | 0 |
| Strict with no change | 4/4 | 4/4 | 0 | 0 |

The monitor added eight replans, all within its two-second modeled
hold. Retry added none. Each policy exceeded the optimistic two-second
initial wait once, in a removal. Median simulated session duration rose
from 18.81 to 21.90 s over disturbances. The maximum rose from 22.65 to
70.78 s. The total CPU requirement over all 20 sessions per policy was
0.128 and 0.172 core-hours respectively. The peak process RSS was
557,112 KiB. We used four workers before a cooling pause between jobs
and three thereafter. These are observation costs on a shared laptop.

The simultaneous discordance interval for correct decisions spans
−18.0 to +55.9 points if requests are independent. There is only one
root identity per task and four correlated disturbances per identity.
Use these figures to check reproducibility. Reserve the full comparison
for the original 28 admitted cases and keep this subset nested in it.

```sh
python -m cx.evaluate cxrecover01 --observations "$DEVELOPMENT_RUNS"
```
