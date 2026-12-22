# cxrigid02 · Predicting the instant a robot releases a plate

The original [64-state test](RIGID.md) rejected substitution. On one
release state the CPU versions disagree by 0.231 rad/s. No prediction
can be within 0.10 rad/s of both if their separation exceeds 0.20.
Keep both independent controls and every original limit. Never convert
a solver disagreement into a placement credit.

Use the original authenticated states, dimensions, solver settings,
20 held-command steps at 250 µs and angular velocity in the same frame.
Reproduce each of the eight release states in each native CPU library
and repeat with the three input arrays rounded once to float32. This
costs 320 steps per installed CPU version. Only those libraries provide
independent double-precision contact and impulse references. Record
every contact on the article, contact force, active constraints and
velocity after each step. Require the ordinary double runs to reproduce
the original frozen endpoints. No other CPU benchmark is required.

Run all 64 real states on MuJoCo Warp. Compare the changing contacts
and angular rates to distinguish the initial state representation,
contact generation and integration. Use the full robot and independent
render-free geometry check. Do not hide solver overflow, a missing
contact or a change of solution in a mean. Measure the complete batch
including input, reset, device synchronization and host retrieval.
Keep the 1.5× speed test separate from numerical acceptance. Warm-up,
compilation, validation and safety holds also enter the job wall time.

A conservative GPU screen may send a transition to both CPU controls
for further review. It must be based on physical state or contact,
never a scene name, frame number, reference output or known score.
Report all 64 outcomes, fallback counts, false negatives and costs.
A flagged prediction still fails the original all-lane substitution
test when it exceeds a limit. If the CPU solvers disagree, withhold a
common prediction. These states have already been inspected and are
development evidence. No prediction authorizes physical operation.

## cxrigid03 · Can the same screen protect different plate actions?

The first 64-state screen caught all disagreement in 12 flagged
worlds, with 10 extra calls for review. It retained 52. The five
predictions varied by up to 0.02921 rad/s relative to the first.
Before examining new profiles, preserve that rule and compare it
with a conservative extension. Also request every determinism option
in the installed solver, including invariant floating-point reductions.
Keep the exact same plant, integrator, step, commands, numerical limits,
warning vetoes and 1:7 isolation. This is a development comparison.

Use the original eight [plate recordings](../cxsense/cxplate01.md)
in published order. Select the same eight equally spaced snapshots
in each of eight phases on each recording. Use each bitwise distinct
position, velocity and command triple once per prediction. Keep an
index to all 512 source slots. The first 64 use the frozen reference
endpoints. For previously unobserved states only, obtain one independent
20-step reference from each installed CPU version. Those CPU integrations
check whether a fixed contact rule could miss a different failure.
Do not use them for speed or as proposal inputs. No new physical
trajectory, parameter search or additional application score.

For every GPU prediction keep the original veto for changing counts of
active article contacts with moving or fixed bodies, or simultaneous
moving and fixed support. For the extension also refer *any* active
fixed support to both original controls. Do not use a phase, technique,
index or reference result to set a flag. Report retained, missed and
over-referred states for each rule and on the new states separately.
Test the first 64 again within the larger solve. Compare all coordinates
and flags bitwise across five repetitions. A discrepancy between the
two CPU controls also prevents a common decision. Count a retained state
as unsafe if either CPU comparison fails. A veto delegates a decision
and never erases an original disagreement. No adoption unless all original
requirements pass. Include transfers, actual launch time, rests and the
cost of any rechecks in performance claims.

## Capped-host release result · 18 December UTC

**Retain both native solvers and reject general substitution.** On
release states 49 and 50 the two CPU versions encountered different
contact sets on step one. The cylindrical foot met the surface at
five points in 3.3.7 and one in 4.1.0. Even with the same initial
state and XML, their angular speeds diverged beyond the limit by
step six. The table reports differences of angular velocity vectors
in rad/s at the end of 20 steps. The device column uses the final
repetition with full contact history.

| State | Native vs host | GPU vs native | GPU vs host | Largest endpoint change from rounding either CPU input |
|---|---:|---:|---:|---:|
| 49 | 0.18881 | 0.13458 | 0.05509 | 0.000010 |
| 50 | 0.23099 | 0.06434 | 0.16687 | 0.000219 |

Rounding initial values cannot account for the observed discrepancy.
In state 50 no single prediction can satisfy both controls. The
transition veto caught both failing worlds on all five passes,
retaining 52 of 64. The 10 additional referrals need independent
checks too. Knowing these results before constructing the rule
precludes an accuracy claim on other conditions.

Measured 6,400 world steps over five passes in 1.749 s, or 3,660/s.
There were 1,280 distinct state-step pairs. Median CUDA interval
35.89 ms and median guarded batch wall 422.23 ms. Total guard 54.22 s
(118 timed steps/s), 354.42 s with admission (18/s). Package and
device peaked at 66 and 43 °C. Peak process allocation 290 MiB.
The four PID samples across the whole guard each reported 1% SM.
No process samples occurred during the timed window, so its SM
utilization is unknown. The median device interval excludes host
preparation and any delay before submission. It cannot be used as
wall performance or utilization.

### Workspace revision before the first 411-world prediction

The first attempt stopped during initialization. With 512 constraint
rows per world Warp requested a deterministic sort workspace of
2,198,873,087 bytes in one dimension, beyond the signed 32-bit
extent. No timed prediction. The guard lasted 112.83 s, 412.87 s
with admission. Four process readings at 1% SM and 1,380 MiB peak.
CPU package 76 °C, GPU 44 °C, minimum free memory 6,071 MiB.

The original 64-world run peaked at 80 constraint rows. For the
deterministic batches reserve 160 rows per world. Keep all 192 contact
slots, every original step, the solver settings and overflow checks.
Reject a run exceeding 144 constraint rows or reporting any overflow.
Do not clip a prediction to fit. Keep the original failed launch.

## First independent 411-world result

The 512 slots contained 411 distinct states. The two one-pass controls
each integrated only the 347 new worlds (6,940 steps). The 3.3.7 and
4.1.0 passes took 6.92 and 3.66 s inside their respective guards,
13.14 and 11.47 s for their supervised workers. No timing repetitions.
All five device forecasts matched each other bitwise. The high-water
mark was 88 constraint rows. The following counts were unchanged on
every repeat.

| Check | All 411 | New 347 |
|---|---:|---:|
| Native CPU versions outside an original limit | 12 | 10 |
| GPU outside either CPU limit | 11 | 9 |
| Worlds where a common decision fails at least one comparison | 13 | 11 |
| Transition referrals | 125 | 113 |
| Transition retained, no observed miss | 286 | 234 |
| Any fixed support added to referrals | 252 | 212 |
| Retained after the extra veto | 159 | 135 |

The GPU disagreed with 3.3.7 on seven worlds and 4.1 on eight.
All angular velocity maxima exceeded 0.10 rad/s, reaching 0.20810,
0.16687 and 0.31717 rad/s for GPU versus native, GPU versus host and
native versus host. The more restrictive veto bought no additional
coverage on these samples. The disagreements remain visible even
when flagged. Preserve both controls.

The 41,100 timed steps took 37.91 s (1,084/s), including five passes
over 8,220 distinct state-step pairs. The guard took 105.56 s (389/s),
405.59 s with admission (101/s). Worker SM mean 86.21%, peak 98% on
62 samples during measurement. Peak worker memory 3,114 MiB, minimum
free 4,340 MiB. CPU package 71 °C, GPU 54 °C. High activity with
this deterministic sparse reduction still left a median of 7.182 s
for a single interval over the 411 worlds.

### cxrigid05 · Match native Jacobian storage on GPU

Before changing the model, require that 4.1.0 CPU selects a dense
Jacobian on the original AUTO setting. The installed Warp backend
chooses sparse for more than 32 generalized velocities. This uses
a large deterministic sort in the sparse Newton update. In a separate
device-only test explicitly select dense storage in the conversion
of the same 35-velocity model. Preserve the immutable source XML,
every constraint, full determinism, all physics options, controller
intervals, warnings and the 144-row rejection. Keep the native model
at AUTO and validate the same inputs and two independent controls.

Run all 411 worlds. Compare the same five guarded forecasts to both
CPU controls and each dense result to the authenticated sparse result.
Reject general substitution on any original failure. Evaluate speed
separately and retain all disagreements. Before using this layout for
the mug-interval test require bitwise repeatability, no newly missed
world after the transition screen, no additional solver disagreement
in any previously retained world and an improvement in measured batch
time. No broad CPU benchmark or new task outcome.

### Dense result

Median batch time fell from 7.182 s to 0.938 s (7.65×). The five
passes took 5.357 s including transfers and holds, or 7,673 timed
world steps/s. With setup and verification the guard lasted 99.01 s
(415/s), 399.08 s including admission (103/s). Peak process memory
was 1,000 MiB, CPU peak 68 °C and GPU peak 49 °C. Seven PID samples
in the measured window averaged 5.29% SM with a 6% peak. The sparse
path kept the device busier while completing substantially less work
per second. Both timings include interruptions from feeder pacing.

The dense result was bitwise stable across five repeats. All 411
endpoints were within the original limits of the sparse forecast.
No transition referral changed and no previously retained world
exceeded either native limit. State 160 now met the 3.3.7 limit
but still has a disagreement between CPU versions. Six states
exceeded the native limit and eight the host limit, ten in their
union. Keep all 125 referrals and withhold general substitution.
The inexpensive layout is eligible for the separate
[integrated mug experiment](MUG_PREDICTION.md).
