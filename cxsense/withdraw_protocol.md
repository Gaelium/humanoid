# cxbrake04 · Can a bounded reversal clear the obstruction?

## Why test another simulated response?

[Slow with Proximal](cxbrake03.md) limited load after two missed
obstacles but left 18.045 s and 17.270 s of disallowed contact.
Never release an autonomous planner into another motion merely
because the load fell. A small pullback using the sender's own
history could remove the remaining pressure cheaply. This is an
unloaded, pre-grasp simulation on two selected development
failures. New motion can also hit something else. Keep the
successful side-aware plans as the preferred way to avoid these
particular approaches. No retry or real hardware operation.

## Policies and causal time

Use the exact stock A and side-aware S trials from cxbrake03 on
plate/room and bin/both. Keep the original single exposure and
frozen Fable planner, simulator, controls, packet loss, delay,
support, wrist and contact checks. At 200 Hz use the same Slow
decision, 25 ms alert allowance and original delayed command
stream. The first changed drive word can arrive no earlier than
45 ms after the alarm. Never send a closing request or restart
a stopped task. Reject a response if the grasp had begun.

For each layout run three A policies and one S sentinel with
PathBack, in that order. Retain all eight tapes and the full
original duration. All policies execute identical code until
an intervention. One S run per layout suffices to test the shared
no-alarm path. Compare S individually to the successful archived S
and Stay to the archived Slow/Proximal A through the entire motion.
The original [Braked results](cxwheel04.json) first implicated
a lift on both approaches. Test the general alternative too.

- Stay retains the exact Slow/Proximal response.
- LiftBack takes the difference between lift goals submitted
  200 and 40 ms before the alarm, earlier minus later. Keep
  only positive lift increments. Hold shoulder and elbow.
- PathBack uses the same time difference on the lifts, shoulders
  and elbows. Keep its signed direction within each arm.

For every method hold wrist and jaw targets as in Proximal,
with the same zero base velocity and measured base hold. Use
the measured alarm posture for the six proximal targets. Apply
no withdrawal until 250 ms after the first modified submission.
At that point require that the common targets have been reached
by the software slew limiter. Otherwise keep Stay permanently.
Also keep Stay for an incomplete sender history. No new sensor
packet or planner information is required. Only the sender sees
the command buffer. No distance, contact, task label or future
goal can influence the response.

Preserve one common scale per arm. Limit the reversal to the
original joint bounds, 8 mm on each lift, 0.04 rad per rotary
axis, and 60 ms of full reference speed per axis. Use a single
400 ms half cosine, then hold. Peak additional target speed is
bounded by 0.236 of the normal per-axis limit. Keep the original
slew limiter as well. These small trial excursions have no
physical safety qualification.

## Evidence and decision fixed before simulation

Use the same initial pose, image, planner path, loss schedule,
pre-delivery dynamics and original 5 ms contact score. Keep
the full 20 Hz tapes and sampled forces. Check the common
approach and applied signals up to the earliest possible
withdrawal against Stay. Independently recalculate target
displacements, timing and bounds from the submission journal.
Audit S and Stay against the prior matched controls. Require
exactly identical code paths on S until the end.

Track actual geometry pairs behind the disallowed contacts
through the first 250 ms after the alarm. Record their signed
MuJoCo distances on the original monitoring state, capped above at
50 mm. Validate that each pair can reproduce proximity ≤2 mm at
its initial contact. Once a second has elapsed after the alarm,
test **every** 5 ms sample through the original end for both
absence of any disallowed pair and at least 2 mm separation
of all initial pairs. Report last disallowed sample, minimum and
final separation. A failed initial distance check means the
clearance evidence is unresolved. Do not use a missing or
inapplicable value as success. The distance witness uses the
same simulator, with no new measurement of real geometry.

A candidate advances only if it moves on both A episodes and
passes **each** of the following on each episode.

- No new disallowed geometry pair after the common prefix.
- Sustained clearance by the above test. No additional machine
  fault or new task event. At least 30 mm support margin.
- No increase in sampled peak normal load over Stay in either
  cxbrake03 window. First-second impulse ≤105% of Stay and
  whole remaining impulse strictly lower. Preserve all absolute
  results, contact times, delivery times and task scores.
- Original S motions unchanged. No task credit on A even if
  clearance succeeds.

Run `python -B -s -m cxsense.withdraw_study guard check`, then
`guard run` and `guard report` using one native 3.3.7 worker on
CPU 28 at nice 15 under the storage guard. Use the original
1:7 pacing throughout. Review any stop before `guard resume`.
No promotion to a hardware safeguard, no estimate of general
success probability and no unobserved autonomous continuation
are supported by these eight motions.
