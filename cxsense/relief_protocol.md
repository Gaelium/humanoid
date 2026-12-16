# cxbrake03 · Separate the triggering time from the distal joint response

## Decision and failure mechanism

In [cxbrake02](cxbrake02.md), returning all 12 joint goals
toward measured positions (Settle) reduced impulse on both
unloaded approaches. Four wrist flags appeared just 2 ms after
the changed packet arrived. The bin still crossed the support
threshold. Holding all goals (Freeze) increased the plate impulse.
Neither is acceptable. The original side-aware planner completed
both tasks. Test a residual response for an approach that missed
the barrier. This is simulation only and uses development cases.
It cannot qualify a reliable recovery or hardware safety feature.

The test has two factors. Preserve **Braked** from the original
study. Also test **Slow** from [cxwheel04](drive_protocol.md).
Both use the same nine-sample buffer and disregard the first
eight ticks. Slow first triggered at 6.215 s on the bin. That is
10 ms after the first sampled disallowed pair but 390 ms before
the official collision time. Retain its original failed timing
classification. Here the separate question is whether reacting to
a transient can prevent the subsequent support failure. The
simulator's contact labels never enter either online detector.

Compare Settle with **Proximal**. The latter issues exactly the
same wheel and jaw requests, and the same measured-position
motion on both lifts, shoulders and elbows. Keep the three
distal joints on each arm at their last submitted targets,
as in Freeze. No speed, wrist, delay or actuator model changes.
The same 25 ms return allowance, 20 ms delayed channel and
actual packet losses apply. No access to contacts, future
positions, object identity or simulator coordinates in a response.
Preserve the original pre-grasp restriction, the original program
duration, the no-resume rule, all existing faults and zero credit
for every interrupted action.

## Exact cells

Reuse only the already verified, unmodified A and S controls,
Freeze and Braked Settle from cxbrake02. All current inputs and
archived journals must match their public summaries. On A run
Braked Proximal, Slow Settle and Slow Proximal on each of
plate/room and bin/both. Run Slow Proximal once on S for each.
Eight new actions. Keep both trigger choices on the plate even
though they appear simultaneous. Require exact resulting
observations, words, applied controls, losses, sampled forces,
events and final states for that paired negative control.
Keep all eight new 20 Hz tapes. Reject a different initial image,
plan, reset, physical state before delivery, or loss history.

## Scores and promotion

Re-score **every** A control and intervention from the same first
disallowed contact in the uninterrupted original. Use two windows,
the next 200 samples (1 s) and every remaining sample through
the original horizon. Sum positive normal force across all
disallowed pairs, using the inherited allowed set and 5 ms cadence.
Report peak, sampled impulse and time with any disallowed pair in
each window. Preserve the official sustained contact result separately.
Earlier response may prevent a sustained flag without eliminating
the original transient. Never count that as a collision-free motion.

To qualify for further study a policy must, on **each** A episode,

- Trigger at or after the first sampled pair and change the first
  received command no sooner than 45 ms after detection.
- Raise no support, traction, speed, duty, reach, wrist or other
  machine fault through the full horizon. Keep disallowed contact
  as a separately reported fault. List every failed task milestone.
- Reduce sampled impulse strictly and never increase peak force
  versus Original in either window.

Both S actions must remain identical, without alarm or intervention.
Compare the same policy across both A cases. Do not combine the
better result on one case with a different policy on the other.
Include failed gates in the comparison. The small selected panel
cannot support generalization or determine physical loads.

Run `cxsense.relief_study run` under the light native guard,
`resume` only after reviewing a stop, then `report`.
