# cxjoin02 · Is it useful to check for a bump before the base moves?

## What the other comparisons cannot establish

A [one-frame transfer](JOIN.md) tests recognition through release.
It has no retry or disturbance. Fable reports 9/9 monitored completions
on the nine original G9 cases in fxrecover06. An improvement there
can be in effort or response time. It cannot raise a perfect score.
Keep the original G9 cup failures, use the archived nominal panel
as a regression check, and separately exercise the two troublesome
side returns from [the recovery review](RECOVERY_SIDES.md).
The same configured policy chooses single-view operation in G8
and a monitored transfer in G9, according to the task interface.
No outcome-dependent switch. These are public development cases.

## Protocol fixed before execution

Use original G9 `reacquire.solve` with A/recover for k. For s
use unchanged watch, A/stale from the isolated frozen Fable commit
`9824e719022a6a34198d291a9e92998af14a4aaa`. Use default G9
options as in fxrecover06, including side detection, right camera
and no wrist-force intervention. Use the real checkpoint
`0db3004dc9689f8f8f0aa4af2199df5ce8d044ee`, never retry emulation
as k. Record any discrepancy with the published results. Use
the original G9 requested hand-feedback delay of 20 ms, separate
lossy drive channel, original 200 Hz controller, dt 0.25 ms,
700-tick initial wait, 24-tick force pulse, direction and mass
scaling. No change to either controller's thresholds, original
scoring, dynamical solver or sensor noise. Inputs are bounded by
each controller's native camera, encoder and contact interfaces.
The original K uses binary strips, s and i use opening and
tracking residuals. Neither simulated contact forces nor scene
geometry select a response.

| Field | Choices |
|---|---|
| Nominal, indices 0–8 | cup late, cup still, block early, spoon late, cup early, block still, block late, spoon still, spoon early |
| New side conditions, indices 9–12 | cup late, cup still, block late, block still |
| Every request | k checkpoint, s frozen, i integrated |
| Cases 0, 1, 9, 10 only | v speed only, r pre-motion check only, m integrated flatmixed, f integrated forward |

Keep original seeds on the original nine. Use the cup room
of fxrecover07 index 2 and block both of index 201 for the
four side cases, with their original noise seeds. Remove **both
loose neighbors** and set clutter to zero on every method in
those four cases. This makes the open-counter G9 scorer applicable.
Retain wall, skirt, item, task, camera and all other physical
details. Do not describe them as replications of the original
cluttered failures. Add no hidden room information to planning.
Counterbalance challenge versus undisturbed observations within
the same layout. Preserve every registered case even on refusal.

## Integration

Use the original monitor's commit look, alarm, reverse, bounded
retry and declaration. V is a fresh single-arm planning instance
per call with exact static geometry reuse. For r, i, m and f only,
add one camera frame from stow immediately before the first drive.
Hold the robot for the same 80 ticks allowed for a commit look.
Compare in the original frame using wheel odometry and the donor
motion thresholds. On a discrepancy send the normal moved result
to the existing controller and charge the original replan budget
and two-second hold. An unseen object follows the normal unseen
response. Never count this as a completed grasp. Keep the later
commit look even after a motion-triggered replan. On an unchanged
observation retain the original plan. This tests whether less
blind travel justifies another 0.4 s hold and exposure. The
simulation pauses for computation. Report process and elapsed
planning time relative to the allowances separately.

## Common scoring

Authenticate reset model, initial state, frame zero, imposed
accelerations and post-wait state independently of planning.
Match every input on the same physical machine, diagnose any
difference explicitly and withhold a matched claim until verified.
Rebuild and record both original Fable flatmixed and Codex forward
for m and f. The hardware contrast permits different machine assets
and resulting observations but requires identical scene, pulse,
seed and timing. Verify that planning and execution use the same
robot architecture. Do not change goals to reward the extra hold.
At exactly tick 700 record a common destination from the actual
article pose using the inherited scoring rule. Require both
controllers' original gates plus the common placement test at this
destination. Report separately any effect from the original G9
80 s versus the donor 140 s limit.

Require full final action, no original strict events, no monitor
interference, no negative planned clearance, a settled tick-700
article, placement ≤25 mm, tilt ≤12°, speed ≤0.05 m/s, supported
≥0.25 s, free, and completion by 80 s for common strict credit.
No retry clears a prior event. Report declaration and silent
error only for controllers that implement a claim interface.
Keep all attempts in continuous 20 Hz local tapes. Give no
completion credit for detecting a change or stopping.

Compare k, s and i pairwise within each panel with gains and
losses, uncertainty and time separately. Preserve k and s even
if another controller succeeds more often. Check s versus v and
r versus i for numerical identity and timing. Compare s versus r
and v versus i for the additional observation, m versus i for the
flatmixed layout and f versus m for the housing move. Reject a
promotion on any new strict loss, interference, silent failure,
collision or tip. Require at least one common strict gain over
both controls or a matched reduction in disturbed median motion
time of ≥10% versus s without a strict loss or any of the above
regressions for a further simulation trial. A latency overrun
always precludes a real-time claim.

Run `bash cx/join_recovery.sh 0 k` with the registered index and
letter, one session under the original cxtwin01 guard and lease.
Require the five-minute cool entry, storage check, continuous
thermal, hardware and other-load safeguards. Keep the active
reference unchanged. Review any interruption before resuming
in a new directory. Preserve all old records. No physical credit.
