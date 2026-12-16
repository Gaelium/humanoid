# cxbrake01 · Does a timely remote response change the physical outcome?

## Decision and constraint

The [two 200 Hz digital prefixes](drive_protocol.md) produced
rapid-deceleration alarms at 5.860 and 6.630 s. The corresponding
first simulated support margin flags in the uninterrupted controls
were 6.060 and 6.685 s. At the bin there are only 10 ms left after
a 45 ms response budget. That calculation says nothing about the
actual machine's momentum. Test the physical response inside
simulation only if **Braked** clears the full cxwheel04 remote
gate on the archived 20-action control set. Otherwise defer this
experiment and preserve all diagnostic failures.

Use the same frozen executor and public G8 inputs as cxwheel03.
The A plate in the changed room and bin with both changes are
the challenge pair. The S methods on those requests already
completed them. Include S as a paired alternative that perceived
the side returns before motion. Both stages of these comparisons
are development evidence. Do not generalize from two contacts.
Do not treat an alarm as a substitute for collision avoidance.

## Matched response arms

Keep the full dynamic duration. Use the identical sensor, physics,
channel loss draws, 20 ms forward delay, slew limits, gravity
compensation and effort limits. No kinematic resets, new forces,
rewritten packets or use of environment truth for the response.
Continue measuring all existing failures. The response does not
resume a task. Any trial with intervention receives zero credit.

1. **Original** runs with the digital observer but takes no action.
2. **Freeze** retains the most recent submitted arm and wheel
   position targets when the response becomes available. Set
   base feedforward to zero. Retain the same jaw request.
3. **Settle** returns the requested joints toward the quantized
   encoder readings captured at the alarm. Move each target no
   faster than its existing speed limit per servo tick. Set the
   drive position to the odometric estimate captured at the alarm
   and base feedforward to zero. Retain the same jaw request.
   This tests whether removing stored position error helps.

Initiate the response at the fifth 5 ms tick after the first
digital alarm to include 20 ms return delay and the next outer
loop. Retain the normal forward packet queue. Report the first
delivered command difference relative to the original. Packet
loss can lengthen the delay. The return link is an idealized
fixed delay without loss. Use the arrival tick's previous plan
target as the Freeze reference. Use only **unloaded pre-grasp**
phases for this experiment. Never intervene after acquisition
or if a closing request has begun. No latch release or escape
motion. Recheck all dynamics before the intervention and every
saved state in unmodified runs. Compare identical applied inputs
through at least the first 45 ms of the response window.
On S run one Settle sentinel per task and require exact unchanged
execution with no alarm. Run all three arms on each A challenge.

## Scores

Record every 200 Hz sample and keep continuous 20 Hz controls
and geometry tapes through the original duration for offline
review. Report the complete event sets, support margin, wheel
slip and wrist readings. Compare sampled disallowed-contact
normal force over the first second following the alarm using
the same pair orientation and allowed set as the original monitor.
Sum nonnegative normal components across disallowed contacts at
each sample, count time with any disallowed pair and integrate
the sampled sum over 5 ms intervals. Exclude intended floor and
hand contacts. Peaks between observations may be missed.

Advance a response only if **both** A cases avoid tip and traction
flags through the original horizon, no new monitored machine
faults arise, the first-second contact integral declines on each
case without any increase in the peak, and both S sentinels are
unchanged. Report contact and all other failures regardless of
these comparisons. No human safety, force qualification, recovery
credit or hardware recommendation follows. Outcomes compare
stopping an unladen simulated approach with letting it continue.
Keeping a load stable requires a separate policy.

Reproduce using `cxsense.response_study run` and `report` in
the original native project guard. Use `resume` after checking
an interrupted attempt. The runner requires the complete matched
cxwheel04 and cxwheel03 journals and their published summaries.

## Execution reader correction · cxbrake02

The first cxbrake01 control under
`9506ec7444abfbaad4c8a9289a53b0ea5d5c8a24` reached the end
of its simulated motion. The runner then rejected Fable's
dictionary of pose errors as if it were a textual exception.
There were zero scored rows. Its manifest SHA-256 is
`4f838ef9ef4fd183cc40002e3b8bf0e480acdc04be3c51185954e65acd141dcb`.
Its unscored tape SHA-256 is
`1adacac49a0ca70a49dea01a7cb03ab2d9281524aa95d7f6acf7e70b1060eaf1`.
Preserve that local directory.

Use **cxbrake02** for all eight trials with the same registered
policies, metrics, timing and eligibility rules. Require
`executed=1` and an exact match to the archived numerical pose
score. Reject exceptions, missing scores and changed scores.
The executable module and stage names are unchanged. Re-run the
first control from scratch and count only its new observation.
