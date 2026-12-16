# cxwheel04 · Observe the received command and detect a rapid loss of motion

## Why change the signal?

The first two public collision replays of [cxwheel03](clock_protocol.md)
matched their original 20 Hz traces. Phase changes alone produced
a 730 ms delay on one plate sample. At 200 Hz the same static rule
fired 705 ms before the recorded plate flag and 1,405 ms before the
bin flag. Two counts in 5 ms allow 0.614 rad/s on a shoulder axis
but only 9.77 mm/s on a lift. A demand can be large at normal speed
because the [joint servo](../robot/machine.py) includes damping.
The recorded bin shoulder was already carrying more than five times
peak **static demand** near the flag. This expresses the setpoint difference in
units of the static limit. No torque sensor is involved.

There is a further observation issue. The [instrumented loop](../robot/instruments.py)
retains the digital word in `previous`, then subtracts its simulated
encoder residual when writing the MuJoCo control vector. Treating
that latter value as the received command, as the recorded-data
proxy did, mixes an implementation detail with a measurement.
Reproduce the proxy only as a historical diagnostic. Test the actual
held digital word against the pre-step position count on the same
200 Hz clock.

The two selected positive trajectories informed this design. The
other 18 drive histories have not been generated at this rate.
All are development runs. They were already examined at 20 Hz.
Keep the decision fixed before generating the remaining 200 Hz
histories. The result is a sensor diagnostic, without a change
to any programmed action.

## Inputs and controls

Re-execute the 20 public actions in a **separate native batch**
with the same reviewed Fable and checkpoint sources as cxwheel03.
Use the original plans and require the same full image, estimate,
program, state, event and 20 Hz tape checks. Recheck the previous
200 Hz observation stream for all six axes against cxwheel03.
Retain the complete drive words and observations locally.

At each 5 ms tick, read `Sensors.position()` before the servo
call. After the unchanged call take the six non-wrist entries of
`previous`. A lost frame retains the prior command. The diagnostic
receives only these channels and installed resolution, velocity,
stiffness, damping and peak effort. It receives no object, contact,
trajectory names, future samples, requested path or physical pose.

Evaluate these rules separately, using a persistent first alarm.

- **Proxy** repeats the previous post-step 200 Hz samples and
  adjusted simulation inputs as a control.
- **Word** changes both inputs to the synchronous digital pair and
  retains the prior two-sample static test.
- **Slow** requires the same axis and direction on two successive
  samples with static demand at least peak. Over the latest 10 ms
  require absolute travel plus one encoder count at most 10% of
  rated travel for that interval. Subtract damping times this
  upper estimate of absolute *average* speed from the latest
  static demand magnitude. Require the remainder at least peak.
- **Braked** is primary. Keep the Slow conditions and require that
  the same output was advancing in the direction of demand at more
  than 25% of rated speed from 40 to 20 ms before this tick, even
  after subtracting one count from signed travel. A channel with
  insufficient history cannot assert this event. The current
  decision may never revise an earlier alarm. Also expose the
  first qualifying lift alone to locate any rotational confound.

The speed fractions, time windows and dwell are engineering choices
informed by these first two contacts. The speed estimate ignores
intra-window acceleration. Neither it nor the static demand implies
a bound on instantaneous load. Braked can miss very slow contact,
a collision from rest, sliding wheels or a hand already under load.
It cannot replace a general obstruction or motion check.

## Scoring and next decision

Retain every cxwheel03 nominal event and timing criterion. Check
the precise interpretation of the archive clock too. The monitor
samples at 5 ms and declares collision after 20 ms of consecutive
disallowed contact. It records the current timestamp minus 20 ms.
Reconstruct the same first flag from the returned geometry pairs
and fixed allowed set after the decisions. Also report the first
sampled disallowed pair, the beginning of the sustained sequence
and its confirmation time. A tip flag means a simulated support
margin violation. No observed tip-over is required by that metric.

The primary digital candidate must have zero alarms in collision-free
recordings, both alarms from 0 through 250 ms after the original
flag, and positive lead after the same 5 ms local or 45 ms remote
budget before the first tip and traction flags. Report the budgets
separately and all controls, gains and regressions. With only two
contacts a pass advances only to a **simulated** intervention test.
Keep held-out and hardware claims closed.

Use the native project guard and `cxsense.drive_study prefix`,
`resume` then `report` after completing cxwheel03. The first two
records count exactly once. Only sanitized summaries and hashes
belong in version control.
