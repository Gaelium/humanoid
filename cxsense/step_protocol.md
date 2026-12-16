# cxstep01 · Plate timestep sensitivity check

[The previous plate traces](cxplate01-analysis.md) show a 10.684 N
support peak above weight during R/native grip. The limit was crossed
on three separate solver ticks, each 250 µs. Check integration
sensitivity with the original CPU dynamic reference before using this
peak in other tasks. Full acceleration of contact observations needs
a separate parity test. All motion remains simulated.

## Paired controls

Keep the public G8 plate/room, R image estimator, right camera, native
grasp, program, original 6 N per side, 30 mm opening, 1.70 s dwell and
[closure assignment](plate_protocol.md) of 15 or 9 mm/s per side.
Use the reviewed Fable source `9824e719022a6a34198d291a9e92998af14a4aaa`
through `cx.frozen`. Deep-copy one frozen initial program. Change only
the integration timestep for each comparison, keeping the XML
identical except for that value. Run each condition from the same
stowed state to just before the planned lift at 15.20 s. Emphasize
the grip interval [13.50, 15.20) s. No release, carry or completed
task is scored. Preserve every prior controller, monitor and pilot.

| Integration step | Outer command and sampling | Wrist slot / write | Jaw period / B read / write |
|---:|---:|---:|---:|
| 250 µs | 20 steps | 1 / 8 | 4 / 1 / 3 |
| 125 µs | 40 steps | 2 / 16 | 8 / 2 / 6 |
| 62.5 µs | 80 steps | 4 / 32 | 16 / 4 / 12 |

The `three` schedule uses six 250 µs wrist read slots on each parallel
bus, write at 2 ms, outer and wrist loops at 5 ms, jaw A read at 0,
B read at 250 µs and both writes at 750 µs within every millisecond.
An integer subdivision of 250 µs preserves those instants. A 500, 200
or 100 µs solver step would shift a read or write. Use
`robot.bus_time.plan` and `robot.wrist_drive.Clock.ticks` to check the
grid. Verify all poll and write counts, 3,040 command intervals, identical
loss stream, 20 ms transport delay and matching per-hand closure onset.
Closed-loop feedback is allowed to change with the computed plant.

A second diagnostic isolates integration from feedback. Save the native
grid's full integration state at grip entry and every actuator input
and updated jaw friction coefficient during the grip. Replay them on
all three grids, holding each input for 250 µs. Keep fully simulated
joint motion and contacts. Require the 250 µs replay to reproduce
the recorded 250 µs contact samples for each speed before interpreting
finer-grid replays. This forced-input control has no task credit.

## Evidence and decision

At each solver resolution measure support excess, time and phase of
its peak, total and longest interval above 10 N, area above 10 N,
the peak 1 ms moving mean after subtracting weight and clipping,
individual pad loads, first simultaneous four-pad contact and the
time left before lift. Record the inherited 200 Hz sample and all
sampling offsets. Report solver-step width in microseconds so a peak
one step wide remains identifiable. Retain the fixed 108 ms acquisition
gate for the closed-loop prefix. Any initial contact or numerical
warning remains visible. Store 20 Hz prefix tapes and diagnostic
signals locally only.

To treat the 10 N classification as numerically stable on this request,
require the same side of the threshold for each speed on all three
grids in both comparisons, at most 5% peak and 10% integrated
above-weight load difference between 125 and 62.5 µs, and no loss of
acquisition in either closed-loop condition. A consistent ranking with
unstable peaks supports further study of the rate, without extending a
pointwise force rule. A failed fixed-input check prevents attributing
differences solely to feedback. These are linked deterministic
comparisons of one article. No home-level interval, fracture limit
or physical qualification follows.

## Budget

Six closed-loop prefixes require 851,200 solver steps. Six short
replays add 95,200. From the pilot wall and CPU costs estimate about
220–260 CPU seconds plus thermal rests. Budget ≤200 MB of new local
artifacts. Schedule through the one-core guard with the original
MuJoCo 3.3.7 environment and the outer storage monitor. Use
`cxsense.steps check` to validate instrumentation on the known
250 µs R/native case. This checks full prefix force and command
parity with the existing cxplate01 trace and exact grip replay.
It creates no new study rows. Only then run `cxsense.steps run`,
using `resume` solely on a validated interrupted journal, then
`cxsense.steps report`. Each speed is an indivisible logged unit.

Compare [13.50, 15.20) s in both methods. Use positive excess above
weight integrated over this interval for the area gate, separately
report excess above the 10 N threshold and retain the whole prefix
for the closed loop. Each relative change uses the finer result
as denominator. Zero on both sides gives zero, a new nonzero
against zero fails. Store the first sample at the pre-step clock,
the same convention as cxplate01. Require all five contact channels
and the terminal integration state to match in the native replay.
Keep the archived per-hand close onset of 13.52 s, delayed from
13.50 s by four control ticks. Do not change the existing 200 Hz
score, rescore an earlier benchmark or interpret a prefix as task
credit. No physical actuator is involved.
