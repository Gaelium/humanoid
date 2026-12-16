# cxplate01 · Plate closure speed and reaction forces

The [camera pilot](cxview02.md) credited the unfiltered S plate plan.
The R plan passed the raw task and exceeded the 10 N support limit in
one 5 ms sample during the grip. Differences in the fitted geometry
were below a millimetre. Before changing the pads, test whether a
lower closing rate can reduce that peak while keeping the same path,
effort, acquisition dwell, channel, controller and hardware. A second
question is whether 200 Hz sampling hides larger transients.

## Frozen comparison

One deliberately selected G8 **development** request, plate/room,
from `0db3004dc9689f8f8f0aa4af2199df5ce8d044ee`. Use the default
planner and joint executor from `9824e719022a6a34198d291a9e92998af14a4aaa`
through `cx.frozen`. Refit the checkpoint S estimate and the Codex R
estimate separately as in [cxview02](action_protocol.md). The planner
receives only the camera-derived estimate and the usual seed-zero
`sight.brief`. No dynamics outcomes influence planning. Keep the exact
same 20 ms delayed control, initial poses, true room, simulator step,
support gate, wrist-based landing and all scoring events. Verify path,
initial and terminal state, support peak, raw result and credit against
both native controls in [the earlier table](cxview02.csv).

For each estimate plan once and deep-copy the complete program and
landing feedback for each physical run. The landing hook keeps its own
grip easing and tare, so each copy must reference its own program. Use
the native per-jaw effort and log the delayed effort. An instruction to
close the jaws does not establish contact. Record the following levels.

| Policy | Per-side maximum rate of motor setpoint during closure |
|---|---|
| native | 15 mm/s, unmodified |
| slow9 | 9 mm/s |
| slow6 | 6 mm/s |
| staged | 15 mm/s, then 4.5 mm/s per hand upon a delayed sensor trigger |

The checkpoint series regulator advances its target every 5 ms, followed
by the existing position and motor control. Change only its `speed`
setting during the first 340 ticks of the already delayed finite closing
command on each hand. This matches the planned 1.70 s grip dwell.
The timing starts when the local drive receives that command. Leave the
92 mm reset to 30 mm approach under the native rate. Preserve the
4.5 mm/s trim below 1.2 N and 21 mm/s opening. Restore 15 mm/s on exit
or timeout. Check byte-identical pre-closure signals and unchanged
compiled assets, path, gap, effort, delay, loss count and duration.

The staged policy uses only 0.1 mm slide encoders, existing binary pad
strips without contact identity, and estimated plate diameter. Feed the
gap and strips through a further four-tick observation delay. Once a pad
reports touch or measured full gap reaches the threshold, latch the slow
rate for that hand for the rest of the closure window. The threshold in
mm is `8 + r - sqrt(r² - 32²) + 4`, with `r = estimated diameter/2 - 8`
in mm. This uses Fable's 8 mm thickness prior, the sagitta across a
64 mm face and 2 mm additional travel per jaw. It is a geometric
approximation. The strips in simulation are ideal binary sensors.
The measured gap can differ from the separation at the inclined rim.
A 6 mm/s rate can exhaust the fixed dwell before full closure. Count
the resulting failures. Do not change dwell or censor failed records.

## Measurements and decision

Record compact 20 Hz local replay tapes and a separate local trace at
each 250 μs integrator step. Solver reactions are read immediately
after the step using the inherited sample convention `t = i × dt`.
Shaft and slide displacements and spring force use their pre-step
values. Keep the following channels distinct.

- Delayed command, signed average finger command, speed limit, shaft
  position, drive demand, modelled elastic
  coupling effort and measured slide gap for each hand.
- Contact normal force summed separately over all plate contacts on
  each of the four pads, with the inherited alias mapping.
- Sum of positive normal reactions between plate and support, less
  true plate weight and clipped at zero. Ignore the initial 300 ms
  only for the support audit, as in `robot.home.Task`.

The latter two use hidden simulator state for post-choice scoring only.
Normal-load sums alone cannot predict pressure or fracture. The
modelled contact stiffness and solver timestep may affect the peaks.

Keep official 200 Hz credit. Verify every aligned support observation at
200 Hz against `Task.sample`. Recompute all 20 integer sampling offsets
from the 4 kHz trace. Report peak and time, sampled duration above 10 N,
number of sample offsets detecting a violation, time integral of excess
above the 10 N limit, highest pad load and coincident signals at peak
support. Validate the local trace and tape hashes before reporting. Also report first positive
four-pad contact, acquisition time within the inherited 120 ms window,
drift, tracking events, duty and wrist moment, planning and execution
time, memory use and interventions.

The primary comparison is staged versus native on R, with S as a required
regression check. Retain a rate for wider development testing only if S
and R both pass the official task, the 4 kHz support peak stays at or
below 10 N for both, and neither 4 kHz peak per-pad load rises by more
than 10% relative to its own control. No hardware or household safety
claim follows. This is one linked physical request with two perception
choices, so independent-home confidence intervals are undefined.

Register this protocol and source before running. Use one CPU under
the project storage guard, CUDA disabled and `cx.cool` active.
Use `resume` only for recovery of a partial run with identical sources.

```sh
taskset -c 28 nice -n 15 python -m cx.cool cxsense.plate run
taskset -c 28 nice -n 15 python -m cx.cool cxsense.plate report
taskset -c 28 nice -n 15 python -m cx.cool cxsense.plate csv
```
