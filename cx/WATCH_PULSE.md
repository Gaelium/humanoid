# cxrigid06 · When should the robot look again before driving?

Two public [recovery histories](WATCH_ROUTES.md) have an actual
motion-triggered replan. The cup was pushed at tick 83 of a 400-tick
wait, the block at tick 284. The donor allows 24 ticks for the pulse
and another 120 to settle. For the block, this interval extends
past the first drive command. A look during the wait could arrive
too early. Waiting too long could commit a blind drive. Test the
physical premise of [the pre-motion check](JOIN_RECOVERY.md) with
two separate parallel simulations. The recorded early and late
disturbances and the original collisions stay in the ledger.

## Inputs and independent controls

Use the already authenticated fxrecover07 development repeats in
cxrecover01, cup index 2 then block index 201, watch, push_wait,
A, stale, 20 ms. No reserved data, new registered action, selection
by outcome or change of goal. Use the same frozen Fable plant, full
installed robot, clutter, article, camera calibration, physical
model, feedback, wrist drive, message delays and command noise.
One 3.3.7 stow through tick 400 per scene must reproduce the
recorded initial assets, first observation and physical state at
the first attempt. End before executing any command of that plan.

Save the state at the start of the pulse including solver warm
start. Save all following 250 µs motor commands, external loads,
positions and velocities until tick 400. Check the measured pulse
and zero load afterward. Keep the original 35-iteration solver
if so configured in the XML. Do not change contact parameters,
mesh, timestep or controller. Reuse this pass as the native
reference. The independent 4.1.0 CPU control integrates only
the affected suffix from identical initial state with the measured
commands. No timing repetitions. These two short CPU passes are
needed to establish the donor command waveform and measure solver
error before using a GPU forecast to decide on observation timing.
Their outputs cannot come from the solver being tested.

## Parallel disturbances

One unmodified measured pulse and a zero-force control accompany
eight evenly spaced accelerations inclusive of 5.5 and 8 m/s²
and 96 directions at 3.75° increments starting at +x. Apply
article mass times acceleration to its center of mass for the
same 24 ticks. Use 770 worlds per root from the same pre-pulse
state. Preserve full contacts with neighboring items, furniture
and robot. Replay the measured command waveform without adding
feedback from counterfactuals. External loads other than the
specified horizontal pulse must match. A new robot contact
invalidates an isolated motion assumption. No prediction can
become a manipulation command or a replacement task score.

Run fully deterministic MuJoCo Warp with dense Jacobian storage
only if native AUTO is dense, bounded graph memory, the existing
constraint reserve and every per-step stability and overflow test.
Submit no more than a 5 ms interval at a time, check device status
between submissions and retain the integer step clock. Match each
world's engine clock to repeated addition in its actual precision.
Require the original 20 steps for the first 5 ms and every later
interval. Preserve all guard limits and count each physical world
step once, excluding warm-up. Report worker SM samples, VRAM, peak
temperatures, admission, actual integration and elapsed time.

## Decision

At every 200 Hz endpoint require the same [short-horizon limits](RIGID.md)
on article and pad positions, article orientation and linear and
angular velocity for the measured pulse against **both** controls.
Report first disagreement and error at the end of the wait separately.
Require the CPU controls to agree too. Keep the 10 mm horizontal motion
threshold from the original monitor. Report whether each solver sees
a change at the first tick, at the midpoint of the original wait
(tick 200), and immediately before drive (tick 400). A tick before
the pulse is shared and comes from the authenticated native prefix.
For every forecast compare the displacement at each earlier instant
with the final displacement, and report first crossing, return below
threshold, speed above 0.05 m/s, tilt above 12° and robot interference.

The 10 mm test here uses simulated state for scoring whether a
physical shift exists. It cannot measure camera detection, prove
support, give a safe departure time or establish recovery. Keep
the commit look and all native checks. Any control disagreement
blocks substitution. Retain counterfactual results as hypotheses
only, with no success rates inferred for a population of homes.

### Camera check before the first native recording

While the single native stow control is running, take the two
alternative second views at ticks 200 and 400. Clone the camera
after the first observation so both comparisons use the same next
noise realization. Keep the original odometry, true mounted imaging
and calibration split, and use the donor estimator with observed
sides on that image. Compute the donor movement detector separately
from the scoring displacement above. Preserve frame digests, missing
targets, measured positions and all detector reasons at both times.
The exposure consumes no additional simulation steps and must leave
the tick-400 state unchanged. No new attempt or hold is executed.
This compares two sensing moments, without the required 80-tick
hold, planning latency or completion gate of the live controller.
