# cxroute07 · Can one tick of joint delay be tolerated at the side panel?

All [six synchronously clear sequences](results/cxroute06.json)
lost the 8 mm guarantee at 5 ms independent lag, each on link 9
against panel 0. The previous distance table is clipped to 12 mm.
A 5 mm debit to a point a metre away can therefore cause a veto.
Keep the old decisions. Determine whether a timing or scene
measurement is actually limiting before specifying an actuator.

## A second distance lower bound

Use the same ten inputs, commands, constant end holds and geometry
scope as [cxroute06](CLOCK_SKEW.md). Require a stationary panel in
the world with an orthonormal frame. For each of its six outward
face normals u, project the other shape relative to that panel at
each of two consecutive endpoints. Subtract the panel extent.
For a rigid box use its support radius, the sum of the three half
sizes times the absolute dot products of its axes with u. For a
capsule use the projected axial half-length plus radius.

Take the lesser endpoint projection along **the same directed
normal** and then the maximum across normals. For any material
point the whole chord satisfies this lower bound by linearity.
For a capsule apply the same argument on its axis with a fixed
offset in the ball. Subtract the chord deviation ΩV/4 established
in [the continuous check](SIDE_CLEARANCE.md), plus 1 nm. A positive
result proves Euclidean separation for the whole interval. There
is no clipping of this supporting plane at 12 mm. Combine with
the prior nominal lower bound by taking the greater of the two
only when both are positive. Preserve all recorded intersections
and unresolved nominal intervals.

## Independent timing and spatial uncertainty

Let each coordinate's instantaneous lag lie anywhere between
0 and τ. Center the nominal reference at t minus τ/2, including
fractional times. On each interval i, find the componentwise
maximum absolute one-tick changes M in this and the adjacent
intervals out to ceil(τ/10 ms) ticks on either side. The distance
in time from the reference to any lagged sample is at most τ/2.
Every coordinate stays within (τ/10 ms) M of its reference.
This follows by integrating its piecewise constant slope. Values
outside the trace hold at the nearest endpoint. The first and
last windows also bound the two exterior half-delay intervals
by the same argument, starting at the clamped endpoint.

Subtract the combined lever coefficients dotted with this
deviation. Evaluate τ of 0, 1, 2, 5, 10 and 20 ms. No inference
of physical motor behavior. Decide each delay using its own
full bounds. Do not select the more favorable of different
reference clocks after observing the results. The excess over
8 mm is a sufficient combined allowance for additional relative
point displacement, including panel position, dimensions, flex
and tracking error. A negative allowance withholds credit.
A single arbitrary rigid offset cannot cover omitted obstacles,
moving fingers or unknown payload geometry.

## Test and decision

Use the existing CUDA graph with all original pairwise geometry,
continuous checks and previous lag digests. Calculate the new
bounds on device for all pairs and intervals, repeat exactly,
verify the prior digest, and check every ordered table against
an independent CPU reference enumerating vertices from recorded
native poses. Retain the native vetoes and nominal 8 and 2.5 mm
qualification. Require all new threshold labels to agree and
errors ≤1 nm, with a further 1 nm reserve before the strict
gates. Report all ten and the actual unclipped witness at each
previous 5 ms limit. A candidate for a future one-tick test must
clear 8 mm at 5 ms. Among candidates rank by remaining allowance
and report the simultaneous budget for panel and tracking errors.
No rescoring, robot motion, solver change or new CPU simulation.
