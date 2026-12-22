# cxroute06 · How much joint timing mismatch can the side path tolerate?

The [first curvature bound](SIDE_CLEARANCE.md) agreed on five paths
above 8 mm. Two block paths had one different label each at the
12 mm clip despite agreement well within 1 nm. Retain those two
mismatches and both legacy capsule vetoes. These are precomputed
paths, with no hardware timing or geometry measurements.

Use one more GPU check of the **same ten** archived sequences to
evaluate sensitivity to independent motion timing errors. An
identical delay on every axis just reparametrizes a geometric
path against static panels. If different joints reach their targets
at different times, that argument fails. Evaluate a worst case
over independent 0–5, 0–10 and 0–20 ms lag per coordinate.
The 5 ms unit is a controller tick. The 20 ms horizon is a design
question informed by G9 feedback timing. It is not a measurement
of actuator lag. No motor model, collision setting, stored tape or
task changes. No extrapolation to opening-dependent fingers,
unmeasured panels, sensed clutter, deformation, odometry error or
actual safe execution.

## First retain the numerical evidence

Reproduce each cxroute05 CUDA interval digest, its native reference
and all threshold changes, record the changed cells on both engines
and retain both prior native vetoes. For the new calculation charge
the existing 1 nm numerical allowance to the curvature estimate
**before** choosing the smaller of the two loss bounds. In metres
the new loss for positive endpoint gaps is

```
min(V/2, C/2 + Ω V/4 + 1e−9)
```

Keep the original V/2 for nonpositive gaps. When actual changes are
too small to distinguish reliably from roundoff of the transformed
corners this reverts to the original [lever check](panel_sweep.py).
Elsewhere it makes the curvature estimate more conservative.
Do not snap a gap up to a cutoff, recode a threshold, or change the
original compatibility decision. The new bound must be no higher
than the corresponding prior curvature bound on the same engine.
All acceptance comparisons retain the extra 1 nm reserve.

## Independent lag in continuous time

Extend each 200 Hz sampled sequence by constant endpoint holds
outside its duration. For maximum lag k ticks use h = floor(k/2).
Compare a staggered pose at t to the nominal pose at t−h. Check
all intervals [i,i+1] from i = 0 through i = N−2+k, covering
completion of the slowest coordinate. For each coordinate j compute

```
D[i,j] = max |q[i+s−d,j] − q[i+s−h,j]|
         s in {0,1}, integer d from 0 through k
```

This bounds continuous independent delays, including fractional
ticks. At any time within a cell the possible delayed coordinate
lies between the extremes over its admissible time interval.
Those extremes occur on either moving boundary or at a fixed
interior knot. The nominal value and both moving boundaries are
linear between ticks. The difference from a fixed knot is linear
too, and each interior knot remains available across the cell.
The extreme absolute difference therefore occurs at a tick.

For each pair subtract the dot product of D with the existing
combined lever coefficients from the nominal interval bound at
i−h. Use the first or last interval when clamped. The coefficients
cover the full recorded slider ranges. All hinge axes and lever
lengths are retained and free rotations are constant. The line
between the nominal and delayed configurations remains within the
same coordinate ranges. Apply the bound only to the listed shapes
and the specified piecewise linear model. A negative lower bound
does not establish a collision. It withholds clearance credit.

## Verification and decision

Evaluate the original, revised and delayed tables in double precision
on CUDA. Check the revised and all lag tables independently from
archived native poses, segment controls and joint commands on CPU.
No CPU dynamics are needed. Require one exact device repeat and
all ordered comparisons within 1 nm, with exact labels at zero,
0.2, 0.8, 2, 2.5, 8 and 12 mm. A disagreement in a new table
vetoes use of that path. Preserve the prior native and numerical
conflicts explicitly. Report nominal and delay-specific clearance
above 8 mm with a separate 2.5 mm screen. Name the limiting time
and shape pair. Keep original nominal compatibility and the new
calculation distinct. The latter can nominate routes for a later
simulated tracking check only. Count useful pair intervals
separately from repetitions, compilation and verification.
