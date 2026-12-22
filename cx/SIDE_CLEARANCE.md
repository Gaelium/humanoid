# cxroute05 · Can the hand pass a measured side return?

Four [camera-based recovery programs](WATCH_ROUTES.md) clear the
8 mm target at the 200 Hz samples. A conservative lever calculation
leaves 7.325–7.697 mm between samples. Recheck the same commands
using a tighter geometric bound. Address the hand and arm along the
whole interval without changing any route, threshold or solver.

## Rigid motion bound

Use exactly the previously registered linear interpolation of the
generalized coordinates between each pair of samples. On a normalized
interval of length one, let V be the sum of absolute coordinate
changes times the existing conservative lever coefficients for both
bodies. Let Ω be the sum of the absolute hinge angles traversed by
the entire model in that interval. The free body rotations must be
constant. The previous result subtracts V / 2 from the lesser
endpoint gap. It remains a valid independent bound for separation.

For each box compute the largest **actual** displacement of any of
its eight corresponding corners. The same bound holds for every
point by convexity. For a capsule take the larger displacement of
the two axial endpoints. A capsule is its axis plus a ball. Keep
the offset in the ball fixed in world coordinates when comparing
sets. The distance calculation needs only a point on the same
solid at the other instant. Let C be the sum of these two
displacement bounds.

A material point with path speed bounded by v and total hinge
angle variation ω has second derivative bounded by 2ωv. To see
this, start at a rigid point with zero derivatives and walk from
the link to the base. Constant translations and rotations preserve
the bound. Linear slides add only to the speed bound. A hinge of
rate a and bounded radius r adds at most |a|r to the speed and
2|a|v + a²r to the second derivative. The new bound
2(ω+|a|)(v+|a|r) covers that increment and all cross terms.
The [existing lever calculation](panel_sweep.py) includes offsets,
shape extents and intervening slides. Using the whole model's Ω
only enlarges each bound. Free translations are linear.

The norm of deviation from the chord of a twice differentiable
path is at most an eighth of its maximum second derivative. Project
the deviation on its unit direction and apply the scalar linear
interpolation error bound t(1−t)/2. The nearer time endpoint
therefore bounds separation loss by **C / 2 + Ω V / 4**. Subtract
the lesser of that and V / 2 from the minimum endpoint distance.
Keep the previous rejection value for any nonpositive endpoint.
Capping a positive distance at 12 mm remains conservative. This
calculation cannot make an intersecting endpoint eligible.

## Advancement

Use all ten authenticated programs with the same aliases, 200 Hz
samples and ordered pairs. Compute the full double precision forward
kinematics, box and capsule distances, movement bounds and reductions
on CUDA. Use the native poses and box distances with the independent
segment-to-solid control on CPU. Verify each original device digest,
all ordered distances and interval bounds to 1 nm and all original
threshold labels including 2.5 and 8 mm. Check a repeat. Count
unique intervals separately. Retain any original native veto,
including both capsule conflicts. A path must have agreement and
a lower bound strictly above the limit including a 1 nm numerical
reserve to pass. A bound on an already sampled collision is never a
clearance claim.

Record full wall time, calls with input and retrieval, device time,
VRAM and process utilization. No new native dynamics, changes to
the primary trial or rescoring. These routes bound only the
specified side boxes and tested rigid shapes under the stated
interpolation. Actual tracking, delayed motion, opening variation,
unseen clutter, cable routes and contact still need full checks.
A better bound can justify testing a path in simulation. It cannot
establish support, recovery, real-time execution or hardware safety.
