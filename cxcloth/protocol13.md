# cxcloth13 · Can a tilted cylindrical jaw start to lift a straight cuff?

## Decision before another integration

Increasing R2 compression by 0.25 mm made the final 24 loading samples
pass in deep2 while every measured late resultant was downwards. The
cloth moved sideways and the fingers met. This motivates testing whether
the outboard end can initially exert upward traction on the edge.
Look for a low-cost change of existing pitch and target. Test necessary
geometry before any new coupled dynamics or new gripper proposal.
Keep the registered cxcloth09 matrix independent.

## Approximation

Use a 2-D local section of the nominal R2 top edge, stationary and
straight. The support plane is at z 0, the mid-surface is z 7, skin
radius 2, and both cylindrical end radii are 2 mm. The nominal lower
stack occupies 5 mm when settled. Also test a conservative 5.65 mm
envelope derived from the uncompressed initial lower cloth. Ignore
pressure, deformation, off-axis contact, finite extent and heel contact.
Use a hand coefficient of 0.78 as in cxcloth09.

The TCP command is 9.6 + 29 − C mm above the plane. Set pitch to
π/2 − β with unchanged vertical-hand roll π/2. Subtract 27 sin β
from the TCP target along the material so the projected nose midpoint
stays at A mm inward from the edge. Let h be half the end-center
distance. At h from 20 to 2 (open gap 36 to 0), the nose centers
relative to the mid-surface edge are

    (A ± h cos β, B ± h sin β)
    B = 9.6 + 29 − C − 27 cos β − 7 + z_bias.

The inboard end uses the plus sign. For an upward outboard friction
component to be possible at first contact, the outboard center must
still be exterior (x < 0), above the mid-surface (z > 0) and meet
the radius-4 circle with 0.78 (−x) > z. This is a force cone bound,
not a prediction of actual traction. Use the first root along closure.
Reject an initially intersecting exterior end, an absent contact before
the edge or a tangency with no approach. The initial step here starts
fully open. Include inboard contact already present at the first step.
Check the entire motion against the lower envelope from the minimum
outboard height at h 20. No claim about dynamic penetration follows.

## Prespecified grid

Evaluate A = 1 through 12 mm in 0.1 mm increments, C = 0.85 through
2.0 mm in 0.025 mm increments, β = 0 through 7° in 0.1° increments.
Use the nominal case and independent error combinations of horizontal
−2, 0 or +2 mm with upward offset 0, 0.24 or 0.50 mm. These are
sensitivity probes, not calibrated noise. Report the specific design
A 11, C 1.90, β 3.5° plus β 0 and 5° controls. The formulas will
also be checked on the original A 1, C 0.85 level reference.

Per error point report four nested counts.

1. Possible upward force at exterior first contact and positive
   clearance from the 5 mm lower surface.
2. Also positive clearance from the 5.65 mm envelope.
3. Also both tips contacting the undeformed profile by the point at
   which the surface opening is 4 mm. Require h ≥4 for the later onset.
4. Also at most 2 mm of travel along the closure of the earlier finger
   alone, using the difference in onset h. This provisional engineering
   preference matches the horizontal error probe and is motivated by
   the 8.9 mm whole-article shift. It has no hardware or fabric calibration.

Count nominal configurations and those satisfying all nine perturbations
for each stage. Keep lower-layer and lead limits distinct from geometric
impossibility. Rank using the final-stage count out of nine, then smaller
worst single-sided travel on passing points, lower C, lower pitch change
and lower A. Require a nominal pass and at least one passing point at
each x shift to nominate a kinematic trial. Do not treat a surviving
point as evidence of physical success. Before a new simulation check
actual pose transforms, all 200 Hz program limits, hand and body
clearance, coverage and the feasible opening range. Withhold any change
from physical design until validation against measured textile behavior.

## Cross-check

Compare all flags from a vector CPU intersection against Warp CUDA.
Use an independent scalar distance search on representative synthetic
inputs. Treat margins within 10⁻⁸ mm conservatively. Preserve any
disagreement and gate selection on exact flag agreement. Warm each
method, then alternate CPU / GPU, GPU / CPU, CPU / GPU, GPU / CPU on
the complete grid. Include host-visible flags and upload, present
first call separately, keep all pauses and interruptions. The grid
has no independent experimental replication or household denominator.
Use `bash cx/gpu.sh edge` in the existing guarded environment. The
small summary is written to a new local invocation directory.
