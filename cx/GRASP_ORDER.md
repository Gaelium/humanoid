# cxorder01 · Try a promising grip sooner

The [bar transfer](INTEGRATED_RESULTS.md) at −90° used 4.915 s
of CPU time in planning. Fable reached candidate 761 before accepting
a complete path. Testing just the first eight grasps at each stop
misses most side and inclined grasps. Use all of the proposed grasps
on the first preferred stop, first target, requested object yaw.
Use measured camera geometry alone. No scoring scene, tape positions,
previous solution, obstacle annotations or condition labels may select
a grasp.

## Prospective rule

For every grasp, on each arm and elbow branch, use double precision
Warp IK on grip, the first 58 mm lift, the corresponding high point
over the destination and the final placement. At the grip, place the
other arm in stow and set the active opening to the original proposed
gap. Apply the full kinematic tree to all boxes. Compute signed gaps
against fixed room boxes and between the grasping hand and the
article. Use the original 12 mm detection band. Rank a grasp by the
best tier attainable on **one** branch without switching arms.

1. All four keyframes reachable, ≥8 mm room gap, ≥2 mm hand gap
   and ≥0.8 mm open fingertip gap.
2. Same with ≥2.5 mm room gap.
3. Grip and put reachable, same 2.5 mm room and hand tests.
4. All remaining grasps.

Preserve the original order within tiers. Change only the order on
this first search. Never prune a grasp, alter a budget, use a stored
command, change the random seed, select a different heading to ease
a goal or switch to an easier hand. The complete native planner
still checks the fit, arm and housing, carried object, base, full
trajectories, non-box contacts, limits and forces. The GPU tiers
cannot certify a path or release. All simulation scoring remains
independent of the ranking.

## Verification and decision

Use the eight authenticated G8 estimates, in the original order,
as development inputs. Include a separate, prospective −78.75° bar
camera frame. For each, compare to independent 3.3.7 Fable vector
IK, original kinematics and exact ordered box distances. Keep the
1 nm and 1e−9 rad limits, all original threshold and sign checks
and zero changed rankings. Check a second graph execution for
stability. Include all failed conditions. Report worker SM samples,
allocation, wall times, cold setup, proposal formation, uploads,
selection and result retrieval separately. Count only one set of
new proposals per input. No simulation throughput from keyframes.

After independent agreement, replan once under 3.3.7 on each
estimate without integrating dynamics. Verify every original
command, screen and actuator setting. Use the authenticated original
G8 planning measurements as historical comparisons. Include the
online cost of making and screening proposals. Check the 10%
elapsed improvement gate on the two slow bar plans, and report
the cost on the six easy plans separately. Exclude mismatched
pacing from elapsed comparisons. Any change in commands on those
eight inputs withholds equivalence. Preserve all prior G8 scores.
Do not replace a measured outcome with a replan. The ninth input
can support a separate simulated action only after native checks
and an explicit review. Do not infer hardware readiness or
generalization to reserved homes.
