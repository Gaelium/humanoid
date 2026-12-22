# cxrigid09 · Does changing the flat contact calculation resolve a solver disagreement?

The unmodified [G8 mug predictions](MUG_PREDICTION.md) disagree
between native solvers on 12 of 695 endpoint angular velocities.
The foot is a cylinder and its support a finite box. The algorithms
for generic convex contacts changed between engines. See the
[collider description](https://mujoco.readthedocs.io/en/4.1.0/computation/index.html#collision-detection)
and [cylinder change](https://mujoco.readthedocs.io/en/4.1.0/changelog.html#version-3-13-0-september-8-2026).
Test the choice of collider directly. Do not assume it explains
all state or decision differences.

## Isolate a single geometric pair

Preserve the original 695 starts and the two original independent
CPU controls, every original GPU endpoint, 347 command pairs and
all disagreements. Use the same table transfer XML. Change only
the collision masks on the original foot and work surface and add
one stationary plane at the exact top of the surface carrying
the surface contact parameters. Permit the new plane to interact
only with the foot. Require equality of every other active-pair
mask after remapping the single additional geom, all original
sizes, frames and contact properties, mass, initial state,
constraints and actuator parameters. Keep the finite box for
every finger, handle, wall and other part. No extra sensing,
motion, re-rendering or changes to a scored model.

Bound the entire foot by a sphere centered at the article joint,
of radius √(37² + 4²) mm. Check both lateral coordinates against
the finite top footprint minus that radius, and the height against
the **bottom** of the slab plus that radius. Require an additional
10 µm on all three inequalities. Require zero margin and gap on
both members of the collision. Under those conditions the portion
of the cylinder inside the solid half space below the top is also
inside the finite box. All contacts are local to its top. This
argument concerns overlap geometry at evaluated states only.
Contact points, constraint torques and responses can still differ.

Check the initial state and all twenty substep ends of every
prediction, including the device's rounded initial state. Require
the check at every sample before accepting any outcome. Failure
invalidates the approximation. Carry this check with the method.
Never replace an edge, side impact or a general collision query
with an unbounded surface.

## Measurement and decision

Run exactly one native prediction per start on each CPU version
3.3.7 and 4.1.0 with the modified collision pair. These two
short controls isolate differences in contact algorithms without
device arithmetic. They determine whether to test this geometry
on GPU. Require fewer native disagreements, no new disagreeing
world, and no new disagreements between the two command decisions
relative to the old CPU pair. Count any new errors relative to
the individual originals separately, even if both changed engines
now agree. Do not time a CPU benchmark or tune a contact.

If eligible, use one deterministic guarded 695-world CUDA graph
with the same measured conditional loop, one warm run and five
exact repeats. Retain the complete [substep checks](DELAY.md)
including independent CPU forward projection, finite state,
constraint, contact, time and overflow limits. Interpret the device
pair decisions independently from its raw outputs. Show results
against **both** native versions for each formulation, plus the
unchanged CPU and GPU comparisons and the two CPU shifts. Use
the original 0.25 mm pad and article, 0.25° rotation, 0.05 m/s
linear and 0.10 rad/s angular limits. A disagreement in a paired
response is a veto even when the single-state checks pass.

Only an all-endpoint, all-response match among the changed
engines warrants considering this particular calculation in a
second shadow study. A discrepancy with either original, between
originals or within the new controls bars general substitution.
Keep transition and support referrals. No registration changes,
task credit, physical accuracy claim, purchase or hardware use.
