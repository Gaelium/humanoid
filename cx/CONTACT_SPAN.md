# Which part of the gripper touches a household article?

A [shorter span](../hardware/cx_cost/hand-fit.md) reduces the
guide load and opens space near a wall. It can also trim material
out of an existing grasp. Use the integrated robot's recorded
actions to decide which sections deserve a physical fit check.
No new rollouts or changes to G8, G9, jaws or success criteria.

## Scope fixed before measuring

Use all eight original i actions in the complete G8 comparison and
all thirteen original i actions once the G9 panel is complete.
Authenticate each against the independent local panel report,
native guard, exact binary model and its 20 Hz tape. Count failures
and absent contacts. Do not substitute a different wrist, smoother
trajectory or control. A refusal has no geometry to count.

Run only the pinned native position and collision calculation on
saved coordinates. No integration, commands, accelerations or
warm starts. The GPU cannot supply the independent native contact
manifold, particularly on the rounded ends. Retain every active
contact between a rigid article and any named heel, strip or
rounded nose. Keep contacts at positive gap separately. Exclude
the palm, room and self contacts from this section measurement.
Record both fingers, hand, time, geometry and penetration. Compare
the span coordinate by transforming into the geom frame and by an
independent projection in the body frame. Require agreement within
1 nm. Report local geometric positions, never infer force or area
from the number of points.

## Decision

Compare the 104/64 mm heel/tip, 64/64, 64/48 and 48/48 profiles.
The tip width applies to both strip and round. For each contact
use the absolute center coordinate along the span. Include half
the absolute signed separation on either side to enclose both
surface points. Classify each center as definitely inside, clearly
outside or uncertain at the edge, allowing 1 nm. Flag all reported
centers that cannot be retained and all frames losing any previously
opposed pair of fingers of one hand. Show both possible and definite
loss. Retain the maximum half-width needed and its witness for each
section. Keep all counts separate from the success comparison.
No later experiment earns credit from an instantaneous observation.

A profile losing opposed contact at a sampled frame is a priority
for an explicit changed-hand simulation. Preserve the broad
reference in the meantime. An absence of sampled loss cannot
exclude transient edge loads between frames, changed contact
manifolds, compliance, slip, self contact, deflection or altered
gaits. Compare these samples with [the physical measurement
list](../hardware/cx_gripper/MEASURE.md) and retain the independent
guide load analysis. No trim, fabrication, hardware motion or
rated force follows from this screen.
