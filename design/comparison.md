# Architecture decision · provisional Twin

Take two independent vertical lifts with horizontal folding arms forward
to contact tests. Select linked, force-limited parallel jaws, bearing-supported
wrists, three wrist axes, and differential drive with ballast below the lifts.
The grip mechanism needs replaceable interfaces kept separate by hygiene zone.
[The paired results](../evidence/architecture.md) support a prototype choice,
not fabrication release. F1 and F2 use different duty assumptions.

## What changed the choice

| Machine | Geometry and governing limits | Decision |
|---|---|---|
| Aha estimate | 315 + 315 mm planar links, 120 mm hand, 51 kg and empirical low-cost drive assumptions | Retain as comparator. Full counter reach, accuracy and duty bound this reconstruction. The paper's actual hardware did not run these tasks. |
| Twin | 365 + 365 mm links, each lift independent, 120 mm hand, 43 kg, 8.1 N m target per horizontal drive in revised screen | Nine nominal paths and seven stress paths fit. Two dry floor pushes still exceed the stress grip and elbow budgets. |
| Independent Cartesian booms | 100–710 mm radial slides, independent transverse and vertical slides per arm, same wrist | Improved transverse travel and timing tie Twin. Avoids its elbow duty failures. Preferred fallback if belt nesting and transport can be solved. |
| Two articulated arms | 445 + 445 mm gravity-loaded links, yaw shoulder and two pitch axes, 780 mm shoulder height | The estimated 9 N m load budget at the pitch shoulder and wrist orientation are limiting. Counterbalancing is a possible separate design. |

The tested boom uses a conventional rail centered on each mast, travel
±345 mm and 60 mm bearing block. Its fixed rail span across both sides is
2 × (180 + 345 + 30) = 1110 mm. Even a single rail moved to the center
needs 750 mm before guards, more than the 660 mm guarded target. A nested
cross-slide changes its stiffness, cost and collision geometry. The current
Twin stow uses staggered lifts at 620 and 820 mm, mirrored shoulder, elbow
and wrist yaw angles of 0.25, −2.70 and 2.45 rad and wrist pitch −1.4 rad.
The [static check](../evidence/runs/pack.0000.jsonl) found a 605.4 mm conservative
occupied width without non-floor collisions. Cable guides, added guards,
rotation through the doorway and a complete path to stow are open.

## Reading the screen

[Code](../robot/architecture.py) exports sampled joint demands and the governing
event for each failed condition. [Protocol](../paper/experiments.md) defines
the sequence. The direct case uses matched nominal and stress tool paths.
The fixture package adds a 60 mm pad offset, 12 N assumed shear support
on a wet rim or hooked handle and shared door/rack pulls. Structure widens
the booms from 265 to 345 mm each way and revises Twin duty from 7/5 to
8.1/8.1 N m. Retiming multiplies every segment duration by 1.25.
Inputs are hashed after trajectory generation and checked across all designs.
A wet rim ledge must still be installed, retain the plate and release by
contact. The assumed gain is unverified.

For each link, project the gravitational and translational inertia forces
at its center through the point Jacobian. Sum these generalized loads with
the applied tool wrench. Rotary axes use the moment arm cross product,
linear axes the axis dot product. Integrate squared demands over time,
divide by duration, then take the square root. Axes follow the order
in each chain, then yaw/pitch/roll. The play term is the norm of the sum
of absolute Jacobian contributions, opposed by no calibration. The residual
also includes 20% of predicted elastic displacement and 1 mm scatter.
A 25% stiffness loss, 60% larger play and 18% duty derating accompany the
stress loads. Tip and longitudinal traction screens project load reactions
to the same 430 mm track support triangle. Grip capacity uses two jaws,
friction in the pad plane and normal capacity transverse to the pad.

These are necessary bounds. Missing effects include motor torque-speed
curves, link rotary inertia, step collisions, angular compliance of bearings,
cable motion, trajectories between sampled poses and real wet friction.
At a horizontal reaction F at the tool neck, a lower hand at coordinate
s2 and an upper hand at s1 have ideal horizontal magnitudes s1 F/(s1−s2)
and s2 F/(s1−s2) in opposite directions. F2 holds that load throughout
the stroke, including during the return, with no help from vertical load
redistribution. F1 has actual sampled duty under changing drag and hinge
motion. An F1 success and an F2 duty failure bracket different use cases.
The model still needs controls and contact qualification under a costed build.
