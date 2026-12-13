# One robot, unfamiliar homes

The unit of progress is a complete, unsupported action by the same
machine after an object, room or both change. Chores exercise these
actions. Keep the assisted chore records as separate comparisons.

## Architecture under test

Start with the Twin platform, differential base, two independently
lifted planar arms, 365 mm links, three wrist axes, remote yaw,
geared wrists, 155 mm reach to the jaw plane and the 104 mm heel
with 64 mm tip. Include both arms and their mass even on one-handed
tasks. Retain the staged linked slides and housing mass. All motion
starts from open empty hands and a free chassis unless a partial
test says otherwise. Keep ordinary household objects free, with
hinges and slides only where the furniture supplies them.

Use the [original architecture comparison](baseline.md) for context.
The estimated AhaRobot derivative is a comparator. Common target
frames must be used for reach comparisons. Do not imply replication
of its actual controller, performance or cost. Preserve the earlier
alternatives and consider a new wrist, complementary fingers, an
exchange mechanism, a lower lift, different base or arm layout when
a specific integrated failure motivates them.

## Transfer and qualification

Record continuous attempts from a mobile approach to withdrawal or
a declared stop. Vary aisle depth, target support, obstacle and wall
positions, stable geometry, target placement, angles, size, mass and
friction. Distinguish a table or shelf in normal use from inserted
pickup aids and deliberately aligned starts. For cloth, keep
ordinary uninterrupted supports. Distinguish a solver diagnostic
with guided fingers from a full two-way coupled arm and grasp.

Partition development starts, same-distribution repeats, novel
objects in familiar homes, familiar objects in novel homes, and
both novel together. Freeze ranges, IDs and seeds before opening a
held-out set. A tuned case can only be used as a regression.
Use at least 100 fresh starts per task for initial qualification.
Report denominator, uncertainty and exclusions. Smaller pilots,
analytical bounds and geometry screens guide priorities.

Keep each mode separate.

- M uses accurate scene state and the best available feasible
  reference under simulated loads. Count infeasible commands
  separately and keep their attempts in the denominator.
- E tracks the same request with execution, sensor and timing
  limits. Report lost contact, slip, clearances, saturation and
  drive, stability and recovery margins.
- A estimates state from inputs it could actually receive.
  Log occlusion, drift and detection failures. Keep known-object
  fits, synthetic sensing and limited registration explicit.

Use three transfer gaps for each stage. Compare fresh familiar starts
to the new item, new room and combined tests. Include unseen objects
that exceed the aperture, workspace or corridor. Require zero manual
interventions on a complete task. A safe stop is useful evidence and
remains a task failure. Avoid counting a press, visible contact or
placement after a drop as an uninterrupted success.

## Decision to start detailed work

Before a new component sweep, record a demonstrated failure, the
choice its result could change and the least expensive integrated
or passive discriminator. Continue only for a high-value unresolved
decision or a necessary safety check. Use approximately 35% of the
effort on integration, 25% on dexterity, 20% on cloth and physical
validation, 10% on navigation and generalization and 10% on detailed
optimization. These guide priorities, not quotas.

Preserve the [$2,500 target and cost assumptions](../Household_Robot_Codex.md).
The $2,736.10 scenario with optical readout is provisional and already
over target. Do not add another mechanism without an estimated system
price and measured gain in non-assisted tasks or reduction in risk.
Keep the [dry fit kit](../hardware/seat.md) separate from the earlier prototype
priority. No powered or wet trials and no purchases are authorized.

## First integrated decision

[G1a–f](../evidence/home.md) exercises the complete robot on
15 rigid actions. Ceiling, rail and inter-arm interference changed
the result even when the hand could hold the object. Retain
full collision shapes in position selection. Move unused arms out
of the way, preserve hand separation during rotation, then test
how often those approaches fit new homes. Check base standoff
and height before concluding that links need to be longer.
The 11 nominal E passes include no estimate of generalization.

Keep the current broad hand for controls. A spoon escapes the
rounded contacts, opposed cases interfere on a bowl and a
plate escapes during rotation. A narrower complementary contact
or a passive edge support deserves a low-cost comparison against
the shared geometry. The pressure-controlled brush succeeds
while the rigid sponge misses its loaded distance. Preserve
the ordinary brush and other readily available cleaning tools
as a design option. All of these comparisons used the current
cost scenario with no newly costed wrist mechanism.

## Access and transfer

The [endpoint screen](../evidence/homescope.md) favors changes
in base standoff first. Its broad reach bound excludes a flat
floor sock on the current machine. A useful next architecture
has to preserve higher work and avoid the deck and tires while
getting lower. Compare the [outboard option](../hardware/access.md)
under contact. A static upper bound and a set of kinematically
possible poses give different evidence. Keep the whole-arm
deployment and the same 92 mm starting opening across tasks.
The initial common deployment hits the mast on four programs.

## Whole-body review after G2

Move the swing forward of the vertical posts before rotating.
The [G2 pilot](../evidence/deployment.md) recovered four lost
approaches. Changing the posts alone recovered no new rigid task
in this pilot. It cost one drawer release and opens a path to
floor contact only with a revised return. Use the outboard frame,
lowered return and wheel-aware arm choice provisionally. Preserve
the original frame and identical hands as controls. On varied
worktops and in cabinets, address approach height and obstacle
clearance before changing actuators. Keep room failures in the
denominator, including those due to saturated rotation or reach.
Do not confuse a known target with vision or independent navigation.

### G4 route choice

With both arms installed and a single common empty start, selecting a
parking offset, hand and grip along the article raised 24 to 32 passes
in the [same 60 development requests](../evidence/routes.md). A 2 mm
end radius added two spoon cases. Retain the chooser as a known-scene
reference. Its sampled clearance still missed four collisions. Protect
the route of the wrist housing as well as the fingertips. Check the
overhead shelf early in withdrawal, the parking stop and the sweep of
the inactive arm. Preserve end goals when exploiting tolerance.

### Contact selection after G5f

Choose the straight part of a thin utensil first. Keep normal-to-wall
opposition with shallow insertion on free bowls. Use a staged final
descent. The 3 N wrist loop reduced indicated unloading error but
left the overall peak unchanged on every nominal pair. The strongest
remaining plate load occurs before lift. Recheck acquisition separately.
Four of eight shifted R2 dish requests could not even be commanded.
Use the complete housing and the stowed approach when testing reach.
The [results](../evidence/entry.md) retain every unsuccessful reset.

### Current integrated reference

[G6](../evidence/twin.md) retains the same platform with the 33.6 mm
effective clearance to the drive, a vertical-first rack entry, staggered
handoff withdrawal and dish effort estimated from known mass and friction.
The canister overlap, shelf height and changed rack failures survive
ideal sensing. A fourth group concerns force and contact continuity
on a dry sponge. Measure material and sampled force before buying a
different arm. The current base can advance to alternative stops. It
still needs lateral repositioning, yaw, local mapping and approach
selection in novel homes. The drawer sequence exercises successive
manipulations in one world. All single-action starts reset independently.

#### Locked G7 transfer set

The [G7 protocol](../paper/experiments.md) fixes independent article
and room IDs and 25 unique starts per task in each cell. The 100
starts per task are shared across reference and delayed control.
Novel alcoves supplement the existing single-return and open layouts.
A shelf or rack clearance problem is counted even if the arm refuses
to move. This first locked set tests motion from known target state.
Do not use it for training and then call it held out.

#### Separating local pose estimation from workspace observation

[The stowed range camera](../evidence/onboard.md) sometimes sees
the target well enough for grasp planning but leaves the arm without
a safe route. Score the [same starts](../evidence/sight.md) for
position, clearance, contact and complete withdrawal. Test whether
fitting planes beside the robot can reduce side strikes. Track changes
to the deployed arm and stop. Count a veto as incomplete. Preserve
the baseline warning-only run before changing feedback or adding
retry. None of G8a–c uses the locked G7 actions for training or test.

#### G7 outcome and next decision

[All 1,500 requests](../evidence/unseen.md) now have paired M and E
results. New objects in the familiar environment retained 336/375 E
completions. Either shift containing new rooms retained only 94/375.
The test changed clutter, overhead space, geometry and side returns
together. The data locate a bottleneck without identifying one cause.

For the next design review compare the same 3D task attempted from a
different reachable base pose and from a different arm package. Use
feasible paths from the same stow, both arms, furniture, carried object
and release path. Include a post-approach observation only in a separate
sensing comparison. Report both predicted and observed contacts. The
current overhead and handoff problems occur even with known poses.
Retain G7 as public regression data. A future transfer claim needs
independent new examples.
