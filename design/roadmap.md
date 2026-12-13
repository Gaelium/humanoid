# Household manipulation across homes

**Current decision, 2026-12-13.** The [first integrated cases](../evidence/home.md)
support retaining the base and dual arms as a comparator. They
expose contact limits on thin and curved objects. Check floor
access, the effect of standoff and the transfer loss to unfamiliar
object and home families before committing to fabrication. Preserve
ongoing studies. Use the [benchmark](household.md) and its transfer
and passive prototype criteria to choose the next hand.

1. Integrate mobility, posture, force-limited acquisition, reorientation,
   placement, withdrawal and safe failure handling in the same simulator.
   Keep efforts and actual contact visible. Film full attempts.
2. Measure transfer to unseen object variants and home geometries,
   including their combination. Compare exact state, execution and
   partial sensing. Identify the first failed stage on each trial.
3. Use the same physical envelope on free deformables. Refine contacts
   to 1–2 mm where practical and compare to inexpensive material and
   acquisition measurements. Preserve existing assisted controls.
4. Compare the most consequential architecture change on matched
   starts before refining brackets, spring fits or readouts. Keep a
   practical cost comparison and reassess after each demonstration.

**Existing wash program.** Retain the ordinary-surface gripper,
cloth convergence and packaged-arm experiments. The [requirements table](coverage.md)
records what each platform has actually demonstrated. A station that
works at one measured pose is useful evidence for that particular
motion. It provides no success estimate in a new kitchen.

## Development order

| Stage | Engineering question | Evidence needed to advance |
|---|---|---|
| Current common hand | Can the hands gather a loose layer, stabilize a long handle and support a wet rim? | Preserve the gripper comparisons, numerical checks and physical tests. Repeat tools, dishes and laundry on every candidate that advances. Check both wrists with motors, guides and cables. |
| Ordinary implements | Can either arm acquire an item and the other hand acquire a cleaning tool from ordinary rest poses? | Compare a loose sponge, ordinary handled sponge, refillable dish wand and bottle brush with a matched fixed-brush control. Include pickup, in-hand slip, wet regrasp, return and safe release. |
| Two-handed washing | Can the robot expose the regions hidden by its own grip? | Reorient, change support, scrub both faces, recesses, rim and handle where present, rinse and drain. Score stable dish retention while the other arm works and through each contact transfer. |
| Direct transfer | Can the robot manage the implement, faucet, appliance and dish with two hands? | Keep the scene and grasp history continuous. Score the rack service operation and the transfer independently, then require the whole sequence with no human restaging. |
| Generalization | Does that same build work across homes? | Test whole unseen layouts, object families, rest poses and appliance geometries. Freeze design and controller before revealing evaluation episodes. Retest the other chores across these homes. |

The path can change after a demonstrated hardware limit. Protect two
usable overlapping workspaces, access to both sides of an object, and
controlled release from either wrist. Treat any finger module that
needs replacement between brushing and handling a dish as an operation
to test. Log human changes as interventions. Reprice the complete robot,
all required aids, consumables and spare food-contact pads against the
[delivered estimate](../hardware/BOM.md). Preserve separation of
floor-contact and kitchen equipment.

## How to select an implement

Measure wet and dry handle section, usable length, mass and balance
when filled, squeeze limit, activation direction, head offset, reach,
bristle or foam deflection, and friction on the grip and work surface.
Include wrist and elbow torques at the bottom of a vessel. Test the same
handles at several wrist orientations. Compare available commercial
geometries on tasks completed unaided, worst force margin, access,
cross-contamination risk, changeover time and delivered cost. A longer
wand can reach a deep cup while increasing wrist load and hitting the
faucet. Keep the loose sponge as a deformable manipulation test. Do
not require a bespoke attachment as the entry condition for a trial.

| Object | Required manipulation and scoring surfaces | Placement to investigate |
|---|---|---|
| Plates | Change rim support to expose both faces and the covered rim | Lower rack, between adjacent pieces |
| Cups | Rotate, enter the bore, scrub base and lip, invert and drain | Upper rack with open end down and stable support |
| Mugs | Include the handle, its shadow and the inside transition | Upper rack with handle clearance |
| Bowls | Follow concavity and foot ring, drain and reseat | Upper rack, no nesting or pooling |
| Utensils | Start with ordinary blunt spoons, separate adjacent items, reach neck and both sides | Compatible basket or tray |
| Cookware | Include long handles and two-hand support, interior corners and base | Compatible rack only when size, rating and item permit, otherwise safe hand-wash return |

Test a pre-opened appliance and an independently opened appliance as
different starts. For a direct transfer, manage the cleaning tool and
faucet before leaving the basin. Approach the appliance with the same
item, pull the appropriate rack, place, disengage, clear the spray
path and adjacent contents, retract and verify closure. Record any
intermediate support explicitly. A handoff to a tray is a staged route.
If two hands are needed just to hold the object, first demonstrate how
the other operation is possible. Keep unsupported objects and unsafe
appliance layouts visible in the denominator.

## Qualification rules for future trials

- Describe each home by a layout ID, sink and lip geometry, faucet and
  control, counters and backsplash, dishwasher and rack geometry, door
  sweep, neighboring obstacles, floor transitions, available aisle and
  approach side. Include mirrored and separated sink and dishwasher
  layouts, different rim heights and depths, and cluttered racks.
  Measure distributions before declaring supported ranges.
- Split by complete home and appliance template **before** variation.
  Keep mirrors, small perturbations, scans, renderings and calibration
  data from one home in one partition. Reserve unseen object and implement
  geometries separately. Report known home/new object, new home/known
  object and both new. A randomized pose in a development kitchen is a
  within-home test. Exclude identifying home data from Git.
- Freeze the actual geometry, assistance status, eligibility bounds,
  force limits, time and retry budgets, collision margins, coverage and
  cleanliness thresholds before running evaluation. Match true inputs
  across mechanical, execution and autonomy modes. Allow only deployable
  sensing and normal on-arrival setup for autonomy. Log mapping time,
  manual calibration and required household changes. Any tuning retires
  that set to development.
- Use at least 100 fresh randomized simulations per claimed task from
  multiple withheld homes, with separate denominators by assistance,
  object, layout and mode. Give per-home results, worst stratum,
  uncertainty accounting for shared homes and counts of exclusions,
  missed grasps, retries, interventions and safe stops. Resist pooling
  a sparse object class into a stronger claim. Target zero repeatable
  hardware failures, then at least 95% unaided end-to-end autonomy
  initially and 99% with recovery. A stop prevents completion.
- Log handle slip, pressure, contact duration, missed surface area by
  region, reorientation and retention, faucet shutoff, drain, spills,
  collisions, rack position and residual motion after release. Score
  every required stage on each attempt. Validate soil removal, residual
  detergent, wet friction, leakage, durability and safe water isolation
  separately with supervised physical measurements before physical
  claims. Begin with unbreakable pieces and dry rehearsals. Hardware
  actuation and purchasing still require explicit authorization.

Unaided means no special attachment, household modification, surveyed
pickup mark or precise person-arranged start. Ordinary rests, fixtures
already part of a home and commercially available implements can be used
as found. Track any prepared pose, human setup, added rail, sleeve,
custom holder, adapter or dedicated insert separately. Preserve the
original fixture-based experiments as controls. Where an aid helps,
give its paired completion gain, extra setup, lost access and cost.

G2a makes [floor access](../hardware/access.md) a whole-body
requirement. Compare a lower outboard travel envelope with a
new route around the wheels. Check nominal tasks first, then
new rooms and object families. Retain the original arrangement
for controls. The common stow trial G2b makes elbow deployment
part of the required approach.

### Follow-up after the G2 floor and room pilots

1. Use [deployment evidence](../evidence/deployment.md) for a
   clearance-aware reference policy. Retest horizontal, rim,
   handoff, cleaning and confined-space actions on the lowered
   return, with matched original hardware and independent seeds.
2. Carry floor approaches through two-way deformable contact.
   Compare coarse integrated outcomes with the G3 GPU runs and
   the passive bench on the same material. Distinguish approach
   accuracy, acquisition, separation and holding.
3. Keep the same frame for observations, failed-grasp recovery,
   tool operation and new-room evaluation. Revisit post placement
   if the nominal recovered capabilities regress or if the guard
   or captive counterweight cannot fit.

### Route and hand decision after G4 and G5b

Keep outboard arms with the lower return. Test R2 across the same
room motions and full tool cycles. Retain R8 and a mixed hand as
controls, including the [passive bench pair](../hardware/surface.md).
Check overhead entry, transfer between the hands and controlled
setdown on the complete machine before another hand study. Use
separate held-out homes once policies are fixed.

### Priority after the G5 utensil and dish trials

Test the shared R2 hand at constrained heights and around canisters.
Separate housing interference, palm depth, aperture and under-load
errors. A good endpoint after a heavy contact does not qualify a plate.
Select routes before the untouched starts. Keep the straight-handle
grasp for the benchmark. Preserve the original scoop as a bench control.

### Review after the continuous G6 kitchen run

Keep the provisional outboard machine and same short tips for an
untouched transfer test. The [current motions](../evidence/twin.md)
gain 15/60 on earlier development starts with no additional hardware.
Four spoon successes depend on sub-millimeter clearance. A control
failure and a wrist clash can look identical in a task score. Keep
commandability, predicted overlap, executed contact, support loads,
end pose and sensing separate.

1. Freeze article and room changes independently. Measure reach at
   height, door clearance, lateral work around clutter, stops and
   transfer across homes. Compare unseen cases with new familiar draws.
2. Add local object sensing and disturbance recovery on the complete
   machine. Include the cost of abstaining. Keep a reference replay.
3. Compare the lack of reliable top-layer acquisition to the coupled
   textile model and unpowered bench protocol. Require ordinary surfaces.
4. At the next review use failed actions to choose between more workspace,
   alternate base pose, different hands, moving clutter or feedback.
   Retain earlier dish, vacuum, dry mop and cloth cycles as regressions.
   Never infer end-to-end chore success from a single manipulation.

### G8 · One frame to an action

Use the [right-post camera](../hardware/view.md) provisionally. It
keeps the existing hand and reaches every required grasp region while
stowed on this set. Cost and viewpoint for a moving base still matter.
Resolve the [five side strikes](../evidence/sight.md) with the existing
range data first. Test the same view under shifted layouts and occlusion.
Retain separate stop, reacquisition and recovery budgets. A closing
jaw can activate both strips, and a load can slide through a sensed
grasp. Establish which faults the robot can detect in time to act.

The [G8d side comparison](../evidence/sides.md) supports keeping
arm selection and high approaches in the shared motion library.
The two missed spoon walls and an unnecessary veto favor additional
coverage of hidden boundaries. Check before motion and use another
view if needed. Verify delayed local feedback and recovery in G8e–9
before crediting autonomy. Keep the room and item results from
the fixed G7 program as a reference, without changing those inputs.

### G9 · Move observation closer to the action

Keep the same camera as a development candidate. The [parked view](../evidence/park_watch.md)
recovered the two disturbed cup motions that crossed a support limit
before a delayed grip warning could help. An empty-grasp warning
still has value for the block and spoon. Evaluate earlier contact
sensing, stopping distance and actual processing delays before
combining the policies. Use fresh perturbations after the last
image as a disproof test. No real actuator operation is authorized.

### Timing and unfinished earlier work

[G8e](../evidence/readback.md) preserves pass counts while increasing
one peak by 5.467 N. Prioritize a local force and motion check under
disturbance before assuming a delayed policy protects tableware.
The [three-rate comparison](../evidence/earlier.md) rules out treating
a higher cycle score alone as convergence. Keep all registered,
unattempted inputs in the [pause inventory](../evidence/paused.json).
Resume one only if it informs a whole-machine decision or necessary
safety test.

### G7 · Reconsider the working envelope before buying reach

[Transfer results](../evidence/unseen.md) show 188/750 E completions
with changed rooms versus 681/750 without that shift. In 535 of the 562
misses the bounded search either had no reference or predicted a clash.
An overhead unit appeared first in 261 of the 468 changed-room motions
with sustained collision. A commanded reference alone is insufficient.

1. Preserve G7. On selected public regressions, test valid parking
   yaw and lateral displacement, lower approaches, simultaneous
   two-arm clearance and escape routes. Count refusals.
2. Compare against relocation or reduction of bulky wrist and lift
   parts using the same effort, ordinary surfaces and cost accounting.
   Include a compact Cartesian or different joint layout if the
   feasible region remains small. Do not assume the base can strafe.
3. Test perception and recovery on feasible commands separately. Hold
   out new rooms and object families before another transfer claim.
   No new campaign starts during the requested pause.

### G3b–d · Validate the first contact before selecting a hand

On the [simulated mobile machine](../evidence/coupled.md), the coupled
model admits both single-sheet floor grasps, yet the same motions on a
three-piece stack fail acquisition at both resolutions. Measure the
settled surface height and compressibility in the passive comparison.
Separate a height miss, insufficient opposition and a multi-layer grasp
using target and lower motion, loaded time and the actual separation.
Changing radius again on these data alone has low value. Keep ordinary
dishes, tools and release as regressions. The registered turnover
motion is a future comparison only.

### Checkpoint 01 · Basis for an independent architecture review

Freeze this period at `codex-checkpoint-01`. Codex resumes only when
the owner requests it. The [handoff](../ENGINEERING_HANDOFF.md) lists
the provisional hardware and established requirements. Compare other
designs by [paired external requests](../BENCHMARKS.md#compare-a-proposed-architecture)
and [tests that could reverse a decision](../OPEN_QUESTIONS.md).
The first unresolved design split is between a different approach
from the mobile base and a change to the arm and wrist envelope.
Preserve tested controls and new code histories independently.
See [recovery and selective integration](../RESUME.md).
