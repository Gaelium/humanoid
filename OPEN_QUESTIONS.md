# Open questions and decisions worth revisiting

This is a decision log for an independent review of
`codex-checkpoint-01`. The [requirements](Household_Robot_Codex.md)
survive an architectural change. No geometry, controller, solver or
commercial part here is a purchasing recommendation. A proposal should
name the observed miss, the decision it can change, the cheapest test
and the evidence that would reverse it.

## Questions with the highest information value

### 1. How much of the workspace problem can the base solve?

The [1,500-scene transfer comparison](evidence/unseen.md) ranks
this first. In changed rooms the E controller completed 188/750.
Its 73 missing commands and 462 predicted clashes account for
535 of 562 misses. Among 468 changed-room motions with a sustained
collision, the first observed pair involved the upper cabinet 261
times. The room shift changes more than one thing. A short-link
redesign, additional yaw, a smaller elbow case and a path kept below
the cabinet are competing explanations to test.

The sampled [clearance search](robot/home_routes.py) ignores
self-contact and saturates at 4 mm. It missed 22 E collision events,
including 19 handoffs. Replay `homesone-0401-3d4a1175`. The opposite
error also matters. Two E paths with negative gaps passed the raw
action and stayed excluded. Replay `homesone-0515-8b107f85` and
`homesfour-0515-85ed171f` for credited cupboard motions with briefer
disallowed contact. Distinguish any observed interference from the
20 ms event gate. Neither is sufficient for a physical safety claim.

[Route selection](evidence/routes.md) improved 24/60 to 32/60 with
the same hands. Two more spoon starts were recovered with a smaller
radius. The [integrated reference](evidence/twin.md) still faces
recesses, canisters, a restricted rack, marginal bin reach and a
moving second arm. A forward stop search leaves yaw, curved approaches
and lateral repositioning largely untested. A reach failure for that
search is weak evidence for buying longer links.

- The least expensive external check is a private clearance survey,
  only if authorized. With an available tape, measure counter height,
  depth to the wall, clearance to the cabinet underside, projection
  of that cabinet from the wall, side returns and unobstructed floor
  space for a turn. Include a shelf and a basin where possible. Repeat
  with the same datum and retain the spread. The G7 overhang is
  217–349 mm deep with 323–548 mm vertical space, subject to the wet-area
  minimum. If measured clearances fall outside the ranges or a side
  panel is absent, do not generalize the 94/375 rate to that home.
  Keep G7 fixed. Later bracket the measured geometry and its error in
  a separate matched comparison. A single home cannot estimate prevalence.
- First compare a feasible new chassis pose and swept path against the
  original, on identical failed **and** successful requests. Include the
  travel to the pose, ability to back out, cable routing, occluded space,
  the idle arm and the whole housing. Reject any gain that assumes
  teleporting, gives up the common empty start or requires moving clutter.
- Use accurate state first. Establish that a commandable approach exists,
  then test tracking, perception and collision uncertainty. If the best
  collision-free base region still misses the task, compare lift range,
  wrist axis location, nonparallel arm planes, retractable Cartesian
  slides or a different base footprint. Check passage, transport and
  floor access together. Preserve upper-rack and high-shelf coverage.

### 2. Are two identical parallel jaws the right investment?

The current heel is useful for shafts. Small-radius tips help some
utensils. A wall, rim, fine textile edge and wet handle present different
loads. [Eight pickup concepts](evidence/grip.md) included compliant,
tapered, friction and roller ideas. A driven cylinder raised the
interior farther than a locked cylinder in one pair. Both missed
the aligned two-layer edge. A compliant wide shoe cleared that
edge. No approach passed both nominal solver families across those
comparisons. A visible rise can occur during slip or fabric bunching.

- Use the [passive comparison](hardware/surface.md) to reject poor
  access, damage and caught releases. Preserve both R2 and R8 until
  measured. Compare a complementary thin compliant lip or rolling
  surface if the flat spoon or layer gate fails. Local geometry alone
  may help more than actuation. A roller adds a drive, routing,
  cleaning, pinch exposure and possible winding.
- Symmetric, asymmetric and interchangeable hands are all open.
  Require the same tools, dish clearance, bin load, bimanual transfer,
  fabric and release checks. Charge a tool change for its mass, swept
  volume, time, docking reliability, hygiene and power. Do not silently
  equip a different uncosted hand in each benchmark.
- [Assisted clock pairs](evidence/earlier.md) warn against selecting
  stiffness from a single favorable run. The measured motor family
  [differs from the proposed unit](design/pendulum.md). Contact force
  at a remote pad can move independently of the drive. Test the
  installed stack through load reversals before treating modeled
  spring force or encoder displacement as normal force.

### 3. Can the robot tell that an object is moving before contact is unsafe?

[Near-wall inference](evidence/sides.md) removed five wrist strikes
and caused an extra veto. An absent wall or shelf top in a partial
range frame is ambiguous. Category labels and synthetic opaque
surfaces make pose fitting easier. Camera intrinsics, mount motion,
registration and latency have yet to be measured on the supplied
sensor. A visible target is insufficient for a safe approach corridor.

The [cup recovery](evidence/recovery.md) loses support reserve before
the empty-grasp warning. A small final error conceals the failure.
[Looking again from park](evidence/park_watch.md) works in the nine
reused starts, but two plans overrun the nominal pause. Commanded
offset is an imperfect proxy for measured base pose. [Delayed wrist
feedback](evidence/readback.md) preserves every score while reducing
a bowl load margin.

- Compare a capped local descent guard, earlier contact detection and
  a post-parking observation against the unmodified command, with
  motion after that observation and with explicit timeout. Measure
  time from first hazard to stop, excess load, tip margin, false
  refusals, regrasp cost and any new collisions. Stop when the state
  or available time is insufficient. Score that refusal as incomplete.
- Test measured odometry and camera uncertainty independently of object
  fit. Include unknown and reflective items, oblique cabinets,
  occlusion during motion, real host computation deadlines and
  interrupted communication. Separate repeatable M failures from
  false A assumptions before adding learned policies.

### 4. Which cloth failures are real?

The [coupled study](evidence/coupled.md) observed nine successful
pickups out of ten single-sheet configurations and no separation
in four pile configurations. The two ends closed onto each other
with sampled top forces of only 0.020–0.038 N. A nominal 0.85 mm
descent relative to the initial top surface has little margin over
the initial 0.60 mm combined layer gaps. Check the **settled** height
and actual compression profile. A discrepancy between intended and
achieved contact could explain a failure before any fabric is gripped.
A weak approach, inadequate compliance and poor friction remain
competing explanations.

Compare observed first contact and pressure with the nominal and
measured top surfaces before changing tip radius. The 4 mm R2 towel
missed the drift gate at 12.302 mm. At 2 mm local spacing it passed
at 11.337 mm. The 14.2% change in sampled peak force and the R2 sock's
18.5% change in resultant force block a sizing conclusion. Require
agreement under mesh and exchange changes and verify against a real
sample before using small computed differences to order the designs.
A separate mixed pile is required after the two-sheet passive screen.

A [free wave](evidence/spread.md) spread almost completely with no
grasp. [Guided half-folds](evidence/free.md) could look orderly while
failing retention or alignment. [Refinement](evidence/micro.md)
preserved gross height while changing peak force by over 10%. The
guided [stack evidence](evidence/earlier.md) has just three active
passes in eight, with a separate no-contact control. Accurate
pregrasp position, a solver step and an uninterrupted dynamic grasp
are different claims.

- Preserve actual edges, material identity and neighboring layers.
  Identify contact from both finger surfaces. Track upper-layer
  displacement in material coordinates, lower-layer lift and drag,
  loss of tension, wrinkles, collision through faces, fold order,
  release, retreat and post-release stability. Include a hover or
  no-hand control, an ordinary flat support and an assisted control.
- Test clock, contact sampling, coupling interval and local mesh
  separately before changing hand geometry. Repeat near 1–2 mm where
  practical. Critical observables include force, drift, penetration,
  energy or power residual, area, self-contact and separation.
  Agreement between two discretizations can coexist with the same
  wrong contact law. Compare hanging, bending, stretching, sliding,
  compression and peel against measured specimens. The
  [motion-capture archive](accelerated/README.md#physical-reference)
  supplies external measurements of other samples.
- Reconsider constitutive law, finite thickness, twist, seams, grain,
  rest curvature and fabric hysteresis. Fixed local refinement may miss
  a moving contact after a large fold. Check conservative state transfer
  and contact history before trusting adaptive remeshing. Compare native
  flex, a dedicated shell, VBD or a hybrid on measured outputs. Measure
  **time per stable completed trajectory** when choosing the solver.

### 5. Is a cleaning-tool failure in the wrist, the implement or the model?

The [dry wipe](evidence/wipe.md) score swings from 0/10 to 10/10
with an assumed compliant pad and a changed contact representation.
The brush met the loaded work gate on ten starts but missed return
on two. The proposed [dry-pad check](hardware/dry-pad.md) can cost
$0 with existing scale and calipers. Five cycles compare stiffness,
creep, hysteresis and set. Failing it rejects a simple spring model
for that sample. A successful compression test leaves tangential
friction, soil removal, wet behavior and rebound under motion open.

Use an ordinary handled sponge, wand, brush or bottle brush before
committing to a custom wrist. Check one hand retaining the item while
the other reaches its interior, rim and underside. Include changing
grip, rinsing and transferring to an actual rack position. Keep
[assisted wash](evidence/valve.md), [rim interference](evidence/wet.md)
and whole-machine sink extraction as separate evidence. Validate
different sink depths, high and low counters, open doors, upper
racks, adjacent objects and fixture-free release. No result
establishes water protection or hygiene.

### 6. What would make the proposed machine safe and affordable to build?

The [bill of materials](hardware/BOM.md) predates the upgraded hands,
readout, posts and camera. No supplier quote validates the whole
assembly. Check stock, delivered quantities, current, battery reserve,
braking energy, thermal duty, wiring, water separation, cable guards
and service access. The [tether or relay decision](hardware/view.md)
depends on the actual sensor, bandwidth, power and safe network loss.
A second computer can solve an interface issue while introducing
another battery load. Reconcile measured capability per added dollar
for the complete system.

The [stop design](design/stops.md) needs independent electrical and
mechanical review. No simulation qualifies response to a broken
transmission, stalled processor or dropped load near a person.
Design for a retained load and inhibited restart on loss of power
or communications. Test brake timing, independent carriage retention,
mechanical limits, force sensing and repeated duty on guarded
fixtures only after authorization. Avoid inferring continuous
capacity from a stall value or a static CAD fit.

## Options set aside and what could reopen them

| Alternative | Evidence behind the current decision | Reconsider if |
|---|---|---|
| Reconstructed AhaRobot as-is | Limited reach and duty under the [F2 assumed loads](evidence/architecture.md). Published hardware did not run our tests. | New measured drive data, lighter tools or different leverage change the matched constraints. |
| Fixed Cartesian booms | Good retimed envelope, but the transverse span compromises passage in the [packing comparison](design/comparison.md). | A costed nested slide retains stiffness, clearance and stow throughout an actual route. |
| Conventional two serial arms | Gravity-loaded shoulder and orientation demand in the same screening assumptions. | Counterbalance, lighter links or revised gearing improve sustained reach with credible braking. |
| Independent parallel finger drives in the early vacuum model | [Prepared push](evidence/floor.md) lost retention. Coupled slides recovered some trials. | A different underactuated mechanism, fingertip compliance or sensing yields better acquisition and load sharing. |
| Powered gathering roller as a default | Edge and multilayer sensitivity, cleaning and mass. Locked contact reproduced part of the response. | Matched physical samples show repeatable separation and a safe free release without rigid-task loss. |
| Slotted furniture, folding leaves and alignment rails as default | They narrow household applicability and can provide much of the manipulation themselves. | An explicitly assisted comparison shows sufficient benefit for a particular user, including setup cost. Preserve [existing controls](evidence/thirds.md). |
| GPU replacement of every CPU path | [Device comparison](evidence/compute.md) shows different effects for batch throughput, single-world latency and exact replay. | The same dynamics, reliable agreement and end-to-end throughput are demonstrated on the intended problem. |
| More component sweeps before integrated diagnosis | High sensitivity and many untested whole-machine functions. | An observed failure would change a concrete decision, or a structural, electrical or safety uncertainty demands it. |

These choices are reversible. Retain superseded controls and any
failed reproductions. A fresh comparison can justify abandoning Twin
without losing the owner's benchmark or the evidence accumulated here.
