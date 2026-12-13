# Engineering handoff · codex-checkpoint-01

**Decision at this checkpoint.** Keep Twin as the reference for comparison.
There is enough continuous contact evidence to challenge a redesign on
the same tasks. There is insufficient evidence to order a complete robot.
The central question is how much unfamiliar work one mobile machine can
finish without arranging the room, supplying an exact grasp or resetting
between steps. Preserve the difficult starts even if a new machine cannot
attempt them.

**First result to reproduce.** With exact target geometry and delayed
execution the [same robot](evidence/unseen.md) completed 681/750
requests on familiar room types and 188/750 on changed rooms.
Of 562 misses in the latter, 535 lacked a reference or had a negative
screened gap. The table, overhead units, neighbors and side panels
change together. A different approach may resolve some cases without
changing the mechanism. Make clearance through the complete action
the first test of an alternative robot.

Read the [owner's specification and amendments](Household_Robot_Codex.md)
first. [Resume instructions](RESUME.md) describe this particular pause,
[benchmarks](BENCHMARKS.md) define the comparisons,
[local artifacts](LOCAL_ARTIFACTS.md) cover installation and recovery,
and [open questions](OPEN_QUESTIONS.md) record reasons to revisit
the design. Use [STATUS](STATUS.md) as chronological history. Earlier
plans and proposed next steps there may have been superseded.

## What is required

| Established requirement | How to decide whether it is met |
|---|---|
| One adaptable machine for ordinary homes | Count complete unsupported actions on the same base, arms, hands and sensing. Include unseen articles and rooms, clutter, limited approaches, mobility, errors and recovery. Report environment modifications and every intervention. |
| Existing separate vacuum and Swiffer | Retrieve, operate, reverse, turn, traverse a transition, return, switch or release as applicable. Measure actual tools. Score adapters and docks separately including installation and removal. |
| Counters and household implements | Regulate pressure and motion including edges and corners. Protect objects and surfaces. Qualify actual cleaning and liquid handling separately. |
| Dishes | Separate loading, unloading and sink washing. Include doors and racks, wet grasp, two-arm reorientation, handheld scrubbing, rinsing, placement and eventual sink-to-rack transfer. Vary plate, mug, cup, bowl, cookware, utensil, sink and rack geometry, including upper racks. Prefer ordinary brushes, wands or sponges where practical. |
| Laundry | Acquire from floor or ordinary flat table, isolate one article from a mixed pile, spread, fold towels, T-shirts and pants, release, withdraw and stack. Keep slotted tables, prepared edges and folding aids as assisted controls. |
| Mechanical performance, execution and autonomy | Isolate these on matched starts with actual contact, finite loads, feedback and clocks. Investigate each reproducible deficit. Seek zero hardware-induced failures in a declared envelope. Initially target 95% end-to-end per chore, then 99% with bounded recovery. Keep failures, refusals and invalid starts visible. |
| Cost and deployment | Aim near USD 2,500 delivered in the US. Justify modest overruns with capability or risk evidence. Count packaging, safety, power, spares required to function and fixtures. The existing laptop, one depth camera, household tools, printer access and assembly labor are supplied. |
| Safety, privacy and reproducibility | Simulation and design only. No purchases, paid compute, private uploads or physical actuation without permission. Preserve both successful and failed attempts, validated stops, source history, local video and the 80 GB working target plus 20 GB reserve. |

The [requirements table](design/coverage.md) and [roadmap](design/roadmap.md)
map these goals to evidence and remaining qualification. The body plan,
number and type of joints, actuation, hand symmetry, planner, sensor
placement, control laws, solver, fixtures and any particular vendor
are **provisional**. Even the reference tasks are revisable as versioned
comparisons. Preserve old versions for independent replay. The repository
name places no constraint on morphology.

## Current working design and its assumptions

The reference is **Twin, outboard155**. The project contains many earlier
variants. Read the recorded configuration and its historical source when
explaining any claim. Defaults alone do not reproduce the integrated
machine. The following is the G6/G7 reference with later sensing work
identified separately.

| Subsystem | Working model | How it can fail |
|---|---|---|
| Base | Ballasted differential drive, 430 mm track, 85 mm wheel radius. Both arms and housings present. Approach, choose a forward stop and park from a common start. | Wheel slip, support margin, posts, deck, tire and inactive-arm clearance. No independent whole-home route or localization demonstration. |
| Arm geometry | Posts at ±235 mm, minimum lift coordinate 170 mm, two horizontal 365 mm links per side on independent vertical lifts. Swing forward before rotation and use a lowered return. | Nominal reach ignores wrist orientation, elbow branch, collision along the approach and loss of margin at withdrawal. The lower limit is a carriage coordinate. |
| Wrists | Three geared axes with remote yaw, 155 mm to jaw plane. Position, speed and load assumptions are bounded in simulation. | Housing strikes, gear compliance, off-axis leverage, cable travel, sustained torque, backlash, thermal duty and jam behavior. |
| Hands | Paired linked slides with staged compliance, series drive, broad 104 mm heel, 64 mm tip region. 92 mm starting opening. G6/G7 use R2 ends on both hands. R8 remains a control. | Thin edges roll out, slip occurs after pickup, two housings can interfere. The 2 and 8 mm radii describe end geometry. They are independent of cloth mesh spacing. |
| Contact and motion | MuJoCo native rigid contact, generally 4 kHz integration, 200 Hz outer control for this suite. Fitted motor model, command schedule, simulated strip, opening and wrist feedback where enabled. | A sampled limit can miss a short force spike. Local strap, strip, gear and link responses on the installed hardware are unknown. |
| Sensing variant | G8/G9 add a 232 g right-post depth package. Synthetic opaque depth, known target category, limited fitted scene and near sides. A stop-and-look variant revises a command. | Transparent vessels, hidden shelf tops, self-occlusion, calibration, drift, slip detection, compute time and movement after the last view. G7 uses known scene state. |
| Computing and protection | Offboard laptop generates plans. Local setpoint handling, independent stops, brakes, limits and a carriage catcher are design obligations. | Host simulation does not qualify electronics, watchdog timing, structural retention or safe use around people. |

Useful source paths, in order of dependency

1. [Mechanism parameters](robot/machine.py), [common machine options](robot/home_layout.py),
   [integrated overrides](scripts/house_trials.py) and [frozen sample generator](scripts/transfer_set.py).
   Use SI units in dynamics. Reports label conversions. Some dimensions
   and masses are proxies. Check the assembled model before calculating
   loads from a nominal design field.
2. [Geometry and randomization](robot/home_domain.py), [room](robot/home_room.py),
   [poses and sequences](robot/home_motion.py), [candidate approaches](robot/home_routes.py),
   [simulation](robot/home.py) and [transfer scoring](robot/home_transfer.py).
   Preserve free articles, actual furniture joints and all robot collisions.
3. [Depth estimates](robot/depth_pose.py), [perception execution](robot/home_percept.py),
   [parked observation](robot/park_watch.py) and [command gate](native/supervisor.hpp).
   Use the sensor trace to decide what a controller could have known.
4. [Native deformable trials](robot/laundry_contact.py), [coupled room](robot/coupled_room.py)
   and [shell pickup](robot/hybrid_pick.py). A material strip, a guided
   fingertip test and a moving pair of articulated arms give different
   evidence. Keep the distinction in comparisons.
5. [Runner](robot/run.py), [ledger](robot/ledger.py), [source resolver](robot/snapshot.py),
   [audit](scripts/verify.py) and [protocol](paper/experiments.md).
   Preserve the branch's full history so old controllers remain importable.

## Why this reference survived

The [AhaRobot reconstruction](design/baseline.md) estimates an improved
low-cost mobile manipulator. Its authors' reported performance and our
simulated estimates are different sources of evidence. In the prepared
[F1 vacuum](evidence/floor.md) screen the linked Twin passed resistance
up to 2 N one-handed, 5 N two-handed and 10 N with coordinated drive at
the tested points. The estimated Aha passed a 2 N two-hand condition.
Higher forces exposed drive, arm, grip and stability problems. These were
earlier designs on synthetic handles. Changing hand spacing, tool geometry
and contact parameters changes the result. [F1 extension](evidence/extension.md)
retains the difficult swivel and edge cases.

In the [matched architecture study](design/comparison.md), independent
Cartesian booms tied the revised Twin in a capability screen and avoided
some elbow duty problems. Their simple fixed rail occupied 1,110 mm
against a 660 mm guarded width target. A compact telescoping cross-slide
deserves reconsideration. Two gravity-loaded serial arms ran into shoulder
load and wrist orientation constraints. Counterbalancing or a different
joint layout could change that conclusion. The old stowed-width calculation
predates the current posts and guards. The [analytical matrix](evidence/architecture.md)
is a screening result, separate from later contact work.

The [outboard change](hardware/access.md) opened a possible floor
approach. Changing the posts alone initially gained no rigid tasks and
lost a drawer release. [Deployment](evidence/deployment.md),
[parking and hand choice](evidence/routes.md) and [entry and effort](evidence/entry.md)
changed the reachable portion of the tasks. R2 improved two spoon
starts in that development comparison. The current approach uses
vertical-first rack entry, carrier clearance, staggered handoff withdrawal
and task-specific effort. A route that needs unavailable object properties
remains a privileged reference.

## What the evidence supports

| Demonstration | Observed result and scope | What remains open |
|---|---|---|
| [Whole-machine G6](evidence/twin.md) | 14/15 nominal and 49/60 varied in each of M and E. In an uninterrupted 62.86 s run one arm opened a drawer, the other removed a loose block, then the first arm turned a cup. | The repeated scenes guided design. The chained trial starts in a prepared kitchen. Shelves, racks, bin clearance and handoff remain difficult. |
| [Held-out G7](evidence/unseen.md) | 1,500 matched M and E requests. M 872, E 869. The four E counts were 345, 336, 94 and 94 per 375. Only 784 E survive the 4 mm rule. | The 22 collision events without a negative warning all had a 4 mm estimate. Nineteen were handoffs. Two credited cupboard openings had brief disallowed contact. The room shift dominates. |
| [Tool station](evidence/stand.md) and [trigger returns](evidence/switches.md) | Contact-driven station handling. 144 completed returns passed the stated 1.60 mm travel and 36 mm/s checks. The tighter comparison was clock sensitive. | Synthetic dimensions, a rail or marked station and specific contact sequences. No actual switch, suction, debris, wet mop, live cable or hose qualification. |
| [Dry wipe](evidence/wipe.md) | Rigid sponge 0/10, assumed compliant tiles 10/10 at each depth and brush 8/10 with return. | Measured compression and shear, wet pressure, corner coverage, retrieval, return and soil removal. |
| [Assisted sink](evidence/valve.md) | Changing the free arm's departure by 250 ms moved one fixture-assisted sequence from 18/24 to 24/24. | Water, wet material variation, arbitrary sinks, both-arm handheld washing and full independent dishwasher service. |
| [Onboard view](evidence/onboard.md), [fits](evidence/sight.md) and [side planes](evidence/sides.md) | Right view covered 75/75 regions at stow. Fits were within limits on 73. Known E completed 63/75. One image completed 54/75, or 60/75 with near sides. Seven gains, one loss. | Same development starts. Five wrist strikes resolved by side geometry. A new mug refusal and other misses remain. |
| [Delayed local readout](evidence/readback.md) | All 225 acceptance decisions were unchanged. Delaying hand and wrist data by 20 ms changed all 24 regulated final states. | One sampled excess rose by 5.467 N. Neither unchanged success counts nor a grip warning prove protective stopping. |
| [Motion and recovery](evidence/recovery.md) and [after parking](evidence/park_watch.md) | Nine paired disturbances. M and E each 9/9. A single view 3/9, timed view 6/9, conditional retry 7/9 with six retries. Parked look 9/9 on repeated starts. | Two cup retries failed. Two parked spoon plans exceeded the 1 s allowance. No coverage of new disturbance after parking. |
| [Measured cotton motion](evidence/cotton.md) and [Newton VBD](evidence/markers.md) | The independent shell cleared 3/15 motion comparisons. Neither VBD material cleared the two error gates on any of three held motions. | Public measurements of different articles under controlled driving. No shell motion kept every free point within 3 mm. Do not infer a calibrated pickup. |
| [Moving-arm cloth](evidence/coupled.md) | Coupled model 9/10 single-sheet and 0/4 pile pickups across end, resolution and clock variants. Corrected native controls 0/4 single sheets and 0/2 piles. One towel decision reversed on refinement. | A flat single sheet stands in for a sock. No prepared ridge or slot. The planned overlap has three separate layers. Compression, the force law and real-pile separation remain open. |
| [Local cloth refinement](evidence/micro.md) | Resolution down to 1 mm near selected contacts, with a separate multilayer comparison. Similar height can hide different force. | Local convergence of pickup, slip, wrinkles, inter-layer drag, extraction, fold, release and undisturbed stacking on actual fabrics. |

## Cost and build status

These are delivered US planning scenarios in the existing model, using
its credits, tax and freight. Each row includes the preceding configuration
in this path. Avoid adding the standalone full price of a replacement
to an already inclusive total.

| Cumulative configuration | Delta, USD | Estimated total, USD | Evidence for the increment |
|---|---:|---:|---|
| [Pooled belt starting point](hardware/BOM.md) | — | 2,491.30 | Historical within-target estimate with the early allocation for jaws. Its adverse scenario is 2,882.20. |
| [Two economy hand assemblies](hardware/hand-cost.md) | 201.76 | 2,693.06 | Explicit rails, bearings, drive and fitted interfaces. Same grip package can attempt dishes and tools. Installed drag and repeatability unknown. |
| [Optical readout](hardware/readout.md) | 43.04 | 2,736.10 | Provides a plausible signal path. Full calibration and real error distribution are missing. |
| [Outboard frame](hardware/access.md) | 29.91 | 2,766.01 | Permits a floor approach with additional changes. Beam deflection, guard width, routing and stability remain to verify. |
| [Right-post camera mount](hardware/view.md) | 11.55 | 2,777.56 | Covered 75/75 development regions. The supplied camera, electrical interface and mount still need a fit check. |
| Optional camera relay and protection | 141.50 | 2,919.06 | Could remove the data tether. No demonstrated gain in task outcomes. Conditional on power, bandwidth and compatibility. |

The modeled right-post option is $277.56 above target before any relay.
This is a provisional comparison platform. There is no demonstrated,
fully costed, compliant build within target. The minimum screen contains
estimates and does not resolve current stock, a complete camera data link,
installation tolerances, wet protection, maintenance or every revised
component. Reconcile [parts](hardware/parts.csv), [belt components](hardware/belt.csv),
[holding hardware](hardware/holding.csv), [jaw changes](hardware/jaws.csv)
and [optics](hardware/optical.csv) against an actual manufacturing BOM.
Verify the product and variant again before purchasing. Regenerate
the scenarios from the repository root with the native environment.

```bash
python -m scripts.bom
python -m scripts.hand_cost
python -m scripts.optical_cost
python -m scripts.view_cost
```

### Cheapest tests before committing funds

These are future decisions subject to owner authorization. No CAD
export here authorizes physical fabrication, assembly or actuation.

1. Measure the owner's items using the [tool and home sheet](design/measurements.md).
   A mismatched diameter, push force or switching method can rule out
   the entire station concept before buying an actuator. Keep all actual
   readings private. Include underside height, overhang depth, side
   returns and free approach area at the actual worktops. The
   [room access question](OPEN_QUESTIONS.md) gives the measurement
   comparison that can change which clearances the design must protect.
2. If a scale and calipers are available, the [dry pad test](hardware/dry-pad.md)
   can cost $0. Five cycles distinguish a plausible normal spring from
   one that needs measured loading and unloading curves. It does not
   qualify cleaning or wet force regulation.
3. The [unpowered R2/R8 kit](hardware/surface.md) costs an estimated
   $22.02 separately. It is the first gripper comparison worth printing.
   Two shapes, five object conditions, stop early if an item can no
   longer reach 9/10. Require ≥40 mm lift for ≥3 s, no contact loss,
   free release, ≤8 mm rigid or ≤12 mm cloth drift, and for separation
   <8 mm lower rise and <10 mm lower drift. Use the stop conditions in
   the guide. A hand-operated pass is evidence about access and shape.
   The separation control uses two aligned layers. An ordinary mixed
   pile is a separate test. Compare the actual settled height to the
   nominal pregrasp plane before diagnosing the end shape.
4. Defer a powered build. The [hand CAD](hardware/cad/README.md),
   [structural estimates](hardware/fea/README.md) and
   [retention fit](hardware/seat.md) describe unpowered work.
   The [safety concept](design/stops.md) sets local behavior and
   independent protective requirements. Earlier [stop simulations](evidence/stop.md)
   include serious lift-drop and travel failures. Do not infer that
   a passing trajectory, software gate or support margin protects people.

## Safety and change control

Conceptually the laptop supplies validated commands. A local supervisor
must reject stale or out-of-order input, inhibit automatic restart and
retain a load through faults. The modeled link expires at 60 ms and
withdraws brake-release power before an 80 ms ramp. A hard trip takes
precedence. The proposed independent hardware timeout, E-stop, limit
devices, carriage catcher, braking energy, fault-to-engagement time,
clearances under jam and environmental exposure all require separate
review and test. Preserve all failed stops. Keep floor-contact material
separate from food-contact implements. No field safety claim follows.

Preserve original failed strategies for future matched comparisons.
Use full history and separate run names. Keep local files, dated fit
guides and regenerated artifacts together. In a redesign, report new
risks, changes in delivered price and new capability by task. Broader
reach that compromises narrow approaches, tool retention or stability
is a trade to quantify. See [questions for review](OPEN_QUESTIONS.md)
for alternatives and explicit reasons to revisit them.
