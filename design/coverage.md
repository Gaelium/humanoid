# Requirements and evidence

Success means the whole sequence within an explicit envelope, without
intervention and with evidence for each stage. Keep adapter-assisted starts
separate from bare tools. A stop, rescue or partial sequence is incomplete.

## Whole-machine benchmark first

The [common benchmark](household.md) uses the same robot across
households. The [G1 reference and control cases](../evidence/home.md)
give initial evidence on supported and unsupported actions. Every
held-out qualification below is open. Keep the scope limits of the
legacy studies and the requirement for physical verification.

| Family | Evidence required on the whole machine | Transfer qualification |
|---|---|---|
| Floor sock | Mobile approach, acquire flush fabric, lift and release | Floors, walls, sizes and pose |
| Mixed clothing | Acquire exactly one free article, spread and release | New articles, layer order, crumple and textiles |
| Thin towel | Pick a thin edge from a flat table, carry, fold and stack | Pitch and material convergence, new supports |
| Plates, cups, mugs and bowls | Independent retention, commanded reorientation, placement and withdrawal per family | New sizes, shape, friction, clutter and wet condition |
| Flat utensils and small items | Empty start, acquire, transport and place | Different thicknesses, directions and shapes |
| Cleaning implements | Ordinary scrubber or brush acquisition, contact, controlled use and return | Tool family, surface and obstacle changes |
| Drawers and cupboards | Grasp, travel with slide or hinge, release and withdraw | Offset, handle shape, resistance and neighboring panels |
| Shelf retrieval | Reach into a bounded cavity and remove a supported object | Height, depth, clearance and occlusion |
| Handoff | Donor lift, receiver acquisition, donor release, continued carry and setdown | Pose, shape, load and friction |
| Two-arm load | Both contacts carry one large or flexible object, place and clear | Size, compliance, center of mass and confinement |
| Floor tools | Retrieve, actuate, push, reverse, turn, return and release | New storage, transition and resistance |
| Sink and racks | Manipulate inside the real boundary, clear neighbors and withdraw | Basin, rim, faucet, upper and lower basket variations |
| Navigation and recovery | Collision-free approach to reachable working position, detect and recover disturbances | Unfamiliar layout and displaced or lost object |

| G1 development question | Observed with the same 155 mm hands | Decision |
|---|---|---|
| Tableware and flat items | Cup, mug and block pass. Bowl, plate and spoon fail | Preserve handle clearance, test under-edge acquisition |
| Household implements | Retail-envelope palm brush passes. Rectangular sponge misses work under load | Check bristle force and handle shape before claiming transfer |
| Confined work | Cabinet, drawer, shelf, basin and basket cases pass | Vary height, overhang, lip, neighbors, direction and clutter |
| Coordinated work | Carton exchange and bin pass. Opposed curved rims fail | Protect the transfer corridor between wrist drives |
| Continuous execution | [12 full attempts](../evidence/homechain.csv) at three block-grasp heights, two modes, two rates. The last four pass | Treat the 6.6 mm rail clearance as vulnerable to size and pose error |
| Remaining scope | No G1 free textile, full vacuum/Swiffer, autonomous search or unseen-room score in this set | Require transfer and recovery separately |

The comparison must account for its complete denominator at every
stage. A kinematic opportunity does not advance the physical column.
Qualifying trials must repeat after any material redesign.

## Chore evidence to date

**Qualification hold.** [Motor measurements](../evidence/package.md)
on ten R1.3 motions reject the shared assumption of unbounded
jaw speed. Treat the earlier rigid-object counts as model-specific
screens. Repeat with a validated drive before claiming execution.

| Sequence | Mechanical evidence | Control | Autonomy | Physical |
|---|---|---|---|---|
| Vacuum retrieve, switch, stroke, turn, return, release | [F10](../evidence/stand.md) empty hands, spring trigger and return, cordless stick on assumed stand or rail, 15 N provisional | [Local aperture loop](../evidence/registration.md) | [F13a](../evidence/flooreval.md) 100/100 camera-guided starts, trigger proxy | none |
| Swiffer retrieve, clean, manage swivel, return, release | [F10](../evidence/stand.md) retrieve and park, 10 N level or 5 N with bevel, every square step failed | [Trim and countersteer](../evidence/registration.md) | [F13a](../evidence/flooreval.md) level 95/100, lower drag on bevel 100/100, [falls](../evidence/parking.md) | none |
| Countertop pad pickup, pressure, edges, corners, avoid objects, no spill | [F5](../evidence/counter.md) 165 mm free pad and detour, known cup position, no fluid | [F15](../evidence/kitchen.md) 100/100 | 100/100 with a 1.7 s descent | none |
| Dishwasher open, rack out, wet load, close | [F8](../evidence/appliance.md) docked, hand-fitted sleeve, one upright disc, closed door to closed door | [F16](../evidence/kitchen.md) 100/100 | 100/100, one extra image | none |
| Dishwasher open, unload, safe placement, close | [F8](../evidence/appliance.md) closed door to V tray and closure, one disc with manual sleeve. [F40a](../evidence/plateguard.md) rejects the wider housing | [F16](../evidence/kitchen.md) 100/100 | 100/100 | none |
| Sink wet grasp, wash, rinse, drain, place | [F9](../evidence/sink.md) loaded rails and valve, dry placement, coverage proxies, no water | [F17c](../evidence/kitchen.md) 99/100 | 99/100, overload on 38017 | none |
| Acquire a loose sponge, handled sponge, dish wand or bottle brush, use and return | future, [implement comparison](roadmap.md) | pending | pending | none |
| Two arms to grasp, reorient, scrub, rinse and drain plates, cups, mugs, bowls, utensils and cookware | future, score each family and all contact surfaces separately. The rail experiment is assisted | pending | pending | none |
| Direct sink-to-dishwasher transfer, upper rack for cups, mugs and bowls, safe release and closure | future, no reset or person-arranged handoff. Existing disc tests use lower rack only | pending | pending | none |
| Vary sink geometry, counter height, rack and door configuration, object dimensions and layout | future, [held-out homes](roadmap.md) separated before tuning across chores | pending | pending | none |
| Loose unmarked coupon, continuous surface | [F22](../evidence/grip.md) 6/16 single-layer shell, 4/16 paired-layer, solver disagreement and speed limits | pending | pending | none |
| Unassisted half-fold, flat dry rectangle | [F24a–b](../evidence/free.md) 1 basic pass in 28 settings with guided palms, 0 with stricter alignment and loaded speed | pending | pending | none |
| Towels spread, fold, release, retreat, stack | [F6](../evidence/fold.md) one flat half-fold at three meshes, [perpendicular fold](../evidence/panel.md) 0/46, [thirds](../evidence/thirds.md) 2/8 on a selected 35-node layout. [Flat-sheet stack](../evidence/stackmotor.md) tested separately | pending | pending | none |
| T-shirts spread, sleeves, folds, stack | [F43](../evidence/stitch.md) two-panel cut and open sleeves verified, task pending | pending | pending | none |
| Pants spread, align legs, folds, stack | [F43](../evidence/stitch.md) connected cut, two ankles and waist verified, task pending | pending | pending | none |
| Separate and spread crumpled articles and mixed piles | pending | pending | pending | none |
| Home navigation, storage, transitions, snag avoidance | pending | pending | pending | none |
| Communications, overload, lift fault and protective stop | [F7](../evidence/stop.md) delay and single-brake failures remain | [Host fault gate](../evidence/link.md) tested, no MCU timing | pending | none |

**Ordinary-surface laundry is the primary requirement.** Every
result above involving a slot, panel, marked pinch point or
prearranged pick is an assisted baseline. [Contact diagnostics](../evidence/slots.md)
invalidate the previous height assumption. Acquisition from an
unmodified surface, single-layer separation, spreading, folding,
withdrawal and stacking must each be demonstrated independently
and then in sequence. Retest the same hand on tools and dishes.

The [assisted storage experiment](../evidence/rail.md) recorded a
separate 99/100 level and 93/100 beveled camera-guided mop cycles with
rail support. All short M and E mop trials passed. In a longer screen
the open rail alone failed on all six selected tools without an impulse.
A rail plus rear stop passed those two-minute tests and 36 selected
mop motions. The combined geometry requires two parking bays, clear
access, rigid mounts and tool-specific setup. In [fresh combined-fixture tests](../evidence/press.md)
each mop route passed 100/100 per mode. The revised stick passed
100/100 M, 100/100 E with two retries and 99/100 A. One camera-guided
attempt stopped before pressing after 2/20 tactile readings. Do not infer overnight stability.

A [matched rest experiment](../evidence/compute.md) contradicted
the coarse pickup geometry. v4 predicts over 16 mm more leading-edge
motion with the slots than v3 on identical Euler XML. Suspend the
old pickup target until discretization, sag and hand clearance are
bounded. Retain earlier fold recordings as simulation evidence only.

[Cross-task geometry tests](../evidence/patch.md) found that
the 104 mm R8 pair retained all seven development routes. At 72 mm
the wash control failed six times. At 44 mm every selected dish
route failed. At full width both mesh-only models lost cleaning
grasps. Require physical grip support and the same assembled
palm for a joint hardware claim.

[Sink positions](../evidence/basin.md) now screen for clearance
from both rims and from the idle brush during rinsing. The moved
installation cleared 100 starts per mode on 220 and 240 mm discs
with the previous fixed hand. The swept wrist test invalidates
using those runs as whole-machine clearance evidence. Preserve
the 17 and 28 mm displacements on the common gripper regression.

[Holding the switch](../evidence/centering.md) for 2.50 s on a
fixed wrist gave 98/100 camera-guided completions, 100 M and
100 E on fresh starts. Both camera failures were interlock stops.
The passive slide cleared every targeted difficult probe at the
lower force. It reached the stop on 19/24 loaded trials at
680 N/m. Re-evaluate in the complete new arm layout and retest
transient and persistent sensor faults.

### Common hand, arm interference and packaging

[All seven loaded routes](../evidence/bridge.md) use the same
104 mm R8 pair. The 680 N/m slide clears the selected trigger
stops only with room behind the working surface. Moving the
unused arm alone did not fix the parent overlap. The 120 mm
step, lowered plate and 40 mm spindle are a kinematic baseline.
They exclude the actual motor volumes. Preliminary larger
envelopes expose new forearm, mast and shaft collisions. The
real build, battery, duty and garment checks remain open.

[Secondary springs and pad geometry](../evidence/float.md) reduced
hard-stop contact from 41/60 to zero on the same full R8 routes.
Both the 44 mm grip and the 18 mm step failed at least one dish
sequence. Do not promote either as a common hand. Preserve the
full backing as the comparison and verify the loaded release on
the longer motorized wrist.

### Timing and load qualification

| Requirement | Evidence | Outstanding gate |
|---|---|---|
| Retain wet rim during motion | [F32f–i](../evidence/rack.md) has four of six refined pairs within limits | Resolve light-load slip and unloading gap under the selected transmission |
| Press a tool switch deliberately | Low-inertia 5 ms feedback at 22% failed 36/36 | Verify controlled preload and rapid release with measured inertia and actual bus timing |
| Match an output under known gravity | [F33](../evidence/pendulum.md) load-dependent fit passed 19/24 drops | Repeat on the proposed motor, with actual coupled racks and external measurement |
| Control loaded release | [F34a–e](../evidence/series.md) passed 30/40 loaded starts at the selected closing speed | Repeat trigger deadline and wet release with the same opening slew, check integration and contact geometry |
| Common rack and spring | [Hub requirements](transmission.md) retain the long backing and 14 mm alternative | Check lost motion, actual force curve, centered guide, envelope, cost, power and fabric lift on this drive |

### Paired reference, feedback and camera results

[F28c–d](../evidence/unified.md) gives 100 fresh starts on each
of seven surveyed routes for the earlier assisted R8 hand.
One load stopped for a plate-size veto after the rack moved.
The minimum sampled housing gap was 7.142 mm. Up to 45.174 s
on the transverse stop motivates the secondary spring test.
These cases exclude actual motor packaging, the new transmission,
unseen homes and ordinary kitchen rest poses. Still require a
fresh qualification on the final assembly.

### Ordinary cloth contact and release

[F24c–e](../evidence/placement.md) tests a known, flush edge
and a complete two-hand half-fold on a dry level table. Both
the locked cylinders and the wide R8 face have passing repeats.
Neither survives all the refinement gates. At 88 N s/m all
seven R8 perturbations missed the tighter criteria. Keep this
as a partial manipulation test. Loose pickup, separation,
multi-fold garments, open-loop timing and the common drive
remain separate requirements.

### Loose starts on a continuous surface

[F27a–d](../evidence/spread.md) adds two-point pickup, withdrawal
and a 64 mm outward pull per hand. Both orientations of a synthetic
overfold were dropped under gravity. One of eight active attempts
and two of fifteen refinements passed all gates. A visually flat
result concealed lost grips and excessive sliding. No configuration
passed across resolutions. Use the two untouched controls separately.
Real piles, mixed articles, arbitrary wrinkles and deformable
household surfaces remain open.

### One loaded hand across the assisted baselines

[F34j](../evidence/loaded.md) tests one opposed rack, spring
load and sampled voltage control on 20 starts. M passed 80/80,
E passed 75/80 and A passed 73/80. All 144 floor, 24 counter
and 24 dishwasher load screens passed. Unload passed 16/24 and
assisted wash 20/24. Changing to a stepped face exchanges four
wash failures for four unload failures. Open issues include
margin behind the dish, contact solver direction, actual
motor duty and friction. The autonomy starts reuse the same
synthetic room geometry. No unseen-home credit.

### Reproduction of loose cloth contact

[Four loose starts](../evidence/repeat.md), each repeated three
times with each summation scheme. 4/4 fixed-order triples and
0/4 FP32 triples reproduced the recorded states and all scores.
The reproducible trajectories still fail. These guided hand
trajectories use the earlier low inertia and count neither as
current motor tests nor as independent household trials.

### Dishwasher unload margin

[F37a](../evidence/stem.md) confirmed six near misses at
151 mm wrist reach on the first development seed. Changing
only the stem length with the associated mass and IK gives
12/12 at 155 and 159 mm on that same seed. Both keep the
sleeve and tray. Repeat on another unload and both loads,
then refine and test the approach without aids. Geometry
and duty remain unverified on the physical arm.

### Assisted wash release remains unresolved

[F37c–f](../evidence/wet.md) retains both tray aids and the fixed
brush. Local contact changes yield 24/24 path passes with no
observed direction faults and 5/8 adjacent integration checks.
Every first clearance is followed by new load. These are
matched development starts. Keep handheld washing, varied
kitchens and unassisted transfer separate and open.

### Ordinary surface pickup under finite closing torque

[Loaded pinches](../evidence/bite.md) retain 11/16 motorized
center and 0/16 edge starts under the stricter finger check.
The eight stepped centers pass on one and two aligned pieces.
The lower piece rises by at most 3.30 mm. Timing changes
recover one full-width center, zero edges. Score as partial
mechanical acquisition. The wrist is guided. Stepped insets,
a two-hand handoff and mesh convergence remain open.

### Working reach for the hand

[Matched starts](../evidence/reach.md) on 3.3.7 with the
155 mm wrist pass 96/96 stick, 48/48 swivel mop, 24/24
counter, 24/24 dishwasher load and 23/24 unload. Include
12 reused first unloads. With local brush contact on 4.1.0,
24/24 assisted wash motions pass but every plate recontacts
the hand. No held-out expansion. The 155 mm stepped face
is the next hardware candidate. Clearances, slip, opening
loads, motor pairing and actual household implements remain
open before selecting the build.

### F38a · 2026-12-13 UTC

[Wrist limits](../evidence/wrist.md). Same prepared floor
starts on the 155 mm hand as F37g, with 12 M, 12 E and 12 A.
The 36 task passes include 24 mop returns with actual motor
effort clipping in the simulator. Every trajectory fails
at least one 60% sharing check on applied or requested torque
and speed. Six-axis wrist authority, torque division, current,
travel, thermal capacity and sensing remain unqualified.
Keep the 216 unobserved paths separate from the dense test.

### F36d and F37h · 2026-12-13 UTC

[Unassisted acquisition](../evidence/mesh.md) in the guided
wrist test passed at every resolution on 7/11 selected
ordinary-surface starts. Zero cleared all adjacent comparisons.
Motion of the load patch and closing forces remain uncertain.
[Assisted sink withdrawal](../evidence/withdraw.md) at
4 kHz passed 27/32 overall, 32/32 for unloaded withdrawal.
The rigid, more damped variant passed 10/10 finer trials.
Only 4/10 comparisons meet all numerical gates. Dish breakage,
residue removal, a moving second hand and shorter dwell are
unverified.

### F38b–c · 2026-12-13 UTC

[Paired motor and ratio change](../evidence/plant.md).
The 155 mm hands and assumed stick vacuum, level mop and
bevel mop finish the selected assisted stand motions with
the 1.40 working stroke under the ideal internal servo.
All three tools have 4/4 M, 4/4 E and 4/4 A here. The shorter
1.20 stroke still clips in four vacuum turns. Rail and heel
are required for these starts. Known-state part models,
observed commands and autonomy remain split. The shared
control and gearing have yet to transfer to the other tasks.
No physical tool pressure, fold, plate or power claim follows.

### F37i · 2026-12-13 UTC

[Rim target](../evidence/rim.md). In the assisted lower-rack
cycle a 155 mm reach and 28 mm offset passed 8/8 load and
8/8 unload per mode across the two disc sizes, faces and
motor fits. No contact with the guide. Manual sleeve, V tray,
initially upright disc and a closed door. No handheld
cleaning or upper rack here. Recheck the coupled wrist
changes before carrying these results to another hand.

### F38d and F26a–b · 2026-12-13 UTC

Assisted floor stands only. The [5 ms wrist](../evidence/pwm.md)
passed 12/12 per mode. This preserves the heel and passive
support. The [free marker test](../evidence/cotton.md) passed
3/15 driven movements and beat rigid motion in 12/15. Driving
the measured corners does not exercise pickup or retention.
Keep ordinary worktop results separate until grip pressure,
cloth contact and material response have independent evidence.

### F36e · 2026-12-13 UTC

[Unassisted pickup and separation](../evidence/inset.md)
on an ordinary support passed 28/56 starts at known poses,
including 8/8 at center and 0/8 at the edge. Ten geometry
failures stay in the denominator. The aligned two-piece
starts are prepared. The free cloth, bare plane and guided
wrist do not cover arbitrary piles or whole-arm execution.

### F38f · 2026-12-13 UTC

[Assisted wash with a sampled drive](../evidence/valve.md).
The original free arm approach exceeded voltage in two of
eight per mode. Earlier departure gave 8/8 in M, 8/8 in E
and 8/8 in A, plus 8/8 at half step in M. Prepared disc
and guided station. Transfer, exposure and release only.
Cleaning, varied homes and handheld implements stay open.

### F35b · 2026-12-13 UTC

[Unassisted spread](../evidence/intrusion.md) with known
drops and guided hands. All 16 failed at least one gate.
One numerical stop. The final roller failed only the input
settle check. Preserve both drop conditions. The fixed
accumulator let the first four repeats reproduce all scores.
No claim for flat-to-folded execution on the same article.

### F38g · 2026-12-13 UTC

[Transport comparison](../evidence/wire.md) passed 88/88
known-state starts including four controls. The original
delayed comparison covers prepared stand motions for the
stick vacuum and Swiffer, and a prepared counter. Wrist
and jaw reads use separate slots. Keep the 14 selected
results for F38h. Physical encoder freshness, independent
motor mismatch and real voltage latency remain open.

### F38e · 2026-12-13 UTC

| Assisted task | M | E | A | Remaining boundary |
|---|---:|---:|---:|---|
| Stand stick and two Swiffer floors | 48/48 | 48/48 | 48/48 | User tools, stand-free starts, cleaning and wear |
| Counter | 8/8 | 8/8 | 8/8 | Soil, spills, loose objects and arbitrary implements |
| Load | 8/8 | 8/8 | 8/8 | 9.845 mm drift near limit |
| Unload | 8/8 | 8/8 | 7/8 | Stepped M6 exceeds 10 mm, still placed |
| Wash | 6/8 | 6/8 | 6/8 | Voltage cap, corrected separately in F38f |

[Shared hardware transfer](../evidence/transfer.md) includes
the earlier 36 matching controls once. Floors use longer
motions. Keep serial timing, physical build and held-out
ordinary home qualification separate.

### F36g, F36j and F36k · 2026-12-13 UTC

The [12 repeated lifts](../evidence/sites.md) add
material-location evidence to 11 passing and one missed
pickup. They are a subset of F36d. No change to its
convergence conclusion. The [stop and read clocks](../evidence/knee.md)
pass 27/36 native versus Warp comparisons on CPU for the
original spring. Under regulation gates the prior and
proposed springs pass 20/40 and 40/40 at 48 kHz. No task
score follows from that fixture. F36l and F38j cover the
shared hardware transfer. Keep unassisted folding and
wet-object handling open.

### F39a–b and F35b films · 2026-12-13 UTC

[Calculated spring package](../evidence/hub.md) passes 8/36
nominal layouts and two of those eight after tolerance
checks and static calibration with ±25 µm added uncertainty.
None can guarantee force at ±50 µm. Mounting and measurement
remain open. [Four continuous spreads](../video/contact.md)
reproduce the selected failures in F35b, with no change to
its zero of 16. These are unassisted surfaces under imposed
hand trajectories, outside full robot qualification.

### F39c–e · 2026-12-13 UTC

[Guide and mesh](../evidence/gear.md) pass 6/48 slide
screens and 0/36 initial joint clearance and play screens.
A finer certificate recovers one ideal tooth pair and
running clearance on one tighter pair with assumed
fabrication errors. None with those errors yet meets both
gates. These component checks do not qualify a chore.

### F35d and F35f · 2026-12-13 UTC

[First rejected edge motion](../evidence/edge.md) occurred
on vertex 195 in both time resolutions of the same
unassisted spread. The four repeats isolate a speed guard
within numerical simulation. No completion, hand recovery
or real fabric damage can be inferred.

### F38h–i · 2026-12-13 UTC

[Three-bus timing](../evidence/serial.md) passed 240/240
assisted development commands across all modes at 4 kHz,
then 79/80 M repeats at 8 kHz. Case 111 failed plate
retention. [Unload contacts](../evidence/creep.md)
give 43/45 on one reused setup with original timing,
including two large real displacements within simulation.
Qualification remains open at both steps. Sink cases
still require a fixed brush and rail insert. Timing
and wet material properties require measurements.

### F39f · unpowered article

| Requirement | Evidence | Outstanding |
|---|---|---|
| Same hand for tools, fabric and dishes | [36, 0 and 108 mm modeled apertures](../evidence/fit.md), two pad options | No build or powered rating, repeat collision loads and all chore regressions |
| No forced furniture changes | [CAD](../hardware/cad/README.md) uses two slides on the hand | Fixture-free laundry, sink and tool testing still required |
| Complete machine near $2,500 | [Revised price ledger](../hardware/hand-cost.md) from $2,693 with pooled delivery | Unpriced sensor relocation and $193 shortfall even on unverified guide stock |

F35g records two more rejected simulation repeats in
[the same edge spread](../evidence/region.md). Keep
the velocity limit and hold physical release qualification
for an independently checked contact law and measured drag.

### F36 and F39 · development checks at the grip

| Requirement | Evidence | Limitation |
|---|---|---|
| Lift one layer without a prepared point | [4, 7 and 10 of ten](../evidence/shoulder.md) across three settings | Five confirmed crossings on the original mesh. No robust lift claim |
| Apply a light force and a working grip | [48/48 Middle CUDA and 48/48 Early CPU](../evidence/seat.md) | Simulated fixture, 2.3 and 20 N |
| Fit the faster return | [2.70 mm travel stop and spaced references](../evidence/cell.md) | Four static loads pass. 172/610 intermediate requests outside band. Peak stop load exceeds 36 N |

### F38j–m · shared hand under identical commands

| Requirement | Evidence | Limitation |
|---|---|---|
| Return the assisted stick with timely release | [66/96 with Middle](../evidence/middle.md), [12/12 on the selected Early subset](../evidence/trigger.md) | Two seeds, stepped M6 in the subset. Test both pads and both motors |
| Load and unload wet dishes | [Three drift failures at 8 kHz](../evidence/middle.md), [three more in the timing test](../evidence/clock.md) | Assisted 220 mm disc. Redo wet support and entry |
| Swiffer, counter and sink regression | [128/128 Middle](../evidence/middle.md) across 4 and 8 kHz | Prepared starts and modeled pressure. No unassisted cleaning or soiling result |

### F26c and F36f · cloth evidence on unmodified surfaces

| Requirement | Evidence | Remaining gap |
|---|---|---|
| Free top-down acquisition | [12/20 single layer](../evidence/band.md) in F36f | No registered position passes the full neighborhood of starts |
| Separate the top piece | [15/20 double layer](../evidence/band.md) | Aligned flat layers. Five geometry failures. No pile claim |
| Compare simulated material against physical motion | [14/28 complete](../evidence/startup.md) on one prior public training motion | 14 velocity stops. Marker error around 14 mm. Local contact unvalidated |

### F39i–j · gripping loads

| Requirement | Evidence | Remaining gap |
|---|---|---|
| Measure pressure on tools and delicate dishes | [26/96 direct-force envelopes](../evidence/padsense.md) clear the static ramp alone | No bar passes size, capacity and environment gates |
| Limit loads locally on a blocked grip | [38/120 delay envelopes](../evidence/loadstop.csv) remain below task and operating ceilings | Prescribed motion and zero braking distance. Need mechanical load limitation and power-loss testing |
| Keep cost near target | [Four bars and electronics](../hardware/pad_sense.csv) would add $92.34 including estimated mounts | Reject this option. Retain the previous $193 gap |

[F38n and q](../evidence/release_grid.md) cover 192 assisted
returns and 24 release traces. All pass the operating criteria.
191/192 pass the F38n reserve and neither faster setting clears
all eight F38q gates. No gain in unassisted acquisition coverage.

| Additional check | Evidence | Remaining requirement |
|---|---|---|
| Transfer a powered grip to two hands | [Half fold, spread, stack](../evidence/twohands.md) on bare cloth | 0/4 powered half folds, 0/8 powered spreads, 4/4 powered center stacks, 2/4 powered edge stacks. Need grid, drive, housing and hardware transfer |
| Identify large initial loads in measured cotton | [18 CPU reconstructions](../evidence/marker_load.md) match all starting hashes | All nine fits concentrate load at a released observation. Test uncertainty before calibration |

[F36l](../evidence/midcloth.md) adds 28 free pickups with
new slide mass and serial timing. All twelve Middle grid
pairs disagree on some criterion. [F39k–l](../evidence/shaft_energy.md)
leave load limitation and holding after an interruption
open. No actuator, force monitor or overload device qualified.

[F39m](../evidence/follower.md) covers shoe retention in
each straight channel. Of 54 compatible shape pairs, four
survive ±15 µm error. Two-axis wedging and force onset
remain unqualified. Use the [passive strip](../hardware/cad/strip.md)
for a first physical fit check with no stored energy.

[F38o](../evidence/early.md) adds 192 non-stick motions
with Early, including 32 stationary-implement sink routes.
Keep these separate from handheld bimanual washing and
unseen-home tests. [F39n](../evidence/seats.md) finds no
continuous-load pass across 24 seat assumptions. The
stationary fit does not qualify a torque or force limit.

[F38p](../evidence/heelspan.md) retains 6/8 matched clock
pairs at the 10 mm projection. [F36u](../evidence/flatrule.md)
checks static integration with no motion. Two of 17 rules
clear all tested offsets. Repeat with dynamic cloth before
ranking nose widths or grip strength.

[F38r](../evidence/parkload.md) retains rail and heel assistance.
The 24 N upper hold clears 64 M, 64 E and 64 A repeats with
a 1.60 mm switch limit. [F38t](../video/switch.md) adds four
illustrative repeats. Neither counts as a new home or a measured
vacuum. Carry the switch dimensions as open uncertainties.

[F39o](../evidence/pinbench.md) separates moving contact
and opening from accurate force. All 416 make and break
contact. Fifteen fail regulation. [F39p](../evidence/pinbins.md)
compares ±5% coil selection against ±10% without assuming
a vendor tolerance. Passing at nominal geometry does not
qualify an assembly. Check pin orbit, take-up and rate on
the same coupon before integrated testing.

[F35c](../evidence/filletload.md) adds 21 true-contact
unassisted spreading attempts. Four pass, three stop on
high speed and three miss the drop gate. No tip and drop
pair passes both denser grids. These are locked drums and
rounded pads. Powered gathering remains a separate result.

[F39q](../evidence/pinmatch.md) clears 576 matched and 576
nominal-pin motions. The adverse geometry and gap have
45 misses. Exact matching requires independent error and
friction checks. The bench has no wrist, real cloth or plate.

[F38s](../evidence/nosearea.md) adds M transfers only.
The 64 mm end clears eight clock pairs on a prescribed
wet plate and guide. No sponge, live water or novel rack
credit. [F39t](../evidence/pinwindow.md) adds two-track
tolerances at one stop, one clock and one friction value.
Neither result advances unassisted garment qualification.

[F38u/w/x](../evidence/switches.md) covers one assisted stick
station and two pad shapes, including 64 completed synthetic
registration cases. Forty known-pose pairs are exact repeats.
Travel meets 1.60 mm in all 144 runs. The worst A case
leaves just 0.0333 mm. Keep 1.50 mm separate. No claim on
an upright, hose or the user's actual handle.
[F39u](../evidence/pinphase.md) fails one shifted 20 N stop.
Neither sensor timing nor regulation is qualified in hardware.

[F35e](../evidence/spreadwait.md) spreads one unmarked
free drop with locked cylinders in two guided grid tests.
The other drop exceeds slip on both. Three of eight runs
pass overall. No fold, stack or integrated-hand credit.
[F39v](../evidence/pinpair.md) adds two selected spring
pairings. [F39w](../evidence/end64.md) checks two passive
end solids with actual bracket relief. Counts and
model-based mass alone cannot qualify either for use.

[Free cotton](../evidence/footprint.md) recovers five numerical
starts under a 2 mm uncertainty assumption. Mean paired
accuracy misses the unchanged gate. Only 8.95% of point
samples on the finest mesh are within 3 mm. No new
qualification. [The paired drive](../evidence/pinport.md)
misses every light request on the hard slide in Warp,
and clears all 20 after the slot A slide intervention.
[Passive predictions](../evidence/tilt.md) distinguish
the models. Actual measurements are absent. Keep both.

[Common 64 mm tip](../evidence/common.md) clears 80/80 M,
56/56 E, 56/56 limited A assisted trials and 72/72 paired
drift checks. Both clock rates cover all modes on stick
returns and M elsewhere. All 39 additional switch cases
are below 1.50 mm. Keep assistance, limited object range
and ideal spring explicit. [Observed spring stops](../evidence/pingap.md)
reject the free gap at +5% secondary and the fitted seat
with a nominal primary in one late slot. No mechanism or
autonomy qualification.

[Guided flat picks](../evidence/earlycloth.md) from a
continuous table pass 8/8 alone and 8/8 over a second
piece through release and retreat with prescribed palm
motion. Sensor order agrees, mesh and pressure do not.
[Cartridge fit](../evidence/early_fit.md) clears nine
poses at the nominal revised stop. No interpretation as
a gripper load rating, free pile handling or folded stack.

[Finite coil intervals](../evidence/ratewindow.md) pass
576/576 dry stop motions per seat rule including 216
earlier trials per rule. This changes the selected
assemblies, with no physical rate data or tool retest.

[Measured motion](../evidence/residual.md) passes individual
training checks with large persistent offsets. Keep F26e's
paired miss. [Dense pressure](../evidence/densepick.md) gives
eight individual dense pickups and two repeats, with no
qualifying mesh pairs and two changes across source versions.
The four mesh comparisons use the same kernel. Fold quality
is evaluated separately.

[F36t](../evidence/midfold.md) adds an unassisted
center grasp, two-hand lift, placement and release
on a flat proxy. All 12 retain both edges of the
grip through transport. All 12 miss both placement
criteria. No stacking or garment credit.
[F38z](../evidence/loadprofile.md) adds 80 successful
assisted M dishwasher transfers in five mechanical
variants. They reuse the same 16 starts. Keep E and A
qualification open on the larger housing.

[F36r edge gather](../evidence/gatheredge.md) gives
six gross passes and no powered transfer through the
strict alignment and speed tests. All 21 start on the
uninterrupted table. The [F36s recording set](../evidence/stackmotor.md)
matches all three nominal decisions. This is one
preparation, two free sheets and a prescribed path.
Both sheet-to-sheet center distance and lower-sheet
motion are available. Continuous fold to stack is open.

[F41b.2–c](../evidence/opposed.md) adds a spatial check
and an analytical diagnostic for the drivetrain. Both
are independent of task performance. The proposed
readout lacks measured contrast, timing and load
calibration. [Budget](../hardware/readout.md) remains
above target before prototype instrumentation.

F36w supports retaining the 64 mm end in single-hand
simulation. All seven cloth mesh comparisons fail agreement.
Two initially registered free layers stay an assisted
initial condition for separation. F41d adds a digital
readout pattern test only. Independent tab drift, loss of
a channel and printed contrast remain open engineering risks.

F40a [rack, sleeve and V supports](../evidence/plateguard.md).
Both housing models across both returns give eight of
eight M unload pairs, three of eight E and three of
eight A. Loading passes all eight in each mode. All
are assisted. No credit for direct dishwasher pickup,
other racks or objects, unrestricted homes or a wash.

### Free-drop pickup and spread · F35h

[Two drops on the unbroken surface](../evidence/drumload.md)
with four locked cylinders and known wrist paths. M
passes 7/8, one of two starts across the complete matrix.
Early contact 0 N, continuous force through carry, all
released. One 12.100 mm lift shift against 12 mm.
E and A on the driven assembly, single-layer selection,
post-spread fold, stacking and tool transfer are open.
Three independent guided recordings are repeat evidence.

### Dry sheets and seam checks · F36x and F43a

[Two-hand tests](../evidence/widepair.md) on the
64 mm powered end at 10 mm pitch. Unassisted M passes
0/2 edge folds, 0/4 loose spreads, 4/4 stacks of
separate flat sheets and 0/4 center folds. No E or A
credit. [Matched CPU and CUDA forces](../evidence/stitchcuda.md)
pass all 768 prescribed conditions on each backend.
An unloaded seam calculation cannot count as acquisition,
separation, garment handling or a material measurement.

### F40e–m · transmission and contact motion

| Requirement | Development result | Remaining decision |
|---|---|---|
| Cover, guide and access | Nine poses, 2,080 pairs per pose, 0.20 mm inward gap, 0.35 mm to block | Passive [fit check](../hardware/fea/README.md) across travel |
| ≤0.10 mm at drive, positive modeled gap | Taper misses, inner buildup passes under both restraints | Resolve tension transfer, preload and strength |
| Motion at remote contact | Up to 2.539 mm at screened physical points at 36 N with screw restraints | Measure low-load slope and test plate transfer |
| Decay within 0.01 mm | 72/96 at 50 ms in generalized lengths, 64/96 over the shoe, all within 200 ms | Identify actual damping at the contact |

These [elastic screens](../evidence/elastic.md) and
[releases](../evidence/decay.md) do not add a completed
household task. Keep assisted and freestanding trials
separate. A readout at the slide cannot certify a grip.

### F43c · aligned two-panel lift

[Free table, 16 simulated starts](../evidence/cutlift.md).
Separate the two sewn cuts (one full local lift and
return out of eight) and two loose controls (four
upper-panel lifts with bottom rejection out of eight,
zero passes including tracking and speed). No full
extraction, finished garment fold, mixed pile, household
scale, physical seam or autonomous credit. F43d checks
the selected starts at 5 mm, higher pressure coverage,
shifted diagonals and changed seam response.

F40c/g · [Clearance](../evidence/covercheck.md) and [rolling](../evidence/outbound.md)
remain open. Assisted plate returns, lower rack and a single dishwasher
geometry. Five primary trim misses. All 24 shorter prefixes end before
the hand reaches the plate. No count toward general home qualification.

F45a,b · Both [flat seats](../evidence/seated.md) pass nominal
digital fit with unchanged grip faces and no new home fixtures.
An unpowered [inspection plan](../hardware/seat.md) precedes
fastener, mounting, moisture and dynamic closure. Neither plate
returns nor fabric transfers earn extra credit from equilibrium.

F40b · [Non-plate regression](../evidence/houseguard.md)
preserves all ordinary modeled task outcomes under mass and
enclosure changes. Four extra switch misses. One tool family,
the same counter and an assisted fixed sink implement do not
cover unseen homes. Preserve the separate future handheld wash
and direct dishwasher transfer qualification.

### G2a and G2b · common geometry and a common stowed state

[7,200 endpoint requests](../evidence/homescope.md) exercise
18 tasks in matched item and room families. These include only
geometric requests for the three textile tasks. The 230 mm
minimum lift cannot reach a flat sock on a level floor. There
are 762 rigid or fabric requests rescued by parking choice and
309 net additional endpoint opportunities with outboard columns.
The later [opening control](../evidence/configs/neutralpose.json)
gives 7 of 15 nominal successes in each of M and E. The upper
arm hits the mast on four horizontal approaches after removal
of the per-task starting pose. Preserve this failure in the
transfer study. Qualification remains open.

### G2c–f · Common deployment and floor control

| Request | Reference | Execution | Qualification gap |
|---|---|---|---|
| 15 nominal household tasks from one arm pose | 11/15 on both columns | 11/15 on both | Sponge work, spoon, bowl and plate |
| Varied rooms and objects | 24/60 original, 23/60 outboard | Open | Single development seed, 12 reference failures per robot |
| Empty hand at a flat sock | 7/7 selected approaches | 5/7 selected | Two positioning misses, no fabric contact, no physical result |

The [controlled comparison](../evidence/deployment.md) also retains
the failed return range and fixed arm controls. Use the outboard
candidate for the mixed benchmark, with an original-column control
and all rigid tasks repeated after the cable change.

### G4 and G5a–b · Shared robot in varied rooms

| Requirement | Observation | Still needed |
|---|---|---|
| Clutter, furniture and approach | Route choice gains eight of 60 requests at fixed hardware | Remove overhead strikes, new rooms and sensor input |
| Small article and shared hand | Two more spoons with R2, no losses in 60 paired requests | Test the stem and retain dish, tool and soft-object checks |
| Low-cost physical falsification | [Manual kit](../hardware/surface.md), $22.02 estimated | Authorization, stiffness check and object-level measurements |

These are [development pairs](../evidence/routes.md). Four cells per
task on the same seed cannot measure generalization.

### G5c–f · Purchase, carry and support force

| Action | Best current evidence on the R2 ends | Open |
|---|---|---|
| Pick flat spoon | Straight handle passes M and E at both physics steps and four varied M requests | Other sizes, flat forks, release on cluttered supports and physical traction |
| Reorient bowl | Nominal M and E pass with shallow grip and staged release | Changed rooms and proximity to limits |
| Reorient plate | Nominal M passes, E excluded by 15 ms over the 10 N screen | Acquisition load, wide guide and slope near the surface |

The [rim and handle report](../evidence/entry.md) separates the full
motion score from the load exclusion. Empty floor, shelf, table and
sink contacts cannot establish wet performance or physical safety.

## G6 demonstration gates

| Requirement | Observed on the current platform | Remaining qualification |
|---|---|---|
| Continuous operation | A opens, B removes a block, A turns a cup without reset at 4 and 8 kHz in both modes | Other layouts, object motion, recovery and carried tool changes |
| Same architecture across ordinary rigid actions | 14/15 nominal, 49/60 varied M and E with earlier load screen applied where instrumented | Holdouts, safe refusal, perception and time to recovery |
| Two-hand access and exchange | Rim placement under load screen, cooperative bin and handoff on 3 of 4 varied handoffs | Canister, handoff slip, bin reach margin down to 0.55 mm |
| Restricted workspaces | Two shelf refusals and a failed extraction in a changed rack | Shelf height, rear and vertical clearance, base heading, bidirectional transfer |
| Cleaning | Brush passes nominally and in three variations. Rigid sponge fails both modes | Implement return, force rate, surface damage, wet cleaning |
| Cloth discretization | 1 mm local edge and 2 mm stacked center, paired clock | Mobile reciprocal contact, measured load, true multilayer separation and fold |
| Across homes | [Paired actions](../evidence/twin.md) and [numerical comparison](../evidence/micro.md) are development data | Fresh draws independent of controller tuning, separate M, E and observation scores |

[G6f](../evidence/wipe.md) records 0/10 rigid, 10/10 assumed compliant
at each depth, 8/10 brush after the return check. All 40 agree at
both sampling rates. The material assumption controls the sponge
decision. Retain the unmodified benchmark until the [passive check](../hardware/dry-pad.md).

### G8 · Sensing on the outboard robot

| Requirement | Development evidence | Remaining test |
|---|---|---|
| Accessible view | [Right and center](../evidence/onboard.md) 75/75 from stow, left 69/75 | Moving arms, reverse asymmetry, wet or transparent surfaces |
| Estimate an unseen pose | [73/75](../evidence/poses.csv) estimates within limits given category. Two large jar-height errors | Occluded shelf tops, clutter, actual calibration |
| Execute from the estimate | [54/75](../evidence/sight.md) including 40/60 varied. M and E each 63/75 | Find missed walls, avoid wrist contact, identify incipient slip, recover from motion |
| Diagnose contact | Opening plus local strip flags caught all six target-contact misses in A. A sliding mug went undetected | Safe stop in time, retries, independent transfer test, grip force validation |

### G8d · Work beside furniture

[Depth side inference](../evidence/sides.md) increased A completion
to 60/75. It recovered all five earlier strikes. Seven gains, one lost
mug, two unseen near panels in spoon scenes, 11 total refusals. No
coverage of two-sided alcoves or the moving camera during a grasp.
In G8c–d the local grip check and vertical wrist correction read the
simulated sensors immediately. Compare extra sensor delay in G8e.
G9 adds a post-image disturbance and a single active reacquisition.

### G9 · Movement after the first observation

| Development scope | Measured | Open |
|---|---|---|
| Free block, spoon, cup, applied lateral pulse or still | [M 9/9 and E 9/9](../evidence/recovery.md), A one view 3/9, timed second 6/9, conditional retry 7/9 | Both disturbed cups exceeded support and jaw speed gates. Failed closures can bring pads into contact. |
| Second depth frame from parked chassis | [A 9/9 motion](../evidence/park_watch.md), 7/9 within the one-second processing allowance | Motion after parking, lost visibility, actual end-to-end latency and physical stop tests |

No assistance, category supplied, known nominal open counter, identical
initial observations across A. Keep the tested G7 architecture frozen
for measuring transfer. Do not pool the different experiments.

### G8e and prior studies · Timing, material and assistance

| Requirement | Result | Remaining qualification |
|---|---|---|
| Readout latency | [20 ms sensor delay](../evidence/readback.md) preserved all 225 decisions but changed every wrist-regulated final state. A bowl gained 5.467 N peak excess | Physical delay distribution, peak load at higher sampling, slip and independent contact stop |
| Appliance hand | [Assisted cycles](../evidence/earlier.md) passed 32/40 at 16 kHz. Eight of 40 survived all three-rate checks | Measured load, travel and cover clearance. Keep supports and guides in the assistance label |
| Laundry stages | [Three of eight active stacks](../evidence/earlier.md). Hover outcome separate. Two successful guided half folds | Same mobile robot from pickup to withdrawal on ordinary garments. Manual placement and guided fixtures remain separate |
| Floor tools | 56/56 marked 36 mm assisted returns at one switch offset | Actual unmarked implements, cord or hose, acquisition, full use and return without fixture |

### G7 · First transfer screen on the complete rigid machine

| Requirement | Observed on 1,500 paired requests | Outstanding |
|---|---|---|
| Generalize across rooms and items | [Delayed control](../evidence/unseen.md) completed 345, 336, 94 and 94 out of 375 each on familiar, item, room and joint shifts. Reference total 872, delayed 869 | Fresh homes and item families, unseen from this decision onward. The four strata are independent synthetic draws |
| Access shelves, sink, rack, furniture and worktops | In the two changed-room cells E completed 0/50 shelf, 1/50 basin and 5/50 rack extractions, 44/50 drawers and 40/50 cupboards | Alternate feasible base poses, housing clearance throughout motion, fitting cluttered boundaries and release |
| Coordinate hands and protect contact | Of 22 E collision events on nonnegative screened gaps, 19 involved handoff trials. Two credited cupboard trials recorded shorter touches. Five additional load exclusions in E | Include self-collisions, brief contact, swept payload, independent stops and validated peak forces |
| Manipulate cleaning tools | The unassisted rigid sponge completed 0/100. The palm brush completed 61/100 under the same mixture | Surface load and wipe coverage with measured wet commercial implements, acquisition, return and soil removal |

No G7 scene used autonomy, cloth, an assist or a retry. The score
cannot be combined with G8 perception or G9 recovery rates.

### G3b–d · Laundry on uninterrupted household surfaces

| Requirement | Moving robot, known state | Gap to qualification |
|---|---|---|
| Floor sock | [Coupled R2 and R8](../evidence/coupled.md) passed six mesh and exchange variants. Corrected coarse flex missed both | Real seams, tubular layers, pile yarn, wrinkles, actual floor friction, perception and varied placement |
| Table towel | Both arms, coupled 3/4. Refined R2 crossed from 12.30 mm drift to 11.34 under a 12 mm limit. Native singles failed | Robustness to measured force, compression, slip, weight, width, recovery, transfer and alignment |
| Mixed pile | Neither end separated the top sheet on either coupled mesh. Both 25 mm native pile attempts also failed. Lower displacement alone would conceal these misses | Settled height, intermediate folds, post-grip identity, self-contact, other layers and surface variation |
| Spreading, folding, release and stacking | Release is scored on every pickup. Earlier guided folds, stacking controls and fixture trials remain separate | A complete mobile sequence on ordinary laundry. G3e is registered and unrun |

Known target positions, estimated materials and planned overlaps make
these contact tests less difficult than work in a real home. They
cannot justify a production gripper.

### Checkpoint 01 · How to read qualification status

| Evidence | What remains required |
|---|---|
| [Matched G7 requests](../BENCHMARKS.md#published-scores-at-the-checkpoint) | Reproduce before comparing. New homes and objects must stay unseen until the next transfer test. Distinguish exact geometry, delayed execution and autonomous observation. |
| [Contact, timing and force controls](../BENCHMARKS.md#material-and-compute-controls) | Resolve differences against measurements before accepting hardware. Treat predicted and observed contacts separately. |
| [Current platform and price](../ENGINEERING_HANDOFF.md) | Demonstrate complete chores at acceptable delivered cost. Preserve generality, report assists, obtain separate authorization for physical work and meet independent protection requirements. |

These entries close a simulation checkpoint only. No requirement has
been waived by an illustrative success.
