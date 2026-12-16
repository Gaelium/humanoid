# Experiment registry

## Common rules · 2026-12-12 UTC, before data

Use SI units and fresh seeded resets. Freeze the controller and parameter
ranges before each held-out comparison. Match inputs across strategies.
Exploratory trials guide design only. After iteration take at least 100
fresh random seeds **per task** for initial evaluation. Stratify by assistance,
start, material and evaluation mode. Count any incomplete stage or intervention
as failure. No trimming of hard cases. Log interruptions, solver failures
and invalid fixtures separately and rerun interrupted seeds with a parent ID.
Never discard a failed run on retry. Publish denominators, Wilson 95% intervals,
worst cases and exclusions. Target 95% complete initially, then 99% with
bounded recovery. Neither applies to development sweeps.

M uses exact initial state and feasible references with finite drives and
contact. Validate unloaded motion and joint limits first. E uses the same
references under realistic sampling, noise, delays and disturbances.
A sees deployable observations only. Truth is for scoring. Re-run errors
with known state and feasible feedback before assigning perception or planning
causes. Default recovery budget is one retry, no extra human help, within
twice the nominal duration. Separate conflicts, saturation, slip and heat
from trajectory errors and numerical artifacts.

### F1 · floor tool, prepared start, development

First qualification is a partial stroke, tool between jaws and head on ground.
No claim about retrieval, trigger or parking. Compare one hand with fixed base,
two spaced hands with fixed base, and two with coordinated drive. Keep head
reference identical. Compare the Aha reconstruction with a higher-capacity
candidate. Smooth forward push crossing the transition, reverse, turn at least
10 degrees and return to the starting side. Score the **actual head**.
Run a low drag pilot, then 2, 5, 10, 15, 20, 30, 40 N at nominal geometry.
Repeat on a lighter, freer-swiveling Swiffer including wet pad drag. Vary grip
diameter, friction, articulation and mass in follow-ups. Stress upright and
trailing hose separately. High resistance is an input, measure realized load.

* Stay within 60 mm horizontal centerline error (roughly a quarter head width),
  finish within 40 mm, reach the far side, reverse at least 50 mm, turn at
  least 10 degrees and regain the starting side. Require ground contact for
  ≥98% of the scored interval. Maximum grip displacement 10 mm from settled
  grasp (20 mm reserve on each side of pad). A dropped tool always fails.
* Require wheel longitudinal slip travel ≤30 mm per stroke and conservative
  tip margin ≥30 mm to support boundary. Record out-of-range commands,
  contact with robot beyond fingers, snag exposure, joint peaks, wrist load
  and RMS/assumed continuous rating. Reject sustained duty ratio >1 and
  any hard joint violation. Report peak saturation separately. A cord-free
  scenario cannot establish cable safety.
* Record failures before redesign. Test half timestep and alternate contact
  parameters on paired cases. Treat threshold changes as new protocols.
  Plot every eligible force and strategy. Estimate usable range only from
  passing points, never interpolate through a failure.
* Before recording, plan a wide uninterrupted view showing seam and wheel
  motion, a close contact view and metric overlays. Retain the median path
  error among passing nominal cases and first failure by ascending force per
  featured strategy, plus matched counterexamples. A replay must reproduce
  the outcome and metrics. Preserve originals when recording live.

### F2 · opposing demands, development

Compare reconstructed Aha, strengthened independent SCARAs, independent
Cartesian booms and articulated gravity-loaded arms under identical target
poses, loads, approaches and clearances. Include bearing, wrist, lift,
base and grip limits. Start with a wet plate at a lower rack, full-depth
pressure scrub and a two-hand cloth fold. Do not select actuators or draw
production parts until the limiting motions are screened. Require a feasible
inverse solution, no joint overload, positive grip reserve, available speed,
collision clearance and task-specific accuracy at every waypoint. A
necessary-condition screen cannot qualify a contact task. Register detailed
scene criteria and holdout ranges before those runs.

### F1b · 2026-12-12, after first local pilots, before mechanical change

The 42 exploratory F1 cells failed the joint screen. At 2 N the coordinated
candidate lost 14.9 mm of palm-relative alignment despite continuous sampled
pad contact. The .5 ms step gave 14.8 mm. Hypothesis is common lateral jaw
translation, since two independent constant-force slides have low transverse
centering stiffness. Measure drift in the shaft frame, opposing finger
asymmetry and slip relative to the midpoint of the pad faces. Keep the original
10 mm palm criterion. Compare free slides with mechanically synchronized,
opposing rack motion with finite compliance on the *fingers only*. Repeat both
designs and all force/strategy cells. Also check zero commanded resistance,
the same 18 contact-sensitivity cells on each mechanism and a no-seam case.
Reproduce both outcomes before selection. Reject the mechanism if lateral
error persists or if it costs path completion. All are development trials.

Before the versioned F1 sweep, implement the dropped-grip rule conservatively
as loss of at least one pad for 50 ms continuously after settling. Shorter
interruptions remain visible in the partial-contact fraction and longest
loss. This can reject glancing grip separations before a drop. Preserve
earlier development attempts locally and rerun every comparison cell.

### F1c · 2026-12-12, after F1, before follow-up data

Use Twin, linked jaws, commanded base motion, the F1 gates and reference.
Apply a vertical target offset over the settling phase (0, 2, 5 mm down).
Compare 235, 340 and 420 mm between hands independently. Test 2, 10, 15,
20 N on the stick. Examine limits and grip relative to both palm and pads.
The preferred nominal setting must retain the low-load pass and pass the
largest contiguous tested range. Break ties by lower worst duty and then
smaller bias. Retain all cells and recheck time step and contact sensitivity
on the most promising configuration before recommending a bench test.

For Swiffer start with 2, 5, 10, 15, 20 and 25 N, the same three strategies
and nominal linked settings. Compare the stock free-swivel proxy with a
removable centering spring (increased passive yaw stiffness only, no locked
joint or control of head). Record added assistance, actuator duty and actual
yaw response. If the pad load law is time-step unstable, register a correction
before using it. Compare upright and hose at 2, 10, 20 and 40 N with the
same mechanism. Map diameter 18–46 mm, grip heights along the handle,
friction 0.35–0.9 and transition size next. Fail any unreachable reference,
even on successful object motion. Report each range with fixed conditions.

### F1d · 2026-12-12, after F1c exploratory sweeps

Spacing 420 mm at zero extra preload won the nominal stick comparison.
Check 0/2/5 mm bias under the F1 timestep and compliance variations, at
2/10/15 N. For the mop, near-invariant 179 mm path error coincided with the
step location. Test flat through 6 mm transitions, holding position and
mop geometry fixed. Compare a transient lift of 0, 4, 8 or 12 mm on the
approaching edge within 40 mm of the leading skid crossing. Keep the original
98% head contact criterion and reject drops. Compare stock swivel and spring
as before. Sweep 2/10/25 N with 0.5 and 1 ms steps at the boundary. If a
sharp threshold is outside the envelope, test a separate assisted ramp with
the same task gates. Distinguish reaching a target from pad pressure.

### F1e · 2026-12-12, before ramp and speed follow-up

Sharp-step relief led either to jamming or to contact loss. A dry flat test
with the more rigid swivel reached the target but had intermittent contact.
Compare passive 40 mm edge bevel versus a square step and flat floor. Use
a 2 or 5 mm bias with 420 mm grip spread and the same 2/10/25 N mop load
scales. Count a bevel as environmental assistance. Track any residual
loss of normal pressure. Apply the same ramp ablation to the stick if needed.
Compare slower movement at 1.5× duration on the stick, maintaining the same
ground contact and effort requirements. Test stick and mop at half step.
Keep the head passive. No attachment or surface modification has been
demonstrated on an actual tool.

### F1f · 2026-12-12, steering, geometry, force and variations

The slower 10.05 s stick stroke passed all 18 sensitivity cells at each of
2 and 5 mm bias. Try 2 mm down first to reduce normal load. At 420 mm
spacing, screen 18/23/32/38/46 mm shafts, 850/970/1020 mm upper stations,
0.35/0.60/0.90 friction, 2/10/15 N on a 4 mm edge. Keep requested force
fixed, reporting failures by geometry, friction and load. Cases with
out-of-range reset geometry are design failures. Keep estimated input bounds
separate from compatibility. The effective upper station must leave 52 mm
of pad length to the pole end.

For unassisted steering, bias shaft yaw by 0, 0.4, 0.7 or 0.9 rad toward
the turn on an easy mop stroke (flat or beveled, 2/10 N and 5 mm down).
Use the extra duration and a smooth lead-in/out. Keep head reference,
turn, ground and stability requirements, plus reject speed or joint overflow
and final heading error above 10 degrees. No spring. For either device
report pressure proxy and worst impacts. A briefly crossed yaw threshold
without a controlled final orientation is inadequate.

### F1g · 2026-12-12, before mirrored hand allocation

The positive yaw lead drove the upper left arm across the body and beyond
reach. Change assignment alone (right hand higher, left hand lower), then
try smaller shoulder offsets by moving the base centerline laterally in the
initial pose only if necessary. Score the same flat and 4 mm beveled cases
and keep strict angle/speed criteria. No model changes to the passive joint.

### F1h · 2026-12-12, before compensating base motion

Mirroring worked on flat floor at 0.7 rad yaw lead but left under 9 mm
reach reserve. Add 80 or 140 mm of base advance proportional to the smooth
lead profile. Compare 0.70, 0.85 and 1.0 rad leads at 2/10 N on flat and
beveled floor. Select by number of strict passes, breaking ties by reach
reserve and then smaller motion. Trigger further investigation for
self-contact, reversal errors or non-robust behavior.

### F1i · 2026-12-12, qualifying the steering strategy

The 1 rad lead with 140 mm advance had four exploratory passes, but beveled
trials reached the estimated swivel end stop (1.2 rad). Treat any approach
within 3 degrees of that limit as a qualification failure. Require motion
within the modeled speed limits as well as commanded rates. Sweep 0.80, 0.85,
0.90 and 1 rad lead with 160 mm advance at 2, 5 and 10 N, nominal and half
step on flat and beveled surfaces. Separate the optional spring. Report
the original F1h outcome as a development gate only. Remove the duplicate
flat-plus-zero-height-ramp case in the published bevel grid, keeping the
physically distinct cases. The zero-height cases have the same two floor
drag zones with no geometric step.

## F2a · paired architecture screen, 2026-12-12 before computation

One row per architecture × task × load case. Compare the 315 mm baseline,
Twin (365 mm links, improved transmissions), independent Cartesian X/Y/Z booms,
and elevated 3R arms with two links of 445 mm, all with a common 120 mm
three-axis wrist and matched gripper interfaces. Aha has its own published
envelope and estimated drives. Hold base placement and hand, scene and
tool waypoints fixed across contenders. Give every design the same ideal
load sharing in two-hand tool poses. This is an analytical necessary-condition
screen. No contact success can be established here.

* Sample 25 points per rest-to-rest segment. Include 10 and 15 N tool pushes,
  2 and 10 N mop drags, lower-rack transfer in both directions, door/rack
  pulls, sink rim clearance and scrubbing at full depth, and simultaneous
  opposed towel grasps through a half fold and retreat. Evaluate nominal
  and stress sizes, masses, friction and effort derating. Record any pose
  or orientation violation, minimum workspace reserve, peak and RMS joint
  utilization, bearing root moment, positive traction and grip reserve and
  required speed, plus worst loaded directional play and deflection.
* For placement allow 8 mm residual error from a 30 mm rack opening,
  10 mm rim and 2 mm registration reserve. Allow 15 mm elsewhere (under
  one third of the 52 mm half-pad), 20 mm for cleaning. Include angular
  play projected to the hand, finite stiffness and gravity. Separate
  predictable compliance correctable with known loads from uncompensated
  error. Assume at most 80% correction of elastic deflection, never reduce
  lost motion by this factor. Repeat with uncertain stiffness and friction.
* Reject any required axis beyond travel or speed, root moment above its
  assumed rating, drive over peak or RMS duty, grip safety factor below 1.3,
  residual error above clearance, or statically unsafe base. Include tool
  and arm masses. Compare under the same notional parts budget before
  pricing a real design. Select by required tasks covered, then stress
  margin, then build cost and complexity. If all fail, identify a common
  fixture or trajectory revision and retest without deleting the initial
  rows. Present a coverage matrix with each binding reason.

### F2b · 2026-12-12, after first local analytical screen

With direct poses the booms came up 46–67 mm short laterally on floor
tools. Twin exceeded static duty on the elbow at sustained drag. The stress
counter was out of reach, and the stress sink grip was marginal. Test all
four architectures under a revised common package of a 60 mm extended pad,
form-support under the wet rim (12 N assumed shear contribution), and equal
sharing of rack/door loads at two stations 240 mm apart. Keep force, payload
and full path length. Also score an intermediate fixture-only package to
isolate structural changes. In the structural revision give the boom 345 mm
travel per side of its mast and the two horizontal joints of Twin an 8.1 N m
duty budget, subject to actual motor sizing. Keep the reference Aha unchanged.
Flag if a candidate benefits only by introducing a hard-to-build slide.
These alternatives are design targets with common assumed wrist limits.
Before declaring a design buildable, apply real mass, power, footprint and
component constraints to the leading candidate and recheck contact.

### F2c · 2026-12-12, common retiming and packaging

The widened boom missed only the stress counter speed by about 6% among
non-floor tasks. Retime every F2b structural path by 1.25× for all four
machines, with no relief of sustained static loads. Examine stowed geometry
against a 760 mm assumed doorway, reserving 50 mm on each side for registration
and guards. Compare a conventional fixed transverse rail covering ±345 mm
with a 60 mm bearing block to the folding links. A nested or shared moving
cross stage would be a new machine. Retain that as a cost risk. Select a
provisional architecture for contact tests using pass counts, packaging,
bearing margins and availability. Keep ratings explicit and verify against
a component-constrained revision later.

## F2d · component-constrained design, 2026-12-12

Compare four integrated DM4340P drives with four belt-reduced 23HE30-2804S
steppers on the same two-lift architecture. Include mass of the steppers,
output bearings, independent 1.8 kg counterweights, common low-cost wrists,
slower lifts and smaller loaded wheel torque. Allow twice the F2a duration
for all tasks. Hold geometry and task loads equal. Use the original nominal
and adverse load, accuracy and derating criteria. Evaluate 18 paths on each
option and actual F1 reference commands under both variants, including the
15 N point, the 4 mm mop jam and steering without contact at the swivel
stop. Report any wrist/drive saturation, over-speed or contact loss. The
existing high-drag gate stays active. Pick the less costly set if repeatability
and essential nominal task coverage are equivalent. The two-stepper travel
and shaft-power assumptions need a loaded dynamometer before parts release.

For directional repeatability run 20 alternating horizontal approaches on each
variant with 0.5 kg at the hand, the assembled arm on its driven base and a
±6 N transverse disturbance, followed by a static hold. Include homing
offset, tracking, elastic shift, 2% band settling with 1 mm noise floor,
post-settle drift, slew, RMS duty and reversal spread. Repeat without load
to distinguish sag. Require <8 mm worst final position error at rack depth,
<4 mm directional separation, <0.5 s settling and <1 mm drift over the last
0.3 s. These are modeled, deterministic drive tests. Bench measure backlash
and thermal behavior before relying on them.

### F3a · 2026-12-12, loaded spread follow-up

The first 20-approach condition stayed below 1 mm unloaded. With ±6 N and
0.5 kg, both drives failed the 4 mm spread limit even with a known 85% wrench
feedforward term. Separate a load-independent centering loop from that ideal
feedforward. In E use a modeled 30 Hz relative wrist marker to rack measurement
with one frame latency, 0.5 mm quantization and 0.35 mm per-axis Gaussian noise,
or a stress observation with 10% dropout, 2 frames and 0.7 mm noise. Permit
bounded correction only after motion, command no more than 18 mm per axis and
reuse the same gates. Run 20 reversals per condition. Include home scatter
and repeatability over fresh resets. This is a sensor model, not camera validation.

For wrist duty on the belt variant vary hand order and tempo (1.5, 2, 2.5×)
at 15 N with the same 850 and 430 mm stations. Repeat at 10 and 20 N.
Keep hard contact, clearance, duty and speed gates. Do not infer that RMS
converges to zero with slow motion.

### F3b · 2026-12-12, after direct-correction instability

F3a yielded 1/8 fully passing cases. The centering command arrived in
30 Hz steps, causing requested speed spikes and late drift. Retain F3a.
Test a timestamped estimate of the load error, 60 mm/s per-axis correction
slew, and a freeze after 0.36 s of the 0.9 s hold. Start observing 0.2 s
before the approach ends. Keep identical actuator and measurement assumptions.
Primary comparison is no external wrench knowledge. If it passes development,
evaluate 100 fresh seeded 20-approach resets on the selected drive, alternating
nominal and stress observation. A pass only describes this marker model.

## F4a · 2026-12-12, before free dish data

R1 belt plant. One free, vertically staged disc starts on a source support.
Test load and unload in separate resets from tray to open lower rack and
back. Floor at 0, kitchen tray at 0.90 m, rack shelf at 0.31 m. Four tines
at each location leave a 30 mm nominal slot. Close by contact, lift clear,
traverse, descend, release into the other support and retreat. No weld,
guide joint, coupling or state assignment to the dish after reset. Start
with a 220 mm 250 g polymer test piece. Then vary diameter 180–270 mm,
thickness 8–15 mm, mass to 0.9 kg, and contact friction from 0.15 to 0.65.
Compare dry and wet proxies and open starts. Test the door and rack actions
separately before sequencing them. No fragile physical items.

Require actual center lift ≥130 mm, transport clear of supports, final
center error ≤15 mm along the tines and ≤8 mm across, height within 6 mm
of support and tilt ≤6 degrees. No loss of both opposing contacts for 50 ms
during carry, grip drift ≤10 mm, or impact on placement above 0.12 m/s.
Require separation by ≥80 mm and no residual finger contact after release,
no sustained unintended collision, no joint or torque duty violation,
≥30 mm filtered base margin and ≤30 mm longitudinal wheel slip. Reject
out-of-workspace or overspeed commands. Count pregrasp failures. Record
independent phases. Angle and edge gates are geometric proxies. Inspect
slot interference and approach feasibility before tuning grasp force.
Plan a side view including both elevations and a close-up of one rim,
and show release and retreat at true speed.

### F4b · 2026-12-12, rim collision after first development runs

Initial palm contact appeared 460–525 ms into approach. Move the TCP from
31 mm below to 19 mm above the top edge, using the lower 33 mm of each pad.
Run this change alone, retaining the 900 mm starting tray. Then use an
850 mm work surface to regain lift clearance on larger plates, and isolate
rolling with two closer but nonbinding stops. Count over-travel on either
side even if the plate ends up in the slot. Measure inbound speed on the
last step before support contact for impact screening. Keep the 130 mm
lift and 80 mm retreat gates. Repeat all friction/mass conditions.

### F4c · 2026-12-12, modeling sensitivity

The nominal cylinder against flat pads exhibited high-frequency angular
velocities and millimeters of continuing motion while stationary, sometimes
ejecting the plate. Treat these failures as unresolved with a suspected
numerical component. Compare cylinder and a 48-sided convex hull of the
same nominal disc, with and without MuJoCo's [multiple-contact collision
detection](https://mujoco.readthedocs.io/en/3.3.7/XMLreference.html#option-flag-multiccd).
Hold friction, force and mass fixed, test 0.5/1 ms and 0.25/0.60 kg at 0.30
friction both ways. Track penetration indirectly via finger gap, worst angular
speed and positional drift. Prefer physically distributed contact if stable,
retain negative rows. No change to outcome gates. All tests use the lower
tray. No attachment constraints on dishes.

### F4d · 2026-12-12, distributed contact and wet grip envelope

Both shapes passed all eight F4c cells with multi-contact enabled and none
with it disabled. Use the true cylindrical proxy with multi-contact enabled,
a 19 mm positive lip target, and an 850 mm transfer station. Repeat all
18 mass/friction cases, add four plate sizes including 180 mm, stress the
directional mismatch with ±3 mm across-slot placement. Repeat the lowest
friction at half step. Score before adding any fixture. A pass does not
demonstrate a curved ceramic rim. Check roll and contact chatter and flag
large gap collapse separately. Register fresh held-out ranges afterward.

### F4e · 2026-12-12, separate contact pass from handling reserve

Before freezing the formal reruns, check ≥130 mm lift **before** the lateral
leg, a contact-free crossing between supports, and continued seating with
both fingers clear during the last 250 ms. Count a missing pad for 50 ms
as grip loss. Report the minimum vertical center rise in the last 100 ms
of the lift. Check inward finger reaction during transit. Report passes
separately from cases with ≥1.30 static grip reserve under the assumed
coefficient, force limit and mass, even if the motion succeeds. A 30%
reserve allows 0.1 g acceleration and roughly 15% force loss, rounded up.
Probe 0.08/0.12 friction, 26/36 N pad force, and 0.60/0.90 kg as an
overload set. Repeat the wet grid with a fixed stop sized for 270 mm
diameter. Compare residual roll and success to individually set stops.
Report the first collision pair even on a transient touch. Score all
formal F4a–e grids under the same tightened motion gates. Single-contact
cases remain simulation sensitivity tests. No liquid model or guarantee
against chipping. Show the median drift load and a matched contact failure.

### R1.1 packaging correction · 2026-12-12

A static review found 23 mm overlap between the R1 mast and its simplified
counterweight. Parent collision filtering hid this. Move each weight axis
43 mm aft, to x = −130 mm, leaving 20 mm nominal space to the mast.
Preserve R1 results as historical. Use this geometry for all formal F4
reruns. The single-arm screen still lumps the idle chain into the base.
Require both arms and a packaging regression before release.

## F5a · 2026-12-12, countertop contact before tuning

R1.1, 900 mm nominal counter, 610 mm deep by 320 mm marked scrub zone,
one active arm. Start open over a free 220 g counter-only implement with
a raised grip, acquire it, traverse four alternating depth strokes and
three lateral links, release onto the same marked station and retreat.
Compare predicted compression at 10 N versus height trim from a sampled
wrist-normal sensor. Include ±3 mm surface error, friction 0.25/0.6,
and a separate 660 mm depth stress. Start with a compliant cleaning face
of nine independently spring-backed tiles. The wrist signal uses known
tool tare, gravity and measured load only. Score actual contact separately.
The cup is a free body near one long edge. Record position and tilt and a
freeboard proxy. Later test an obstructed route and faults. Keep all rows.

Count grid centers at 5 mm intervals under a touching tile carrying ≥0.2 N
with total 7–13 N and ≥20 mm accumulated sliding travel. Require ≥90% of
the scrub zone, ≥80% of the outer 20 mm, and ≥65% in each 30 mm corner.
Report travel, force percentiles, error and coverage maps. During the
traverse require ≥90% within the force band, no loss below 2 N for 100 ms
and no 25 ms mean above 20 N. No object motion over 3 mm, tilt over 4°
or contact, no inferred spill, no grip loss for 50 ms or >10 mm drift,
no collision, speed, duty, approach or hard-limit violations. Keep base
gates from F4. Final pad on surface within 20 mm, released, hand ≥75 mm
above grip. Score every pickup. No exclusions for setup errors. This
estimates mechanical scrubbing, with neither liquid nor soil simulated.
Show an elevated wide shot and a low inset on the working edge. Preserve a
failure, a typical pass and a map from every eligible run in the comparison.

### F5b · 2026-12-12, adverse contact and an obstructed route

All six initial feedback motions passed. Test depth 660 mm at ±6 mm bench
errors, 220/480 N/m per shoe versus nominal 350, ±0.4 N sensor zero,
0.25/0.60 friction and two 0.5/1 ms steps. Compare fixed and adaptive
height at 610 mm against a cup moved from outside the work area to
(0.600, 0.328) m. Also compare a route around the cup that reserves a
120 mm lateral clearance for the hand center. Count the whole zone, and
separately subtract only a 50 mm radius around the cup center to compute
accessible area. Keep gates including the whole-zone 90% criterion.
A spill check uses a 15 mm assumed freeboard, static level surface and
recorded cup tilt. Record any touch or displacement even during retreat.
No motion of the vessel is commanded. Compare the measured coverage and
force band before changing pad geometry. Retain initial settings on the
unobstructed trial. A safe abort remains a failure.

### F4 and F5 scoring correction · 2026-12-12

Inspection at t = 4.5 s identified a contact-index error. A filtered pair
list omitted three wheel contacts and then indexed the raw force array.
Withdraw the F4 reaction column at 9f3b259 and all initial F5 development
pressure counts. The force check for the controller comes from a separate
wrist sensor. Fix the monitor to retain every contact, still permitting
wheel contact with the floor. Gate on index-by-index correspondence in a
unit test. Freeze all nine F4 grids again with a v2 suffix. Assert unchanged
assets, events and all metrics other than finger reaction. Recompute F5a–b
from scratch before optimizing any controller. Preserve the original rows,
recordings and hashes. Neither pressure estimate is physical validation.

### F5c · 2026-12-12, forearm clearance

Straight strokes hit the cup with the palm. The first detour cleared the
pad but caught the forearm. Test 150, 165 and 185 mm grip-center height
against the original 93 mm, moving the same 95 g handle mass and
extending its shell down to the plate. Keep the spring array, offset,
0.25/0.60 drag and applied pressure target. Compare both paths in every
case, even when collision is likely. Score all gates, including wrist
duty and full-area coverage, and record first impact time. Favor the
shortest height with ≥10 mm nominal forearm clearance and no contact.
Re-evaluate compliance extremes and both timesteps after this screen.

### F5d · 2026-12-12, 165 mm grip stress

The initial 150 mm grip provided only 6–8 mm nearest arm clearance. Use
165 mm, measured in the pilot at ≥20 mm on the detour. Repeat all 32 F5b
stress cases with just this change. Also run the same 32 with the internal
cup at the registered location and the detour. Preserve any reduction in
whole-zone coverage even if the route avoids every contact. Select the
lower median pressure-band example among passed nominal wrist-trim runs,
its fixed-height counterpart, and matched high-drag detours before and
after the height change. Preserve full originals at 1×.

## F6a · 2026-12-12, first two-point towel fold

Test whether both costed hands can physically acquire a flat cloth and
release it across a complete fold. No pin to fingers, scripted vertex
motion, fixed cloth edge or rigid replacement. Begin with a planar,
initially flat 480 × 360 mm towel, mass 200 g, rounded contact radius
5 mm. Use [MuJoCo 3.3.7 flex](https://mujoco.readthedocs.io/en/3.3.7/XMLreference.html#body-flexcomp)
with self-contact, bending and approximate edge-length preservation. A
slotted folding board provides lower-finger access. Document assistance.
Start outside the near edge, advance open hands into two slots, close,
lift, move over the midpoint, open, then withdraw and let the cloth
settle. Compare a solid table. Vary squeeze, friction, mesh and step.
Start with a 9 × 7 grid, 60 mm pitch. This is an exploratory proxy for a
single towel fold. Additional folds, stacking and harder states follow
separately. Never score an unstable mesh as a mechanical failure.

Require cloth contact on both pads per hand before lifting, retention
until release (no loss ≥100 ms), each gripped region rising ≥130 mm,
no hand contact at the end, and ≥80 mm retreat above the work. Fold error
compares each moved vertex to its mirror across the original centerline,
paired to the actual resting far half. Require ≤45 mm median planar error,
≤80 mm 90th percentile, ≤45 mm far-half median displacement, ≥85% of
moved vertices on the intended side, and ≥95% of the full mesh on the
board within 60 mm of its surface. Require 95th-percentile residual speed
≤50 mm/s and no part below the board by >40 mm at the end. Record transient
strain. Flag >25% extension or compression on any cloth edge as unresolved
numerics/stretch. Keep reach, speed, duty, chassis and collision gates.
Count every physical reset including sagging and partial grasps. Plot
actual final configurations and use a high camera plus a pinch inset.

### F5e · 2026-12-12, remove the remaining cup touch

F5d had a cup touch around t = 31 s even with >20 mm arm clearance.
The first pad detour left 7 mm nominal at the negative-x side. Increase
center clearance to 130 mm (21 mm nominal working-face gap), symmetric
around the cup. With the taller grip also reduce the positive-x gap to
the same value. Sweep 104 mm below the cup center to recover area.
Compare a single change in left clearance with the revised detour, and
then extend depth endpoints 10 mm for corner travel. Repeat all F5d
conditions. Record minimum clearance and the touching geom. Retain
90/80/65% criteria for comparison. Verify against 610 mm nominal depth
after selecting the route. Target at least 95% whole-zone coverage
on the revised path and retain failures if the gate is missed.

### F6b · 2026-12-12, pitch the hands under the folded edge

The slotted approach held the cloth but the palms caught it at 4.45 s
and it bunched up on release. Start by rotating from zero to 1.20 rad
pitch, with a lower 48 mm release and an intermediate lift of 205 mm
instead of 250 mm. Compare this as a revised reference, keeping 3 and
7 N per finger. Compare angles and backing clearance next if necessary.
Retain strain, self contact, release and stationarity gates. Use the
MuJoCo Newton result as primary. Compare against conjugate gradient at
12 and 35 iterations on identical contacts, and a smaller free grid
for development. No inference from solver speed to cloth performance.
Record wall time, steps, maximum solver iterations, sudden folding of
neighboring mesh cells and edge error. Compare to the baseline 1 ms
physics and verify the selected motion at a smaller step. Preserve every
final grid for a figure. Do not accept success based only on final pose.

## F7a · 2026-12-12, local protective-stop logic

Supervisor-in-the-loop only, no hardware. Test an independent local 1 kHz
state machine receiving timestamped 50 Hz packets. Compare continuous
enable to a latched stop on the same message stream in the test harness.
A direct-continue comparator is analytical only. Use a 60 ms freshness
deadline, reject reordered packets, impossible future times, expired
epochs and malformed requests. Require a separate local reset edge with
safe feedback followed by a distinct arm edge and fresh zero-speed
command after a fault. Assert no automatic restart, no positive motion
request on reset, no acceptance of invalid traffic and drive inhibit
within one tick of any hard fault. For stale streams require zero target
immediately at expiry and bounded deceleration with drive inhibit within
80 ms of expiry, including reconnect. Exercise clock wrap, E-stop, lift
and bumper limits, overforce, loss of feedback, stalled scheduler, 2/10/40%
iid loss, burst loss, delay and laptop disconnection with at least 100
new seeds. Verify explicit stale, out-of-order and reboot tests. Scope
the benchmark to command gating. Record worst time and distance at 0.18
m/s lift and 0.30 m/s base, excluding physical response. No claim about
stopping performance of hardware from these timing tests. Test a free
base under loss of torque separately. Plan a timeline diagram.

### F6c · 2026-12-12, cloth throughput and support diagnostics

The CG trials encountered instability under contact. The 7 × 5 Newton
mesh still exhibited a palm catch, a board-height violation and apparent
wheel unloading during descent. Compare a finite-stretch fabric at 75 or
210 kPa effective modulus to the edge-equality fabric and test a 2.5 ms
coarse step with matched contact times of at least 6 ms. Timestep,
iterations and material are bundled in the latter speed screen, so
avoid causal attribution. Use 5 N. Record a compact 20 Hz pose trace for
a relevant failure to determine where the pressure and motion metrics
diverge. Follow with a changed grasp before selecting release posture.

### F6d · 2026-12-12, shallower pickup

The traced edge stayed caught at the end of the 48 mm descent, with
the center rising and migrating toward the far side. Move the grip from
18 mm past the edge to 14 mm outside it. The 29 mm pad half-length still
reaches 15 mm onto the cloth. Test an earlier 80 mm descent after crossing
the midpoint, 82 mm release, a nominal 1.10 rad pitch, and low or high
grip force. Run the 7 × 5, 2.5 ms grid as a speed screen only. Include
original insertion and the original descent as controls. Retain complete
fold gates, then check any success at 1 ms with 9 × 7 and smaller steps.

### F6e · 2026-12-12, isolate near-fold behavior

A sudden support shift and high extension under some fabric models
coincided with the moving edge doubling back on itself. Isolate the
effect of the bending term on the coarse equal-length grid. Compare
the same motion with zero bend moment, 1/100 and 1/10 of the original
modulus and the registered modulus. Keep full triangle self contact,
towel mass, table friction, 7 N grip, 82 mm release and compare two
insertion depths. Check edge strain, grip contact, support and far-half
shift. A limp mesh is a lower bound, not qualification for towels.
Record wheel loads throughout. If folding is still poor, add a physical
creasing bar to stabilize the midpoint and recheck release.

### F7b · 2026-12-12, availability with unchanged expiry

The compiled gate passed all 1,300 F7a checks. Under 10% random loss
and up to 10 ms delay only 47/100 streams remained active for 1.8 s.
Keep the 60 ms freshness deadline, 80 ms local stop ramp, interlocks and
fault tests. Compare 50/100/200 Hz fresh packets with 2, 10 and 40%
loss, plus up to 45 ms delay at 2%. Each packet holds a current finite
trajectory point validated by the sender, never a restamped old packet.
Match the packet loss generator by physical clock slot per seed. Compare
100 fresh 1.8 s streams per rate and condition. Then repeat the selected
rate over 40 s, with fresh seeds. Count service interruptions separately
from gate violations. Shipping target ≥99/100 unbroken at 10% independent
loss over 40 s with 10 ms delay. A link fault still requires manual reset.

## F7c · 2026-12-12, base and lift power loss

Use both loaded R1.1 chains and the free chassis. First test a 0.30 m/s
cruise on level ground before torque loss. Differentiate a software
disconnect with up to 60 ms stale motion and 80 ms deceleration from
hard supply removal. Compare no wheel holding brake to 1.1 and 2.2 N m
per wheel of passive friction after 30/70 ms. Vary tire friction 0.3/0.68.
Keep a separate test with brake failure on one wheel. Compare stopped
distance, drift, slip, lift fall, joint travel and tip reserve. Exercise
a descent with lift brake 0/60/120 N equivalent and delayed engagement.
Use ≤100 mm base travel and ≤15 mm lift drop as design screens, also
≤30 mm differential slip and ≥30 mm tip reserve, rest under 5 mm/s
by 2 s and heading change ≤5 degrees. Record rebound and skid. These
internal targets are not safety separation distances. No powered test.

### F6f · 2026-12-12, passive crease bar and hand pitch

Even the limp equal-edge mesh caught during the turn. Test a 12 mm
diameter, freely vertically sliding gravity bar (500 g along y, x = 560 mm)
on top of the midpoint. This is an assisted prepared start. No pinned
vertices, undercut or attachment to the garment. Compare with an empty
board under the same taller approach, release height and three pitch
angles. Evaluate release at x = 745 mm for the nearly vertical grasp.
A trapped bar requires extraction before a product-level pass. Keep a
force trace for fingertip, flex self-contact and the board. Try to remove
the bar introduction if the motion alone fixes the problem.

### F6g · 2026-12-12, retime the unassisted fold

The 1.62 rad pitch, 104 mm release, 2 mm inset at 4.5 N placed the two
halves within 4 mm but exceeded the reference speed cap by 1.04%.
No bar needed in that coarse case. Change duration alone by ×1.08
and repeat on 7 × 5 at 2.5/1 ms and 9 × 7 at 2.5/1 ms. Test 11 × 9
and 0.5 ms if the alignment transfers. Consider a pitch change, tighter
endpoint tolerance and release timing if the result is resolution
sensitive. There is no reliability claim from this tuning case.

### F7d · 2026-12-12, brake and free joint diagnosis

All 56 initial power-loss trials failed. Unpowered coast exceeded 440 mm,
a stronger symmetric wheel brake reduced travel to 54 mm, but the lifts
still crept at about 8 mm/s and at least one joint hit a stop. Keep
the original outcomes. Compare the default MuJoCo friction-loss
regularization with a firmer contact model for the same friction limit.
Report the joint excursions individually. Then test 0.8/1.5 N m passive
holding at the wrist on shutdown as a separate hardware hypothesis.
Record engagement delay and the maximum pitch excursion, in addition to
F7c criteria. Flag a >15 degree free swing even short of a hard stop.
Do not infer physical holding performance from a solver setting.

### F7e · 2026-12-12, retained load and brake force range

Apply a constant downward proof load equivalent to 0.60 and 0.90 kg at
each TCP. This is a suspended-load force test only. Test release torque
0.8/1.5/2.2/3.0 N m on both pitch axes, a 120 N carriage brake and
2.2 N m on each wheel at 30 ms during descent. Repeat with 70 ms
engagement and compare 0.08/0.18/0.30 m/s on level ground, no wheel
brake versus 2.2 and 9.52 N m and low/high tire friction. A 9.52 N m
holding scenario corresponds to 2.8 N m × 4 × 0.85, not a claim of
dynamic torque. Include a single-wheel fault. Retain the 15 degree
swing gate. Model the gravity load as external force only, with no
kinematic attachment or inertia. Test actual grip loss separately.

F7e entry check clarification before formal runs. A held lift at
commanded zero speed sometimes had a tiny positive velocity. Require
90% actual entry speed only for commanded nonzero axes. Preserve all
other stopping criteria. Add a crossed 30/45 ms verification at
0.18 m/s driving, 0.12 m/s lowering, both soft and hard loss with 600 g
per TCP. Compare wheel brake scenarios and include the 2.2 N m
pitch hold. Use this to set provisional limits pending bench tests.

### F6h · 2026-12-12, lay down a standing edge

At 1 ms and 9 × 7 the sixth through first vertices of the near edge
remained raised to 895 mm. Despite 4 mm median alignment this violated
the board-height gate. Test tapering pitch in the last 1.60 s before
release to 1.35/1.15 rad at 775/792 mm x, and a separate lay-down
motion with the open fingers after release. Check joint speed through
the near-singular posture. Use a 9 × 7, 1 ms screen. Preserve grid
start and all criteria. Require 7 × 5 and finer 11 × 9 sensitivity as
well as ±5 mm starts before claiming transfer.

### F7f · 2026-12-12, ordered link shutdown

In F7e the stale link sequence ramped down wheel speed only, allowing
the lift to descend until power was removed and losing >25 mm. Test
the same 60 ms timeout and 80 ms maximum ramp with commanded deceleration
of all translating axes, brake coil power removed at the start of the
ramp, drive power removed at the end. Assume brakes engage 30–70 ms
after coil power loss. Retain independent hard-cut trials. Do not
extrapolate to a controller crash. Cross 0.06/0.12 m/s descent,
0.18 m/s forward motion, 600 g equivalent force and both brake models.
If reducing speed rescues long delays, treat it as an operating limit.

F7f implementation. The first gate kept the brake release signal energized
during the ramp. At the revised gate, brake release falls at timeout,
while the drive ramps toward zero until t + 80 ms. Assert both signals
at every sample. Repeat the entire fault set at 200 Hz and 40 s
availability on additional fresh seeds. Confirm the brake signal precedes
inhibit on stale traffic. A hard trip removes both signals together.

### F6i · 2026-12-12, sweep sensitivity

Both open-finger lay-down cases passed the 9 × 7, 1 ms screen. Freeze
the first (1.35 rad near release, x = 775 mm). Test 7 × 5 at 2.5 ms
and 9 × 7 at 1 ms with centered and opposite ±5 mm x/y offsets, plus
11 × 9 at 1 ms, 9 × 7 at 0.5 ms and 7 × 5 at 1 ms nominal. Include all
trials even when the solver fails. Show the matched raised-edge case and
the first matched sweep, both at 9 × 7 and 1 ms. Retain 20 Hz diagnostics.
A half-fold is one complete fold, short of a complete laundry chore.

## F8a · 2026-12-12, door and lower rack manipulation

Kitchen poses use a compact 494 mm wide panel with hinge at (876, −165,
205) mm, moving length 578 mm. Test a free, counterbalanced door with
a closing detent and a free lower basket sliding on a constrained rail.
The panel and basket are driven only by contact, gravity and passive
loads. Score stock front handle and removable outboard sleeve separately.
Keep the costed arm, physical pinches and wheel support. Bare rail diameter
28 mm, handle offset 75 mm, mass 6 kg, hinge return 10 N m/rad,
friction 0.65 N m and damping 2.2 N m s/rad. Vary latch equivalent pull
8/16/24 N, nominal and adverse return spring, basket drag 4/8/16 N.
Open and close in independent resets, then test the sequence. A sleeve
start needs manual installation and side clearance. A door already open
for the rack subtask is a separate partial start.

Require acquisition on both sides, release, retreat by ≥60 mm, no missing
pad for 80 ms in transport, no >15 mm rail-center drift and no unintended
robot collision. Require final door within 3 degrees of target, within
1 degree for latch capture on close, ≤0.1 rad/s residual angular speed,
rack within 8 mm of its intended limit and ≤20 mm/s. Require ≤0.50 rad/s
during door travel and ≤0.25 m/s on the rack. Keep speed, load, stability
and slip gates. Inspect peak wrist load and mechanism play. No extrapolation
to a different appliance or real latch. Show the hinge, rail and clearance
above the base with a close-up on the pinched rail.

### F8b · 2026-12-12, spring and rack drag sensitivity

Stock opening stopped near 75° on palm interference, and closing starts
overlap the chassis. The extension passed six direction/latch cases.
Vary spring return between 8, 10, 12 and 14 N m/rad, and use the three
latch loads for both directions. A door that cannot stay open fails
regardless of grip. The rack missed by 8.056 mm at 16 N drag. Add 3 mm
to the commanded pull near the end, retaining actual slide stops and
8 mm gate. Compare 4, 8, 16 and 22 N in both directions with no change
to the push. Keep clearance and force limits and inspect any rise in
release speed. Only use a compatible return spring in the continuous
cycle. The extension represents a one-time manual fit to the door.

### F8c · 2026-12-12, sequence without resets

Start with door closed, one plate in its source, hands free. Use the
assisted outboard grip for the door and bare bar for the lower basket.
Open, pull, acquire a free plate, transfer, release, return the rack,
close the door and retreat, with the same objects in one uninterrupted
physics model. Test load and unload as separate complete cycles with a
250 g disc before repeating at 600 g. Check 0.15/0.30 wet friction and
4/8/16 N rack resistance. Keep the F4 and F8 acquisition, retention,
impact, load, endpoint, clearance and motion gates. Also require the
dish to remain upright and seated after door closure. The left arm must
be physically present and under control. Bottom tray at 850 mm is
shifted 31 mm farther forward in x to clear a 50 mm advance of the base.
Report door, rack, transfer, return and final state separately. This
is one item and a prepared docking pose. No fragile physical test.

### F8d · 2026-12-12, keep clear of the basket bar in transit

In the first pair both dishes landed successfully. The right pad hit
the basket handle at 68.89 s on load and 36.005 s on unload during the
change of wrist orientation. The load attempt displaced the basket and
missed the subsequent grasp. Insert a purely vertical clearance leg in
front of the bar before rotating the wrist or reaching across it. Retain
the first failed pair. Repeat both directions at 250 g before expanding
the load and drag envelope. Time is secondary to avoiding the strike.

### F8e · 2026-12-12, continuous footage and failure diagnosis

Retain the original loaded bar strike, its corrected counterpart and the
corrected unload at the nominal 250 g, 8 N point. These captures repeat
the scored cells once for the edit, without counting more successes.
Investigate the placement flag at 58.880 s in rackcycle case 16. Repeat
that exact case and sample support and position inside the last 250 ms.
Require the original placement tolerance at every sample. If a small disc
rolls within the common support, narrow the longitudinal slot by reducing
the offset of the 11 mm end stops by 3 mm. Rerun all 24 friction, mass,
direction and drag cells before any claim of improvement. Check clearance
for the larger 270 mm disc outside this grid later.

### F6j · 2026-12-12, fold-line migration

The 11 × 9 grid at 1 ms missed alignment despite passing at both lower
resolutions. The centerline crease shifted about 101 mm toward the far
edge. Its mid-grip cross section remained nearly flat through 8.8 s and
moved during the last 74 mm of carry and the sweep. Compare releasing
30 or 60 mm nearer the base and lowering the release 20 mm, separately
and in combination, at 11 × 9 and the same 1 ms. Preserve the original
pitch and open-pad sweep initially. Repeat the best change on the two
coarser nominal meshes. Use all original gates. No reliability claim from
a successful mesh. Inspect time near release and the overlaid profiles.

## F9a · 2026-12-12, sink fixture and full-face proxies

Start with one upright wet disc in a dirty tray, two empty hands and
a manually fitted sink insert. Test 250 g × 220 mm and 600 g × 240 mm
discs at μ = 0.30 and 0.15. Acquire the top rim, lift out of the slot,
lower between two opposing unpowered brush rails, perform two down/up
cycles, move to the rinse zone, traverse both assumed spray fans,
drain vertically for at least one second and place in the separate
clean cradle. Retreat with empty hands. The initial sink fixture includes
a manually running rinse and assumes an unobstructed drain. Never infer
soil removal, actual spray, liquid containment or food safety here.

Both brush rails slide independently with nominal spring rate 700 N/m,
4 mm unloaded gap and 26 mm cylindrical section. Use actual normal
contact force to qualify brush motion. For the full projected area
of each face sample 5 mm cells. Accumulate relative travel only while
a rail is in contact at 1–8 N, and only in a 26 mm band along its
projected working length. Require at least 20 mm accumulated motion per
counted cell and ≥75% of each complete face. Film displays this optimistic
geometric footprint. It assumes continuous bristles where the model
can have point contact. Bound peak rail normal at 15 N. Measure both
sides separately. In rinse, count cells inside the fan footprint for
≥50 ms, exclude the gripped top zone and require ≥80% of the complete
face. A later fixture or regrasp needs to address uncovered areas.

Retain F4 grip, loading, placement, collision and stability gates. Require
a lift ≥130 mm, no support outside the rails during transport, both pads
engaged, ≤10 mm slip, ≤10° plate tilt, ≤0.12 m/s vertical placement
speed, final offsets ≤15/8/6 mm, tilt ≤6°, actual tray support and ≥80 mm
retreat. Reject an insufficient friction reserve below 1.5. Report every
case and classify brush drag, pinching and arm-clearance failures before
changing the fixture. Figure will show both coverage and force gaps.

### F8f · 2026-12-12, gravity-centered tray

The 3 mm change moved the sole failure from high to low wet friction
at 250 g and 16 N drag. Return both stops to their original position.
Compare against a passive tray with two contact planes rising 0.18 rad
outward from the center. Leave the moving basket, hand, plate, latch,
gains, tolerances and reference intact. The tray uses a 135 mm design
radius. Record support on either face of the V, excluding the upright
pins and roll stops. Retain the 250 ms continuous seating gate, target
24/24 paired cases and compare worst displacement. Inspect both earlier
failures first. Repeat at other radii if the centering concept survives.
A stopped run still counts as a failure. Separately list interrupted
worker attempts and their linked retries.

### Measurement revision · 2026-12-12, contact-only support

The base-body wrench during the F7 lift crash included other contacts.
For F9 onward compute each ground load by projecting the six-vector
from each tire or caster contact onto world z. Exclude every other
reaction from the support polygon estimate. Match the previous method
on a standing, undisturbed chassis and inject an unrelated external
force in a unit test. Repeat selected original stop rows to separate
a changed measurement from a changed outcome. Keep the original records.

Run all 160 F7c–f rows in order, with the original settings plus a
cross-reference ID. Verify the asset digests and all non-support
measurements against the originals. Counts describe corrections of
the same trials. Do not double the sample size. Leave any legible
fault or acquisition mark in the original clips and annotate corrections.

### F8g · 2026-12-12, wet rim clearance

The V-shaped tray removed both sampled support gaps. The 250 g case at
16 N and μ = 0.30 now records palm contact at 57.135 s. Raise the
pinch center from 19 to 24 mm above the top edge on both the flat and
V trays. This leaves 28 mm nominal jaw overlap. Keep both arm bodies
and the bar clearance move. Compare at every F8d grid point. Look for
a cost in slip or an impact caused by the shallower grasp.

### F9b · 2026-12-12, slip decomposition and measurement frequency

The first four exploratory integrations had two slip flags (both at
μ = 0.15) and a 5 ms sampled brush peak near the 15 N ceiling. Before
the scored set, check every physics step for peak pressure, also keep
the original 5 ms indicator and the timing of the largest change in
the material point at the jaw. Measure translation and yaw effects.
Change the location of the top pinch to +24 mm as in F8g and compare
700 versus 450 N/m on the rails at both lip positions with identical
contact settings. Test the 2 × 2 × 2 × 2 grid with both discs, both
frictions, both spring rates and both grips. Retain the exact first
four cases with the additional metrics. Keep the original criteria.

### F9c · 2026-12-12, distinguish contact drift from grip overload

Under the low wet friction assumption, most of the observed relative
motion is vertical and the maximum is near the end of the approach to
the drain tray. MuJoCo documents slow motion under constant tangential
load as a property of its regularized contact model. See
[Preventing slip](https://mujoco.readthedocs.io/en/3.3.7/modeling.html#preventing-slip).
Use elliptic cones throughout. Lift and hold, without brushing, for
40 s at two integration periods (1 and 0.5 ms) and two friction-to-normal
impedance ratios (8, 40). Keep nominal top pinch at +24 mm and the same
plates, μ = 0.15. Measure motion from acquisition, late movement over 30 s
and weakest normal load per pad. Add 600 g negative controls at μ = 0.06.
Theoretical grip there is 4.32 N versus 5.89 N weight. Require the
same 10 mm slip limit and actual support throughout. These are diagnostic
holds, separate from task success.

For full cycles at the original ratio, compare one and two down/up passes,
at +24, +28 and +32 mm in both sizes. Also repeat two passes at +24 with
ratio 40. Retain all coverage and peak gates. One pass halves brushing
time. Check total qualified path per face. A more favorable solver
result alone cannot establish physical grip. Keep all default tests.

## F10a · 2026-12-12, stand, trigger, stroke and parking

Initial upright stand trials use the F1 heads and unrestrained pole.
Both arms begin 90 mm away with open jaws. Compare a bare pole resting
at a 0.13 rad forward pitch limit against a shallow forward lean on a
separate storage rail. These are two possible parking geometries of
the same simulated tool. Measure the real travel stop, equilibrium and
grasp clearance before assuming either works. Give the unsupported tool
one second to settle before approach and at least two seconds after the
hands retreat. No hidden locks or moving tool targets. The vacuum has a
spring-return trigger at the upper station activated by one closing jaw.
Check physical switch travel during the entire stroke and return to off.
Keep the mop head passive. Use a 420 mm separation with the upper hand
on the right. Lower the tool, drive the F1 maneuver, restore heading and
home lane, raise and release. Show the storage fixture and any swivel aid
separately. Assume cordless for the trigger screen.

Start with the 32 mm stick at 5 and 15 N across a 4 mm vertical seam
and a 23 mm free-swivel mop at 5 N on level floor. Require two-sided
grasp in each hand, ≤10 mm initial station error and drift, no ≥50 ms
missing grip during transport, ≥98% skid support, and all F1 qualified
reach, speed, traction, alignment, duty and stability gates. Report the
stroke, return to the lane and post-release settling separately. Require
a pressed trigger for ≥99% of the active vacuum stroke and <0.5 mm
depression after release. Bound final head offset by 30 mm, heading
by 10°, shaft pitch error by 0.04 rad and speed of the free upper
station by 20 mm/s. Require ≥70 mm hand retreat and no residual contact.
Any collision, drift or stand failure is a failed sequence. Compare
against the prepared-start record at the same drag. Use side view and
grip inset. Log trigger travel and final head and hand offsets.

### F9d · 2026-12-12, deeper brush travel at restricted descent speed

At +32 mm both two-pass low-friction tests cleared all first gates.
One pass missed coverage on the lighter disc. Keep two full down/up
passes. Add the stopping-study limit of 120 mm/s loaded descent speed.
Command 110 mm/s or less on downward legs after pickup, and measure
actual descent during the carry. Compare rim clearance above the brush
axis at 70/50/43/38 mm with the same two masses and both frictions. Use
the unchanged contact ratio of 8. Preserve the first coverage threshold
and additionally report the proportion above 90% for brushing and rinse.
Deeper travel must leave both jaws and the palm clear. A higher proxy
score says nothing about actual washing. Record the leading result and
recheck on the finer timestep. Later add a valve interaction.

### F9e · 2026-12-12, clean-tray height and self-closing valve

All eight deeper passes at 43 and 38 mm hit the dry V tray with the
forearm. Lower the empty dry tray and its support by 32 mm. Repeat all
16 F9d cells, same brushes and wet grip, same guards. Compare clearance,
≥90% per-face proxy coverage and actual seating. For the best travel
test a separate spring-return rinse control pushed by the spare hand.
The valve is a normally closed mechanical slider with 8 mm travel, 900
N/m return spring and 0.2 N slide resistance. Flow requires ≥3 mm travel.
The cycle must produce flow during ≥99% of rinse samples and release
the button within one second of the end. Require ≤0.5 mm residual travel
and a 15 N peak button force limit. A rinse cell cannot accrue dwell when
the valve is closed. Check both masses and both friction values, then
0.5 ms sensitivity. A colored fan represents geometry only.

### F6k · 2026-12-12, transfer of the first fine-grid pass

The first passing 11 × 9 trajectory in F6j used 715 mm carry and 84 mm
release. Repeat on the 7 × 5 and 9 × 7 meshes at 2.5 and 1 ms respectively,
with the same three offsets per mesh as in F6i. Keep the prior sweep
and postures and report any regression. This secondary comparison uses
the first completed passing variant. Report all remaining F6j rows.

### F9f · 2026-12-12, approach the button from the side

In four development trials the valve opened throughout rinse and
closed afterward, but a finger swept into the front basin wall as the
wrist turned. Include all four original routes at 1 ms. Move to
y = 285 mm before rotating, then reverse the sequence on withdrawal.
Retest all four with each of the two integration steps. No changes
to release timing or permitted contacts.

### F10b · 2026-12-12, mop pressure during stand transitions

Both parking conditions passed the development stick cases. Mop ground
contact was only about 90%, and the free head parked just above 11°.
Retain the complete original six cases. Add 2 or 4.5 mm downward command
during the tilt and righting phases only, eased in after grasp. Maintain
the established stroke bias. Compare no yaw correction with 0.17, 0.34 and
0.51 rad opposite shaft excursion in the alignment phase, ending straight.
Run all 16 pressure, angle and rail cells. Count contact separately in
each stage and use the original 98% overall gate. Report pressure and
heading together with any increase in load or loss.

### F9g · 2026-12-12, sink footage

Keep the first failed direct button approach and its matched side approach
at 250 g and μ = 0.30, plus the highest observed slip among corrected
cycles (600 g, μ = 0.15, 1 ms). Store uninterrupted footage and timed
pressure, slip and valve traces. Exclude these repeats from sample counts.

### F10c · 2026-12-12, correct unheld reference and steering time

The new downward trim also modified the open approach when its scale
was zero. At a 90 mm standoff and 0.13 rad wrist pitch this shifted z
by 11.67 mm on the first command, more than twelve times the slew gate.
This is a reference defect. Keep every F10b row and repeat the full grid
with trim active only between acquisition and release. Verify both open
endpoints agree with the physics reset. The 4.5 mm trials had adequate
ground contact. Compare the corrected yaw sequence at 0.51/0.63/0.75 rad
with 3.0 and 4.4 s available, both parking geometries. Inspect hard-stop
margin and the worst crossing speed with the original stroke limits.

### F10d · 2026-12-12, full handling envelopes

In the longer steering grid 4.4 s passed all six combinations. Carry
0.63 rad counter-yaw and 4.5 mm hold bias into the next free-mop test.
At 2/5/10/15 N, both stand conditions, compare level, 4 mm square lip
and 40 mm bevel. Also test a removable spring's target torque curve on
the bevel, both with and without the aggressive free-swivel yaw lead.
Installing this aid is a separate untested action. Do not combine it
with bare scores. Compare stick vacuum generation at 2/5/10/15/20/30/40 N
across the 4 mm square step in both stands. Add 18/24/32/40/46 mm shafts
and two friction levels at 5/15 N on the self-standing stick. To check
switch dependence on the user's tool, slide the 40 mm long trigger up
the pole 0/35/65/95 mm relative to the upper grip and use three return
spring constants, 700/1450/3500 N/m. Require at least 2 mm stroke.
Keep all previous motion gates. Carry the 120 mm/s descent cap into
these new tests. Report initial, working and parked states separately.
Show the first 15 N self-standing stick and the same mop before and
after correcting contact with a 4.4 s alignment. Pick an additional
head-edge failure from the next grid.

### F10e · 2026-12-12, active duty and footage

The full-sequence RMS can hide a repeated-stroke overload because it
includes parking. Reintegrate all 14 stepstand and 40 moplevel cells.
Compute per-axis RMS over the 6.7 × tempo seconds of the actual maneuver,
and retain the full-cycle ratio as a separate result. Add an active
duty gate to the new evaluation without altering the earlier results.
Compare matched geometry, motion and other metrics before treating these
as a correction. Record mean and peak normal from skid contacts and
an observed maximum tangential load under the running-resistance model.
Use the lower of the single-maneuver and sustained drag boundaries for
further tests. Preserve the original 15 N self-standing stick, level
mop before and after steering changes, and 5 N mop at the square edge
versus the bevel. Keep no-rail and assisted labels distinct.

### F9h · 2026-12-12, valve sightline

Original sinkfilm valve insets are occluded by the basin. Repeat the
two 250 g comparison cells from the opposite side with button travel
on screen. Verify all metrics against the initial experiment. Retain
the first originals alongside the corresponding 600 g wash. These are
camera repeats, excluded from new observations.

## F11a · 2026-12-12, second fold with a passive panel

Use the 715/84 mm F6j first fold. Replace the far worktop by two
flush 12 mm faces. The positive-y face rotates on a physical hinge.
The left hand must reach its free handle, raise it past vertical and
lower it onto the other half of the worktop. Return the panel by hand
and open the jaws. No motor on the hinge, cloth pin or reset between
folds. Compare a rigid raised-axis pivot at 19 and 30 mm and a commanded
excursion of 2.7 and 2.96 rad. Start at 7 × 5, 2.5 ms. Keep every first
fold gate and repeat the pairwise alignment limits across both folds.
Require 85% of moving material crossing the second fold, 45 mm maximum
median lower-half shift, 95% within the surface footprint and 80 mm
height band and final 95th speed ≤0.05 m/s. Require ≤15 mm handle drift,
loss under 100 ms, panel within 0.05 rad of nominal at both extremes,
at least 80 mm final disengagement, no retained cloth and no contact
between the hardware and the robot except the intended pads. Keep
finite joint effort, speed and clearance guards. Failures of the first
fold remain failures of the whole attempt. Stop early after a missed
panel grasp if needed. A two-fold packet is still short of a stack.
Show the hinge line, free fabric and both sides of the handle in footage.

### F11b · 2026-12-12, dense contact calculation

All four exploratory F11a trials reset at 1.43 s as the first pad joined
the fabric and board contact system. The first invalid step produced
nonfinite constraint forces. The smaller time intervals, changed contact
impedance, alternate solvers and island setting tried in diagnostics
still reset. Dense Jacobians completed a 2.6 s diagnostic, with all
geometry and masses unchanged. Retain the four original integrations
and rerun them using dense Jacobians. A separate kinematics check found
a 1.028× lift reference speed on withdrawal of the spare hand. Extend
the 5.1 s leg to 6.4 s in a third set, holding panel timing constant.
Keep any unstable row as a simulator failure. Stop short of any claim
of numerical convergence.

### F11c · 2026-12-12, handle extension and rim stop

The retimed spare arm cleared its speed gate. All panels still caught
the fixed leading edge with the left palm. The cloth shifted up to
431 mm across the table. Move the grasp point from x = 367 to 338 mm
and extend the handle rear portion to keep the same bearing. Fix the
angular command at 2.7 rad, keeping the 19 mm pivot. Compare no rail
with 22 and 40 mm high stops, inside face 194 mm from centerline,
and the same three settings with a higher-friction stationary surface
(assume 1.10 instead of 0.55). The stop and liner act by contact only.
Inspect the lower surface and hinge as well as the endpoint. The
initial and final operator workload must include placing a board.

### F11d · 2026-12-12, hold the fold line

Rimstop case 1 at 38 s showed the lower layer arching by roughly 77 mm
while the top reached 115 mm at the center. The upper layer then folded
back over itself. All six cases failed. The extended pin reduced the gap
on withdrawal to 75 mm, so move 15 mm farther back. Use the right hand
to support the lower side during the first 1.50 rad of panel travel.
Orient the hand across the board with both open fingers contacting cloth
at x ≈ 624 and 736 mm. Pause, lift the hand and clear the wing, then
continue. Test y = −45/−72 mm at 0.3/1.0 mm nominal compression, with
and without the 22 mm backstop. Retain release and alignment gates.
Require both pressing fingers to establish contact at some point in the
first 1.5 rad and peak measured pressing load below 25 N. Log profile
points near the two hands. This is a development test on coarse mesh.

## F12a · 2026-12-12 · floor station registration and execution

Use a single fixed, calibrated depth camera per prepared workstation.
The free camera can move between stations during supervised setup. No
second camera or instrumented tool. The controller gets metric depth
only, no geom IDs, colors, poses or hidden masks. Test before pickup and
after release, plus contact checks between them. Fit a cylinder of known
diameter to the visible shaft and use the orientation of the planar
head to check the parked tool. Reject undersampled or inconsistent fits.
Allow one re-observation before acquisition or after release. Record every
retry separately. Give up on poor confidence within the trial budget.
Test with the sensor blind, wrong fixture placement, and switches missed.
Sample the empty-hand scene first over ±15 mm horizontal displacement
and ±2° heading. Plot translation and heading errors against the final
30 mm and 10° limits. No fitting to the evaluation cases.

Keep F10's complete free-standing sequences and all success conditions
including descent and stroke duty. M gets calibrated initial station pose
and the existing reference with finite actuator dynamics. E receives the
same reference, encoder-based gravity and odometry, calibration residuals,
command delay and loss. A adds initial registration and final verification
from depth, with exactly the same low-level loop as E. Use three matched
modes per seed. No assistance during the cycle. Compare raw outcomes
including aborts, actual and indicated faults, control timing, tracking,
stance, tool slip, completion and retries. Investigate changed outcomes
on the privileged twins. Test a small disclosed development grid first.
Freeze the exact bounds and seeds in a new section before holdouts.

## F11e · 2026-12-12 · sliding panel and hinge height

All eight F11d efforts lost pin contact. The press held the lower median
shift to 11.9–22.7 mm but an edge arched across the panel. During a
diagnostic rerun the left finger stem hit the forearm after the pin
slipped. Test an unpressed 1.1 friction receiving liner with panel
friction 0.55 or 0.13, matched contact priority, 6/19/34 mm pivot height,
no fence. Hold all previous alignment and load limits. Use 7 × 5 and
9 × 7 at 2.5 ms. Inspect the moving and final sections at both resolutions.
Count every integration including solver and speed failures. This tests
whether the imposed bend or layer slip is limiting. No claim that a
given surface attains the modeled friction or that the mesh has converged.

### F12b · 2026-12-12 · keeping a swivel head down

On six development starts (5/15 N stick, 2 N beveled mop and
2/5/10 N level mop), the M and E trials failed at 10 N on ground fraction
and heading on return. A also rejected the parked 2 N level case. Explore
0.63/0.75/0.89 rad countersteer amplitude with 2 mm added pressure at
mid-alignment. Release the shaft before unloading the vertical trim.
Test on the same four mop starts. Account for full-cycle grip, park,
descent and swivel angle even after a good working stroke. Reproduce
the original 18 plus these 24 trials with frozen source to document
selection. Report any adverse cases and keep them out of holdouts.

### F12c · 2026-12-12 · fresh calibration and fault challenges

For the static test compare principal axes against a robust metric
outline at the same 100 new random poses per head (seeds 4900–4999,
uniform independent ±15 mm per direction and ±2°). Fix the hands at the
850 mm approach for both, so occlusions match. Accept ≤5 mm near the
station and ≤1° yaw. Reserve half the 10 mm acquisition tolerance for
arm error. One frame only. Publish optical-depth hashes. The primary
endpoint for moving trials remains F10. Compare 1.5/3 mm additional
compression on return with 0.89/1.03 rad steering in a 5.1 s alignment
on F12b starts. Repeat M and A. The earlier delayed release produced a
0.27 mm vertical discontinuity at the end of the blend. Correct it in all
formal F12 runs. Separately obstruct one or both frames, displace the
tool past the workspace, drop all commands or move the trigger 95 mm.
Require exactly one automatic new frame for a lost image. Declare a
detected stop incomplete. A controller that proceeds with the switch off
is a missed detection. Quoted timings include motion and sensor sample
windows, with up to two 30 Hz frames allowed at each acquisition endpoint.

## F11f · 2026-12-12 · mesh contacts

The higher 34 mm pivot passes the rotation limit on the coarse mesh but
neither folded half stays aligned. Inspect a 2 × 2 × 2 grid on that panel,
with internal contacts off/on, Young parameter 5/55 kPa and bending
thickness 1/3 mm. Keep vertex radius and edge equalities unchanged.
[MuJoCo's contact reference](https://mujoco.readthedocs.io/en/3.3.7/XMLreference.html#flex-contact)
distinguishes self-collision from internal vertex checks for neighbors
sharing mesh vertices. Internal contacts also change effective stiffness.
This tests sensitivity and does not justify selecting a fabric by score.

### F12c protocol deviation · 2026-12-12

Copying the 850 mm approach overwrote the requested module in
`scenes/scan.json` with the full standing task. Keep all 200 moving
trials, labeled as an extra exploratory control at 5 N. In particular
the mop receives the stick motion with no steering compensation, a
4 mm edge and the same 850 mm grip. Exclude this group from static
calibration and the moving holdouts. Use `staticview` for the
predeclared 200 first images, with identical seeds and geometry.
Cross-check images against the full-run start estimates. No changes
to the camera, estimator, pose grid or acceptance rules.

### F12d · 2026-12-12 · early refusal at a floor transition

The centroid comparison rejected six stick observations in F12c.
Use opposing silhouette quantiles for consistency to remove viewpoint
bias, keeping the 28 mm disagreement threshold. Retain the same pose fit.
Before operating, measure three height bands on the visible floor on
either side of the head. The seam location x = 942 mm is surveyed.
Compare elevation gains in the last 20 mm and on the far side. Refuse
unknown steps, occlusions and square edges with the mop. Test this on
four new 50-start cells at the same placement bounds as F12a, with
level, beveled 4 mm, vertical 4 mm and vertical 8 mm profiles. Plot
the height estimates. Score the observed label and go/stop decision in
this static test. A refusal on an actual chore remains a failure. Top
surface, floor offset and shaft marks remain unvalidated on hardware.

### F12e · 2026-12-12 · travel from the jaw encoder

The displaced trigger was not noticed by the controller. Add a 0.65 s
stage before the upper hand takes full load. Compare 1.1, 1.6 and 2.2 N
light closure per finger on three varied tools with 0 and +95 mm switch
offsets. Measure aperture over the last 100 ms of preload and compare
with a 120 ms window at full holding force. Candidate discriminator is
0.9 to 4.0 mm compression. Do not inhibit the diagnostic trials. The
bottom grip should precede switch actuation and open 180 ms after upper
release. Count premature or late actuation, missed presses and false
acceptance in addition to the complete F10 gates. No motor-current,
suction or pickup claim. This assumes a compliant momentary trigger at
a known position relative to a rigid shaft.

### F12f · 2026-12-12 · integrated development pilot

The 1.6 N test in development separated all three offsets from three
correctly placed switches. Use this setting and 0.65 s. The 1.03 rad
mop overshoot exceeded reach in all 16 trials. Use 0.89 rad with
1.5 mm additional downward trim and 5.1 s. Test the floor guard, new
outline consistency check and probe together across six independent
draws per route in M, E and A. Define the distributions in
[scripts/challenges.py](../scripts/challenges.py). Stick uses a 4 mm
step, mop uses level or a 40 mm bevel. Test six more vacuum A cases
with the switch displaced by 95 mm. Require an inhibited departure
in these six cases. Count the stops as incomplete tasks. These pilots
are for detecting integration errors before the larger holdouts.

### F12g · 2026-12-12 · local aperture loop

In routepilot, a delayed proportional jaw command let the upper finger
recontact the trigger after release in three E and two A trials. Test a
local 200 Hz aperture loop. The host still chooses pressure or opening
and that command is subject to packet loss and delay. Hold the last
valid setpoint locally. Keep the 170 ms switch deadline, all other
timings, gains and modes. Repeat the same 54 tasks, require identical M
motion, include the six displaced controls. Capture one matched late
release at E seed 8200. Compare the switch time series after release.

## F13a · 2026-12-12 · matched floor holdouts, series 1

Freeze the local jaw, 1.6 N probe, 0.89 rad mop countersteer and
1.5 mm extra pressure. Compare independent 100-start distributions
on the naked stick with a 4 mm edge (11000–11099), naked mop on
level floor (12000–12099) and naked mop with a 40 mm floor bevel
(13000–13099). No hand adapter or rail. Prepared, calibrated station
and forward hinge stop. Each seed has M, E and A with the same physical
asset. Output one estimate per route per mode with Wilson 95% intervals
and all failures, retries, worst cases and discordant pairs. Require zero
mechanical failures and 95/100 A as a first target. No tuning on these
draws. Post-change estimates require new seeds. No removal of solver,
sensing or abort outcomes. Keep interrupted attempts separately.

Uniform independent variations in [generator](../scripts/challenges.py)
include friction 0.62–0.88 at the shaft, tire 0.58–0.76, steering
0.09–0.15 N m, placement ±15 mm and ±2°. Stick head 1.43–1.67 kg,
shaft 1.52–1.78 kg, diameter 28–36 mm, switch offset ±20 mm,
spring 1.2–1.7 N/mm and drag 2–15 N. Mop head 0.29–0.35 kg, shaft
0.34–0.42 kg, diameter 20–26 mm and drag 2–10 N level or 2–5 N with
bevel. Diameter given to A has ±0.4 mm error. Use the stated F10
duration, extended for the new probe or alignment, plus at most
four observation frames in 0.134 s. Time out after 45 s simulated.
At most one extra frame each before grasp and after release. No
manual recovery. The initial home and marked seam are surveyed.
Use M/E twins to investigate every A failure. Test actual tool fit,
power and trigger ordering separately before any operation.

## F14a · 2026-12-12 · two parallel inward folds

A different goal shape for the 480 × 360 mm flat towel. Make two
inward folds at 160 mm and 320 mm, leading edge first. Each operation
now moves one layer. Require both mirrored pairs of thirds to register
to the center third within F11's 45 mm median and 80 mm p90 gates, ≥85%
crossing at each operation, center shift ≤45 mm after each, the original
grip, lift, strain, release, settle and robot gates. Require final
95th-percentile height ≤55 mm, x extent ≤220 mm and y extent ≤420 mm.
Keep the 80 mm pin withdrawal and peak 15 mm handle drift bound.
No stacking claim. Start with nine carry paths at x 555/585/615 mm,
release 65/84/105 mm at 7 × 5. Use the named first-only flag to score
that phase and characterize the selected shape. Plot end sections.
Then test actual hand-driven rear leaf travel on feasible references.

### Precision correction · 2026-12-12

The version 2 worker rounded both metrics and the display copy of
initial conditions to six decimal places. The full distribution draws
in F12 and F13 have seven. A re-render of staticview case 0 from the
summary failed both asset and depth digests. Reading its immutable
configuration with the recorded grid order reproduced both. Keep the
original records. Resolve every replay by hashed configuration, case
number and source. Audit all affected rows, preserve full initial
conditions in schema 3 and make precision loss a hard failure for new
cases. F12 jawfilm used rounded inputs. It recorded new variants.
A late maximum changed from 2.507 to 2.602 mm. Preserve those four
recordings separately and replace the intended comparisons with
jawtruth using the exact source cases. Do not count either recording
series in the scores. No change to the held-out trajectories or results.

### F13b · 2026-12-12 · fallen tool investigation

A known-state level mop start failed at seed 12074. Its inferred
position was near the parking mark but a diagnostic replay showed
a 92.6° lean. Repeat with two comparison seeds 12005 and 12033 in M,
E and A. Observe three more seconds after release, sample world-frame
shaft and head inclination at 200 Hz. Add failure for shaft beyond
12° or head beyond 5° after release. Compare the same free stop against
a 24 mm rail at 0.02 rad starting slope. The rail is in world coordinates
with the station, aligned before approach. It cannot follow the tool.
The holder changes storage angle and support together. Charge and label
assistance separately. Preserve all original F13a scores.

### F14b · 2026-12-12 · smoother roll

The first nine cases gathered an extra wrinkle and shifted the
remaining fabric. Retain the first-only gates and add centerline
snapshots at one-second intervals. Use an arc around the intended
crease at 148 or 172 mm high with two landing distances and either
an open-finger sweep or immediate retreat. Score all eight.

### F14c–d · 2026-12-12 · crease position and wrist inversion

The 172 mm arc, 615 mm release x and sweep passed in thirdarc case 6.
Median anchor shift was 34.7 mm. Retain the free contacts from the
beginning, including any change in where the first crease lands. With
this path, test the complete parallel sequence at hinge x = 640, 657
or 674 mm, to 2.85 or 3.01 rad and back. The fixed handle approach
is x = 820 mm. The shorter moving leaf has the same conservative mass.

Independently test a wrist maneuver. The 148 mm arc caused a second
wrinkle as a near-vertical held edge pushed the next row of the sheet
ahead. At the wrist pitch singularity, turn yaw and roll together
without moving the fingertip or changing orientation, then reduce the
pitch coordinate while continuing the physical tip rotation. Check
2.10/2.40/2.65 rad effective final angle and 591/625 mm release x on
the first-only assay, retaining all motion gates. Reject if it needs
interference or an encoder discontinuity.

### F13c · 2026-12-12 · separate support and initial angle

Compare the 0.02 and 0.13 rad initial shaft inclinations with and without
a fixed rail. Same three F13b starts, M only, complete sequence, same
extended park observation, world-frame gates and actual contact. This
discriminates active support from a change in storage pose. A later
stationary check must test extended storage beyond the pickup interval.

### F13d · 2026-12-12 · storage without the robot

Remove every robot body and channel before stepping. Retain the same
three free mop models and home positions as F13c, the rail/no rail
crossed with the two initial slopes, and all drag/contact parameters.
Integrate for 15 s. Compare no disturbance and 0.02 N s in ±x and
+y, 0.05 N s in ±x at 900 mm along the shaft. Use a 100 ms half sine
at three seconds. This is a perturbation test, not a child or pet
collision model. Reject tilt above 12° shaft or 5° head, movement
above 15 mm, solver failures and final joint rate norm above 0.05
(m/s and rad/s combined, each scaled by one SI unit). Report loss
before perturbation and distinguish bump direction. Follow insufficient
retention with a positive capture test, including removal force.

### F13e · 2026-12-12 · remove the forward stop as a dependency

The 130 mrad forward angle on a fixed rail passed all 18 storage
tests. At 20 mrad an impulse of −0.05 N s toppled all three. Reuse
the three parking controls with forward travel extended from 0.13
to 0.65 rad. Keep 0.13 rad nominal storage, shift the rail 0 or
3 mm away, and retain the 15 s stationary test. Repeat 12 complete
M/A attempts. Check the same world-frame upright bounds. If the
passive holder works, test a fresh assisted level route. Rails must
be securely fixed to a wall in a real station. No unattended use.

### F13f · 2026-12-12 · rail regression and fresh holdouts

Recreate all five failed level mop starts (12013, 12015, 12066,
12074, 12091) in every mode with and without a fixed rail. Preserve
the 0.13 rad stop and nominal stored angle on both sides, add only
the common world-angle checks and three settling seconds. These are
selected failure regressions. The extended joint range passed 36/36
stationary and 12/12 moving pilots on the rail. Use that 0.65 rad
forward limit, store at 0.13 rad, and sample 0–3 mm setup clearance
on the far side of the tube in a fresh series. Freeze the same F13a
distributions for 100 level and 100 beveled assisted starts in each
mode (14000 and 15000 blocks). No retuning. Use F13b lean gates and
45 s total budget. Test the same station with eight fresh vacuum
pilots (16000 block) separately. Plot endpoint inclinations and
report paired failures, retries and intervals by surface and mode.

### F14e · 2026-12-12 · clear the folded layers

34 mm forward hinge shift by itself produced a registered packet on
one attempt but the pin slipped and the remaining shape was too high.
Keep 2.85 rad of travel. Compare 18, 26 and 34 mm pivot heights.
For the 615 mm carry use the 34 mm hinge shift with sweep, or 14 mm
without sweep, to align with the measured crease on each. The swept
18 mm case is a repeat. Preserve all prior limits.

### F14f · 2026-12-12 · resolution of the parallel crease

In leaf case 4 the pin, anchor, loads, angle, footprint and mirrored
pairs cleared their limits. The 95th-percentile height failed, with
vertices up to 64 mm high. Preserve the 55 mm bound. Test the two
matched paths of F14e at 18 and 26 mm hinge heights on 10 × 7.
This includes both full creases at the same 2.5 ms step. Workload
estimate 1,500 s per job from the 9 × 7 dense solver. Compare to the
corresponding 7 × 5 cases and report any earlier acquisition failures.

### F13g · 2026-12-12 · retaining the heavy tool

The extended-travel stick can push its head out from under a support
rail. In seed 16000 the head slid back 86 mm, so the world-angle bound
was exceeded. The applied drag law approaches zero at zero speed,
which could exaggerate motion when a real cleaner exhibits stiction.
Repeat unperturbed 15 s storage at 0.004 and 0.017 m/s regularization
on the same eight tools with rail alone or a 10 mm gap to a low stop.
Keep the independent shift and lean gates. During M retrieval and park
compare 5, 10 and 15 mm gaps. The backstop is a 42 mm wide, 28 mm tall
shoe bolted to the base of the wall bracket, centered behind the head.
Reject any working interval contact with the stop and peak contact
over 30 N, in addition to prior gates. Do not use an unverified high
static friction coefficient to certify parking.

## F15a · 2026-12-12 · countertop with measured starts

Retain F5's 165 mm grip, segmented free pad, detour and all score gates.
Include the second arm, stowed and controlled, and the F12 motor,
tolerance, camera and communication models. The assigned strip measures
610 or 660 mm deep and 320 mm wide. Sample pad x/y offsets ±6 mm, cup
center x 565–635 mm and y 321–335 mm, height error ±6 mm, tile spring
220–480 N/m, drag 0.25–0.60 and tare ±0.35 N. Compare M/E with known
features and A with only depth for cup, grip and surface. One stationary
extra frame at each endpoint. Require final observed cup shift ≤3 mm
and pad shift ≤20 mm along with the same independent truth scores.
Abort on 60 ms lost touch, 50 ms of filtered wrist estimate over 18 N
during scrubbing or stale link. Budget 65 s motion plus four frames.
Draw five development starts per mode. Test a missing frame, two missing
frames, an extra obstacle, a misplaced cup and missing post separately.
Require inhibited motion on uncertain starts, counting those tasks as
incomplete. Compare all attempts by pressure, coverage and collisions.
No liquid or soil simulation.

### F13h · 2026-12-12 · seating the tool and departing

The 15 mm rear stop avoided working contact on all eight attempts
but allows nearly 15 mm of drift. A call to mj_geomDistance reported
a −70.85 mm gap in one tighter cell and exactly zero in multiple
contact-free cells. Do not interpret this column as actual penetration.
Recompute the two extreme gaps and measure the largest separating-axis
projection for the two boxes. Include both sets of three normals and
nine edge cross products. Positive values lower-bound separation.
Require ≥2 mm while working in this new test. The original gates
still apply. With a 2 mm heel gap, blend a 17 or 27 mm forward
motion relative to the estimated station origin into lowering and
the last part of the return. Compare both in M and A across the
eight stick controls. Keep the 30 N ceiling and no-snag rule.

### F15b · 2026-12-12 · countertop holdouts

The 15 pilot attempts passed. One missing frame recovered. Two lost
images, extra clutter, a displaced cup and an out-of-position post
inhibited motion. Freeze F15a distribution, perception, trajectory
and gates. Use seeds 17000–17099, with M, E and A on each identical
physical draw. Report 95% Wilson intervals, outcomes by depth, worst
pressure, coverage, corner fraction, cup movement and clearance,
automatic re-observations and all discordant outcomes. Keep pressure
regulation, contact strip stop and the starting guard active. Accept
no exclusions. Require every mechanical trial to pass and at least
95/100 A for the first evaluation. No changes based on these seeds
count toward the estimate. A physical spill remains untested.

### F13i · 2026-12-12 · assisted stick evaluation

Both 17 and 27 mm departure shifts passed all sixteen pilot runs each.
The smaller offset leaves 17.52 mm minimum working separation against
a 2 mm criterion. Freeze it, the 2 mm rear gap, 0–3 mm pole clearance,
0.65 rad forward travel and 0.13 rad parked angle for seeds 18000–18099.
Use the F13a stick distribution, the F13f dwell and the F13h stop gates.
Test M, E and A on each start with no exclusions. Measure contact, motion
limits, trigger timing, minimum projected separation, parked lean,
head translation and stability. Report paired results with Wilson
intervals and plot the endpoint postures alongside assisted mopping.
Target 100/100 M and ≥95/100 A. Compare support choices using matched
pilots, keeping the independent assisted and bare batches separate.

### F14g · 2026-12-12 · terminal hinge clearance

Increasing the axis to 26 and 34 mm leaves the rear edge elevated. At
18 mm the upper vertex settles near 64 mm in the 7 × 5 section. Compare
6, 10, 14 and 18 mm pivots at 2.85 and 2.93 rad, retaining the shorter
unswept motion with x = 654 mm and the same 16 N pin command. At a
150 mm radius, a 10 mm pivot and 2.93 rad yield about 51 mm of space.
Repeat 10 and 14 mm at 2.93 with 26 N to distinguish slip from geometric
interference. Require every original F14a criterion. Record unrounded
p95 height and x/y spans as well as integer end coordinates for all
new cases. Flag forces, clearance, pin, retreat and alignment separately.
Treat these as search trials, with a separate mesh and step comparison
required before accepting a solution.

## F16a · 2026-12-12 · descent and wet contact in the complete cycle

The F8 +5 mm V tray passed its 24 prepared tests. A direct check of
the quintic references now finds 0.15–0.156 m/s peak descent in the
transfer stage and 0.163 m/s in transit. The provisional limit for the
lift is 0.12 m/s. Score that constraint on both lifts throughout the
entire sequence, retaining all F8 gates. Compare the original timing
to per-segment duration increases targeting 0.096 m/s peak commanded
descent. Keep all paths, waits, 1 ms physics, threshold speeds and
release positions. Include both 250 g and 600 g plates at μ = 0.15,
8 N basket drag, load and unload. Add matched M and E on the retimed
motion, with drive variation, quantization, communication and local
aperture regulation from F12. Stop on stale command or 60 ms without
both strips in the carrying window. This is still a simulated inhibit
request. A stop is a failure. Report actual descent maxima by phase,
impact speed, slip, placement and time, then assess whether the
station camera can sense progress on a closed-to-closed sequence.
Allow at most 150 s per attempt. Plot descent by phase and outcome.

### F13j · 2026-12-12 · common heel stop on both tools

So far every failed assisted mop start returned the tool upright with
18–22 mm shift and failed the final shape gate twice. Leave this gate
in place. Compare the 2 mm heel plus 17 mm departure to the earlier
rail-alone results at every failed seed. Include the highest A grip
slip and largest absolute heading error during the stroke on each
route as additional guards. Deduplicate by physical seed. Use the same
M, E and A cases. Report change in task counts, working gap, drift,
repeated observations and any new failures. If no gates are violated,
test on fresh samples before making a reliability claim. Independently
test storage for 120 s without the robot on the lightest drag and
heaviest shaft in each route. Compare bare rail and combined fixture,
with and without a 0.05 N s bump toward the tips of the arms (+x) at
3 s. Retain the F13d independent storage gates including ≤15 mm shift.
Plot peak inclination and endpoint shift. This is a short storage
screen within the existing friction model. No overnight claim.

F16a reporting incident. The first five workers of softdish encountered
a TypeError after integrating the cycle. A boolean indicating incidental
support had overwritten the metrics function name. All five remain
interrupted. Eleven had not been dispatched. Preserve the frozen batch
and repeat all sixteen cases in softretry with the colliding name fixed.
Retain parent IDs for the five retries. The audit checks ordered case
equality, parent links, zero terminal scores in the interrupted group
and one terminal outcome in its replacement for every requested case.

### F16b · 2026-12-12 · one depth camera at the dishwasher

Use single frames of independent, static arrangements with a closed
sleeved door, an open door and a closed basket, or an open door and a
fully extended basket. Keep both real arm volumes at their prescribed
rest positions at that stage. Compare three fixed camera positions
with the F12 noise model. Use 250 and 600 g discs in the tray and
basket with 4 mm x and 3 mm y disturbance, each at its respective
fixture. Four cases per arrangement per camera. Only return optical
depth to the estimator. Inspect the outboard handle, revealed rack
bar and disc above its tines. Require visible supports in their expected
states and, on an exposed source, correct assignment of the two size
templates and fitted center within 5 mm. The closed machine conceals
the internal dish. Count absent support as an error. Image repeatability
is tested by digest. Plot the successful and blocked sightlines. These
independently initialized poses prove no motion or retrieval.

### F13k · 2026-12-12 · new draws with the common heel

All 36 selected mop retries passed with 20.85 mm minimum working
clearance and 6.09 mm maximum endpoint displacement. Freeze the same
settings as the stick trials for the fixture and departure. Continue
using tool-specific grips and trajectories, the original camera shape
test and independent fall gate. Use fresh samples 20000–20099 for the
level mop and 21000–21099 on the bevel in all three modes. Report both
groups alongside F13i under the same confidence and exclusion rules.
The previous eight camera failures and the 12/12 extended rail-only
storage failures stay separate. For each route report worst physical
and optical outcomes including false positives. Capture the lower
median of peak head error among A trials and any new failure mode.

### F13l · 2026-12-12 · trigger transients under load

E at seed 18047 reached 2.020 mm during a 1.6 N probe, crossing the
2 mm switch limit while its matched M reached 1.900 mm. Compare
1.00, 1.25 and 1.60 N in a short diagnostic through the decision to
depart. Test that seed and five other small early margins (18014,
18032, 18015, 18029, 18081), in M, E and A. Repeat the six 95 mm
misalignment checks with each setting in A. Retain the aperture gate
of 0.9–4 mm and measure switch travel every physics step in addition
to the earlier 5 ms monitor. A trigger refusal is a failed pickup
even if it is the desired response to missing alignment. Require
under 1.8 mm during the probe for margin, positive activation at
grasp in ordinary cases and no acceptance of any misalignment. These
short tests end before leaving the station. No floor task is scored.
Compare peaks and inter-jaw changes for the two categories.

### F13m · 2026-12-12 · let the jaws settle

At the fixed 650 ms end of the 1 N probe the estimated compression
was 4.0–7.8 mm on centered controls. A gap change of up to 3.2 mm
on a missing button could also trigger a false acceptance. Extend
the pre-load to 0.95 or 1.30 s at 1.00 and 1.25 N in the same 24
cases. Retain the ≤4.0 and ≥0.9 mm compression check, every-step
1.8 mm safety margin and decision errors including false acceptance
on all missing buttons. Select a setting for full motion only with
all 18 controls passing and all six inappropriate departures refused.
Prefer the lower peak, then the shorter observation.

### F16c · 2026-12-12 · decide between stages

All 36 static vision cases passed. Camera 1 had the smallest worst
center error (2.36 mm). Use that calibrated camera at (0.105, −1.585,
1.09) m. Retain the F16a timing changes and every cycle gate. Start
with a closed appliance, a manual sleeve, an upright disc in a 30 mm
slot, a clear work cell and two open hands. Test the optical check at
initialization and near the end of each of five stationary dwells.
Require the sleeve at the expected end, the bar visible when open
and a disc at the source when exposed. After transfer require the
disc at destination (≤15 mm x, ≤8 mm y, correct measured template),
and a vacant old slot. Require clear receiving space before lifting.
One extra stationary range acquisition per unavailable observation.
Stop before the next stage on a failed check. The controller knows
the fixture dimensions. Its transfer uses only the template and center
from the exposed disc. M and E get the true center at that same dwell.
Treat time for real image formation and computing as unverified.

On both tasks compare M, E and A using two 250 g and two 600 g
development starts, 220/240 mm diameters and 10/12 mm thicknesses.
Draw rack drag 4–16 N, latch 9–12 N, friction 0.15–0.30, spring
9.75–10.25 N m/rad, ±4 mm rolling displacement and ±3 mm slot
offset. Retain all stops. Report stage errors, rechecks, false
acceptances and no-motion faults. No arbitrary dishes or clutter.

### F13n · 2026-12-12 · motion after a shorter, gentler squeeze

At 1.25 N, 950 and 1,300 ms each accepted all eighteen ready tools and
rejected six displaced switches. The 950 ms peak was 1.640 mm versus
1.711 mm for the longer wait. Use 950 ms with a probe force of 1.25 N,
checking <1.8 mm on both sides of the activation window at 1 kHz,
retaining the original 2 mm at 200 Hz and 99% during the stroke. Test
the six control triplets in a full cycle. Compare to the same earlier
starts once that batch has finished. No other changes. Require the
same motion, storage and touch scores. Separately test the probe
through the decision point on forty further tool and drive draws in
A (22000 block), with matched controls and 95 mm displaced switches.
Demand all positive and negative decisions correct with travel margin,
then use fresh cases for complete trials.

### F13o · 2026-12-12 · verify contact before actuating

The 950 ms check had one false rejection on seed 22014 and a false
permission on displaced 22010. The recorded 4.0 mm median in the
former can exceed 4.0 by binary rounding. Compare the difference of
two medians in integer half-counts at 0.05 mm in E/A, including the
original inclusive endpoints. Do not widen the band. Before applying
the upper grip load, demand both top pads over the last 100 ms at
least 90% of samples and a max–min aperture range ≤0.40 mm. Inhibit
if either condition fails. Check 1.15 and 1.25 N, each for 1.6 and
2.3 s, on both versions of all 40 cases. Keep the 1.8 mm every-step
gate. Count missed activation, decisions, trips and early motion.
Choose the lowest observed peak among all-perfect cells, breaking
ties by shorter dwell. If none passes, consider the actuator's
stiction before assuming better recognition is needed.

### F14h · 2026-12-12 · flex cost and crest geometry

The first four lower pivots left p95 height within 0.16 mm of each
other and three lost the handle. A typical 7 × 5 complete attempt
takes 300–520 s with concurrent work. Profile 500 ms of simulated
rest, without playback or control changes, for 7 × 5 and 10 × 7.
Compare dense and sparse Jacobians with Newton and CG, retaining
contact, 2.5 ms timestep and 12 iterations. Measure elapsed time in
the run record, constraint count and solver iterations. Require ≤25%
strain, ≤3 mm rest displacement and a finite solve. Use the same
motion and gates to compare any faster candidate solver before
relying on it. A fast rest check alone proves no fold.

In a separate first-crease search move the desired line from x = 480
to 472.5 or 465 mm. Leave the far crease at 640 mm and outer dimensions
unchanged. This shortens the tucked layer by 15 or 30 mm relative to
the stationary third. Compare a fixed landing and the landing shortened
by twice the crease shift, using the 172 mm arc. Include an identical
uniform mesh using explicitly indexed triangles. Test the unswept
first stage alone. The mesh alignment is favorable by construction.
Keep all previous point-pair gates, and require a subsequent dense
comparison with the full free hinged leaf. A change in topology is
a model change, not evidence of physical compaction.

### F14i · 2026-12-12 · matched solver test

Both CG rest integrations diverged at each resolution. Both Newton
options passed the coarse displacement target. Sparse took 0.303 s
vs 0.525 s dense in one rest comparison. At 10 × 7 both reported
10.855 mm displacement in the same board, above the 3 mm target.
Check that behavior independently of the mesh under the slots. Compare
the 18 mm untucked highleaf no-sweep case and each of the five tuck
paths with sparse Newton. Require consistent physical event lists,
≤5 mm median alignment deviation and terminal p95 within 5 mm when
available. Measure run time on this shared CPU. Exclude no failures.

### F16d · 2026-12-12 · complete cycles on new starts

All 24 development cycles passed without an extra image. Freeze F16c
including the camera, supports, six visual decision points, transfer
law, local feedback, touch condition and 150 s deadline. Test 100 new
starts for loading (23000 block) and 100 separately for unloading
(24000 block), each in M, E and A. Balance the two disc sizes 50/50
per direction using parity. All stops, placement failures and failed
checks stay in the denominators. Report Wilson intervals and paired
outcomes by direction. Separate trigger, stage, impact, hand drift and
seating failures. Plot worst endpoint excursions in the quarter second
after withdrawal, keeping short gaps visible. Require all M cases
and ≥95/100 A for each direction. Include transfer registration errors
and any false confirmations in the diagnosis. Keep a continuous A
recording nearest the lower median maximum slip over successful trials,
per direction. Also retain the first example of each new failure mode.

### F13p · 2026-12-12 · move after verified preload

The 1.25 N, 2.3 s setting was the only one with all eighty decisions
correct and preliminary travel below 1.8 mm. Use it on the six F13l
triplets, plus 22010 and 22014 which had decision errors at 0.95 s.
Retain the verified pre-load and both switch windows in all 24 full
runs. Use forty fresh A draws (25000 block) through decision only, with
a matching set of 95 mm misalignments. Require all controls to pass,
all displacements to inhibit motion and full motion within 45 s.
No combined success rate from the two experiments.

### F14j · 2026-12-12 · compare tucked layers under the free leaf

The indexed 7 × 5 first crease passed at x = 472.5 mm and 465 mm
with shortened carries and 472.5 mm with the original landing. Match
each with a rear pivot at the nearest observed location of the next
crease (x = 647, 677 or 674 mm), 18 mm axis height, 2.85 rad motion,
16 and 26 N grip on the side handle. Retain dense Newton and all
previous gates. Check two more cases with the original mesh and the
smallest and largest tuck using a 3 mm contact radius to assess a
thinner article. This changes the modeled cloth. Keep sheet dimensions
and mass fixed. Plot end profiles relative to the board, including
pin drift and any returned handle failure. Do not relax the 55 mm
height or interpret a different material as a fix for the original.

## F17a · 2026-12-12 · observed sink and local interlocks

Retain F9's raised grip, cycle count, tray drop, load, coverage,
footprint, pressure, motion, placement and valve gates. Limit actual
downward speed to 0.12 m/s on both lifts throughout, with a 0.10 m/s
nominal reference for the wet-side descent and longer valve retreat.
Use the same single-view disc estimator as F16 at the sink. Require an
occupied dirty tray, a vacant destination and the reverse configuration
after release. Require the same template and placement within 15 mm
by 8 mm. One extra stationary frame at each end on unavailable data.
Use a fixed starting pose for both sizes, a known fixture, ±4 mm x and
±3 mm y offsets at the dirty side, spring 640–760 N/m, brush drag
0.18–0.30, passive gap 3.6–4.4 mm and grip μ 0.15–0.30. No actual water.
M and E receive true pickup center. A receives an optical fit. Add a
60 ms local inhibit for lost grip, absent contact with the valve while
rinsing or expired commands in E and A. Require no contact after the
valve retreat. Optical endpoints and touch do not measure flow.

Six alternating 250 and 600 g discs per mode at 1 ms, identical
physical draws, under 60 s each. Require all passes before a fresh
assessment. Plot the worse face, actuator peaks and release failures.
Examine every failure at known state. Independently test a blind start,
one missing image, an occupied destination and missing valve contact.
No incomplete chore, stopped case or proxy failure leaves the denominator.

### F13q · 2026-12-12 · verified trigger holdouts

The 24 full-cycle regressions cleared every gate with 1.7475 mm worst
preliminary travel. Forty new ready starts and forty matched missing
switches each produced the correct decision. Freeze the common heel
and assisted stick motion with verified 1.25 N, 2.30 s contact. Run
the F13i distribution on 27000–27099 in all three modes, 1 ms, including
the 1.8 mm margin and all previous safety, clearance and dwell gates.
Count all failures and any uncommanded activation at the physics rate.
No tuning on these cases. Report worst loads, travel, arrests, Wilson
intervals and physical twins, preserving the earlier 299/300 result
under its original 2 mm order gate separately. Show the revised trace
on 18047 with its earlier failure and capture an A median control.

### F15c · 2026-12-12 · qualify the vertical approach

The earlier pressure gate did not include the open-hand approach.
The nominal 80 mm drop in one second with a quintic time law calls
for 0.15 m/s, above the provisional 0.12 m/s limit. Score peak actual
downward velocity on both lifts throughout, separating before grip
and after grip. Compare the 15 F15a pilot starts at the same one
second approach and at 1.70 s with identical dwell durations and
all subsequent motions preserved. Hold the same force, clearance,
placement and coverage limits. Do not relabel the existing F15b
holdout. If the retimed pilot passes, use a new holdout. Sample
each physics step and count all stops. Show worst cases and
distributions before and after the timing change.

### F17b · 2026-12-12 · registered sink repeats

All 18 ordinary pilots passed. Two missing views, an occupied
destination or a missing valve contact stopped the cycle. A single
lost view recovered. Freeze F17a on 28000–28099, 50 of each mass,
with the same three modes, metrics and hard limits. Report all 300
cycles with paired attribution, retries and Wilson intervals. Show
coverage on the worse face by size. Capture a near-median A stroke
and the interrupted valve cycle from the fault group.

### F15d · 2026-12-12 · slower pad assessment

The new speed gate failed on all 15 earlier pilots at 1 s and none at
1.7 s. Freeze the latter on 29000–29099, M/E/A, identical physical
starts and same F15b distribution, retaining all F15c gates and
counting every trial. Show coverage versus worst downward speed,
placement and cup clearance, with Wilson intervals by mode. Select
the A case nearest median coverage and pair with the earlier fault.

## F18a · 2026-12-12 · accelerated flex compatibility and timing

Compare original CPU MuJoCo 3.3.7 with CPU and Warp 4.1.0. First
check construction, upload, stepping and supported integrators on
the exact F14 7 × 5 flex and complete resting machine. Preserve the
original XML. Try discrete and Euler on identical geometry. Record
unsupported input explicitly. Where the coupled model cannot run,
isolate the same flex over a flat board and match CPU and GPU
integrator, time step, precision as supported, initial velocities,
controls, gravity, contact and material. Keep separate any reduced
features. Use a rigid control for problems specific to flex support.
These are timing and validation runs with fixed initial targets.

Before citing speed, verify a CUDA device, process memory, a timed
CUDA event and changed device state. Track all warnings, finite state,
step count and constraint overflow. Compare single rollouts with
batched copies, separate initialization/compilation from steady wall
time and retain host RSS and actual utilization samples. Measure peak
edge stretch and drift, report CPU/GPU end disagreement and throughput
at each world count. Warm the exact kernels before timing independent
initial states. Do not combine results from different models into a
single speedup. Thermal aborts and unsupported cases stay visible.

### F18b · 2026-12-12 · slotted-board stability

Construction accepts sparse Newton, 133 velocities. In an exploratory
CPU integration at fixed controls, changing from 3.3.7 to 4.1.0
changed maximum motion over the pickup reliefs from under 1 mm to
about 17 mm. A solid-front control settled. Keep both cuts. Neither
a solid table nor a fixed-target arm is evidence of pickup. A solid
front blocks the jaws.

Use M, 7 × 5, same free rear board, 200 steps at 2.5 ms, 12 iterations,
sparse Newton, 1e-6 tolerance, initial setpoints and one sampled servo
update before holding. Compare Euler on all platforms, discrete on
both v4 platforms, and separately the prior dense implicitfast v3
and original tolerance. Single CPU thread. Warp one, 32 and 128 copies
subject to 1.25 GiB free and 85 °C abort. Three repeats once viable.
Check each step before data export. Report maximum displacement,
peak edge strain, contact and constraint high water marks, vertical
and horizontal displacement of the leading edge, CPU/GPU endpoint
distance and within-batch differences. Keep F14's 3 mm displacement
and 25% strain rest checks. Flag end disagreement over 1 mm for the
same model. Require finite motion, all steps, no warning or overflow.
This tests numerical equivalence and initial geometry. Unsupported
settings are compatibility findings. Show throughput and discrepancies
side by side, separating actual slotted geometry from the control.

## F19a · 2026-12-12 · dedicated cloth screening

Test Newton VBD deformables on Warp. Check compilation, floor contact,
self-contact monitoring and thermal telemetry first. Keep all vertex
masses free in a drop. Use 0.48 × 0.36 m sheets, identical density
across discretizations, membrane Lamé constants, hinge bending with
stiffness scaled inversely with spacing, friction and damping. Compare
against the original flex and a CPU Warp path. Distinguish solver
development drops from measured cloth tests and scored robot motions.
Validate geometry, total area, mass, triangle orientation, support
contact, finite state, strain and self-contact capacity before trusting
a fold. Record resolution and step size even for failed attempts.

### F18c · 2026-12-12 · contact capacity

A 128-candidate single-world development build of the coupled model
ran after 521 s cold setup but emitted flex candidate overflow warnings.
Discard its speed estimate. Allocate 1,024 contact candidates and
1,024 constraints per world. Require zero warning flags throughout.
Retain all F18b limits. Time GPU stepping including in-graph maxima and
periodic synchronization. On CPU time direct batched steps without
diagnostic overhead and confirm the monitored duplicate ends at
identical positions. Report these asymmetries.

### F18d · 2026-12-12 · actual clock limits

The 475-vertex development drop reported all particles in contact and
a 1.499–1.500 mm center height for 1.5 mm radius. Waiting on every
software thermal flag stalled even with a cool 52 °C reading and
11 W draw, with 659 flagged samples out of 678. For all timed GPU
batches, record NVIDIA's software and hardware thermal flags separately.
Preserve the driver limits. Reduce graph submission duty to 80% if
software-limited below 70 °C and pause at and above 70 °C if flagged.
Always pause on hardware thermal limiting. Preserve the independent
82 °C pause and 85 °C stop. Include monitor waits in end-to-end rates.
Reject samples with insufficient free memory. Use wall time for the
matched comparison. CPU sweeps run concurrently on this laptop.

### F18e · 2026-12-12 · reduction order and repeatability

With all deterministic operations selected on the single slotted
Euler development case, the corrected capacity had no overflow. It
reached 19.5 world steps/s and sampled 97.5% mean GPU use. At 32
worlds the sort/reduce workspace requested 13,106,705,919 bytes,
beyond int32 indexing and available VRAM. Retain one-world fully
ordered Euler as a control. For the scaling series preserve ordered
contacts and constraints. Use normal floating-point atomics in all
three groups, including the one-world denominator. Require the same
1 mm bound on interworld spread and between independent repeats.
Keep strict bitwise replay checks. Record differences if replay fails.

### F19b · 2026-12-12 · finger slot sag and convergence

Measure two free pickup points at y = ±108 mm. Reuse the original
320 mm leading edge and 307 mm board front. Replace the resting wing
by a continuous rigid support behind the slots. Remove robot contact
and quantify deformation before either hand arrives. This is a
separate, explicit tabletop boundary condition. Use the same 480 ×
360 mm outer dimensions at 13 × 10, 25 × 19, 49 × 37 and 97 × 73,
with alternating diagonals. Preserve the heavy F14 assumption
(200 g, 5 mm radius) separately from a 304.6 g/m² proxy at 1.5 mm
radius. Neither proxy describes the user's towel. Test a closed
control, the 120 × 103 mm finger slots and narrower alternatives.
Use a free fall from 20 mm over the solid board to expose contact and
damping artifacts. Include independent CPU Newton and a no-self-contact
ablation. Vary the solver iterations and timestep for convergence.

On 1 s motion check maximum strain ≤25%, no NaNs, no capacity overrun,
no vertex center deeper than 0.5 mm inside support, final p95 speed
≤50 mm/s and a physical mass check. Require both sampled edges to
end within 3 mm of nominal rest height for reuse of the old unmodified
target. Report displaced yet settled cases separately. Compare final
two meshes and halved step. Target ≤2 mm change at either edge,
≤1 percentage point difference in p95 absolute strain, no overlap
or contact failures. Plot the edge profile, resolution and cost. A
height match cannot certify a complete grip or folded shape.

### F19c · 2026-12-12 · resolution and contact correction

The finest 5 mm pitch development screen exceeded 25% strain.
Freeze the control and full slots at four mesh levels with six
iterations and 1/600 s. Compare all slotted meshes with individually
doubled iteration count, halved step and both. Add heavy-sheet trials
at a 5 mm collision radius, retaining the same membrane prior 1,800 N/m
and increasing bending rigidity to the 0.132 mN m shell estimate.
Use the same nominal 0.55 friction at the board. A second control
brings slot depth from 103 mm to 58 mm without changing the width.
Compare 88 mm and 120 mm widths, plus one directed triangulation.
A width below 104 mm may obstruct the present hand. Treat it only
as an isolated cloth experiment. Require explicit clearance in later
contact trials. Each configuration is a deterministic model check.
Promote no material without measured validation.

## F20a · 2026-12-12 · prediction of measured cotton motion

Use Coltraro et al.'s 120 Hz stiff-cotton A3 hanger trials, with
their measured 304.6 g/m². Map CSV marker IDs into three rows and
four columns with world Y as up in the original. Verify time, units,
marker identities and missing values. The sample is 297 × 420 mm.
Model the span between markers, estimated at 283 × 412.5 mm from
the first slow shake frame. Omit the borders and marker masses.
Pin only the measured top corners with piecewise linear interpolation
in this material calibration. Initialize from the first grid using
bilinear interpolation. Drive no other points. This is a boundary
condition experiment with no robot or grasp score.

Tune only on 0.5–5.0 s of the slow hanger shake. Exclude the first
0.5 s from accuracy scoring but retain safety and numerical checks.
Use ten free markers at every source frame. Baseline rotates and
translates the initial shape according to the two corners. Compute
Euclidean RMSE, median, p95 and worst error, constrained residual,
lower row RMSE, high water strain, self-contact buffers, frame count,
cost and displacement trajectories. Use no time shift or post-fit
alignment. A successful proxy needs no numerical failures, less than
25% peak strain, constrained residual below 0.1 mm, lower RMSE than
baseline, at most 15 mm RMSE and 30 mm p95. These limits are modest
compared with a 3 mm pickup tolerance. Report a separate 3 mm gate.
Use 17 × 25 at 480 Hz, 8 iterations and enabled self-collision.
Compare the 1,800 N/m membrane prior and 0.04 mN m bending rigidity
with and without aerodynamic loading. Screen 1, 4, 16 and 64 × 10⁻⁵
N m bending, 600, 1800 and 5400 N/m membrane and 0 or 0.75 N s²/m⁴
quadratic drag. Check the two best settings at doubled rate and
increased resolution. Require stability before transfer. Hold back
fast shake and both twists in entirety. Report the complete retained
motion after 0.5 s on validation. Never fit to these free markers.
Distinguish a failed motion prediction from a failed household task.

### F19d · 2026-12-12 · smaller pickup notch and layer thickness

The 88 mm opening conflicts with a 104 mm wide pad. Restore the
120 mm width. Reduce unsupported length, choosing 18 or 26 mm beyond
the flat towel's leading edge (slot ends at 338 or 346 mm). These
would respectively need a 10 or 18 mm forward pad reach at 2 mm
inset and 6 mm nominal rear clearance. Compare 25 × 19, 49 × 37 and
97 × 73, 1,200 Hz and 12 iterations. Test the same thin proxy and
the 200 g, 10 mm thick proxy. Require the F19b gates. No jaw credit
until an integrated grip clears both the table and stem.

With a 5 mm mesh the thick proxy penetrated the support by over
6 mm. Its 10 mm contact distance exceeds one element. Test a local
self-contact exclusion of 11 mm in rest coordinates, leaving
well-separated material points active. Compare the same coarse and
fine heavy-sheet tests with and without self-contact on original slots,
plus solid heavy controls. Report any unresolved solver dependence.
Use refinement with matched spatial and time steps and a second
halving at the finest scale to check against an artificial stiffness
from incomplete iterations. Do not change physical mass or geometry.

### F13r · 2026-12-12 · a second stationary contact window

F13q held the other 299 cases. Execution seed 27020 had both pads on
17/20 samples and zero observed aperture variation. M passed 20/20,
A passed 19/20. Keep the 90% and 0.40 mm gates unchanged. If the
first window has at least 80% but less than 90% contact with stable
aperture and a complete sample set, remain at the same low force for
0.20 s once. Read a new disjoint 100 ms window. Neither continued
loss nor missing data may enable a stroke. Preserve all 1 ms travel
gates. Report retries separately from camera retries.

Retest all 3 modes on seeds 27019, 27020, 27034 and 27076 (including
the closest affected execution margins). Require completion ≤45 s
and no unsafe action. On five additional starts per E and A remove
three in twenty contacts in the first window and compare with the
same fault repeated, complete touch loss and a 95 mm switch shift.
The first must recover if the final sample is valid. The latter three
must block departure. Count every attempt. If the screen clears,
allow 100 new draws per mode from 31000. Plot travel and decisions,
show the same seed both ways and label a stop as an incomplete task.

### F13s · 2026-12-12 · enforce exact acquisition counts

The delayed decision on 27020 observed 17 positives in 19 samples.
The lower timestamp was evaluated at 4.720000000000001 s, missing
the 4.720 s reading. Keep the failed attempt. Retest identical F13r
inputs on integer physics ticks with exactly twenty 5 ms samples per
window. Reject an incomplete window. Record counts, retries and
aperture range. Keep all gates. Separate the changed result from the
earlier incorrect window and check that all zero-retry cases retain
their physical trajectories.

### F19e · 2026-12-12 · candidate capacity

At 5 mm pitch and 10 mm layer contact distance, the extended 8 mm
detection gap produced as many as 96 candidates per vertex and 143
per edge. The 48 and 96 capacity limits failed. Keep those attempts
and their invalid classifications. Repeat the overloaded geometries
with 160 and 224 entries per row. This includes both short lips,
original slots, a solid sheet with and without the 11 mm local filter
and both higher time rates on the short lip. Preserve thickness and
all forces. Require no lost pairs. Test a 5 mm detection gap at the
same 10 mm physical contact threshold and enlarged capacities on
both slot depths. Compare sag, contact count, throughput and worst
strain. The smaller gap is acceptable only if the 2 mm edge bound
and all numerical checks hold. Distinguish candidate pairs from
active contacts.

F13s passed all twelve ordinary replays, ten transient fault recoveries
and thirty expected stops on persistent faults. Freeze the integer
sampling controller and run the registered fresh seeds 31000–31099
on all three modes. Record retry count and the lowest remaining margin
in addition to the unchanged score and plot.

### F20b · 2026-12-12 · transfer test for two candidate materials

Rank the 24 F20a settings by RMSE on the registered 5 s segment.
Discard numerical failures only from candidate selection (strain,
overflow, solver, pin, clock, nonfinite). Keep them in all tables.
Break ties by source case. Retain exactly two candidates even if
neither reaches the accuracy gates. For each, rerun on 17 × 25 and
33 × 49 at 480 and 960 Hz with 8 or 16 iterations. Test the same
parameters once at 65 × 97, 960 Hz and 16 iterations, plus 33 × 49
at 1920 Hz and 16 iterations. Report mesh, iteration and timestep
changes in RMSE and p95. A change over 2 mm or a numerical failure
blocks interpreting a material as converged. Never discard an accuracy
failure for that reason. Use 33 × 49 at 960 Hz and 16 iterations for
the three held-out clips if numerically stable. Evaluate both candidates
separately, primary by original F20a rank. Report numerical failures
as such, keep motions held out while refining a failed stability test.
Show time-dependent errors in each experiment and aggregate over free
markers with frame counts.

### F21a · 2026-12-12 · independent material tests

Use Figure 1 of [Coltraro et al.](https://www.iri.upc.edu/files/scidoc/2996-Tracking-cloth-deformation%3A-a-novel-dataset-for-closing-the-sim-to-real-gap-for-robotic-cloth-manipulation-learning.pdf)
and the [measurement protocol](https://arxiv.org/abs/2403.04608).
The stiff cotton has areal density 304.6 g/m². Targets for the two
principal directions and bias are 0.8%, 0.6% and 1.0% extension at
a 0.5 kg scale reading. Use 4.9033 N at each end, uniform traction
over the edge and a second 40 mm center or corner grip. Remove
gravity during the pull. Use centroid separation including the clamp
area and 0.5 s smooth loading. Require mean last 0.20 s extension
within 0.2 percentage point, range at most 0.05 point and p95 speed
under 20 mm/s. Compare small-strain full-width prediction F/(Ew)
with each direct physical measurement, including disagreements between
directions. These distributed loads idealize the unspecified clamps.

The paper incline coefficient is 0.68. Tilt gravity to 45° over 3 s
on a stationary plane. Check a 0.55 prior and the assigned value.
Estimate apparent friction at the first sustained 20 mm/s and require
agreement within 0.05 and under 3 mm creep by 80% nominal tangential
demand. Treat the measured-input case as a contact implementation
check. Paper cannot identify pad, board or textile-to-textile friction.

Drape a full A3 specimen on a 12 mm thick disk. Test diameter 60%,
77.46% and 100% of the short dimension because the exact fixture was
not supplied. Report their actual supported area fractions. Require
projected free-area ratio 0.437 ±0.05 on the same measurement formula,
less than one percentage point difference between raster pitches 0.5
and 0.25 mm, final p95 speed below 50 mm/s and center shift under
5 mm. These are provisional transfer screens. Plate dimensions, the
source specimen size used for Figure 1 and clamp width are unresolved.
Do not claim experimental replication.

Start with the 1,800 N/m prior and the primary F20b bending choice at
17 × 25, 1,200 Hz and 16 iterations. Use full width, 40 mm width
and bias pulls, the two friction conditions and three disks. Compare
grids and biases with all trials reported. Retain the F19 numerical
gates on all coupons. Chart final strain, shadow ratio and sliding.

### F20c · 2026-12-12 · stabilize before unsealing

The 33 × 49 cases at 960 Hz and 16 iterations stretched by 26.97%
and 25.28%, both over the 25% limit. No held-out marker score has
been evaluated. At 1920 Hz both were below 10%. Use that stable
rate for validation of both selected materials with the original
integration count. They remain unqualified for pickup. First compare
the same tuning segment with 32 iterations at 960 and 1920 Hz,
16 iterations at 1920 Hz without self-contact and with double detection
slack. Use the same 2 mm resolution comparison. Report all cases and
compare against the unchanged 15 and 30 mm gates. Proceed on the
stable 1920 Hz settings independent of prediction accuracy. If a
validation run fails numerically, keep it. Never refit to those clips.
Report the fast shake and both twists separately.

### F19f · 2026-12-12 · matched inspection of the leading edge

Record the actual positions before each 10 ms interval on the thin
full-slot runs at 10 and 5 mm pitch, 1,200 Hz and 12 iterations,
plus the short 338 mm lip at 5 mm pitch, both masses with corrected
buffers. Encode 100 observations into 5 seconds at 20 fps, label 1/5×.
Use one full and one low camera. Compare all outcome flags, mesh hash,
thickness, input, final edge samples, strain and support minima with
the earlier no-render runs. Retain the separate trial in every case.
Exact metrics or a bounded discrepancy below 0.1 mm and 0.1 percentage
point on peak strain are required for illustration of the original
diagnosis. Report departures. These are repeat checks outside the
matrix and profiling counts.

### F19g · 2026-12-12 · table contact between vertices

The F19f preview showed the tabletop occluding the edge stripe in two
places. A 9 × 7 development check found 9.86 mm triangle intrusion.
Add a separate separating-axis test on every step. For each triangle
and rectangular support record the largest uniform six-plane inset of
the support that still intersects the triangle. Negative values measure
a separating gap in the box infinity norm. Reject a mid-surface more
than 0.5 mm inside any support. This is an additional gate, distinct
from agreement with the previous vertex query. Retain all other gates.
Compare particle-only contact with analytic edge and face contact in
the VBD pipeline at 20, 10 and 5 mm pitch, 1200 Hz and 12 iterations.
Use the full and shortest slots, plus solid controls, and the 52.6 g
prior. For 200 g bracket 10 and 5 mm pitch at both slot depths using
a 5 mm search gap, 11 mm local exclusion and 160/224 capacity. Match
the opening, solver settings and mass within each pair. Report early
events, final intrusion, sag, strain and throughput. A pass of the
mid-surface gate still needs a thickness margin and collision timing
check for a real grasp.

## F22a · 2026-12-12 · acquire fabric without reaching underneath

This replaces the board as the primary task. Use a continuous flat
surface larger than the material on every side. No marked points,
pegs, above-table starts in the hand, air jets, adhesive or attachments.
Try a flush unmarked interior region on 240 × 180 mm rectangular
fabric first, and a separate flush edge condition. A coupon is an
acquisition screen. Full-size action and departure still have to pass.
No pinning to the hand and no upward force applied to fabric except
contact. Compare the same gravity, mesh, starting height, coefficient
and material within each sweep. Retain the slotted and assisted-panel
results in separate columns. Run M before declaring an E or A test.

Hold the palm normal to the surface with a finite, limited spring and
damper representation at the two moving fingertips. Start 20 mm above
the flat sheet, approach below 0.12 m/s, close each jaw below 0.04 m/s
commanded, lift by at least 60 mm, dwell 0.3 s, open and leave. Each
jaw has finite mass, inertia, return force and torque. Score contact
forces, material trajectory, entry, retention, release, excessive
effort, surface penetration, slip and layer count. Include the
104 mm plain hardware, vertical compliance without a change of width,
a shorter high-friction pinch, a tapered toe, opposed rolling fingers,
a fixed roller control, and a single roller against a toe. Separate
configuration changes from paired controls. Additional strategies may
be entered as new groups. The flat coupon starts under no external
tension. Trials with two independent layers must leave the second one
behind. A raised wrinkle, airborne unretained cloth or pushing an edge
off the table cannot pass. Use identical contact constants for matched
fixed and driven surfaces. Treat coefficients as sensitivity inputs.

The initial mechanical screen requires contact ≥0.05 N per side on the
top layer in at least 90% of the lift dwell, a sustained rise ≥40 mm
from rest, and at least 5% of top mass raised by 25 mm. During dwell
track the initially lifted patch. Require relative slip ≤12 mm.
An unselected layer must rise by <8 mm and translate by <10 mm in
centroid. Require final hands at least 40 mm clear with no residual
contact and p95 speed below 50 mm/s. Count all numerical faults,
including F19g, and max absolute edge strain >25%. Report self-contact
clearance, local compression, contact effort and duty as diagnostics.
No damage limit is established. Test finger effort under 36 N, approach
and jaw-speed feasibility, bench reaction, minimum gap and deflection
before promotion. These tests cannot qualify the complete arm, garment
or a protective stop.

F22a scope details before the first held comparison. Use a 10 mm
pitch 25 × 19 grid, 1,200 Hz and 12 iterations. Simulate 5.6 s per
configuration. Record the first patch within 2 mm of contact at 2.08 s,
during lift. Report its p90 translation relative to the midpoint of
the jaw centers until 3.35 s. Sample geometry at 100 Hz, contact
forces and table triangle intrusion every physics step. Require less
than 0.5 mm penetration into a tip or the table on the geometric
samples. Use 0.35 for the assumed dry plane coefficient, 0.85 or 1.1
for rubber, diameter 18 mm for the roller, 36 mm opening,
1.8 N per jaw preliminary effort and 2.3 N additional closing demand.
All 8 models share travel and timing. Two smaller 120 × 80 mm
coupons on CPU at 8 iterations serve as unscored implementation tests.
Match the sheet corners to a regular grid without moving a row for
a desired grasp. Change pitch, orientation, centering, load and table
friction in later checks. Mass per shoe and reflected carriage are
combined into a 109 g moving mass. Do not interpret a fingertip-only
pass as mobile-arm capability. Keep sensor, drive and build assumptions
explicit.

## F23a · 2026-12-12 · independent shell checks for top acquisition

F21a missed the 0.68 paper coefficient by 0.292 even when the
coefficient itself was supplied. The equal and opposite uniform
traction case retained 0.83 m/s p95 motion without gravity. F20c
missed the measured motion envelope on all six predictions. A
simulation may overstate friction or suppress the start of a real
wrinkle. Do not select a jaw on VBD output alone. Add an independent
thin-shell implementation on Warp CUDA and CPU. Use a conservative
fixed time step with equal opposite nodal reactions, an explicit
velocity update, damped membrane and dihedral terms and tangential
contact history. Check resultant and torque on rotated patches,
force gradient, gravity, mass and step refinement before contact.

With no contact use the same 297 × 420 mm 304.6 g/m² material,
1,800 N/m, Poisson 0.25, no rigid anchors. Compare both prior
bending values, gravity over 0.1 s, the two 4.903325 N full-edge
tractions, the 40 mm and bias pulls, and the exact F21a gravity
tilt. Require net center displacement below 0.5 mm without net
force, 0.1 mm ballistic error and full-width strains within 5%
relative of F/(Ew). Keep the earlier physical screens separately.
Use at least two mesh densities and halve dt, recording instability,
throughput and all contact failures. For paper use assigned 0.55
and 0.68 to distinguish correct execution from physical transfer.
Use a 20 mm strip yawed out of the fabric plane in a separate
prescribed-curvature force check. Compare drape and dynamic marker
motion after these unit checks. A3 hanger outcomes were already
read, so any later comparison there is exploratory. Hold back A2
and bare-hand sequences for a fresh transfer test.

F23a details frozen before scoring. Compare 17 × 25 and 33 × 49,
24 and 48 kHz at the first grid, 48 and 96 kHz at the second.
Use a 50 MN/m³ foundation with 0.35 damping ratio and shear stiffness
half the normal value. In addition to the ±0.05 coefficient test
compare travel to the analytic solution for a rotating gravity vector,
equal static and dynamic friction, using the same sampled velocity
threshold. Require agreement within 0.5 mm over the whole 3 s ramp.
A 1 s CPU code check revealed a measurable delay between exceeding
static friction and reaching 20 mm/s. Keep the original coefficient
gate. Use the same 3 s ramp as F21a. Apply the start and end velocity
and extension checks there. Separate numerical gates from material
transfer. Count any failure in aggregate. CPU runs repeat gravity,
the short full-edge pull and the 0.68 tilt at the first coarse setting.
Report solver and device agreement as separate questions. F23a
contains no self-contact model. Straight pulls, free fall and slide
are tests without self-intersection. No cloth grasp is implied.

### F22b · 2026-12-12 · edge, grip and wrinkle controls

F22a 0/8, including driven and fixed rollers. Hold every score, the
unbroken table and F22a inputs fixed unless specified here. Move
the grip to 1 mm inside the free short end, all eight tools,
without moving the cloth. For the narrow pad, opposed rollers,
toe and asymmetric sweep add five single changes around the
interior case. Use a 3.1 × 4.2 mm offset, 0.15 table friction,
5 mm mesh, 2,400 Hz with 24 iterations, or 0.5% initial slack.
For the latter start the entire piece in a shallow cylindrical
corrugation (five periods with random phase, arc-preserving edge
lengths, unheld and free to flatten for 0.4 s before touching).
This is a sensitivity test only. Report available wrinkle height
at contact. Separately test a 3.4 N preload at the edge on the four
compliant variants to reach the table with the unloaded outer sole.
No clamp or support under the hem. Nominal coordinates are
privileged M input. Flag any penetration or approach violation.

Record originals for the broad pad, narrow pad, locked and powered
roller at center. Compare new metrics to prior flags, force,
peak and dwell rise, grip clearance, release and strain. These
contact repeats have their own IDs. Require the same flags,
within 0.25 mm rise and 0.5 percentage point strain for narrative
use. Use each recording's own force values, disclose any difference.

### F23b · 2026-12-12 · skin contact and layer separation

On an unbroken plane use two free horizontal independent sheets,
120 × 80 mm each. Set bottom friction to 0.8, interlayer 0.35.
Acceleration of the upper material along x ramps from 0 to 0.60 g
in 0.24 s and holds for 50 ms. This is a friction test only. No
artificial force is allowed on a grasped layer. Use static and
dynamic Coulomb limits of the same magnitude. Before running
compute the travel at 0.29 s from the integral of the prescribed
excess acceleration. Require within 1 mm, <1 mm drift underneath,
<0.5 mm plane entry, 5% peak membrane extension and minimum
two-layer mid-surface clearance ≥50% nominal thickness. Test
initial registration and a 2.7 × 1.3 mm relative offset, 10 and
5 mm grids, halve step size. Report all comparisons. Use an
additional zero coefficient sliding pair. Compare CUDA and CPU
on a smaller reference. Measure resultant and moment balance on
the normal force pair and verify edge interior detection on
skew segments with all vertices clear.

Search vertex-to-face and nonincident edge-to-edge pairs. Hold a
bounded candidate list between broad-phase updates. Reject overflow,
an expired movement bound, collapsed local area, a singular contact,
insufficient separation or a solver fault. Report layer thickness
and friction sensitivity. No continuous collision guarantee. A
penalty representation and finite step are subject to refinement.
Test grip, loss and separation on both the Newton baseline and
this independent shell with all limits identified.

The registered CPU test initially dispatched to the single-sheet
traction reader and raised ValueError on the layer task. Preserve
that interruption in layercpu. Dispatch this task to the two-sheet
solver and repeat the same input once in layerretry. The direct
solver CPU development checks were separate. No GPU layer trials
had begun at this correction.

### F23c · 2026-12-12 · isolate tabletop drag after sliding

F23b achieved 9/9 on the assigned interlayer coefficient and 0/8
on the zero coefficient control. A 99.18 mm slide takes most of
the 120 mm specimen beyond its support. Test the same zero-friction
conditions with the bottom piece extended by 120 mm in the direction
of travel and 10 mm on the other three sides. Include the original
length with the new instrumentation, and a second matched standard
length with zero table friction. Record minimum height anywhere
on the upper piece relative to the paper plane every integration
step. Keep original 1 mm, clearance, strain and motion gates. For
the longer support also require zero upper plane contact. If speed
recovers when the support extends beyond travel or the exposed
plane loses friction, retain F23b as a different boundary condition.
No retroactive passes or change to household tests. Figure will
separate three controls from the original interlayer test.

### F22c · 2026-12-12 · independent contact acquisition

Use the F23a–c shell and explicit contacts. Same material, initial
conditions, two 109 g carriages, position springs and drive limits
as F22a. Translational guides constrain pitch, yaw and roll except
the driven wheel spin. Use matched 3 mm thickness, 0.35 tabletop
and 0.35 fabric friction, 50 MN/m³ foundation and return mapping,
0.5 mm nominal gap stop at 100 kN/m. Integrate on CUDA at 48 kHz,
10 mm grid, dual-area nodal weights on the virtual 5 mm subdivision.
Test each configuration on the interior and flush short edge.
Compare complete acquisition and release, independently of Newton.
Force, moment, spring travel, effort, load and actual carriage speeds
are engineering outputs. Retain F22a contact, rise, underlayer,
strain, table, patch and release gates. Mark >40 mm/s jaw motion or
>120 mm/s descent as a promotion issue even on an acquisition pass.
A rapid unloading of a spring differs from a motor speed command.

No missed support, finger or shell intersections may be discarded.
Check finite-cylinder and oriented-box intersection against all
triangles, not only pressure points. Check the F23b list, travel,
clearance and solver gates. Also report gross changes above 25%
edge strain at the 100 Hz samples. Do not award a cross-model pass
on failure of either simulation. Use two original repeats of the
F22b geometries that passed the first nominal free edge and their
powered-wheel control. Repeat labels and comparison as in F22b.

Repeat the locked 18 mm wheel at the flush edge with the same
integration and shape on the CPU. Count its outcome separately.
Compare force, rise, drift, clearance, processing speed and memory.
Any difference in outcome blocks device-independent interpretation.
Use no seed-only claim of exact determinism.

### F22d · 2026-12-12 · contact timing and acquisition ablations

In F22c's CPU control the 20-step search displacement reached 1.41 mm,
over the allowed 0.90 mm. Retain F22c, including its CUDA matrix. Rerun
all 16 cases with a refit every five steps and unchanged skin width.
Repeat the same CPU control. Retain over-limit steps as failures.
For the first four edge methods of interest (locked cylinder, taper,
opposed wheels, wedge and wheel) and the same four from center,
repeat at 96 kHz. Compare to 96 kHz at 5 mm mesh and the same 5 mm
pressure sampling (vertices) and a separate 2.5 mm sampling. For
the leading designs vary the quadrature alone at 10 mm. Report all
flags, forces, pressure, onset, slip, lower layer and motion. Block
claims of convergence for disagreeing flags, >2 mm change in hold
or slide or a >20% change in peak drive. Include rejected geometries.

Newton F22b heavy refinement changed the result of the narrow pad,
taper and powered wheels. Preserve the 12 mm gate. In F22d fill
the other two corners of the 1,200/2,400 Hz and 12/24 iteration
comparison for the same four center cases. Register a second
matched subset at the high settings with a 5 mm mesh and with
3.1 × 4.2 mm offset on the coarse mesh, and include a paired test
on the two successful edge cases at the high settings. No agreement
claim from comparing one solver at one setting. Include no-contact
or numerical failures in all reports. Production claims still require
randomized tests with physical measurements.

### F22e · 2026-12-12 · retained acquisitions and independent repeats

For the edge film use F22b cases 4, 5 and 6 in that order. Show
the locked cylinder, powered version and one roller with a fixed
toe. Also record the narrow pad, taper and roller from the interior
at cases 20–22. Preserve all six recordings, including misses.
Report differences from their no-render trials using the F22b
thresholds, with force and slip comparisons. Timing is 1× at
20 fps. No exact replay assumption for atomic GPU reductions.
The measurement stripe belongs only to shading. Any disagreement
in flags is a distinct result and bars substitution.

### F17c · 2026-12-12 · camera isolation from graphics

The basinfilm case 1 endpoint image digest changed while all fitted
parameters, numerical scores and flags matched. On the same seed
and initial frame toggling only the modeled transparent flow volume
from alpha 0.22 to zero changed 746 pixels. The rendering branch
sets that value to zero when the valve closes. The volume indicates
the nominal rinse footprint for viewing only. Hide it during optical
sampling, with restoration even on read failure. Leave physical spray
bars and all other occluders in place. Test two identical poses with
the overlay in either state and expect exact equality. Repeat the
original valve fault and the washcheck A median both without recording
and with recording. Require exact task, fitted values, both frame
digests and all flags before using the repeats interchangeably.
Preserve both previously recorded originals and digest discrepancy.
Then run 100 fresh starts per mode at seeds 38000–38099 using the
unchanged F17b distribution and all gates, no exclusions.

### F22f · 2026-12-12 · layer selection without a prepared edge

Repeat with two independently meshed free pieces on an unbroken
horizontal table. No pins, under-sheet support blade, marker target
or placed hem. The upper and lower edges start flush. Repeat each
of the same eight F22c methods at the interior and free edge with
the F22d five-step refresh, doubling only the specimen and adjusting
the nominal descent for the second thickness. Record any touch of
the plane by the upper piece, any lower contact with a finger, the
maximum lower rise and center drift. For F22f separately enforce
a no-lower-bite criterion of <0.05 N on each finger during lift
dwell, in addition to the original F22a thresholds. No claim about
the inaccessible interface from top height alone. Never count a
moved lower layer as a separated article. A numerically invalid
attempt is not scored as a hardware failure.

For the broad shoe, fixed cylinder, powered cylinder and tapered toe
add independent checks at offsets of (+2.7, +1.3) and (−2.7, −1.3) mm
with 3.33 mm pressure sampling. These signs change which free edge
is foremost. At center use a (3.1, 4.2) mm shift of the pair
relative to the gripper. All offsets are in the table plane. Also
test single sheets at that same pressure resolution. Compare the
four edge and interior controls at identical sampling. With Newton
use one pair of flush layers each at the edge and center for
the four methods at 2,400 Hz and 24 iterations. Include matching
single controls where absent. Report separately because layer
contact is resolved differently. No tuning on these runs.

## F24a · 2026-12-12 · two empty hands to a released half-fold

The independent F22d interior tests leave broad pads, locked
cylinders and driven cylinders eligible for a progression test.
Newton does not establish agreement. Use these three as exploratory
candidates. No hardware promotion. Try first a 240 × 320 mm
rectangle and then a 360 × 480 mm one, normal-weight cotton prior.
Flat on a 600 × 800 mm plane 820 mm above the floor, centered
540 mm from the robot origin. No hinges in the furniture, slots,
clamps, targeted wrinkles or points attached to the hand. The
length axis is along robot X. Midline y is zero. Attempt both a
point 1 mm inside the flush edge and one 32 mm inside. Use the
same symmetric hands, gravity, air, contact, clearance, 10 mm
mesh, 5 mm pressure sampling, 48 kHz, five-step search refresh,
actuation and solver gates as F22d. Report actual jaw speed and
excess as in F22c. Wrist pitch and roll are constant at 90°.
Keep both arm-reach and velocity checks in the experiment.
These are reference feasibility tests on guided stages. They
omit coupled arm and base dynamics, structural compliance,
unmodeled carrier collisions and calibration error until tested.

Acquisition and its first hold use F22a commands and gates on both
pairs simultaneously. Widen by 1 mm total during the hold exit to
take up slack. Record span before and after and the proportion
of the hem supported. This alone is not a spread from crumpled.
Carry the edge in an arc over the middle, lower to 18 mm, release,
open to 48 mm and withdraw. Profile each move with bounded smooth
velocities. Limit downward reference to 0.12 m/s and local closure
to 0.04 m/s. Require two-sided contact ≥0.05 N at least 90% per
hand through transport with no uninterrupted loss of 60 ms. Report
p90 motion of the contact patch during initial hold and carry.
Reject relative drift over 12 mm in first hold. Report travel of a
rotating patch separately through transport.

Use F6 median mismatch ≤45 mm, p90 ≤80 mm, median movement of
the far half ≤45 mm, fraction crossing ≥85%, 80 mm retreat,
fully supported and peak strain ≤25%. In addition, no final
finger contact, p95 material speed below 50 mm/s, ≥85% of the
moved half above its corresponding mate, final projected area
between 43% and 62% of the original and less than one percentage
point raster discrepancy. Register a separate useful alignment
target at 15 mm median, 30 mm p90 and far-half drift ≤15 mm.
A failed acquisition cannot pass on fold geometry. Keep
calibration and assistance labels. Compare trajectory traces,
actual loads, errors and rejection reasons by hand and specimen.

F24a CPU stand-alone timing control. Repeat the short broad-pad
edge trial without changes on the CPU. Compare max aperture speed,
grip during transport, projection, fold mismatch, alignment, events
and duration. A separate measurement of differential carriage
speed excludes the common palm velocity.

## F25a · 2026-12-12 · preserve the other chores

The broad face passed some free pickups. A rounded fixed surface
passed others. Test a full-width pad with a semicircular nose as
a common geometry without a wheel motor, ejector, board or hand swap.
Start from a 58 × 16 × 104 mm envelope and remove the forward
corners over the last 8 mm. Retain 50 mm of planar engagement,
8 mm radius and 65 g pad mass at unchanged width and aperture.
Keep the same 0.85 nominal grip friction. Represent one convex
solid with 32 segments on the half circle. Include an identical
box represented as a mesh. The latter separates shape changes
from MuJoCo's contact representation. No friction enhancement
or new motion command in the cross-task experiment.

Use M, E and A of the first two seeds of tickseat, levelseat,
bevelseat, padcheck, loadcheck, unloadcheck and washcheck. Include
31098 with the known vacuum tactile failure. Each input runs with
the original box, a flat mesh, and the rounded mesh on the new
revision, including corrected flow visibility. These 135 attempts
are matched development controls. Retain all original success,
force, timing, displacement, registration, switch and collision
gates. Compare failure flags, onset, retries, bounds on slip and
operating margins. A new loss blocks promotion. A pass is a screen
only. Repeat on fresh starts if a viable design remains. Do not
attribute a regression shared by both mesh shapes to radius alone.
Test the same rounded envelope under the independent cloth solver.

### F25b · 2026-12-12 · common tip, tracking and actual surface motion

Compare the 8 mm fixed nose on the same 50 mm vertical gripping
surface to broad, locked and motorized cylinders, plus the nose
on a 950 N/m vertical guide. Use F22d's nominal independent shell,
unmarked interior or aligned edge and F22f's layer selection
matrix at 1.8 N, 20 matched attempts. Keep all F22 gates, including
12 mm at p90 for the patch neighborhood. The signed contact
distance is the union of the stem and cylinder. Test their entire
surface against the cloth triangles. Use analytic curvature on
the GPU and <10 µm sagitta in MuJoCo. Guide and effective inertia
remain held equal across variants here.

Supplement patch displacement by integrating the instantaneous
load-weighted tangential speed relative to each moving surface
from 2.08 to 3.35 s while carrying ≥0.05 N normal force. Report
elapsed loaded time, load fraction at the friction bound, mean
normal force during hold and the share of hold loading at material
quadrature samples with >0.1 mN between 2.06 and 2.10 s. Separate
each layer and finger. These observations exert no forces. A high
p90 movement with little surface motion motivates inspection of
contact migration, bending and loss of registration. No retroactive
change of pass criteria. Report whether measured jaw speed remains
within 40 mm/s, independent of success at pickup.

Repeat broad and rigid nose at coefficient 0.78. This is a sensitivity
case motivated by the fitted cotton/silicone coefficients near
0.78–0.80 in [Kobayashi et al., RollUP](https://d197for5662m48.cloudfront.net/documents/publicationstatus/258096/preprint_pdf/b36f6b09132f9460c73f2b7d5fa62c84.pdf).
Their roller with suction, cloth and test method differ. Hold all
else fixed, change axial damping from 31 to 58 N s/m then additionally
reduce the opening from 36 to 30 mm. Crossing those three levels
with both locations and layer counts gives 24 attempts. Finally
vary layer friction 0.15 and 0.60 and preload 1.2 and 2.4 N with
the slower closing profile and two layers, both locations and
shapes, 16 attempts. Plot surface motion, force and patch displacement
on the same cases including failures. Check solver and load limits
before any downselection. These are engineering screens.

### F17d · 2026-12-12 · first brush contact

On 38017 the front brush exceeded 15 N at 11.716 s in E and
11.715 s in A. The corresponding M case cleared the gate at
13.679 N. E sampled at control rate would miss that violation.
Repeat 38017 at 1 ms and 0.5 ms, M, E and A, on the same F17c
revision of the design. Use a full factorial of time step and mode
with six alternatives. Preserve nominal motion and hardware as
control. Reduce spring rate by 25%, reduce descent reference from
100 to 80 mm/s, reduce the moving brush and slider mass to 46%,
change the brush-only normal contact time constant from 5 to 9 ms
or reduce both mass and spring rate. No change in electronics or
camera. The contact constant tests sensitivity to unmeasured
bristle compliance, which cannot be assumed achievable by tuning
a simulator. Report both rail peaks and times, peak 5 ms average,
duration and impulse above threshold, wash coverage, cycle time
and full F17c gate results including 15 N at the integration rate.
Keep stops and compare by mode across time scales. At the peak
record rail extension, rail velocity, plate lateral offset and
vertical velocity after the integration step, in mm and mm/s.
Select a candidate independently of the holdout and retest both
disc sizes before relying on it.

### F24b · 2026-12-12 · isolate transport and release

In F24a on the smaller sheet, a vertical lift followed by transport
moved the far end toward the start by about 50 mm on both flat
and fixed-cylinder pairs. At 9.10 s the broad pair held the near
end at x = 94.5 mm. By 10.10 s that end reached 163.5 mm after
leaving contact. A pass on initial hold alone cannot predict a
fold. Keep the 240 × 320 mm article, 1 mm edge inset, 10 mm
mesh and all F24a outcome and guide speed screens.

Repeat the flat, locked cylinders, R8 wide nose and compliant flat.
Compare four successive configurations per shape. First reproduce
F24a. Second, compensate for 56 of the initial 68 mm lift with
inward hand translation during that lift and finish at the same
target. Third, reduce open gap at release from 48 to 14 mm to
limit wiping of deposited material. Fourth, additionally deposit
24 mm short to test for excess travel on withdrawal. Keep both
tips active with the same finite spring and drive. Plot the near
and far edge positions over time. Store nine compact material
sections under one hand, including approach, release and retreat.
Score the same force, mesh, loss, overlap and placement gates even
if the attempt has an apparent full fold. All are deterministic
diagnostics. Preserve any control that fails to repeat.

### F17e · 2026-12-12 · lighten each moving brush

The 25% softer spring left the peak unchanged in F17d. The 51.06 g
moving assembly, 33.58 g brush and 17.48 g guide, cut the largest
38017 front load below 12 N at both time steps and in all modes.
Keep the original 5 ms simulated contact and 100 mm/s descent.
Mechanical weight and flex under load remain unverified, especially
with liquid retained by bristles. Repeat 38000, 38002 and 38004 at
220 mm diameter and 38017, 38073 and 38075 at 240 mm using M, E
and A with the lighter rails. Use all F17c gates, 1 ms. Compare
registered nominal results at the same seeds. Record peak and
time-average force as in F17d and both face coverages. Repeat
F17a faults unchanged. Require all 18 ordinary cycles plus the
same fault and retry decisions before new randomized tests.
Missing observations and stopped cycles stay incomplete.

### F17f · 2026-12-12 · lighter rail envelope

All 18 F17e ordinary trials passed at ≤11.743 N. The four fault
decisions and retry counts repeated. Freeze the 100 mm/s and
5 ms contact settings and the lighter design. Estimate a ±10%
installed moving mass range, including water retained in the
bristles. Use uniform 0.414–0.506 times 111 g common to both
moving brushes, drawn independently of the original F17c variation.
This narrow assumed range needs a scale test. Use 39000–39099
M, E and A, 1 ms, with every F17c limit including overload and
60 s timeout. Compare peak normal force at full rate and moving
average, both coverage proxies, placement verification and
retries by mode and size. Count stopped or failed attempts,
report uncertainty and preserve the earlier 298/300. No fitting
on this group.

### F25c · 2026-12-12 · isolate numerical contact patches

Both MuJoCo mesh contact skins in F25a passed the 18 dish cycles
and failed all 27 other cycles, including every known-state floor
and pad run. The box passed 44 of 45. Do not assign the difference
to radius. Preserve each mesh as the sole contributor to mass,
center of mass, inertia and visible geometry, and disable its
collision response. Use a 50 × 104 × 16 mm analytical box and
an 8 × 104 × 16 mm tip box for flat, or a 16 mm diameter by
104 mm cylinder centered at the end of the common 50 mm section
for round. The union gives the D section within the original
10 µm mesh tolerance. The curved primitive overlaps the box and
can generate redundant contacts near the seam. Count tip load
and test for artifacts. Transparent collision volumes have zero
mass and no separate tactile channels. The gripper contacts the
same objects. Never allow a stem hit as a successful grasp.

Repeat all 45 F25a inputs per primitive pair. Repeat the three
M stick inputs for the three original representations. Score F25a
without changing hardware, commands or thresholds. At the 200 Hz
samples during the first 2 s after departure record mean number of
loaded shaft contacts (>0.05 N) per finger, fraction multiconnected,
axial span, normal force, tip share and worst drift, and peak load
through transport. Store a 100 ms probe sequence of actual jaw
positions and each contact force on tube and trigger. These are
diagnostics only. Compare first violation, retries and duty by
seed. A repeated change with representation blocks transfer to
hardware until validated physically, even if a primitive passes.
Show contact span and drift together with load by tip.

### F13r · 2026-12-12 · unseated upper jaw

On 31098 A the trigger-side pad applied about 2.2 N at the initial
probe. The opposite pad registered 0 N at the start of the 100 ms
decision window and only seated near its end. M and E supported
both sides. Run stationary probe controls on 31098, prior 17/20
case 27020 and premature-press case 18047. Use the corrected
1.25 N, 2.30 s command, all three modes. Keep the integer contact
window, one bounded retry for borderline readings and inhibition
criteria. Compare four single changes to that control. Reduce dry
slide friction from 0.28 to 0.14 or 0.07 N per jaw, or lengthen
static probe to 2.50 or 2.70 s. Lower friction changes force transfer
and may cause early activation. Preserve the 1.8 mm limit at the
integration rate. Keep compression, seating, switch movement,
false triggers and retries, and compare force histories and jaw
travel. All cases stop before departure by design. Retain missing
contact stops and require a full cycle and faults on any proposed
revision. Confirm actual guide friction in a bench test.

### F13s · 2026-12-12 · longer stationary interval

The 70 mN guide exceeded 1.8 mm on 18047 E. The 140 mN guide had
only 0.063 mm of margin. A 2.50 s preload produced 20/20 contacts
on 31098 A, passed all nine tests, and held travel below 1.675 mm.
Use this shorter of the two longer waits with unchanged force and
guides. Repeat 31098, 27020 and 18047 M/E/A through full return,
plus all forty F13 tickfault cases. Require complete cycles on
ordinary and transient cases, the same bounded single retry and
stoppage on persistent, absent and missing-switch faults. Keep all
position, contact, travel and parking gates. Record actual retry
counts and initial force curves. Repeat on a fresh holdout only
if the ordinary and fault trials pass their respective checks.

### F17g · 2026-12-12 · move both stations to clear the front rim

The F17f M trial on seed 39067 touched the basin front at 35.12 s
during the rinse descent. Front inside x = 277 mm gives nominal
clearance of only 3 mm for radius 120 mm at x = 400 mm. Idle
brushes start at x = 529 mm, nominal clearance 9 mm. Increase
those clearances together to 20 mm. Move the spray and its motion
to x = 417 mm and the rails, mounts and wash motion to x = 693 mm.
Keep the exposure mask tied to the physical emitter. Nominal rear
clearance during washing becomes 40 mm. Preserve both cycles and
all timing and instrument limits.

Use 39067, 39000, 39001, 39002 from F17f, each original and changed,
M/E/A. Retain all F17f criteria. Also require conservative ≥8 mm
clearance at the physics rate between the projected disc and both
rims at low height, plus the full idle brush during rinse. The
8 mm allowance covers the observed 4.6 mm grip slip on 39067 plus
about 3 mm of fixture setting error. Below 813 mm at the lowest
disc point, within 20 mm of the rim, check both x extremes using
the actual tilted cylinder. Sample over transfer between the two
trays. Require at least one low sample each at wash and rinse.
Plot new clearances and compare the original flags with and without
the new screen. Avoid any new hardware claim from the proxy.

F17g implementation correction. The retreat clearance reused the
name of the three station margins in the last quarter second. The
first dispatch stopped on a scalar/list mismatch. Preserve the
interrupted starts and run the identical 24 settings with separate
state for the measurements. No score or reference changed.

### F13t · 2026-12-12 · held-out stick return after settling

Nine of nine F13s full cycles and ten of ten transient strip faults
completed. All thirty repeated, absent or missing-switch cases
stopped. Freeze 2.50 s preload, original contact criteria and
stand geometry on 41000–41099, M/E/A for each, matching the
31000 block distribution. Keep all F13 interlocks and timing,
measure stops, interventions and first versus final decisions,
and report outcomes, confidence intervals and worst case by mode.
No contact-record instrumentation in the evaluation. Keep the
same box pad and all observed failures. No new estimate for mesh
contact, unmodified storage or an actual vacuum.

### F24 recordings · 2026-12-12

Retain the first full F24a trajectory with broad pads (case 0,
a failed fold), its trapped roller case 5, first basic F24b success
1, short landing 3 and round-nose withdrawal 9. Show both hands,
one close-up and a complete uninterrupted trajectory on each.
The original configuration is repeated on the GPU with the
renderer on. Require same event list, ≤2 mm change in median,
p90 and stationary error, ≤1 percentage point in projected area,
≤5 points in layering and ≤20% change in peak drive for replay
agreement. Keep disagreements as additional attempts.

### F17h · 2026-12-12 · independent clearance envelope

Rimretry had 12 of 12 passes with the relocated stations, including
all three 39067 modes. The previous layout passed six of twelve with
the clearance margin added to its original gates. On a separate
42000–42099 draw freeze the two station offsets and F17f mass
distribution. Repeat M, E and A without changes and enforce all
F17g limits, in particular 8 mm geometric margin and the original
force and 60 s gates. Show the minima per size and paired outcomes.
Keep the earlier and in-progress washmass observations separate.

### F24c · 2026-12-12 · contact migration during withdrawal

On the 240 × 320 mm bare-table article the 56 mm infeed cut
stationary drift to 3.15 mm at the wide R8 nose. During release
the hem moved along the forward finger. It then landed 58 mm
beyond its mate. On the locked wheel, reducing the gap alone made
the positional result worse. Setting down 24 mm short with a
14 mm release gap left only 83.3% of nodes across the line, under
the original 85% threshold. Keep that failure. Measure the effect
of release gap and placement independently, then release lower
and withdraw the hand along x while opening.

Use F24b first with the round nose, then fixed cylinder. Eleven
cases per shape. At the F24b short landing add the 40 g reflected
inertia of the jaw drive in the differential axis alone, then raise
effective damping from 31 to 58 N s/m. No increase in motor force.
With both changes compare all six 14/48 mm opening and 0/12/24 mm
short placement combinations, counting the shared case once. At
48 mm opening and 12 mm short, include a 2 × 2 of setdown height
18 or 9 mm and 0 or 18 mm backward palm translation synchronized
with opening. The backward palm motion nearly cancels forward jaw
travel. Count the shared 18 mm, zero shift control only once.
Keep the same angular, linear and contact limits. Now include
actual differential jaw speed over 40 mm/s in the outcome in
addition to all F24a gates. Report time over the limit by pair,
peak timing, patch drift, edge motion, overlap and stricter
alignment. Never reinterpret F24b without its original gates.

### F25d · 2026-12-12 · how much tool support must stay?

In F25c the round nose with analytical collision passed 45/45
development trials. Both mesh-only skins lost the long shaft
contact span. Do not infer a need for the full 104 mm or
recommend a pad without measuring its width. Shorten only the
axial extrusion of the R8 analytical pad to 72, 44 or 20 mm.
Use 65 g for the moving skin at every width as a matched inertia
load, allowing the inertia tensor to change with width. A narrow
variant would need ballast to match the mass in practice.
Keep the separate stem and report any contact with it as before.
Change both hands. Repeat the same 45 settings as F25c per
width against the registered 104 mm controls. Preserve force,
grip window, release, route and time limits per task. Examine
loaded contact spans, loads, angular drift and earliest event
for the same M stick controls. Compare failures on both mop
routes, counter and dish screens. The new dimensions also define
a common R8 profile for later cloth testing. No tests of a bare
roller on a pole count as full-face support.

### F13u · 2026-12-12 · probe force and joint losses

The 2.50 s dwell stopped on 41066 A (4/20 readings) and 41095 A
(16/20 twice). The highest early compression reached 1.793 mm
on 41023 A against 1.80 allowed. Increasing force might improve
seating but leaves little margin. Repeat these three, the largest
M and E cases 41090 and 41045, and the previous three stops 31098,
27020 and 18047. Matched M, E and A, 2.50 s and box contact.
Cross 0.28 or 0.10 N dry slide loss with 1.25 or 1.07 N symmetric
probe commands. The last also approximately preserves net force
after sliding friction on a clean lower-friction jaw. Keep the
F13s contact decision, single retry, full-rate travel, switch and
stoppage limits. Stop after the stationary verification by design.
Check jaw forces and travels on both missed starts, record the
largest early displacement and require all 24 decisions for any
proposed follow-up. Do not merge previous faults or evaluation
results with these targeted trials.

### F23d · 2026-12-12 · separate axial stretch and shear

F23a used equal principal moduli. Fit F21a full-width readings
analytically, with E1 = 4.903325/(0.420 × 0.008) and
E2 = 4.903325/(0.297 × 0.006) N/m. Those readings and paper
friction now test implementation and identification only. Retain
the 40 mm traction interpretation and its bias measurement with
no change in tolerance. Test shear rigidities 100, 400, 800 and
1600 N/m with ν = 0.25 on 17 × 25 and 33 × 49. Retain .04 mN m
bending, F23a thermal and material checks and 24/48 kHz steps.
Plot bias error against width-limited and full-edge errors.
Stop using any unstable material. Keep mass, dimensions,
damping and load timing fixed. Use 800 N/m as a preregistered
near-isotropic shear case in the motion comparison even if
the bias clamp is a poor match.

## F26a · 2026-12-12 · independent force model of measured motion

Apply the same top two marker trajectories and first shape
used by F20 to the Warp shell. Apply gravity everywhere else.
Pin no free material. Measure the reaction at the two driven
points. No robot in this validation experiment. Keep F20 scoring
at source frame times and the physical data license. Test
1,800 N/m isotropic and F23d 800 N/m shear with the new axial
values. Vary bend 0.04, 0.16 and 0.64 mN m, normal quadratic
drag 0 or 0.75 N s²/m⁴ and linear drag 0 or 1 N s/m³. Evaluate
24 configurations on the 0–5 s A3 slow shake at 17 × 25
and 24 kHz. Repeat the original prior with a CPU-only control.
Check strain and time step, use self-collision and fail on
a stale search, overflow or penetration as in F23. Verify a
0.1 mm driver tolerance and report contact force maxima.
Rank only on free-marker RMSE after 0.5 s among numerically
stable configurations, ties by index. Compare the top two at
double rate and double mesh resolution and rate. Include one
65 × 97 at 96 kHz for the leader and replace the alternating
diagonal pattern at 33 × 49 with a uniform diagonal to inspect
orientation sensitivity. Require change ≤3 mm in RMS and ≤5 mm
in p95 on refinement for use in placement. Compare one no-contact
control before trusting the search, and show reference and
predicted errors through time.

### F26b · 2026-12-12 · held-out motions and size transfer

Freeze the first numerically stable F26a material in RMSE order
at 17 × 25/24 kHz, with the correct F20 geometry and no parameter
changes. Evaluate fast shake and the two twists on the A3 hanger
for a direct comparison against both F20 models, then all four
A3 hand and eight A2 motions. For A2 use 25 × 33 and 408 × 551 mm
between marker centers estimated at frame zero. The marker grid
is 4 × 5. Score the 18 free markers and both driven corners with
the F20 gates. The A2 slow hand twist has 15 missing scalar readings
after frame 1381. Use a complete contiguous 0–1381 prefix, retain
the omitted count and publish this limitation. No interpolation
of missing targets. Other files have all coordinates. Keep the
source archive and marker trajectories private. Aggregate errors,
failures and hashes only. Report relative to the rigid predictor
even for slower motions. Test all frozen inputs when thresholds
are missed, but do not promote a failed proxy.

### F13v · 2026-12-12 · floating the jaw pair

F13u produced 22, 12, 22 and 14 successful decisions out of 24.
Even 0.10 N slide loss failed the margin at 1.25 N command and
left ten unseated at 1.07 N. A leading pad can press the switch
while the rigidly linked pair moves the entire handle toward the
other pad. Let the pair translate together instead. Keep the
coupling between individual jaws. Place both finger mechanisms on
a transverse guide with ±3 mm travel, 120 g from the 780 g palm
allowance, viscous loss 8 N s/m and static loss 0.08 N. The moving
guide occupies 12 mm at the distal end of the existing palm.
Only the upper hand gets the guide. No active centering or
feedback from the extra joint. The electrical wrist and both
binary contact strips are unchanged. Such a guide needs load,
backlash, stop and envelope tests.

Repeat the same F13u probe inputs, 0.28 N jaw guide loss, with
260 or 680 N/m centering and 1.25 or 1.07 N. Add 0.10 N jaw
loss at 1.07 N with each spring. Compare against the four fixed
palm groups, same 2.50 s probe and aperture, seated contact and
early travel gates. Measure full-rate transverse displacement,
peak speed, spring force, time contacting the stop, and signed
position during the sensor window. Reject 0.5 mm or more stop
overrun. Every failure and original trigger travel remains in the
results. Rank candidates with 24 passes by worst probe margin
then smaller transverse travel. Require full loaded, fault, fresh
holdout and cross-task screens before revising hardware.

### F26a correction · 2026-12-12 · motion bound

The initial CPU run found a 1.831 mm maximum point excursion
before contact search refresh. Twice this exceeds the 2.5 mm
search margin and fails the numerical gate. The initial grid
strain reached 6.32% and the speed peaked at 9.20 m/s. No
self contacts were detected. Keep the baseline and repeat it
on CUDA. Repeat the CPU trial and primary 24 fit settings
with a 4.5 mm search margin, wider than twice the maximum
five-step travel at the existing 10 m/s speed abort and 24 kHz
(4.167 mm). Retain the five-step refresh and every gate. Only
rank the wider search. In reaction results distinguish instantaneous
peaks at interpolation knots from per-frame averages. Neither
bounds pressure at a real grip.

### F13w · 2026-12-12 · do the compliant hands still work under load?

F13v cleared 144/144 probes. With the original 0.28 N guide
loss and 1.07 N command, the 260 N/m spring kept maximum early
travel to 1.167 mm. Its 3 mm stop was in use for up to one second.
The same command with a 680 N/m spring kept the peak below 1.389 mm
without touching that limit in the probe tests. Compare both through
the full stroke on the eight F13u starts, M/E/A. Repeat the original
40 switch faults on each. No new sensor. Keep F13s, F13v gates and
track displacement and stop time at full rate, wrist load, parking,
release, initial seating and retries by arm, setting and mode.
Include agreement of correct inhibitory decisions by fault. All 24
normal and ten transient cases must complete with no threshold changes.
All other faults should inhibit motion as registered. Retain original
travel and impact checks. Repeated stop engagement requires a
durability test even on a passing simulation.

### F24d · 2026-12-12 · reduce the short pickup overspeed

The R8 12 mm short landing with 18 mm backward palm during
opening cleared all but speed in F24c. Excess lasted 5.12 ms
per pair and peak occurred at 1.394 s while gathering. Keep
the 40 g reflected load and all finger geometry, forces and timing.
Retain F24c case 8 as a 58 N s/m reference and run 72, 88 and
110 N s/m viscous gain. A local velocity term has finite
force authority. This only checks the guide dynamics on a
known-state flat rectangle. Require every F24c gate and
15/30/15 mm useful alignment. Preselect 88 N s/m for a paired
sensitivity check, regardless of the gain results. Compare
both insets offset by 2.5 mm from 1 mm, layer friction .18
and .60, and table friction .18 and .60 separately at 10 mm
pitch. Include the larger 360 × 480 sheet with unchanged
release and slower registered carry timing. No exclusions.
Flag every penetration, load, loss and incomplete fold.

## F27a · 2026-12-12 · loose starts on a continuous plane

Do away with the flat initial pose. Use the 240 × 320 mm
F24 stock and material at 10 mm mesh and 48 kHz. Create a
randomly phased smooth corrugation over the entire sheet, with
its axis parallel to or yawed from an edge. Integrate a direction
field of unit tangent length along the material, preserve the
orthogonal coordinate and report discretization strain. The
entire piece starts clear of the plane, 8 mm above first contact.
No fixed point, slot, panel, local pleat under a finger, gripper
in the initial state or relaxation to a specified end pose.
Let the fabric fall for 2.0 s with self-collision, air, surface
friction and gravity. All initial coordinates are generated from
the registered seed and material dimensions. These are synthetic
loose and wrinkled starts. They do not establish mixed pile behavior.

Use four seeds, each with nominal wave angle amplitudes 0.90,
1.30 and 1.65 rad, inclinations 0, 0, 12 and −20 degrees by
seed. Repeat seed 55000 at 1.30 rad on CPU. Score free
evolution, numerical events and settling. Accept a nonflat
spreading input only if area remains ≤90% of a flat reference,
the compressed projected hem span ≤95% of nominal, height ≥6 mm,
p95 speed ≤50 mm/s and no numerical or table event. Require
initial mesh distortion <5%, all F24 strain and contact integrity
gates and ≤1 percentage point raster discrepancy at 0.5 and
0.25 mm pixel pitch. Report the settled span and height of both
hems, projection of the union relative to a flat article, area
history and force. A self-flattened case remains as a negative
control for causal attribution. Use the same free drop as the
start of the hand trial. Do not reset the settled material or
discard velocity or contact states at acquisition.

### F25e · 2026-12-12 · combine the general nose and transverse slide

Only the full 104 mm R8 compound pad retained all six wet disc
cycles in F25d. The 260 and 680 N/m F13w guides each cleared
24/24 loaded controls and gave ten transient completions and 30
stops across 40 faults. Peak stop dwell was 5.726 and 2.093 s
respectively. Keep the stiffer one as the first candidate because
it reduces time at the stop. Keep the softer one as a control.
Measure actual constraint force on the guide limit separately from
the returning spring. Integrate absolute impulse at each step.
A sustained load against the end stop needs static qualification
as well as an impact check.

Combine each guide with both 104 mm R8 analytical jaws, changing
only the upper palm. Repeat F25a with the 2.50 s, 1.07 N trigger
probe from F13w, include the five newer F13u stick controls.
Keep the same mop, pad and dishwasher inputs. For sink use the
first two F17h tray settings with the latest geometry. Sixty
starts and modes per design. Compare the same 60 with the fixed
palm at identical force. Preserve original travel, seating,
clearance, collision, placement and stop limits. No relaxed
thresholds for an abort. Probe detail and raw contact measures
are monitors only. Require all 60 for a candidate. Repeat the
switch and perturbation tests and use unseen inputs after selection.
Physical verification must include instrumented end stops and the
correct pressure distribution. The nominal 780 g palm mass includes
a 120 g moving block, subject to a separate mass audit.

### F25 recordings · 2026-12-12

Record the first M stick control with diagnostic R8 mesh and
then its R8 pair. Use the first M wash on the 72 mm R8 failure
and the 104 mm R8 retained control under the same path. Record
41066 A at fixed and 680 N/m floating palm, and include the
trigger force change in the narration. Keep both complete cycles
or an uninterrupted lead-in through a stop. Require identical
source inputs, branch flags, physics asset hashes and original
metrics before grouping any recordings in the cut. Verify lengths
and overlay traces and keep out-of-tolerance captures separately.

### F27b · 2026-12-12 · self-overlap instead of open waves

Six free-wave controls flattened to at least 99.99% projected
coverage by 2 s at nominal bending. The article would already
be spread before the reference approached. Keep all F27a cases.
Create an alternative loose drop over the same plane. Bend the
whole material through two arcs of radius 15 mm joined by
25 or 50 mm of reverse material, randomly displaced across
the width by up to 27 mm. Four fresh phase and inclination
combinations, half inverted. Drop every case with the old
0.04 mN m bending and a softer 0.01 mN m prior separately.
Keep mesh, gravity, step, damping, pressure, plane, height and
all F27a gates. These starts include a full-width overfold.
No preinstalled tabs, pinch points or edge support. The arbitrary
softening is a sensitivity check. It must not be used to certify
unmeasured household materials. Report both arc directions,
the projected widths at contact and near and far height profiles.

### F24e · 2026-12-12 · can the free fold survive refinement?

Use F24c fixed case 14, the first 15/30/15 mm pass with measured
jaw rate, and F24d R8 case 0, the first such pass with the full
working face. These are frozen controls, selected on the coarse
mesh. Preserve the same material, full cycle and gate set. For
each, double the rate at 10 mm pitch, order 2, and keep that
96 kHz rate for 10 mm order 4 and 5 mm order 1 and order 2.
The finer mesh puts movable nodes under the old pressure samples.
Also test uniform forward and reverse diagonals at 10 mm, order 2,
96 kHz. Track early patch displacement and force, actual speed,
contact dwell, final projection and relative errors, latency and
memory cost. Keep the screen blocked unless both finer coupled
meshes reproduce the event-free state, ≤3 mm change in median
and stationary displacement, ≤5 mm in p90, ≤2 percentage points
of area and ≤20% change in peak jaw load. Keep the stricter
alignment and speed requirement at every resolution. Report in
a convergence table with every numerical issue.

Film the first qualified locked and full-width settings and the
58 N s/m full-width case 8 which almost passed. Use the F24b
repeat gates, add agreement on overspeed and useful alignment,
and preserve disagreements without swapping footage.

## F28a · 2026-12-12 · the swept working housing

F25e found a slider collision with the upper tool arm's own forearm
on both mop routes and in both dishwasher directions. A fixed palm
is the direct child of the forearm. The simulator can omit such
intersections. Add a separate swept-clearance check for the housing
from 29 mm past the wrist center to 63 mm, covering both the body
and the moving block if present. This is identical material space for
the old and revised working housings. The first 29 mm contains the
intended rotary attachment. Do not count it as free space. Measure
the minimum signed gap to the 23 mm radius forearm, and to riser
and end supports if present, at the 200 Hz monitor rate. Require at
least 5 mm for the observed guide travel plus 2 mm installation
allowance. Preserve existing active collision checks and enable
explicit contact on revised parent housing pairs. A failed
geometric check rejects the attempt even without force response.
For comparison continue measuring the old paths after interference.
Such motion cannot demonstrate mechanical feasibility.

Retain the center distances, TCP reference, link mass and normal
lift limits. Place the forearm 120 mm higher than the two ends,
allocate 70 and 90 g to 22 and 18 mm radius vertical end links,
and replace the proximal rectangular housing by a 16 mm radius
29 mm spindle of 75 g. The assumed axial attachment must be detailed
and costed. Account for changed inertia and keep the old feedforward
as a control. Static inspection showed a collision with the new
drop at the old spare hand's upward pitch. Mirror only the stowed
pitch and lower its grasp reference to 560 mm, including the valve
waypoint. Do not change any tool or pickup point. Compare original
and new arms at the 60 F25e inputs, with 680 N/m floating upper
palm or fixed palm, R8 working surfaces. Keep F25e limits and
the new gap on every test. Summarize per-branch outcomes and
clearance position, stop force, duty, grip and contact pair.
Require all 60 routes on a setting before a fresh common evaluation.
Use downward parking as a separate control on the old layout
for the first M counter, load, unload and wash starts. No start
with a known overlap can be called qualified.

### F28b · 2026-12-12 · wrist pitch at floor-tool reversal

The first moving F28a arm events were at the drop, now on floor
routes. The rectangular rear top corner at nominal −0.55 rad has
only 10.1 mm radial clearance from the post center, less than its
18 mm radius. Retain pivot, working face, guide, mass, actuation
and commands. Use a 40 mm spindle ending in a backplate extending
from −28 to +16 mm and the same outer 51 or 63 mm plane. The
corner projection is now 25.7 mm, to be checked dynamically. Its
11 mm structural thickness on the guided wrist and the joint
internals need a packaging study. Count the cylinder as part of
the rotary joint envelope only. Do not thin the slider or shrink
the pads. Compare first M from each of seven routes on each guide
setting, then all 120 F28a inputs under unchanged limits, retaining
pilot duplicates as such. Record signed closest points and reaction
loads. Do not carry old success rates to these revisions.

### F27c · 2026-12-12 · can the bare hands spread a real overlap?

Use the two 25 mm, 0° overfolds with the softer bending prior.
These were the unskewed, opposite-facing, settled controls.
Do not set either hem position or reset the integrator after the
drop. Place two hands 100 mm above their usual open posture,
wait 2 s, then lower for 1.8 s. Measure the input gates again at
2 s. Record any contact before this reading. For each orientation
compare a suspended no-contact run, a 104 mm R8 lift and return
without spreading, and four active grips, the 104 mm and 44 mm
R8 noses, 44 mm locked cylinder and powered roller. Begin with
hand centers at ±78 mm across the compressed hem, 1 mm inside the
original x end. Use 88 N s/m differential damping, 40 g reflected
inertia, the same lift with 56 mm feed, a lateral motion to ±142 mm
in 1.80 s, a smooth setdown at the starting x in 1.80 s and the
F24d opening and withdrawal. Do not condition on a successful lift.
Every attempt with both hands shall include the reference reach,
speed, hand separation, penetration, strain, load, grip, slide, hold,
carry, release, table and settling checks of F24c. Hover controls
require no touch throughout. This is still a guided subassembly
with the arm reference checked separately.

Require both hands to spread the sheet to at least 90% projected
coverage, both end spans at least 90% of nominal and height
variation ≤15 mm after withdrawal. Require a gain of at least 20
percentage points over the 2 s baseline and separately over the
paired untouched final coverage before attributing the effect to
the hands. Record coverage, free versus attached motion, both hem
widths, corner-to-corner widths, early and final grip drift, initial
and final height and p95 speed in a figure and table. Count any
failed free start. Controls remain outside active-grip counts.
The four architectures are exploratory. Follow up with skewed
drops and different bending before any general claim.

### F28b input correction · 2026-12-12

The first F28b pilot (`clearfirst`) accidentally used a name already
assigned to a numeric seam-height compensation. That made the floor
trajectory request a one-metre lift, with a vacuum reference speed
ratio of 77.12. Preserve all 14 attempts as invalid for the intended
paired inference, including kitchen controls. Reject boolean height
inputs. Use the distinct key `palm_relief`, verify identical floor
poses sampled at 200 Hz and repeat all 14 as `platefirst`. Update
the unrun full scene in this commit before any full-batch attempt.

### F17 paired recordings · 2026-12-12

Repeat both F17g M configurations on 39067, the prior rim-contact
case. Keep verified full originals and cut 32–39 s, or to the end
of the stopped attempt. Mark both as layout checks on the older
arm. Require equal original physics inputs, asset digests, flags
and all original metrics before including the replay in a cut.

### F28c · 2026-12-12 · same hardware, fresh route evaluations

The relieved wrist with the 680 N/m upper guide cleared all 60
development commands. Freeze the two spans at 365 mm, 120 mm
forearm step, relieved plate starting at 40 mm, upper transverse
guide, lower fixed hand, R8 pair, measured-housing gate and
downward stow. Keep the same unknown-tool priors, interventions,
sensor rules, controllers, F28b task limits and interlocks. Do
not add a gap to the floor command. Screen all seven routes again
on independent inputs, including the F17h sink arrangement.
Use 100 new starts per route, M/E/A with identical physics per
start. Seeds 61000–61099 stick, 61100–61199 level mop, 61200–61299
beveled mop, 61300–61399 pad, 61400–61499 load, 61500–61599 unload,
61600–61699 wash. Keep original eligibility and all stops. Use the
existing 1.07 N switch probe for 2.50 s, no retry beyond the single
window extension and the original observation rules. No tuning on
these results. Preserve interrupted records separately. For any
changes test fresh draws. Show successes, Wilson 95% intervals,
first and repeated commands, clearance, stop reaction, time on
stop, slip and load by route and mode. Require zero mechanical
failures over the assumed envelope and compare A with the original
95% then 99% goals. Plot the worst clearances by route against 5 mm.
The assembly and cleaning fixtures remain assisted. None of these
tests establishes fabric behavior. This series also cannot resolve
adjacent spindle packaging, actual contact or prototype wear.

### F28b paired recordings · 2026-12-12

Use the first floating M level mop on the old and relieved arms,
the first floating M stick on the high and relieved arms, then
the highest stop-load case in the relieved comparison and the
first M wash. Keep the full unedited originals including
collisions, grip loss, button, end clearance and every recovery.
Require all original fields, impulses, event times, inputs and
asset digests to match before using the shots in the comparison.
These are repeats and add no independent starts.

Two peak values agree to six decimals. Take the earlier case 31.

### F29a · 2026-12-12 · preserve support behind the cloth tip

The first active F27c 104 mm R8 trial covered the surface but
violated the contact and speed gates. The 44 mm nose completed
the motion without those violations. Its worst early patch motion
was 12.37 mm against 12 mm allowed. Cutting the entire support to
44 mm already failed the dish controls. Test a single permanent
stepped R8. Keep a 40 mm long rectangular section of the full
104 mm bearing surface. The last 18 mm is 44 mm across, with a
10 mm flat and an 8 mm radius in the closing plane. Keep 65 g
total pad mass redistributed by volume, 16 mm thickness, same
grasp center, order, friction, and frame. No fixture or change
in the command. Treat the backing, new flat and nose as one
tactile pad with multiple contact pieces. Check signed corner
distances and triangle intrusions across both sections.

On the F28b relieved arm, 680 N/m guide, repeat the same sixty
cases with both an entirely 44 mm R8 and the step. Compare
against all sixty F28b full-width trials. Include switch and
tool margin, disc retention, idle and active housing, forces
and release. Require all sixty for consideration across chores.
The narrower silhouette merits no scoring exception.

### F29b · 2026-12-12 · compare the assembled fingertips on cloth

Use the same free overfold seeds, both directions, plane,
commands, stroke and numerical gates as F27c. Repeat the 44 mm
R8 with its full backing. Also match the 240 × 320 mm F24d
known-edge 88 N s/m fold with the narrow and stepped grip.
Report differences against F27c, F24d and F29a at the same
mass. The common upper slide still needs coupling to the cloth.
At this stage the guides in the cloth model represent the
F27c bench. Do not transfer these results to a mounted wrist.
If the wider support interferes or if early grip motion fails,
compare at ±87 mm and ±96 mm versus ±78 mm starting span on
these same two drops. Use both ends at ±142 mm and all existing
constraints. Compare fixed and stepped 44 mm R8 upper ends.
These secondary tests are sensitivity screens on selected inputs.

### F28d · 2026-12-12 · support a rolled hand without hammering the stop

The 680 N/m guide reaches an end during every dishwasher route in
F28b. The carriage, stems and fingers total 338 g. At horizontal
pitch with 90° roll the opening axis carries about 3.32 N from
gravity alone, exceeding 2.04 N from the centered spring at full
travel. Peak modeled reaction occurs just 30 ms after initialization
on eight of twelve cycles. Examine this transient separately from
latch and plate loads. Add a pair of passive secondary compression
springs on the same 3 mm guide. Retain the 680 N/m primary spring,
8 N s/m damping and 0.08 N static loss. Use a
[fixed tendon with a rest interval](https://mujoco.readthedocs.io/en/3.3.7/XMLreference.html#tendon-fixed)
and verify the force curve. No active signal, pose or gravity reset.
Test symmetric engagement after 2.0 or 2.3 mm at additional stiffness
of 12 or 24 N/mm. End contact and travel limits remain active.
Record the peak elastic and stop forces, time on stop, limit impulse,
peak speed, energy stored and peak travel. These are design priors.

Repeat relieved F28b cases 1, 6, 13, 16, 31, 35, 47, 50, 53 with
both springs and gaps, fixed 104 mm R8 nose. These include largest
stick and mop reactions, earliest and later door impulses, and all
three difficult camera probes. Require nine completions with the
original limits, zero hard stop engagement and a lower maximum of
combined elastic and limit load than on the original guide. Rank
by largest load then margin to stop. Repeat the best qualifying
configuration on all sixty and the forty same interlock faults.
Compare critical impulses at 1, 0.5 and 0.25 ms. Never describe a
computed reaction as a verified component rating.

### F28d impulse detail · 2026-12-12

Use indices 31 and 35 for the startup and late dishwasher load
peaks. Include stick 1 with high stop reaction. Keep 200 Hz
commands, the complete motion, both original and selected springs.
Halve and quarter the 1 ms step, compare each with its nominal
trial, retain gate changes and require the same decision, peak
stop and elastic load within 20% of the previous step or within
1 N absolute, and travel within 0.3 mm. For the original guide
check peak stop load and peak spring load separately. A failed
numerical comparison blocks impulse sizing even if motion clears.

## F30a · 2026-12-12 · can the nominal motors fit?

The [manufacturer drawing and STEP](https://docs.waveshare.com/ST3215_Servo/Resources-And-Documents)
do not fully agree on the external depth. The imported model
has one invalid solid. Use both bounding measurements, the
larger in each dimension, plus a rounding allowance. A single
servo is at least 24.72 mm thick in its narrowest orientation.
The 11 mm rear plate in F28b does not locate the seven drives.
Make the package explicit. Check all seven motor boxes per arm
against each other, including ±3.5 mm guide translation and
assembly supports. Retain two 365 mm links. Put two yaw drives
beside the raised forearm, two pitch drives in a rotating fork,
two roll drives beside one jaw actuator, and use opposing racks.
Test 151 mm pivot to grasp center. Keep total link masses as
provisional ceilings. Split the modeled mass and inertia across
the actual axes, update gravity feedforward and use the new
offset for inverse kinematics and rate limits. Log gaps to the
fork and drive housings. Deliberate spindle, trunnion and rail
interfaces are mating volumes. Require 5 mm to fixed housing
outside the intended interfaces. Verify terminal gears and
running clearances separately. No claim of cable, strength,
thermal or mounting clearance from a motor box alone.

Compare against F28d selected springs. Keep the same seven first
M inputs, plus E load 31 and A stick 47 and 50, for both full and
stepped R8 pads. Require all ten outcomes per candidate under the
original gates. Show even invalid reset and reference outcomes.
Separate new geometric blockers, duty and known-state planning.
Run the full 60-case matrix on any viable version. Record any
changes as new experiments before further held-out assessment.

Reset check amendment before the first F30a trajectory. The
pair-distance query returned zero on four of eight test resets
even with more than 10 mm between bounding boxes. For this new
package use projections on the six face normals of the two
oriented enclosing boxes. A positive gap proves a lower bound on
separation. Flag any bound below 5 mm and inspect before assigning
physical collision. Preserve the previous solver for F28.

### F30b · 2026-12-12 · raise the drive deck

F30a starts 1 and 2 report actual jaw-to-yaw contacts, clearance
and duty failures during the mop stroke. Start 4 hits the yaw
housing again when opening the dishwasher. Start 6 hits the mast
while approaching the valve. Retain F30a paths and ten paired
inputs per hand. Change the beam height from 120 to 180 mm, put
the pair of yaw shafts at ±36 mm and 17.436 mm behind the pivot
for a 40 mm center distance to that pivot. Move the gear housing
floor to 145 mm and use a 50 mm half-width. Keep the same mass
ceilings. Check the projection gap also to both stems, pads, end
radii and the narrow strip, with the same 5 mm threshold. Record
all failures, including unchanged collisions outside the yaw
housing. Report the separate clearance, interference, slip and
duty outcomes per route. Apply the same gates as F30a.

### F27d · 2026-12-12 · refine the contact beneath the spread

The 44 mm nose reached 12.372 mm of pickup motion on the first
drop, just outside the 12 mm gate. The reversed arc lost its fold
in the same grip. Keep both 44 mm rounds, the two locked controls,
the solver stop with the powered roller and both untouched controls
(F27c indices 0, 3, 4, 5, 6, 9, 10). Repeat at 96 kHz on the same
10 mm mesh with order 2 and 4 pressure integration, followed by
5 mm order 2 at 96 kHz. Report whether the powered run reaches
the end, including the time and stage of any repeat stop. For any
viable hand require agreement of the full gate set, 2 percentage
points of drop and final projected cover, 2 mm in early relative
motion, 5 mm in both final spans and the F24e load limit. Recheck
the 20 point advantage with the same untouched solver. No geometry
resets, discarded contact intervals, or replacement of stopped runs.

Film the first arc R8, narrow near miss, reversed locked pass and
opposing locked failure (2, 3, 10, 4). Use full-speed uncut CUDA
originals starting before free fall. Require matching flags, coverage
within 2 points at both times, height and span within 5 mm, early
drift within 2 mm and peak drive within 20% for a matched repeat.

### F30c · 2026-12-12 · move yaw motors toward the elbow

The 180 mm case clears the local hand yet contacts both free shafts
during tilt. On the 120 mm beam move the two yaw motors 240 mm
toward the elbow. Allow a 46 mm wide belt cover above the nominal
30 mm square beam. Include that envelope in collisions and swept
housing tests. Reassign 30 g of the original 190 g case allowance
to the cover. Retain all F30a pilots and thresholds. Record the
modeled pulley spacing, interference pairs, load levels and
clearances. Keep the existing grip, diameter, paths and furniture.
Follow with one separate approach for the sink. The projected
upper-arm clearance at the mast is −0.93 mm near the 251 mm
valve approach. With identical times, an approach at 271 mm
predicts 7.97 mm. Repeat M for both hands with only this waypoint
changed. Test the actual dynamic pose against a 5 mm mast margin.
Measure all complete trials, including failures, before promotion.

## F31a · 2026-12-12 · a second free article under a released stack

Test stacking independently from folding. On the same bare
600 × 800 mm support, place two separate flat 160 × 280 mm
rectangles at x = ±95 mm. Both start 0.35 mm above nominal
contact, neither fixed. Use separate material coordinates,
inter-piece vertex-face and edge-edge contacts and two empty
hands centered at ±84 mm. Move the negative-x sheet over the
positive-x sheet. Never replace either state. This is a partial
stacking task with known poses, neither a fold nor an entire
chore. Compare a no-touch control with two strategies. Pinch
the middle, lift 129 mm and center above the receiver, or pinch
1 mm from the forward edge, lift 194 mm, carry it past the
receiver's near edge, then progressively lay it across the
surface. Compare 44 mm locked, driven roller, 104 mm R8 and the
stepped R8. Keep identical dry friction and constitutive priors,
10 mm material pitch, second-order contact subdivision, 48 kHz
and 88 N s/m closure damping. Include all gate failures.

Screen reference reach and speed as in F24 with the F30 palm
offset. Keep all solver and loaded speed checks, measured
hold and carry occupancy ≥90% for each pair, no 60 ms loss,
early grip motion ≤12 mm, lift the entire moving sheet ≥10 mm
above support throughout a 300 ms dwell, no direct grip on
the receiving article above 0.05 N, measured clearance ≥80 mm
and last 500 ms touch ≤0.001 N. Require lower article maximum
rise ≤8 mm and mass-center motion ≤10 mm, final upper center
error ≤15 mm, pointwise p90 registration ≤30 mm, each coverage
≥90%, intersection over union ≥70%, ≥80% nominal common area,
and upper sheet above the lower by ≥1.5 mm on ≥97% of overlapping
area. Compare exact linear height raster tests at 1 and 0.5 mm
pitch, with ≤1 percentage point change in all area fractions.
Height variation ≤20 mm, p95 final speed ≤50 mm/s. Keep the
passive trial outside active counts and require no touch or
spontaneous overlap. Plot all overlap, order and lower drift
measurements. No reliability inference from these nine starts.

### F29c · 2026-12-12 · how far should the narrow tip project?

The 18 mm distal step passed 57 of 60 selected rigid-object
commands. Unload 24000 crossed 10 mm of drift in M, E and A.
Retain these three inputs, the other M unload, first M load
and first M wash. Use F28b unchanged. Keep the 44 mm wide R8
nose and the 104 mm backing. Move only the shoulder between
them. Compare 10, 14, 18 and 22 mm of narrow material measured
from the front. Keep the 65 g mass and calculate its distribution
from the solids. Include the original 18 mm shape as a matched
control. Do not alter initial grasp height or force. Also test
the 24000 M unload with each shoulder on the remote drive and
secondary spring. Use identical numeric geometry on the Warp
rig for any profile advanced to fabric tests.

Retain 10 mm allowable slip, all prior task gates and all
failures. For the dishwasher measure signed motion in dish
coordinates at peak error, normal loads and pressure span on
the backing, straight strip and end radius at 200 Hz. Compare
normal impulse fractions and drift. Rank profiles with all
commands complete by worst slip, then longest narrow end.
If no profile passes, re-evaluate depth of rim engagement and
jaw alignment before changing force or sensing. Verify any
choice across all 60 development routes with the same hardware.

### F30d · 2026-12-12 · provisional packaged development matrix

The full-width remote yaw design cleared nine of ten cases on
the original paths. The 271 mm valve approach cleared the one
remaining collision. Retain both histories. Repeat all sixty
F28d development cases on the motorized envelope with the same
guide, 120 mm beam, 151 mm palm, remote pair and secondary springs.
Change only the valve waypoint for dish washing. Check the 5 mm
mast and housing limits, contacts, engagement, tracking, duty
and all prior vetoes. Check matched pilot repeatability by
event and metric. No extra independent starts from duplicates.
Run the identical matrix with any F29c profile passing the
registered full comparison. Keep every failure in the route table.

## F32a · 2026-12-12 · measure jaw speed before sizing a rack

R1.3 still has two identical force-limited motors constrained
to the same jaw displacement. Their electrical speed is
unbounded. Reuse the ten F30c full-width inputs with the
271 mm valve path. Add measurement alone. Require exact agreement
of simulation asset hashes and prior physics metrics with the
corresponding F30d rows. Collect half-aperture and derivative
every integration step using the mean of the two slide joints.
Compute equivalent motor torque from the sum of both efforts,
10 mm pitch radius and 82% assumed efficiency. Measure total
motion, peak speed, time over 40 mm/s and over the ideal free
speed, peak and RMS torque, time outside a linear DC effort-speed
envelope, maximum positive mechanical power and peak engagement.

Use the [nominal 12 V data](https://docs.waveshare.com/ST3215_Servo)
as limits for a design screen. Require ≤40 mm/s per side,
peak motor speed below 60° per 0.222 s, RMS torque ≤10 kgf cm
and no positive motoring beyond a straight line between
30 kgf cm stall and unloaded speed. Stall is only an endpoint
for the diagnostic. It does not establish allowable pulse or
continuous output. Check travel ≤54 mm per side for the shorter
guide proposal. Retain the original 60 mm physical stop in the
audit. Report stored elastic or externally driven motion separately.
Any failure blocks promotion even if task contacts passed originally.

F30d follow-up dated 2026-12-12. Both the 10 and 14 mm tips
passed seven screens, with the 10 mm tip ranked first. Preserve
both 60-case geometric comparisons. The F32a audit supersedes
any interpretation of these as motor-feasible runs. Do not
combine speed-unconstrained outcomes with later actuator tests.

## F32b · 2026-12-12 · voltage and joint damping under load

The floor-tool audit exceeded 580 mm/s at a rated no-load
47.17 mm/s. Use a first-order approximation for a loaded 12 V
motor. Retain identical reference timing, 36 N available force
per finger, 10 mm pitch, 82% efficiency, 40 g reflected inertia,
physical contacts and opposed jaw equality. Use the same voltage
on both halves, split the speed-dependent damping evenly
between them, limit each half to 36 N and cap command voltage
at 79% of nominal. A hypothetical local current loop compensates
counter EMF using measured mean speed at the integration interval.
Check the difference in jaw travel explicitly. No velocity or
state projection. Torque control bandwidth is an unverified
requirement. Compare against F32a's ten starts, including all
timing conflicts and stops. Test command validity, jaw travel,
loads and all prior gates. Reject any active trial with a
failed task gate or actuator audit.

A free-motion calculation uses a 149 g slider per jaw, 18 N s/m
damping and 0.28 N friction loss. Compare applying damping through
a shared tendon with identical voltage applied at each coupled
slider for 1.07, 12 and 36 N at 1, 0.5 and 0.25 ms. Require
peak speed ≤40 mm/s and <1 mm/s change in steady speed. Record
all 18 combinations. Test convergence separately in contact.

### F32c · 2026-12-12 · separate approach time from contact force

The first mop and stick with voltage limits respectively missed
the pickup deadline and pressed the simulated trigger 2.011 mm
before permission. The 32 to 4 mm plate closure alone takes
at least 0.75 s per side at the voltage-limited free speed,
versus 0.45 s available. Keep aperture, contact thresholds, paths,
force, low-effort probing and all interlocks. Add 0.65 s at rest
before motion on all non-probe grasps and 0.65 s for opening
before withdrawal on every grasp. On the stick keep the existing
2.50 s probe interval. Move grip measurement windows with the
motion start. Keep the other guards timed relative to command
issuance, including the 170 ms switch-off check. Repeat F32b's ten
cases. Keep the 60 s sink and 150 s appliance limits.

Test a low-voltage approach to the trigger separately. At 1.07 N
requested, vary only the motor voltage ceiling of the upper hand
during the probe, at 79%, 55%, 35% and 22%. Repeat the known-state
31000, 31098, 41066, 41095 starts and the two camera starts from
F32b. Stop at the full-force compression check. Log time and
speed at 0.1 mm trigger travel, peak trigger travel and time, jaw
loads, seating and final aperture change. Require every earlier
gate including 1.8 mm early travel, 2.0 mm activation, 0.9–4.0 mm
compression, speed and torque. Select an all-clear variant by the
lowest observed maximum early travel then fastest permitted speed.
If none passes, inspect seating versus travel before changing
the arm. Test sensitivity at 0.5 and 0.25 ms. Keep all starts.

### F31b · 2026-12-12 · does the stack survive refinement?

Repeat the two pickup sites for the full and stepped R8 fingertips
and the marginal center result for locked rollers. Preserve all
of F31a's loaded limits. Use 96 kHz on the same mesh and order,
then compare 10 mm with order four against 5 mm with order two
at the same nominal pressure spacing. Require the same passed gates
and events, ≤5 mm change in upper center, lower drift, p90 and
lift, ≤5 percentage points in overlap and ordering, ≤2 mm local
slide and ≤20% or 0.5 N in peak jaw force, whichever is greater.
Check the 48/96 kHz pair, pressure change, and mesh change
separately. Keep all discrepancies. Film the powered middle
roller, full and stepped middle grips, locked leading grip and
full leading grip. Trace hand contact and lower motion on the
live solver. Do not add repeats to task counts.

### F29d · 2026-12-12 · match the physical shoulder on fabric

The two shorter 10 and 14 mm projections advanced past F29c's
rigid screen. Repeat the F29b stepped 18 mm fold and spreads
under the two shorter lips. Use both signs of dropped double
arch, the same grip spans, 48 kHz and 10 mm mesh. Compare
by achieved clean release, fold registration and spread. Also
repeat the F31a center and leading stacking commands at both
depths. Require all prior gates. No adjustment for missed grips.
Where eligible refine at F31b settings.

### F32d · 2026-12-12 · shorter steps on the home switch

F32c selected 22% of nominal voltage, with a 1.652 mm worst
premature travel on six attempts. Compare both that and the
original 79% at 0.5 and 0.25 ms. The modeled compensator still
runs at the integration rate, so this measures combined solver
and loop sensitivity. Compare activation, abort, voltage, speed,
onset, and travel independently. Require equal gate results
and ≤0.10 mm difference in peak early displacement, 0.25 mm in
compression and 2 mm/s at first 0.1 mm displacement. Retain the
1 ms tests, including failures. Use the 22% cap on F32c's three
complete stick runs at 1 ms to isolate release and carry behavior.
Successful early seating alone cannot qualify the electrical
loop. Require physical tracking under load and sensitivity to
a fixed feedback period before ordering or trusting the motor.

### F32e · 2026-12-12 · freeze the motor clock

The 22% ceiling avoided the early switch limit on all starts
but worst travel changed by 0.244 mm across integration rates.
The feedforward term is recomputed from shaft speed. A slower
update can brake the jaw for longer after contact. Hold applied
voltage constant for a fixed period. Continue evaluating motor
back EMF and reacting to contacts at every step. Keep arm and
tactile loops at 200 Hz. Compare 1 and 5 ms motor sampling in the
mechanical reference with 22% probe voltage. At 5 ms also test the
two generic ST feedback units of 0.0146 and 0.732 rpm with 0.1%
PWM quantization and a shaft encoder differenced every 5 ms.
Simulated speed feedback is instantaneous at each sample in the
first four conditions. Include quantization without assuming that
firmware delivers those rates or that the drive is lossless.

Use first nominal M 31000, worst early M 41095 and corresponding
camera attempt. Repeat all conditions at 1, 0.5 and 0.25 ms steps.
For each draw compare outcomes and increments as in F32d.
Retain the F32d gates, record actual applied duty, saturation
duration, speed error and early switch motion. Do not silently
drop failures to acquire. Use these comparisons to distinguish
a timing approximation from a demand for tighter speed or
load sensing. Follow any stable design with full loaded commands.

F32c correction dated 2026-12-12. The kitchen planner reconstructed
commands from a restricted input list that omitted the new dwell.
The first load produced identical measurements in both arms of
the comparison. The scrub scoring window moved without moving
the path. Exclude jawtime 3–7 from timing inference, keep them in
the attempt history, and repeat precisely those five starts as
jawplan. Assert that each reconstructed path preserves clock
settings. Record commanded grasp and release times and the
start of motion in the new evidence. No change to allowable slip,
accepted starts, tactile gates or other F32c criteria.

### F32f · 2026-12-12 · retained effort during a wet transfer

The corrected delayed load 23001 held through pickup. Slip crossed
10 mm at 57.72 s and the interlock stopped at 61.99 s. Two earlier
unbounded-speed 24000 trials on the 10 mm nose touched the plate
with the transverse carriage. Compare the full face and the 10
and 14 mm steps on both starts in M and E with the F32c corrected
clock and fixed 1 ms voltage updates. No perception inference.
Repeat the full M/E load at 0.50 and 0.25 ms integration. Match
the exact 10 mm unbounded-speed E unload for diagnosis alone.
Use the 200 Hz reference, 0.65 s extra dwell, the original wet
surfaces and all F32 task and motor gates. Check paper-thin
clearances explicitly. Report signed drift, backing and tip
normal impulse, contact span, minimum plate to guide distance,
moment of closest approach, force and aperture history. Any
unintended guide contact is a failure. Demand ≥2 mm guide margin
for promotion pending tolerance measurement. Compare pressure
during hold and initial loss with each run's own gate timing.
Do not use targets or measured forces as grasp constraints.

Add M/E 23000 on all three geometries after the light M load
also flagged slip, before any F32f attempts. Use the same gates.

### F30 and F32 · filmed repeats · 2026-12-12

Keep the three matched level mop housings on the first M pilot,
the 18 and 10 mm tips on the M 24000 unload, the 79 and 22%
probes on M 31000 and the stopped E 23001 transfer. Film all
eight original sequences with their original setup. The first
five illustrate geometry with unbounded speed. Compare events,
asset digests, initial conditions apart from the label and source
link, and original metrics before citing any repeat. Do not count
them as new samples. Use continuous shots before and after contact.

### F32g · 2026-12-12 · lower speed for a 200 Hz sample

The 5 ms motor clock failed all F32e cases. As a diagnostic on that
same low-inertia model, allow a longer steady approach at lower
voltage. Match the F32e 5 ms fine speed and differenced position
tests with the ceiling and window respectively 15% and 3.5 s,
11% and 4.5 s or 8% and 6.0 s. Preserve 1.07 N requested force,
sampling, trigger and timestep limits. Repeat all three steps
with the three F32e starts. Reject any early press or sensitivity
failure for the bench candidate. Reflected inertia and friction
are now independently suspect, so use this to establish control
sensitivity only. Do not advance a motor on this result.

### F32h · 2026-12-12 · refine the plate contact clock

The full-width 23001 M dropped the disc at 1 ms. At 0.5 ms
drift reached 13.09 mm. At 0.25 ms drift was only 0.66 mm. Keep
the motor loop fixed at 1 ms and arm at 5 ms. Complete the M/E
pair at 0.125 ms. Also repeat M/E stepped 10 mm 23001, M full
23000 and E full 24000 at 0.25 and 0.125 ms. Check both against
the previous coarser trials. Compare events, slip (≤1 mm change),
minimum spatial clearance (≤1 mm), RMS and peak normal effort
(≤20% or 1 N change, whichever larger), shaft speed (≤2 mm/s)
and all prior gates. Use 200 Hz contact sampling as in F32f.
Require paired completion. Keep coarse failures even where the
two finer trials agree. This remains a low-inertia diagnostic.

## F33 · 2026-12-12 · pendulum test of the motor assumption

Use the [Feetech 12 V measurements](https://github.com/T-K-233/bam/releases/tag/sts3215-12v-bam-data-v1)
and [BAM identification reference](https://bam.readthedocs.io/en/latest/usage/actuators.html).
This is one third-party servo and apparatus, firmware 3.10,
with four gains and measured encoder angles. The installed
part may differ. Keep the archive local. Check SHA-256, log
count and SI units. Reference individual logs by zero-based order
of sorted JSON paths. Do not infer fit from the all-zero load
channel. The published M1 and M6 parameters already used these
data. The tests are reproduction and sensitivity checks. Basic
ranges and final drop angles were inspected during protocol design.

### F33a · with power disabled

Use all 24 lift-and-drop logs. Take only the first unpowered
state as the initial condition and model gravity, arm inertia,
dry and viscous friction through the last observation. Assume
a uniform rod at the stated length with point tip mass. Compare
the M1 constant-friction fit, the M6 load-dependent fit and an
ablation that keeps M1 except for replacing its apparent inertia
with the F32 value of 8 × 10⁻⁶ kg m², from two 40 g sliders at
10 mm radius. This isolates inertia, a rod and tip remain present.
Score unsigned 100 ms motion error and full-trajectory angle MAE,
peak speed, final angle and identity of a drop (>0.1 rad travel).
Classify any >0.05 rad MAE or 100 ms error or wrong drop decision
as a failed model comparison. The 0.05 rad threshold maps to
0.5 mm at the proposed rack. It is already too coarse for switch
qualification. Use 0.5 ms steps. Repeat all at 0.25 ms and require
unchanged decisions and MAE within 0.005 rad. Show time traces and
errors by load. No forced state after initialization.

### F33b · powered tracking

Use all 97 logs including unloaded, low gain and disabled intervals.
Compare M1 and M6 with the published maximum internal target speed,
duty limit, delay, gain and offset parameters. Hold the most
recently issued measured target until superseded. Use nominal
12 V throughout, initialize from the first observation and update
control, angular inertia and friction on a 0.5 ms grid. Also repeat
at 0.25 ms for the no-load trajectory and all 0.61 kg starts at
gain 32. Require ≤0.05 rad MAE, ≤0.10 rad p95 error, ≤0.5 rad/s
difference between observed and predicted peak speed and the same
refinement gate as F33a. Report duty and equivalent effort beyond
catalogue stall separately. Fitted constants on a bench can imply
unphysical static extrapolations. Do not use those to increase
allowable torque or current for the robot.

### F33c · inertia check independent of the powered fit

Use 100 mm logs only to infer apparent inertia, constant and viscous
friction from unpowered gravitational motion. Regress the integrated
angular equation on 120 ms windows every 30 ms, using a raised
cosine with zero value and slope at both ends. Include windows with
at least 0.05 rad forward travel before the first turning point.
Use angle only, nonnegative bounded least squares, and gravity offsets
of −0.10, 0 and +0.10 rad. Report usable windows and residual torque.
Evaluate the three inferred plants on all 150 mm unpowered sequences
using F33a gates. Compare to 100 mm trajectories as training diagnostics.
The split is exploratory. Assess whether any inferred inertia approaches
the old slider surrogate. No motor purchase or actuation.

## F34a · 2026-12-12 · isolate the motor from first touch

F33 rejects the lightweight drive assumption. Use the packed R1.3
hand, the full rounded pad, a single output with two linked rack
slides, and the same six upper switch approaches as F32c. Run both
the M1 and M6 inertia and friction estimates with each of three
series spring laws per side. Compare a stiff 40 N/mm spring, a
linear 15 N/mm spring, and a 1.5 N/mm lead spring stiffening to
30 N/mm at 1.1 mm deflection. Use 45 µm lost motion either side
of neutral and 18 N s/m in parallel. Keep the rail damping. Use
the F32 catalogue torque-speed line, voltage ≤79%, 1.2 N m
temporary ceiling and 0.981 N m RMS limit. Additional load loss
assumes 82% rack efficiency. Do not use the M6 electrical fit as
a torque allowance.

Use 200 Hz local position requests based on 0.1 mm slide encoders,
one sample transport delay and a quantized 4096 count output with
a 1 kHz proportional loop (35 N m/rad equivalent before saturation).
These are design hypotheses. Slew commands at 29 mm/s per side,
4.5 mm/s below 1.2 N, seek 1.07 N before the switch test and
limit the working demand to 31.5 N per side. Allow 5.5 s probe
time. Log integrated spring effort, shaft torque and speed and
slider speeds. Flag >36 N transmitted per side, >3 mm absolute
spring motion, >40 mm/s on either shaft equivalent or jaw, >54 mm
stroke, drive curve violation and all existing F32 switch and
mechanical gates. An aborted grasp is incomplete. Preserve prior
flags on abort. No claims for peak force, thermal or firmware
limits until validated on the bench.

Score 36 attempts at 0.5 ms. Plot initial switch travel and paired
force versus compliance. Require the same decisions with ≤0.10 mm
change in early travel, ≤0.20 mm in gap change and ≤2 mm/s in
shaft speed at 0.25 ms before promoting a candidate. Compare
regressions and seating failures before retuning. Keep ordinary
surfaces as the default for subsequent cloth evaluation.

### F34b · 2026-12-12 · separate impact from sustained force

Only the staged spring seated the probe in F34a. All twelve
staged trials exceeded 36 N on the other arm. Match those twelve
at 29, 21 and 15 mm/s command slew and at 31.5 and 28 N working
demand. Reuse the original combination and run all 60 others.
Keep the same probe rate, switch time, gates, recorder and 0.5 ms
step. At each speed compare the effect of changing effort. Select
the highest working demand passing 12/12 and then highest passing
rate. If no setting passes, diagnose the worst event. Repeat the
selection at 0.25 ms against all F34a gates. Keep preliminary
plots and mark controlled perturbations separately from holdouts.

### F32i and F34c · 2026-12-12 · check physical clearances under load

F32f returned one −79.97 mm guide clearance during a known
contact on unload. Retain the original distance. Use an independent
projection bound between a solid cylinder and the oriented guide
box. For each tested axis subtract both support radii from the
projected center separation. Include the raw witness direction
only as another axis, the resulting distance still comes from the
two analytic supports. A positive maximum certifies at least that
much separation. Negative results require contact evidence. Record
minimum actual solver contact distance and maximum normal load at
the integrator rate. Compare with the 200 Hz bound. Repeat F32f
case 16 with logging only and require identical slip, geometry and
prior failure flags. The guide must remain ≥2 mm clear.

If F34b refinement passes, repeat the ten F32a motions with the
selected actuator using M1 and M6 at 0.50 ms. Match both the 104 mm
R8 and 14 mm projection fingers on each. Budget an additional
2 s at stationary pickups and releases except for the 5.5 s probe.
Preserve original paths, appliance sequence, water and collision
criteria, 150 s dishwasher cycle ceiling and all F34a gates.
Log transmitted spring effort separately from external contact
pressure. Inspect the first failures by stage. A light or heavy
wet transfer also needs F32h refinement before qualification.
This comparison probes the same mechanism from both mounted tool
and loose-object starts. It cannot establish free home use.

### F34d · 2026-12-12 · distinguish motor speed from contact release

During F34c the full pad on wash 42000 briefly exceeded 69 mm/s
on both plants. The M1 vacuum return on the camera-controlled
41066 and 41095 also left the switch beyond 1.8 mm at 170 ms.
Preserve their complete reference, starts, closure speed, probe,
timing and all limits. Measure the common shaft, individual jaws,
spring force, lateral guide, constraint reactions and switch state
from just before release to 240 ms afterward. Keep 2.5 ms samples
and the highest slide speed sample between them. The extra fields
must not change the baseline physics or common measurements.

In 16 full trials compare the original 15 mm/s bidirectional
slew with a 21 mm/s opening command, both with the prior
18 N s/m coupling damping and a 64 N s/m option. Test both
motor models on the wash, and M1 on each of the two affected
vacuum commands. This is a mechanism screen. An effective
64 N s/m would need hardware and temperature testing. Check
whether the strongest transient is in the shears between the
jaws, in their mean gap or at the motor. Include contact
reactions and retained slip. Test identical paths and constraints
at 0.50 ms. If a common option passes, prefer unchanged hardware,
then slower opening. Repeat the choice and baseline at 0.25 ms
for the affected starts, requiring ≤0.1 mm change in switch
travel, ≤1 mm in slip and ≤2 mm/s in peak shaft and slide rate.
If none pass before refinement, refine the baseline and best
by count, then worst speed. Investigate timing and support before
advancing. An open handle or the wrong release time is a failure.

## F35a · 2026-12-12 · repeat the same material trajectory

None of the four F27d filmed CUDA repeats met the replay gate.
The reversed locked success exceeded the 2 mm pickup motion
difference. The opposing locked case changed from failure to pass.
Isolate order sensitivity on exactly those four starts. Freeze all
forces, contacts, time steps, hand references and gate thresholds.
Use one code revision, 10 mm order 2 at 48 kHz. Compare ordinary
FP32 sums with an optional signed 64-bit fixed-point accumulator
at 2⁻³² N or N m. Keep FP32 force laws, velocities and FP64
positions. The gripper still uses F27c's low inertia and does
not establish motor feasibility. Both arms of the comparison
choose the smallest triangle ID for an exactly tied closest pair.
Force overflow, stale searches and rejected coordinates remain
failures. Round observational bins separately. Verify energy
gradients, momentum and work bounds on CPU before CUDA trials.

Run three identical interleaved repeats per summation and start.
No retuning and no reruns to replace failures. Record one running
SHA-256 per attempt of all material positions and rigid jaw poses
as little-endian doubles at 100 Hz, from 10 ms after drop to
withdrawal. Include number of observations and all task metrics.
Check exact equality of trajectory digests, outcomes and complete
metrics separately for each triple. Report changes in speed, memory,
power, slide, force and penetration. Compare with the earlier
filmed data separately, without mixing counts. Only time-complete
and bit-identical triples clear repeatability. Also retain the
F27d tolerance tests. Repeatability by construction addresses
summation order on this device alone. Mesh, constitutive response,
friction, sampling and material accuracy remain separate questions.

### F34e · 2026-12-12 · a moving shoe at the contact

The paired jaw backs briefly moved inward at about 70 mm/s on
wash 42000 as the shaft moved outward. Explicitly separate
the 65 g working pad from its 44 g stem. Allow each pad to
compress independently on a 40 or 80 N/mm axial spring, from
−0.1 mm free extension to 1.25 mm compression. Use 70% of
critical damping calculated from the pad mass. Keep total mass,
outer shape, initial aperture and contact materials. This is a
lumped, unmeasured pad mount. Compare the rigid reference on
the same switch and dish motions. The 21 mm/s opening command
helped both camera releases and reduced the wash peak. Hold
it fixed with the original 18 N s/m series damping.

Use full and 14 mm faces on wash 42000 M1, stick 41066 A M1
and 41095 A M6 at 0.50 ms, 18 attempts total. Keep all earlier
gates including 40 mm/s on the output, each rack and now also
the actual faces relative to the sled. Reject any face limit
excursion. Report pad deflection and absolute sample velocities.
For wash measure pad normals, contact count, plate and jaw speeds,
carrier travel and tray reaction around the release. At 200 Hz
throughout unsupported wash and rinse, require the p05 of
μ times total pad normal divided by weight to be ≥1.5 as well
as the earlier capacity check. This static grip proxy excludes
lateral brush and moment demands. Use actual slip and contact
loss for the full task. Check agreement against the rigid
reference before using further hardware changes. If results
depend on the integrator or pressure clock, retain as unresolved.

### F34f · 2026-12-12 · release at 4, 8 and 16 kHz

Halving the time step on F34d’s damped, faster opening dropped
the M6 wash release speed from 52.66 to 28.15 mm/s. Separate
a contact discretization error from a hardware overload. Use
the full uncompressed face and the 14 mm stepped face with M1
and M6 for 42000. Use the 21 mm/s opening with the original
18 N s/m coupling and the original rigid shoe. Replay all four
complete paths from reset at 0.25, 0.125 and 0.0625 ms. Compare
against F34e at 0.50 ms where available. Preserve the 200 Hz
arm, 1 kHz motor clock, 1 ms contact log and integrator-rate
sensing through separation. No changes to support conditions,
voltage or scoring.

Require agreement between each successive pair on all gates,
≤2 mm/s change in shaft and jaw peak, ≤1 mm slip difference,
≤20% or 1 N in either side’s mean grip and peak tray reaction,
≤5 ms in first clear time and ≤1 mm in final center. Report
release direction and separation path as well as speeds. If
the velocity peak scales with time step, examine sub-step
aperture changes and sustained speeds. Do not classify hardware
from one step size. The same grip may still need damped load
distribution after the contact test.

### F34g · 2026-12-12 · is a 26 mm penetration physically possible?

Washrelease 2 reported 30,240.65 N at one jaw 106.5 ms after
opening. Prior samples showed load effectively disappearing.
Keep the anomalous record. Repeat the entire stepped 42000 M1
trajectory with the identical 0.25 ms dynamics, logging exact
primitive poses before the time-step solution, raw contact norm,
direction and depth. For every reported overlap above 0.2 mm,
test the exact support interval on the plate normal. Translating
a pair by the interval overlap separates them along this normal,
so the minimum penetration cannot be larger. Store the worst
disagreement and the corresponding primitive poses losslessly.
A discrepancy over 0.1 mm or depth over 1 mm fails geometry.
Keep all later flags, including any downstream pressure or slip.

Compare the original native pipeline, tighter distance tolerance
(1 nm, 100 iterations), an alternative single contact solve,
legacy libccd and a 128-sided inscribed plate with explicit
analytic mass and inertia. Keep outer dimensions, reference, clock,
load, friction and enabled safety interlocks. The mesh loses at most
0.034 mm at 110 mm radius. In the support check the plate normal
is also an exact supporting direction for the mesh. Compare early
motion, output speeds, peak pad reaction, chambering in the tray,
slip and existing task gates. The alternative collision algorithms
may change the pressure distribution. Use as numerical controls
only. For any reproducible bad pair, isolate both measured transforms
and perturb their separation by known fractions of a micrometer.
Use [MuJoCo 3.3.7 collision conventions](https://mujoco.readthedocs.io/en/3.3.7/computation/index.html#convex-collisions).

### F34h · 2026-12-12 · contact error at known relative poses

F34g reproduced the anomaly on the right pad, including identical
30,240.65 N total. The original pair returned −26.000342 mm from
four contacts despite a separation translation of 0.000245 mm.
The legacy solve had a different failing pair at 14.2965 s.
Freeze both poses from contactcheck 0 and 3 before choosing
any new algorithm. For each use the complete model, zero speed
and no integration. Vary the signed outward separation by 0,
±0.01, ±0.1, ±0.5, ±1, ±2, ±10 and ±100 µm crossed with local
plate x rotations of 0, ±5 and ±50 µrad. Perturb the translation
first. Compare default native multi-contact, 1 nm and 10 pm
tolerances (100 iterations), native single contact, legacy
multi-contact and inscribed polygon. Evaluate all 900 poses
including algorithms in both locked MuJoCo runtimes. Both use
CPU narrow phase. The 4.1 comparison uses the CUDA environment
solely for its separate library version. Record all calculated
depths and contact counts, with the independent distance call
scored separately. Reject a configuration for a contact that
overstates possible penetration by >100 µm, a contact when
an axial gap exceeds 10 µm or missing a contact when a box
corner is demonstrably inside the inscribed cylinder by >10 µm.
The latter requires that much clearance to both planar ends
and the cylindrical rim. Apply the same 100 µm disagreement
criterion to signed distance and report separately. The selected
directions can miss other errors. No force or motion is scored
in the static test. Verify the unperturbed stored poses to 1 pm
for centers and 1e−12 for rotation entries.

Plot anomalies by tolerance and separation, retaining errors
in the legacy algorithm and any difference between contact and
distance APIs. Run the tightest necessary setting through the
dynamic checks at matched time steps before adoption. A solver
change that passes these poses still needs validation under load.

### F34i · 2026-12-12 · restart wet contact from rest

At 1 nm, both versions passed the 150 registered poses, including
both independent checks. Use this setting throughout the four
F34f complete 42000 starts at 0.25, 0.125 and 0.0625 ms on
3.3.7. Repeat the 0.25 ms quartet with 10 pm to check distance
tolerance and with the newer 4.1.0 CPU engine at default and
1 nm. The second environment uses CPU dynamics with a different
linked MuJoCo and numerical stack. Keep timing, mass, firmware
model, grip, backing and all task gates unchanged. Each trial
includes the independent F34g contact check. Require identical
original metrics on the F34g 1 nm case. Record signed extreme
per-jaw displacement rates over 1 and 5 ms windows in addition
to original single-step peaks. Compare all 24 results using F34f
pair tolerances and the F34g geometry gates. Report any change
in slip or gate under the solver change with the same prominence
as agreement between time steps. Separate numerical flags from
the physical test recommendation. Preserve the moving shoe as
a comparator only.

F34i implementation correction, 2026-12-12. The first 4.1 run
interrupted before the first step. The Python binding compared a
NumPy 3 to the capsule enum differently in opposite operand order.
Normalize geometry indices and enums to Python integers in the
clearance check. Verify capsule extents, grasp schedule and reset
in both runtimes. Retain the interruption. Resume with contactlib,
identical case list, in the same locked environment. No changes
to thresholds, timesteps or clearance checks.

### F28d · 2026-12-12 · how close was the size veto?

The four F28c repeats all involved size at the tray. Rerun these
four selected A starts and the next A start by index on each
route as controls. Use the same distinct physical cases, view,
frozen commands and existing 7 mm gate. Do not alter thresholds
or collect extra observations for control. Add diagnostics to
each existing frame. Retain its digest, candidate count, nominal
radius, 99.3 percentile, maximum, signed margin and the ideal
height of the oriented disc from the scoring pose. Keep all
truth out of decisions. Require exact asset digests, scores,
events, retry counts and metrics after removing the new recorder.
Log any difference as a replay failure. Tabulate the four
near-boundary sequences and their neighbors. Test whether
template error or camera sampling accounts for more of the
size margin. These diagnostic reuses never augment the 100
starts per task or authorize tuning on those starts.

### F34j · 2026-12-12 · complete loaded-hand regression

The small F34i screen shows a promising 1 nm solve but slip
moves by several millimeters across time steps. Treat the
following as development evidence only, including when the
other gates pass. Use the frozen 60-command F30d matrix. Cross
two faces (original R8 and 14 mm projected R8) with both M1
and M6 plants. Retain all 20 physical contexts per combination,
including the eight deliberately challenging switch starts and
two starts per mop, scrub, load, unload and wash route. Each
context has identical input for M, E and A apart from observation
mode. All 240 on 3.3.7 with 1 nm and 100 iterations, 0.25 ms,
15 mm/s closing, 4.5 mm/s low force, 21 mm/s opening per side,
31.5 N ceiling and fixed backing. Keep the second guide spring,
the 5.5 s switch probe and F34c transport schedules.

Apply the existing task and motor gates, including drive torque,
spring force, 40 mm/s on either slider and shaft, 1.8 mm early
and delayed switch limit, 2 mm plate-to-guide lower bound on
the dishwasher transfer, 10 mm slip and the 60 or 150 s kitchen
limits. Check nominal and observed grip separately. Apply F34e
fifth-percentile static retention ≥1.5 to the 200 Hz normal
reactions during unsupported rack transport between lift and
across waypoints. Retain the same test in wash. Record all
plate-to-pad overlaps above 0.2 mm as in F34g, extend those
geometry gates to the sprung brush capsules. In all four scene
types record the maximum contact depth over every pair at every
step. Flag depth over 5 mm for numerical inspection. Preserve
prior flags on early stops. Compare each completed group by mode
and sign of change, including resources, greatest loads and worst
margins. Plot matched failures and gaps. No exclusions or camera
retries beyond the original rules. Before choosing a face require
refinement, actual motor tests, and capability on loose cloth.
Independently replay the 28.49 N brush event of contactstep 5
using the extended recorder for localization.

### F34k · 2026-12-12 · recover signed endpoints and test the second engine

The existing final_mm columns are componentwise absolute position
errors. Their difference can understate movement across the tray
centerline. Keep the earlier data. For F34f and F34i, repeat the
12 original, 16 tighter, 8 newer CPU engine cases and the two
earlier F34e rigid washes. Add the signed displacement at the
same final 200 Hz contact sample. Match asset and digest of the
complete prior metrics, events and score after removing just this
field. Require exactly identical original numbers before using
a new coordinate. Use Euclidean distance between the two signed
positions and mark unmatched rows unresolved. A repeat of a
failed wash remains a failed wash. Do not count extra independent
cases. Store just checksums and signed displacement if unchanged.

Also refine the four F34i contexts on 4.1.0 at 0.125 and 0.0625 ms
with both distance tolerances (16 new motions). Keep F34f gates,
the signed recorder, brush and depth checks and the CPU-only
execution. Reduce CPU contention by assigning bounded pools to
the two engine environments. Isolate the CUDA process and VRAM
budget. The second runtime includes differences beyond collision
detection. Check the four 0.25 ms native pairs and each refinement
chain separately. Do not combine engines into a success rate.

## F36a · 2026-12-12 · can one drive model span wet and cloth trials?

Compare native MuJoCo (the accelerated environment's native CPU
library) and the new Warp equations on a symmetric rail bench.
Replay the same pulse on the Warp CPU and CUDA devices. Both
inputs use the delayed 200 Hz slide command, 1 kHz output servo,
M1 or M6 rotor and staged spring from F34j. Use 109 g per jaw,
18 N s/m and 0.28 N Coulomb loss per slide. Begin at 12 mm
per side. Close at 2.3 or 20 N demand starting at 150 ms.
Against a 3 mm per side test stop use 30 kN/m compression and
80 N s/m damping while in contact, truncated at zero force.
Request +2.3 N at 1300 ms, finish at 2 s. Include 4, 8 and
48 kHz integration on each device. No cloth or active contact
solver in this diagnostic. The test isolates friction, passive
spring effort, inertia and sampled control. MuJoCo's constraint
friction and projected dry friction have different near-zero laws.

Use `scripts.cloth_shaft` to register all 12 pairs on each
device. Report open, reversal and release histories, contact
times, peak slider and shaft speed, RMS torque, stable stop
load and final gap. Before treating a case as interchangeable
require maximum per-side position discrepancy ≤0.5 mm,
touch and last contact times within 10 ms, both speed maxima
within 2 mm/s and mean seated force within max(0.25 N, 10%).
Missing contact or failure to leave fails. Report independent
F34 duty, torque-speed, speed, stroke and spring flags even on
agreement. Require each fine result to meet the same tolerances
against its 8 kHz comparison and compare device extrema with
the same criteria. No exclusion or averaging over the two motor
hypotheses. Plot position error and speed, plus release phase.
These comparisons concern numerical portability. They do not
validate the actual drive.

### F36b · 2026-12-12 · passive closing force on an ordinary surface

The original guided cloth hands could apply force directly at
each slide. Test them against a shared shaft with paired opposing
racks. Start with identical 36 mm and 22 mm apertures and the
original 1 s closing schedule. Include both M1 and M6, plus
the direct-drive simulation control, at each width. Keep a full
R8 pad and a 14 mm shoulder cutback, 0.78 friction, 1.8 N
preload, one or two coincident free articles, edge at 1 mm inset
or center pinch (48 attempts). Keep the same nominal symmetric
motion, nominal pinch of 2.3 N, 58 N s/m reference damping and
48 kHz step. All use signed fixed-point reduction. Use the
old 40 g differential inertia only on the direct control.
The new configuration also couples the other directions and
adds the F34 transverse float and 120 g carrier. The contrast
tests the complete hand change. Motor effects remain confounded.

Log contact, acquisition, second layer displacement and loading,
pinch slip, release, clearance and settle under the existing
F24 criteria. Add 40 mm/s slide and shaft gates, 3 mm float
and all F34 spring and motor gates. Record every attempted case,
including numerically inadmissible geometry. Plot paired lift and
slip with slide, force and drive failure markers by layer and site.
Revisit duration before blaming a grasp that closes late. Repeat
promising and counterexample settings at finer resolution before
any recommendation. Keep the wrist guiding assumption explicit.

## F37a · 2026-12-12 · gain clearance behind the fingertips

The ongoing F34j sweep shows no measured carrier force in
unload 137, yet only 0.149 mm of certified gap at 69.645 s.
Five of the first eleven completed unloads have failed that
check. Investigate before changing the feedback. Rebuild both
arms at 151, 155 and 159 mm nominal wrist-to-grasp distance.
Only extend the 24 mm finger stems by 4 or 8 mm, preserve the
8 mm overlap with the pads and move the tips and TCP together.
Add 7.33 or 14.67 g per slide by scaling the assumed 44 g stem
mass with length. Charge both arms, gravity compensation, body
inertia and lever arm. Keep the original 18 mm deep moving guide
and its 3 mm transverse play. Recompute IK and the speed plan
for the new tool center with no retuning of object locations,
guide, contacts, spring, motor or feedback.

Register 36 trials on F34j cases 132–143 of the first unload.
Preserve both faces, M1/M6, M/E/A, 1 nm contact at 0.25 ms.
Use the old gate set, 2 mm analytic bound at 200 Hz and
force monitoring each step. Match each 151 mm trial back to
F34j on asset, metrics and events except for new measurements.
Independently bracket the true minimum plate-to-carrier distance
during transfer over all integration samples. Enclose it between
support-plane lower bounds and separations of points in the two
solids. Target 0.010 mm interval width, flag unresolved comparisons
and retain the historical checks. A lower bound under 2 mm alone
cannot establish physical contact. An upper bound under 2 mm
establishes inadequate margin for the simulated geometry. Record
when the interval is tightest and the transform and points at
the closest observed pair. Plot all three lengths by motor and
mode including failures, grip, rim motion, duty and finish time.
Treat these as exploratory and unpaired if an input changed.
Require all gates and the integration-sample margin for a
candidate. Prefer the shortest passing option per face. If one
passes, repeat it on the other unload, two loads and other tasks,
then refine timing before promotion. No changes to the furniture.

## F37b · 2026-12-13 UTC · direction at a sprung brush

F34j brushcheck reproduces a 28.488011 N peak at 14.502 s.
Reconstructing the rail and plate from the saved position reveals
one contact normal opposite to the two others on the negative
rail. It carried 13.183737 N. Verify contact generation independently
of dynamics. Do not subtract the outlier from a solved motion.

Use the existing 15 signed translations along the plate axis and
five local rotations from F34h, including zero. Move the dish
first, then rotate about its local x. At each of 75 poses inspect
both rails for native original, 1 nm, 10 pm, single contact and
legacy settings on both CPU engines. Keep the actual cylinder
and capsules and the exact position signature. Include an
independent distance calculation from the capsule centerline
to the capped cylinder. Minimize over the entire segment,
subtract capsule radius and use the axis from the closest
segment point toward the cylinder as the reference normal.
Account for either order of solver geometry IDs. For each pair
also check the returned normal against the radial direction
from the segment to its reported contact point.

For this shallow region reject a reversed contact, cosine below
0.99 against either direction, missed overlap or spurious contact
beyond 10 µm, or maximum penetration depth differing from
the analytic value by over 10 µm when contact is reported.
Keep diagnostic distance API errors above 10 µm separate.
Require the analytic segment-to-cylinder distance to be positive
and the first pose to reproduce the witnessed directions, count
and depths at 1 nm solver tolerance on 3.3.7. No dynamics,
reaction magnitudes, time-step claims or safety credit from
the perturbation grid. Tabulate both sides, signed offsets and
angles. Plot the worst cosine and separate the abnormal force
from the historical 20 Hz or 1 ms displayed signals.

### F37b observation-rate correction · 2026-12-13 UTC

The existing brush display at 20 Hz does not publish the force
maximum. Source inspection shows a 200 Hz load monitor, a
rolling 5 ms mean and direct integration-step peaks. The
1 ms logger records jaw motion. Keep the registered directions,
distances and limits. Report the 200 Hz and 5 ms brush observations
separately against the original 0.125 ms event.

### F37c · 2026-12-13 UTC · live direction checks across wash routes

Contactstep 5 and loadedhand 173 both show one rail with a
reversed direction among three contacts. Attach a read-only
observer to every active rail and dish-pad pair. Use the vector
from the capsule centerline to the contact point for all brush
pairs. For contacts whose midpoint is at least 1 mm inside
the plate rim and within 1 mm of either flat face, also require
the correct plate-normal direction. Count off-face and near-edge
contacts explicitly. They cannot clear that second check. Reject
any available direction cosine below 0.99, count negative
projections separately and retain the least aligned contact
with forces and geometry. Keep the existing pose, load, geometry,
20 Hz video, 200 Hz control, slider, voltage, grip, brush and
placement criteria. No outlier removal. In the 250 ms release
window record both the original first sample below 0.05 N per
side and the first permanently clear sample through its end.
Report recontact count and peak at any later touch. Keep first
clear as the F34f gate.

Repeat the 12 seed 42001 cases of F34j in 3.3.7 with this
instrumentation. Require bit-identical assets and prior metrics
after removing only new fields. Also run all 24 washes across
both seeds, M1 and M6, both fingertips and all three modes at
0.25 ms, 1 nm in the native 4.1.0 CPU environment. Check the
same dishes, assisted rails and full route. Match each to F34j
by its exact case, preserving the loaded reference and software.
Plot the number of inconsistent directions, peak and 5 ms brush
loads, slider rates, drift and first versus last release. Retain
any aborted trials. These remain development starts. A hardware
claim needs the same numerical refinement and physical data.

#### F37c continuity · 2026-12-13 UTC

The original 4.1.0 batch finished cases 0–7. Case 8 stopped in
the first vision observation with a binding TypeError. Preserve
the eight results and the interruption. Use `wetray` to run
only 8–23 with the same inputs. Pass an empty normal buffer
argument to the newer ray function. Check against a 1 m plane
in each runtime and the existing noisy tool test. Leave all
gates intact. This revises the recorder and software interface
only.

### F37d · 2026-12-13 UTC · rim contacts and manifold size

The worst saved poses from wetlib 0, 1 and 6 show oblique
normals near the rim even though depth API and analytic gap
agree. Exploratory single contacts aligned with the geometry.
Register both 1 nm contact modes on wetlib 0 and 6, the first
unloaded and first positively loaded oblique direction in case
order. Apply F37b's static perturbations and require the exact
worst contact on the original manifold. Also compare all 24
matched F37c motions on 4.1.0 at 1 nm and 0.25 ms, disabling
the optional multiple contact calculation globally. This can
change the gripper patch as well as the brush. Require all
prior gates, particularly retention, slip and valid directions,
before recommending a mode. Compare raw and 5 ms peak load,
slip, slider speed, time of final release, grip and placement
and plot the trade against direction faults. Treat early stops
as failures and unavailable metrics separately. Retain the
auxiliary-rail classification. This diagnostic cannot establish
a handheld cleaning result.

### F37e · 2026-12-13 UTC · continuous approach to the limits

Record the full F34j E-mode wash on 42001, M6, with the
28.60 N brush event and a slide overrun. Pair with its
stepped-face counterpart (173 and 175). Use stempilot 0
and 1 for the smallest F34j gap on 24000 and its 4 mm
extension. Keep all starts and flags and the exact MJCF.
Only the view, labels, recorder and display fields change.
Require identical scores, flags, event times, complete
metrics and asset hashes. These four recordings repeat
chosen tests without adding reliability trials. If a recording
disagrees retain the new result separately.

At 20 fps show the running 4 kHz brush and right-hand slide
peaks and the 200 Hz minimum gap bound during the transfer.
Compare the trace endpoints with the ledger. Inspect the front
face at 14.25 and 52.10 s of each wash and 69.65 and 69.40 s
of the unloads. Keep any interrupted take. Include both the
full task and detail view, simulation mode, ID, time and speed.

### F37f · 2026-12-13 UTC · localize the rail change

A global single contact solved both F37d rim grids but failed
all 24 motions. Test the same 4.1.0 narrow phase with multiple
contacts disabled for exactly the rail1–ceramic and rail-1–ceramic
pairs. Leave all other geometry and physics settings alone.
Use the public collision table in the serial worker only.
Check both shape names and types. Restore the prior entry on
normal and exceptional return. Verify that the same model
outside the scope and a second model inside it retain their
original contacts, including the pad contact patches.

Start with F37d's two 75-pose grids. Both rail pairs must match
the single-contact data exactly and meet F37b's direction and
depth limits. Then retain all 24 loaded motions at 0.25 ms,
1 nm and 100 iterations and meet F37c criteria. Record dispatch
counts to both rails. Report early aborts separately and reject a
completed scrub that reached neither rail. Compare the coupled
load, slip, clearance and recontact to the multi-contact and
single-contact cases. Preserve the same selection order and
inference rules. Refine the four seed 42000 reference motions
from 4 to 8 to 16 kHz with signed endpoints and the F34f limits
if successful. Keep the original first-unload criterion for
comparison. No hardware inference from the contact substitution.

### F36c · 2026-12-13 UTC · actuator-limited reference timing

F36b case 4 is still closing from 13 mm gap at 1.61 s,
compared with 3.5 mm on the direct comparator at the same
sample. Both lifted the leading ridge near 2 s. The first
then lost it. Center cases 16–17 did retain the cloth. Use
all eight M1 36 mm opening starts (full and stepped, center
and edge, one and two layers). Record the original schedule,
then add 1.4 s stationary dwell before lift, or extend the
closing trajectory from 1.0 to 2.4 s without the extra dwell.
For both slower trials extend reopening to 1.65 s. With
17.6 mm requested motion per slide the quintic reference
peak is 13.75 mm/s at close and 20 mm/s at release.
Keep the command force, relative lift, hold and retreat
motion unchanged, including all F36b gates. No trajectory
feedback from the cloth. Paired slow routes each take 7.65 s.
There are 24 trials including eight instrumented repeats.
Retain failed grips. Compare the repeat score after removing
only the pre-lift sample and require identical states in the
recorded 5 Hz curve and identical event lists.

Add gap, ridge height, underside and 50 ms bilateral force
history summary at lift. Shift the original patch observation,
contact and slip scoring, initial material labels, dwell, hold
and final clearance together. A closed gap can still contain
no cloth. Diagnose a lost gather separately from speed,
excessive indentation and a double pick. Plot paired changes
in held height and retention versus jaw speed and separation.
Isolate time at preload by directly comparing dwell versus
slow closure. The original versus either longer motion also
changes the opening clock. Repeat promising conditions on M6
and finer meshes before a hardware conclusion.

### F37g · 2026-12-13 UTC · carry stem changes across tasks

Once all 36 F37a cases are packed, accept the shortest
candidate per face only if it passes all six positions in
that face's matrix. Require all task and motor gates, at
least 2 mm lower bound over sampled transfer motion and
at most 10 µm uncertainty in the distance calculation.
Confirm the controls reproduce prior outcomes and numbers
before accepting the contacts. Leave the 24000 start as a
development screen.

Test both choices at both 23000–23001 loads and at the
second 24001 unload with the same three observation modes,
both motors and the dense bound (36). Complete the remaining
168 floor and counter motions on 3.3.7. Match these to
F34j at identical settings. Run the 24 wash trials against
the separate F37f 4.1.0 local-rail control once all 24 have
passed. Retain the diagnostic checks and compute signed
positions. If the control falls short re-examine its
discrepancy before any recommendation. No mixing of engine
settings in the totals. Reject a start on any original flag
or failed new diagnostic. Plot the change in minimum gap,
grip ratio, slip, spring effort, speed, wrist duty, tip
margin and times across these matched contexts. Keep
interrupted attempts and all early aborts. Refine before
accepting the changed mass or choosing hardware.

### F35b · 2026-12-13 UTC · triangle or pressure sample

On start 4 the recorded maximum indentation is 1.72 mm,
below the 2 mm sample threshold, yet the combined gate fired.
For each of the four fixed F35a starts keep the same 0.5 mm
eroded-volume test at every step. Save the first violating
triangle at each tip in the fingertip frame, with time, ID
and face count. Break simultaneous ties by lowest triangle
index. Separately observe the first quadrature penetration
beyond thickness radius plus 0.5 mm. Keep the original flag.
Check the recovered triangle on the CPU. Compute the maximum
inward distance on that face over barycentric coordinates.
Use a feasible point and an enclosing set of tangent planes
to bracket it within 0.000011 mm in the recorded local frame.
At the threshold label any ambiguous classification as such.
Compare the maximum at the actual triangle quadrature sites.
A face crossing with no corresponding sample demonstrates
a spatial coverage limitation, even on a plausible render.

Register four instrumented repeats (sumrepeat 1, 3, 5, 7),
then the same with neighbor search every two steps instead
of five, then order 4 at that search rate and finally a
5 mm mesh at order 2, 96 kHz, refit two. The last comparison
jointly changes the time step and mesh and keeps nominal
pressure sample spacing at 2.5 mm. All 16 use signed reduction.
Require exact hashes, prior scores after removing only the
new fields and identical flags on the four repeats. Plot
drift, crossing count and first-event intrusion bracket,
contact sample maximum, pressure and travel between refits.
Preserve the previous numerical, speed and task limits.
The independent calculation checks the recorded local inputs,
without extending precision to the physical surface.
Continue past a failed pickup and retain numerical stops.

### F36d · 2026-12-13 UTC · refinement before accepting a center bite

The F36b samples include a failed full-width center grasp
and a successful stepped one at 36 mm. The two motor models
disagree on the two-layer full-width center. Keep counterexamples.
The free coupons measure 240 by 180 mm. Repeat the
following original F36b ordinals with their original motor and
109 g slides. Use 4 and 28 for failures at the edge. Use
13, 16, 17, 22, 37, 38, 40, 41 and 46 for center and two
opening widths, including 46 regardless of its outcome.
Use 96 kHz at order 2 on the same 10 mm mesh, then order 4,
then 5 mm at order 2. There are 33 new attempts. Keep all
stops, gate events and physical inputs. Compare each adjacent
step independently. Require identical pass and event sets,
≤5 mm change in held height, ≤5 percentage points in raised
mass and bilateral hold, ≤2 mm change of patch drift, lower
lift and lower center motion, ≤2 mm/s change in peak slide
speed and ≤20% or 0.5 N on each peak drive effort. If one
patch is absent the drift comparison fails. If both are
absent report the missing acquisition and compare the other
signals. Failed controls cannot qualify. Plot hold, lower
motion, peak effort and slip including every resolution.
If no choice qualifies, preserve timing and contact diagnostics
as development screens and proceed to solve the discrepancy.

#### F36b recordings · 2026-12-13 UTC

Select the stepped M1 edge failure, center single, full-width
double-layer center M1/M6 disagreement and stepped double-layer
M1 center (4, 16, 37, 38, 40). All start at 36 mm. Use the
existing rendering and inspection pathway. Record the plant,
layer count and actual gap in the trace. Require identical
assets, prior flags and task metrics for exact reproduction.
Retain mismatches and the original secondary F24 tolerances.
These five repeats have no independent reliability weight.

### F36e · 2026-12-13 UTC · interior starts on an unbroken table

F36b showed zero motorized edge successes but eight stepped center
successes. Estimate the smallest useful inset on a bare, flush
240 by 180 mm piece. Use the stepped 14 mm shoulder with the new
28 mm stem, 116.333 g per slide and the unchanged 120 g carrier.
Derive slide mass from the same reach as the rigid model and test
the integrated response. Use F36b's 48 kHz, refit five, 10 mm
mesh, 0.78 face friction and 5.6 s motion to isolate this change.
Match the eight motorized stepped edge and eight center starts
from F36b (two openings, one or two layers, M1 or M6) with the
extended slide. Add insets of 11, 21, 31, 41 and 61 mm to the
1 mm and 120 mm starts for 56 attempts. Command the same
approach, close and lift about the chosen position. Record
pre-lift geometry throughout. Both pieces remain unconstrained.

Retain the F36b gates and every stop. Plot pass and retained
mass versus distance, lower piece drift, slide motion and
pre-lift ridge. Report the lowest tested inset for which all
larger insets pass in both layers and motors, per opening.
Also report gaps in any apparent interval. Do not extrapolate
between samples. Use only an interior point with at least 10 mm
of adjacent successful samples on each side for subsequent
pose perturbations. Check surface friction, wrinkles, alignment
and refinement before using the result for folds. This screen
cannot qualify a particular home, article or acquisition method.

### F37h · 2026-12-13 UTC · plate release through withdrawal

The scoped F37f model unloaded briefly and recontacted in every
motion. Case 173 on the older 151 mm hand was still touching at
200 ms. Use F37g reachsink cases corresponding to 156–159 and
172–175. These include both motors and faces at 155 mm, reference
commands on seed 42000 and control disturbances on seed 42001.
Keep the full motion, all wash gates and 4 kHz native 4.1.0 with
local rail contacts. Run a 2 by 2 comparison per case (32 trials).
Vary the staged spring damping from 18 to 64 N s/m. Compare a
solid shoe with one on an 80 N/mm compression stage. Preserve the
65 g face allocation and the F34e face travel and speed checks.
F34e's moving face exceeded speed in a different solver. Count
every stop and excess here too. This is a diagnostic before
considering a compliant mount in the cloth model.

Keep the original 250 ms support statistics. From 50 ms before
opening to trajectory end also record per-pad contact every
integration step. Define a contact as load ≥0.05 N on either pad.
Track the first and uninterrupted unloading, return count, loaded
duration, maximum subsequent force and impulse of that force.
Report durations to unloaded for 5 ms, 20 ms and continuously
through retreat. Measure the separation of every pad, strip
and nose by projecting their support onto the plate axis
against the two flat faces. Take the smallest bound and require
opposite sides before withdrawal. A negative bound is inconclusive.
Retain the first sustained 2 mm clearance, minimum after withdrawal
begins and peak force on the return path. Reject any load on
withdrawal, absence of 20 ms sustained unloading or failure
to establish 2 mm margin at least 20 ms before withdrawal and
through its start. This margin allows the F37a position allowance
plus four 200 Hz control periods of quiet as a development screen.
No claim of a physical threshold. Compare the first 200 ms
summary to the independently recorded original exactly. The
unchanged repeats must match F37g assets, old metrics, flags
and event times after removing only new fields. Plot return
impulse, peak, clearance and face rate by configuration.

Select a passive change only if all original and withdrawal tests
pass and it reduces worst later impulse and peak without increasing
the worst slip by over 1 mm or worst slide or face rate by over
2 mm/s. Rank by worst impulse, peak and fixed face in that order.
Refine the retained configuration by doubling rates twice on
156–159 and the worst later force across 172–175. Require F34f
including its original first clearance check, also ≤5 ms changes
in sustained clearance and ≤20% or 1 N changes in later peak.
Use the larger of the two side loads for impulse. Count samples
at or above 0.05 N after the first light reading, as for returns.
Keep the force estimate separate from work or material damage.

### F37i · 2026-12-13 UTC · finger reach versus rim target

The 155 mm full-width M6 guide still comes within 1.620 mm on
case 153 of the previous load matrix. The dishwasher hand stays
horizontal through transfer. Its rear pad extends 52 mm down
from the TCP, 28 mm below the ideal rim when targeting 24 mm
above that rim. A 28 mm target reduces this ideal overlap to
24 mm. The moving guide extends 26 mm downward. The plate is
curved, so evaluate the actual transfer over each integration
step. An observed pose can differ from the reference.

Use all twelve second unloads of F37g at 155 mm, 24 mm target,
4 kHz as controls. Change reach to 159 mm, target to 28 mm or
both. Include 36 new motions in all modes, full and stepped
faces, same camera, motors, mass model and assisted setup.
Test the unchanged pose with added reach separately. Retain
every failure and F37g criterion. Require the same 2 mm dense
bound with ≤10 µm uncertainty in addition to the task gates.
Plot lowest gap against slip and support by motor, mode,
face, target and reach. Record the plate center correction,
closest instant, clock and thermal duty. Prefer the lightest
version meeting all gates with both motors, then the larger
minimum clearance and lower worst slip. If the unchanged
155 mm target fails, repeat any selected change on the
other 12 unloads and 24 loads before any recommendation.
Revisit the return path on a failure. This two-level constant
rim target is a reference command, independent of contact history.

## F38a · 2026-12-13 UTC · did the simulated wrist hit its limit?

F37g level mop cases 48, 57 and 59 report 4.926727 N m
and zero saturated fraction. Rebuilding the model shows
4.926726548 N m available on B and 4.832351124 on A.
The original counter used the nominal 5 N m for both.
Preserve every legacy record. Change future 200 Hz scoring
to use each joint's actual compiled force range. Report
the old counter alongside it in this diagnostic. Rebuild
the compiled bound for all F37g motions separately. An
axis maximum combines both arms and catches only sampled
frames. Label matching either cap a candidate unless it
exceeds the lower one unambiguously or a full-rate record
confirms. A quiet sample cannot rule out a pulse.

Re-run all 12 starts each on the 13.45 N vacuum (reachtools
24–35) and the 6.57 N level mop (48–59), 4 kHz, 155 mm,
both faces, M1/M6 and M/E/A. Require identical assets,
commands, flags and prior scores after removing only the
new observer, restoring the old counter and filtering the
new audit events. Keep all failures. At each step on all
six wrist axes combine the applied torque and velocity at
that solve. Reconstruct the unclipped position actuator
demand from compiled gain, bias, length and velocity.
Compare clipped demand to measured effort to 1e−8 N m.
Record maximum excess, hit duration, longest excursion and
the associated time and task phase. Plot the first and
worst episodes with the sampled and full-rate limits.
A task can pass through saturation. Treat any real excess
as a drive design failure in this screen.

Pair two estimated 12 V servos per axis. Use 1, 5/3, 1
reductions and 90% transmission efficiency, the [R1
hypotheses](../design/drives.md) with an explicit 10% loss
also on yaw and roll. At 50% and 60% worst share,
compute conservative shaft torque as joint torque times
share divided by reduction and efficiency. Use this also
under braking as an upper estimate. Compare simultaneous
signed torque over 2.942 N m plus shaft speed over 4.717
rad/s in absolute value to 1 and to a 0.79 duty allowance.
Check free speed, ≤2 N m per motor under either sign and
≤0.981 N m RMS separately. Use the exact constants already
in robot.rack. Apply both load shares to actual effort and
report the same checks on requested effort. Require no
violation of the conservative 0.79, peak, speed or RMS
screens to recommend the pair. Distinguish voltage demand,
braking and positive shaft work. This idealized DC bound
alone cannot identify electrical current, friction or
heating. Retain the perturbed mechanical gates. Measure
the effect of reflected inertia separately before selecting
a ratio or controller.

### F38a extension · 2026-12-13 UTC · both mop routes

The 240 digest-checked model rebuilds recovered twelve
additional matches on the 4 mm transition route, cases 72–83.
Here the peak equals the lower of the two pitch limits, so
the saved peak cannot identify which wrist reached that
load. Repeat the same F38a test on all twelve cases at
4 kHz. Use identical gates, assets and comparison, separate
the 4.58 N transition group from the two groups above and
show it on the same figure. Do not generalize this targeted
follow-up to the other 216 motions.

## F38b · 2026-12-13 UTC · paired gearbox inertia and drag

Before changing wrist control, repeat the twelve known-state
motions from F38a (24–27, 48–51, 72–75). This includes both
jaw motor fits and both faces, same perturbed robot, controller
and assets except wrist drive parameters. Use the same shaft
fit on the six wrist drives as on the jaw in each run. Replace
the per-axis reflected inertia with 2 J r² for two motors and
reduction r, preserving the explicit link and hardware masses.
In a second block also replace the assumed dry drag with
2 r times the bench-fit baseline, retaining the manufacturing
scale, and add mechanical viscous drag of 2 r² times the
fitted viscous coefficient. Leave velocity feedback unchanged.
The M6 value in this test is a lower bound on internal dry drag.
Use no fitted motor-current or load-dependent friction term in
this block. The fit comes from a different unit and only bounds
sensitivity. Leave the nominal position loop in place to isolate
passive changes before testing realizable motor authority.

Run these 24 changes at 4 kHz and retain F38a's drive and task
gates. Check all six installed inertias and loss values, identical
gain, effort clips, joint bounds and matched asset differences.
Tabulate task outcomes separately from the drive screens. Show
worst slip, active duty, torque excess, parking time at limit,
individual demand, base tip reserve, trigger, return and lost
contact, and show the three mechanical conditions by tool.
A persistent failure with the passive changes requires redesign
or an experimentally justified reference change before increasing
the controller scope. Preserve the original replays as controls.

### F38a recordings · 2026-12-13 UTC

Record the case with the largest request over the installed
limit and the highest per-motor applied torque for the 60%
vacuum share. Use wristlimit 10 and 17, B pitch and B roll
respectively. Keep the active arm's close-up until release.
At 20 fps show the largest request magnitude since the
previous image, applied effort at the same 4 kHz sample,
60% share of that demand and accumulated clipped time.
Keep sign, speed, sample time and installed bound in the
trace. Require the original MJCF digest, full scores, times,
and events including the observation-only flags. Verify
the peak in the trace and its frame against the original.
The last fraction after the final image remains in the
trial record. Count no independent evidence.

## F38c · 2026-12-13 UTC · trade torque for travel

The F38b passive transfer increased peak pitch demand to
5.647 N m and upper pitch clipping to 1.173 s. Keep both
fitted plants with drag and the 12 F38b reference starts.
Compare three transmissions on each. Use the heavier 60%
motor to size the joint clip at 2 N m times reduction times
0.90 divided by 0.60, then the same 0.95–1 production
draw. This changes the yaw and roll cap at the original ratio.
Use a capped stock ratio as the direct control. Keep each
controller gain, mounting mass, jaw and outer velocity command.
Retain F38a electrical checks on demand and achieved effort.
This is a gear screen with an ideal position loop. Test the
sampled drive separately.

| Name | Yaw | Pitch | Roll |
|---|---:|---:|---:|
| stock | 40/40 | 40/24 | 39/39 |
| pair | 40/40 | 44/20 | 44/34 |
| three | 44/36 | 44/20 | 44/34 |

Use external module 1 hypotheses at 40, 32 and 39 mm
nominal center distances with a direct remote yaw belt.
Update modeled pitch gear and pinion radii including a
1 mm addendum. Leave the other enclosed gear spaces at
the original gross envelope for this control comparison.
Mass is held by assumption. Actual fit, stiffness, tooth
forces and printed tolerances require independent CAD checks.
Use one motor turn with 0.05 rad margin each end, intersected
with existing travel. Index the new 44/20 pitch pair at
0.40 rad joint angle to cover the negative floor-tool
pitch and the positive quarter-turn required for cloth.
Keep all other centers at zero. Count any motor position
or target outside that margin as a failure. Keep every
other task and motor gate, including the 60% voltage bound
even if torque no longer clips.

With each transmission also change the 8 mop park references
by subtracting 3 mm from the existing +1.5 mm return term.
This asks for 3 mm total steady downward bias instead of
6 mm once the realignment term vanishes. Keep the 4.5 mm
bias during tilt out, let go at the original time and keep
all active stroke forces. This is a fixed pressure command
comparison, independent of perception. Include missing floor
contact or failed parking in the results. Total 60 changes.
Plot peak per-motor effort, voltage fraction, position margin
and slip against the original 12 with paired passive losses.
Evaluate the reduced pressure with the vacuum tests reused.
Prefer no duty, travel, force or task failures, then the
fewest changed axes and the largest minimum margin. Reject
any candidate that loses the quarter-turn cloth and door
postures. Recheck candidates on control and autonomous
disturbances, then verify gearing, authority and thermal duty
before changing the costed hardware.

### F36g · 2026-12-13 UTC · contact or nearby material

In F36d case 40 the held patch changes from 21 to 29 to
143 vertices across the 96 kHz settings. Its peak drift
changes from 0.53 to 9.96 to 7.67 mm. The maximum of the
two previously logged load-weighted tangential paths stays
below 0.52 mm. Add a retrospective table of those paths and
the share of normal load carried at initially loaded sites.
These tests use different observables. Do not change the gates.

Repeat cases 16, 22, 37 and 40 in each 96 kHz setting, 12
trials. They cover both opening sizes, both layer counts,
a failed control, the disputed bite and a large displacement
change. Use actual free faces and existing forces. Identify
upper-piece points on a 2.5 mm material grid by interpolating
within each solver triangle. At 2.08 s mark distances below
radius plus 2 mm and separately reconstruct the actual vertex
selection. Count loaded sites using the existing normal force
threshold of 0.1 mN anywhere within the open interval 2.06 to
2.10 s. Compare common loaded sites only at locations shared
by both quadratures. Report the Jaccard overlap and counts
by pad, also the common proximity set. Where both lack data
report empty, without inferring retention.

At 100 Hz from 2.08 to 3.35 s record the peak P90 change in
position relative to the hand midpoint and to each moving
pad for its loaded material. Save sparse IDs and individual
maximum excursions rounded to µm for identifying differences
on a shared set. Distinguish the P90 of individual maxima
from the peak of simultaneous P90. Report normal-force
weighted sliding, pad separation change and upper material
motion. Require original asset and event identity and exact
legacy metrics after removing only this observation. Compare
the reconstructed vertex score within 1 µm. Preserve the
F36d gate including 2 mm drift. Add no incompatible threshold
by substituting a different quantity. Plot the initial
neighborhood and loaded locations in rest coordinates, with
the common-set displacement shown alongside.

### F38c follow-up · 2026-12-13 UTC · yaw ratio

A 44/36 yaw cleared four M vacuum turns. Keeping yaw direct
with both other changes still clipped the lower yaw in all
four. The larger yaw ratio also reached 0.7985 of the bus
in two level-mop starts against the 0.79 gate. Reducing
return pressure failed ground contact. Preserve the original
6 mm bias and the unchanged vacuum. Test 42/38 and 43/37
on both arms, retaining the 44/20 pitch and 44/34 roll, same
24 known-state starts in total. Keep all limits and plot all
yaw alternatives at 6 mm. Compare simultaneously measured
angular velocity, shaft effort, clipping and remaining travel.
Prefer a common ratio with every task and drive screen met,
then the lower maximum demand fraction and the greater
travel reserve. Check all three poses together, including
the transition group. This follow-up was planned after
seeing the vacuum and partial level-mop results. If no
ratio qualifies, separate the roles of the two arms and
check the time scaling of active commands before considering
increased motor power. No change to the observed-state or
autonomy tests without requalification.

### F38c timing · 2026-12-13 UTC · fixed turn references

Lower A yaw at the stick turn needs 44/36 in four starts.
Upper B yaw on the bevel mop reaches 0.891 of the supply
at 19.05 s, stroke time 3.78, with that reduction. This is
the turn itself. All four ratios with increased pitch and roll
exceed 0.79 on the bevel. Preserve both identical wrists, the
full return bias and the fixed shape. Test slower floor strokes
with the same 44/36, 44/20, 44/34 wrist. Multiply the active
stroke clock by 1.20 and 1.40 over its original 2.0 stick and
2.5 mop values. Pressure, approach, reset and retreat retain
their own clocks. Use all 12 M motions at each factor.
The comparison uses no sensor conditionals. Measure clipping,
voltage and speed with simultaneous motor demand, slip, tip
margin, contact, active duty, reset and time to completion.
Keep all previous checks. Show A and B yaw separately.
Choose the shortest common passing time factor, then test
all 24 E and A cases at that factor before selecting a
sampled controller. If pressure or slip fails, localize the
phase with the same known state before considering a local
change to the time law. This is a timing study on selected
starts, with 24 new reference runs.

### F37i recordings · 2026-12-13 UTC

Repeat the only failed 155 mm control, case 153, and its
matched 28 mm target using A with the original 4 kHz step.
The render is the only change to the solver. Require equal
asset digests, events, times and metrics to feature either
motion. Compare the running 200 Hz video readout with its
own trace and the 4 kHz bound with the original analysis.
Do not infer the minimum from a 20 Hz image.

### F38c sensing follow-up · 2026-12-13 UTC

At 1.20 times the active duration the floor motion itself
passes 36/36. Adding the drive checks leaves four M1 lower
yaw clips lasting 4.5–5.75 ms on stick vacuum turns in E and
A. Repeat the same 24 observed motions with the 1.40 factor
already screened on M, all modes, hands, gears, poses and
checks unchanged. Compare per-hand actual and requested yaw,
active duty and turn time. Prefer 1.40 for a single common
setting only if all 36 pass. Otherwise keep the failing
examples and test yaw gearing separately. No change to the
controller or limits in this comparison.

## F38d · 2026-12-13 UTC · sampled wrist voltage

A position loop that can change joint effort every simulation
step can mask timing and quantization failures. Test whether
the F38c 44/36, 44/20, 44/34 pair on 155 mm hands remains
usable with a held motor voltage. Use its 1.40 clock on
the 12 matched M references. Include this comparison even
if the current E/A group fails. Keep the 200 Hz outer loop,
the actual joint limits, the passive estimates, the assumed
60% share, 0.9 efficiency and the same production draws.
No change to initial placement, gearing, grip or friction.

1. Hold a new voltage each 250 µs with exact feedback.
   Compensate for armature back EMF and check against the
   original implicit actuator. Use a signed PWM fraction
   bounded at 0.79, no rounding in this control.
2. Hold for 1 ms with exact feedback and voltage.
3. Hold for 1 ms with shaft positions and targets at
   4096 counts per turn, measured shaft velocity quantized
   at 0.732 rpm and PWM to 0.001. Repeat at 5 ms to
   align with the existing command cadence. Count centered
   positions at the indexed gear zero. Treat this as a
   local drive model, with no assumed means to deliver
   a 1 kHz loop over a shared serial bus.

The joint stall gain is the production-scaled pulse clip
times the 12 V stall rating divided by the 2 N m pulse bound.
For signed held duty d the solved request is that gain times
(d − r ω / ω_free). It is clipped by the installed joint
bound. The local command is proportional position error minus
velocity feedback, divided by that gain, plus measured
r ω / ω_free. Thus back EMF remains live between samples.
Account for feedback offsets once in the inner loop. No
position in radians may reach a voltage actuator as a duty.
Check reconstruction, phase and elapsed limits at every
solve. Save the worst signed three-channel window and per-axis
summary instead of long traces.

Require the full F38c gates, no unrounded drive beyond
the available command (half an output count allowed on
rounded PWM), no installed torque clip, no position or
target travel breach and per-motor RMS ≤0.9 A. Use a
linear current proxy of 2.7 A times the absolute shaft
torque fraction of the installed stall value. Include an
upper coincident two-arm sum for the 12 wrist servos using
the 60/40 split. Report peak current and excursion time.
These are estimates of torque-producing current. Idle,
electronics, voltage sag, braking, actual winding resistance
and paired load balance remain separate. Preserve oversight
of motion and drive separately. Show peak commanded voltage,
saturation duration, current and grip by task and rate.
A perfect electrical control must recover original outcomes,
peak effort within 0.05 N m and slip within 0.5 mm before
interpreting quantization. Select the slowest passing rounded
loop. Repeat on E and A, then M at 8 kHz with the same
inner and outer periods before accepting the change.
If neither passes, isolate velocity measurement and command
smoothing on the limiting phase before retuning gains. No
physical controller or thermal rating is inferred.

### F26c · 2026-12-13 UTC · initial reconstruction and speed abort

Sixteen F26a fits and three refinements stopped. The legacy
solver flag called "nonfinite" can also denote a speed above
10 m/s. Keep every stop. Before changing the material or
revisiting the held-out set, inspect the original calculated
and measured starting state on A3 slow hanger shake only.
The driven markers stayed below 0.194 m/s on the 600 training
intervals, but the original simulated maximum was 9.2 m/s.
Bilinear interpolation cannot represent out-of-plane slack
between measured markers. On the 17 × 25 grid it gives
local edge strains down to −6.32%. Test the hypothesis that
the burst comes from excess elastic energy at initialization.

Instrument the original force solver to distinguish a speed
abort, nonfinite arithmetic and accumulation overflow and
log the first step and peak through 50 ms. Limit this new
classification to the new tests. Preserve every F26a gate,
including 10 m/s, 4.5 mm search margin and fixed dimensions.
First repeat four hypotheses on the measured five-second
training prefix. Use settings 3, 7, 11 and 15 of the wide
search on 17 × 25 at 24 kHz, 33 × 49 at 48 kHz, and the
latter at 96 kHz. These cover both good slow-shake fits,
a stiffer bend and a directional fit. Retain the contact
search and membrane damping. Compare the existing bilinear
initial condition against a mesh fitted to the first frame
alone. Use paired CPU controls on the 33 × 49, 48 kHz
configuration for setting 3.

For the fitted start minimize discrete membrane plus hinge
energy at fixed first-frame marker centers, beginning at
the same interpolation. No fitting of rest lengths, forces,
later coordinates, material coefficients or measurement gates.
Use deterministic L-BFGS with at most 1500 iterations,
report final energy, convergence and unconstrained force.
Accept a reconstructed start for this diagnostic only if
every marker stays within 1 µm, the total elastic energy
does not increase, the opposing normals do not fold through
each other at rest, and the entire grid remains ordered in
projection onto the initial marker plane. Count optimizer
limits, projection failures and aborted trajectories. A free
shape between sparse markers is unobserved. Keep a fixed
0.5 s score exclusion and report whole-prefix diagnostics.
The two driver points are the only driven nodes in motion.
Inspect initial energy, free-node speed, strain, self-contact
and search range, free-marker RMS and tail, driven-frame
reaction, timing and first solver failure. Plot maximum
speed and error against both initialization and resolution.
The result can diagnose startup artifacts. It cannot validate
a different fabric or repair the historical scores. If the
initialization passes, apply these same two starts to the
previous 65 × 97 leader as a final convergence check.

## F38e · 2026-12-13 UTC · cross-task transfer

Use the passing F38d 5 ms count-based drive with the same
44/36 yaw, 44/20 pitch, 44/34 roll and passive estimates on
all 240 earlier 155 mm development motions. Retain the two
faces, both motor fits, prepared starts, original seeds and
M, E, A modes. Keep the same controller gains and motor
envelopes. Include all sensing failures. Retain the original
spring and rigid backing so wrist effects are isolated.
Use the 1.40 stroke clock for all floor motion. Reuse the
36 selected 4 kHz starts exactly from F38d. Run the other
108 floor and 24 scrub references under CPU MuJoCo 3.3.7.
Do not change the scrub routes or feedback. Check 24 loads
and 24 unloads at the F37i 28 mm rim goal with CPU 3.3.7.
Repeat all 24 F37g assisted sink cycles using CPU 4.1.0,
the same rail solver and signed center observers. Preserve
the independent runtime lock. Total 204 new motions.
Check every starting configuration can compile. If the new
gear travel excludes a reset, report it as a geometric
failure first. No silent replacement of failed starts.

Use all prior task, drive, support, clearance and contact
checks. Record every requested and achieved effort at the
same integration rate internally. Retain per-axis peaks,
time to limit, current proxy, shaft and command travel, 5 ms
demand windows, slip, pressure, tip and ground contact in
the compact measurements. Compare outcomes against the
matched 155 mm baseline under the earlier gates and report
new gate failures separately. Split results by mechanism
and mode. Plot minimum drive reserve, peak demand, thermal
proxy, duty and grip change by task. Neither the floor nor
kitchen study is a fresh holdout. Investigate any failure
on the same input using a known-state reference before moving
to additional autonomy. Preserve full independence between
assisted starts and the ordinary table tests.

### F36h · 2026-12-13 UTC · collision at the shoulder

The 21, 31, 41 and 61 mm partial F36e starts show a geometry
failure at either aperture despite no sampled midpoint coming
within the 0.5 mm intrusion limit. A conservative test at the
inside corner covers a slightly larger volume. Separate true
geometry events from that approximation. Keep every original
gate, including the conservative one. Repeat M1 starts 24, 26,
32, 34, 36, 38, 44, 46, 52 and 54. These pairs keep layer
count and position fixed and reverse aperture. Include ten
48 kHz repeats, then order 4 at fixed mesh and time, then
5 mm mesh, order 2 and 96 kHz. Keep refit every five steps.
The last contrast changes both resolution and time step.
Require exact initial assets, flags and prior metrics on the
observer-only ten after removing just the new crossing field.

Record the first flagged cloth triangle per finger. Give
the event time, number of distinct faces, first time any
pressure sample crosses, a point realizing the independent
lower bound and the deepest regular sample on the recorded
triangle. Treat a lower bound over 0.5 mm as confirmed and an
upper bound at most 0.5 mm as an overestimate for that first
triangle only. Otherwise label unresolved. Bracket positive
depth to within 0.000011 mm in the stored float frame. Use
an inscribed rounded end and split the wider portion into two
regions at the midplane. Above the root the distance to the
exposed inside corner is convex on either side. Clip to the
remaining planar constraints, then bound this distance at
the resulting vertices. Check against direct point values,
a closed-form corner and a crossing between samples. Plot
first event vs phase, intrusion beside sampled depth and
result by refinement. Never clear a run because one triangle
was overestimated. Retain all stops.

### F36f · 2026-12-13 UTC · inset interval and mesh alignment

The 22 mm opening passed all four starts at 61 and 120 mm,
with no neighbors sufficient to identify a placement for
pose testing. Keep the registered hand, movement and F36e
checks unaltered. Add 51, 71, 81, 91, 101 and 111 mm. Use
the same mesh phase relative to the material as 61 mm.
Treat 51 through 111 mm as a development grid. Include
56, 66, 76 and 86 mm for intermediate positions shifted
half a mesh step. Run M1, M6 and both layer counts at all
ten new positions, 40 attempts. Reuse 41, 61 and 120 exactly.
Do not introduce an opening or parameter retry.

A potential reference must pass on the tested point and at
±10 mm for all four starts. Among 61, 71 and 81 require both
±5 mm probes as well. Choose the smallest passing among
these three for any perturbation study. If none qualifies,
keep only the measured samples and diagnose first. Record
both drive and task flags, drift, contact and retained mass,
finger geometry, ridge, lower piece motion. Include all
stops in the matrix. A shift of grip position also changes
the real free length. Test a different mesh and orientation
before attributing a change to discretization alone. A center
grasp for separation need not be a workable fold path.

### F36i · 2026-12-13 UTC · from an isolated bite to two powered hands

Test transfer from the 155 mm slide to five bimanual motions.
Use a 240 × 320 mm flat half fold at the original 1 mm inset,
two opposite loose drops for spreading at ±78 mm hand spacing
from center, and 160 × 280 mm two-piece stacking with both
center and leading-edge paths. These paths predate F36e.
Keep the old edge as a failure control. Select no successful
inset from that study for folding. Use the depthcloth inputs
1, 3, 5, 15 and 17, the same unmodified horizontal surface,
14 mm cutback, 44 mm strip and no grasp linkage.

Set both openings to 36 or 22 mm. Hold 116.333 g per slide,
0.78 grip friction, 88 N s/m axial reference damping, 48 kHz
with order two on 10 mm mesh, fixed reduction, five steps
between refits and the same reference motion including
48 mm release. Compare a direct guide with 40 g reflected
differential inertia to the 120 g carrier and two M1 or
two M6 staged spring drives. There are two drives, one
per hand. No inertia is counted twice. The comparison
changes both the drive and carrier constraints. Thirty
runs, each with the wrist path checked at 200 Hz against
155 mm inverse kinematics, including 44/36, 44/20 and
44/34 travel. Command feasibility alone cannot establish
arm accuracy, housing clearance, tool or plate performance.

Keep every original task gate and every F36b drive limit
on each hand. Record interventions, first geometry events,
lift and bilateral contact, retention, drift, release,
registration, coverage, edge alignment, travel and motor
constraints. Preserve invalid starts and solver stops. Require
both motor hypotheses to pass a path before recommending a
powered grip. Require resolution checks and paired rigid arm
motion before treating a guided path as transferable. Plot
the five tasks by aperture and drive with flags, peak slide
speed and minimum held contact. Separate plate storage
from cloth stacking. Do not aggregate passes on different
article preparations into a full chore estimate.

#### F36h implementation amendment · 2026-12-13 UTC before powered or shoulder repeats

An analytic test failed on the initial GPU scan. For a root
at z0 and t = 0.5 mm, the supplementary box actually started
at z0 + t, leaving a blind spot. The simple offsets 0.4 mm
inside each material direction have distance √2 × 0.4 mm
from the exposed corner, yet the previous guard returned
zero. At 0.25 mm in both directions it should remain clear.
The old upper face check also reaches to the top of the
backing. Preserve that conservative test. The previous
explanation of an overestimate at the shoulder was wrong.

Retain the same force solver. Add an independent test in
both inside corners at every step. Intersect the face with
the box of remaining x travel and offsets 0 to t along
both axes, using the clipped triangle edges and the box
edges through the triangle. Check the squared distance at
their endpoints. Count the new region in the same intrusion
gate. The original score remains in the old ledger. Trace
the legacy crossing count and earliest time alongside the
new status on stepped observer runs. Preserve new failures
in assessments of reproducibility. Apply the correction to
the upcoming shoulder, material, inset and two-hand tests.
Older simulations retain their original replay sources.
Check against the independent clipped-polygon bound on
random triangles away from threshold, both signs and the
two analytic examples.

### F38f · 2026-12-13 UTC · valve wrist voltage

The first assisted sink transfer on seed 42000 reached a
0.798 rounded demand with M1 during the free arm approach.
It clipped to 0.79 for up to 30 ms. The periodic input
is a development failure even if wash and release finish.
The peak falls inside the 2.05 s free pitch rotation
from 1.36 rad to zero before the valve. The A-side drive
operates the valve, B retains the wet disc. Use the same
commands and limits except the time at which A departs
standby. Advance departure and the final side waypoint
by 0.10 or 0.25 s. This lengthens only the rotation segment.
Hold the push, hand release, drain and all dish targets
and times fixed. Widen the button-load observation window
to include the earlier approach. Preserve the camera veto,
gear, loss estimates, 5 ms feedback, voltage and load guards.

Rerun both face types, both motors and two sinks from
drivesink under M for each new schedule (16 at 4 kHz).
Both scenes use the same rail furniture. Only the disc,
contact conditions and variation differ. Do not claim
distinct homes. If all eight per schedule meet every existing
gate, prefer the least added lead whose maximum rounded
PWM ≤0.75. If neither reaches that design reserve, retain
the complete pass with the lower maximum command but leave
the reserve outstanding. If neither passes, diagnose first.
Apply that schedule to the 16 matching E and A starts at
4 kHz and repeat the eight M motions at 8 kHz. Check the
same 200 Hz command period and drive update at both steps.
Record all failures and compare control phase, timing, PWM,
shaft effort, peak current, valve contact, slip, wash, rinse
and brush loads. Plot identical starts, the cap and the
effects on release. Retain every prior event. Check the
order of valve and plate movements before accepting this
as a feasible command change rather than increased drive
capacity.

#### F38f recordings · 2026-12-13 UTC

Capture case 158, M1, stepped, known-state at the original
and selected 4 kHz command. This is the candidate finger on
the first failed valve condition. Each clip covers the full
wash. Report maximum absolute quantized A pitch request since
the preceding frame, actual held duty at that peak, cumulative
clip time and button travel or slip. Check peak value, sample
time and last accumulated clip time against the original
records. Require every original metric, event, intervention,
asset digest and result to match. CPU 4.1.0 with offscreen
NVIDIA rendering and frame guards, two workers maximum.
Retain any failed takes.

### F38g · 2026-12-13 UTC · serial traffic and delay

The held-input model acquired feedback and applied its command
in the same step. Test an implementable schedule hypothesis
on the live rigid simulation. No electrical interface is used.
Assume two independent 1 Mbit/s TTL buses with six wrist
servos each. Read position and speed individually, then send
one synchronous duty write. Use 250 µs slots and a final
500 µs slot for compute, transmit and response of the bridge.
In each cycle, retain the 200 Hz target at the beginning.
Read each pair consecutively at the start of its two slots.
Average the two quantized shaft readings in a common sign
convention. Apply all commands at +2.0 ms and hold through
the next write. Angle offsets and equivalent pair losses stay
as in F38e. This isolates sample age and command delay,
without modeling two independent rotors yet. Poll yaw, pitch,
roll in order. Assess a second order with yaw last. Stress
with 500 µs read slots, original order and +3.5 ms application.

Jaws retain the original 5 ms local reference and 1 ms inner
clock. Test two separate jaw buses, +0.50 ms from encoder read
to applied PWM. Also test sharing one extra bus with A read
at 0, B at +0.25 ms, joint application at +0.75 ms in every
1 ms cycle. Use two dedicated slower jaw buses with +0.75 ms
each under stress. All start from zero voltage. Verify achieved
timing and continuous holds. Record packet bounds with and
without optional synchronous feedback. No assumption that the
stock firmware actually provides fresh readings at this rate.

Four zero-delay plumbing checks on stepped M1 starts 26, 50,
74, 98 must match the original controls exactly after removing
bus diagnostics. Then for all F38d M starts at 5 ms plus
counter 98 and 99 run six arms of the comparison. Isolate
wrist-only delay and jaw-only delay, then test four buses,
three buses, four with yaw last, and the slower four buses.
Eighty-eight starts including controls. Keep every F38e
gate and report task and drive flags separately. Preserve
every attempt, including aborts. Plot per-schedule outcomes,
shaft and slide speeds, requested voltage, instantaneous effort
reserve, contact and drift. Select a schedule only if all
14 nominal tests pass. Prefer three buses, then four with
yaw first, then four with yaw last. Keep the stress results
separate. Compare E/A, wet motion with F38f clock, rack
release and timestep sensitivity before adopting any change.
Use the same authority and delays on both wrists. Verify the
calculated bus budget against [the protocol](https://docs.waveshare.com/Servo_Communication_Protocol)
and [ST register map](https://docs.waveshare.com/Memory_Map_Explanation/ST_Servo_Memory_Map_Explanation).
A transmission budget excludes sensor update time, wiring
errors, jitter, load imbalance and driver bandwidth.

### F35c · 2026-12-13 UTC · round the transverse edges

In F35b the first narrow R8 and both locked rollers entered
the cloth near the flat end cap at local y ≈ 21.5 mm.
Refitting more frequently left those entries, while order
four introduced a different crossing near the end of the
broad pad. On the original drops and known-state trajectories
replace the rolled nose by a ball swept over a rectangle.
For a locked roller use a ball swept along a line. Use R8
and R9 respectively. Preserve overall dimensions, nominal
mass, normal law, axial response, material and friction.
The rear edge of the R8 pad is also rounded. Report the
loss of full-width engagement. This removes geometric
corners but concentrates the load. On the three 44 mm
starts, add 16 or 18 mm width to restore the straight
contact length as a second variant. Keep the 104 mm wide
start inside its envelope with no wider alternative.

Test seven variants with two-step search at 48 kHz and
orders 2 and 4, then 96 kHz and 5 mm mesh at order 2 as
in F35b, 21 new simulations. Keep all starts and all gates.
Check the analytic distance against separate triangle
intersections of the core, edge cylinders and spherical
corners, and verify the pressure samples and CPU bracket.
Compare flags, pressure, first event, drift, two-hand
retention, spread, end force and clearance against F35b's
same-resolution, same-refit controls. Plot by variant, with
the straight contact length and the width visible. Require
success at both denser settings and on both drops before
advancing a roller. The R8 and roller have different
stiffnesses. Compare only within their own families. A
different pose after pickup may change spreading as well.
This is a hardware exploration prior to integrating the
staged drive or checking the tool and plate constraints.

### F35d · 2026-12-13 UTC · first rejected velocity

The first F35b 5 mm trial stopped in the interval ending at
5.36 s. The historic field `nonfinite` can represent either
a rejected speed or nonfinite arithmetic. The 10 m/s guard,
10 ms observation interval, previous state hashes and every
gate remain fixed. On the original command recover the first
rejected proposed update at each vertex and the maximum
finite attempted speed up to that step. Preserve the actual
pre-integration position and velocity. Separate resultant
forces from internal material and air, plane with gravity,
self-contact and hand, by differencing the four successive
force arrays. Use the first offending step with lowest
material ID for ties. If none fails, report the highest
finite speed with the same tie rule. The force components
measure the proposed velocity increment only. A large load
need not identify the source of the instability.

Repeat each F35b solver stop on the identical input. Check
that proposed speed times are within the last observed block
and the earlier full position hashes and recorded scores and
events match. Keep the historical flag in the originals and
label a speed-only stop explicitly in the new rows. Halve
the step on those same starts, keep 5 mm and order two.
Keep the same refit count. Report pressure penetration,
slip and jaw speed when the motion finishes. If a trial
still stops, compare peak force components and identify the
next refinement before using it to rank contact surfaces.

Also include this observation on the pending F35c family.
A rejected update precludes motion success even when finite.
Only detect causes. No velocity replacement, softening,
interruption of the running F35b batch or changed scoring.

Use `filletload` for these 21 F35c+D measurements. It adds
only `observe_rejection` to each frozen `fillet` request.
Do not count both definitions as trials.

### F38h · 2026-12-13 UTC · transfer under serial timing

Use the first qualifying F38g scheme in the declared order.
Reproduce all 240 F38e inputs with this transport schedule
on both wrists and both jaw motors. Adopt only the F38f
earlier valve motion on the 24 sink starts. Reuse the 14
identical known-state commands from F38g. Complete the
remaining 154 stand or counter motions, 48 dishwasher cycles
and 24 washes at 4 kHz. Repeat all 80 M starts at 8 kHz.
In both grids retain the wrist and feedback phases in
microseconds, the original speed and voltage guards and all
task criteria. Use native MuJoCo 3.3.7 and the isolated
4.1.0 sink with selective rail contacts. Retain the 5 ms,
1 ms and execution-level clocks. Keep real packet latency,
motor update rate and voltage loss as bench questions.

Pair the 240 standard-step outcomes with the zero-latency
F38e and revised F38f commands, then all 80 M refinements
with their delayed 4 kHz originals. Report changed flags,
first affected task, peak shaft and slide speed differences,
wrist effort, voltage limits, grip drift, sustained duty,
wet support and load, return contact and rim clearance.
Keep task and drive outcomes separate. Plot the weakest
margins per task and timing condition. Require all gates
under each grid before retaining the schedule for further
development. If delayed feedback is limiting, isolate one
clock at a time on the same M input before redesign. No
changes to gains or contact models in this comparison.
Reused seeds and E/A overlays cannot establish reliability.

### F38i · 2026-12-13 UTC · plate drift during unload

On F38e case 143 the norm of the relative displacement passed
10 mm at 68.28 s. Peak displacement was 10.036905 mm at
68.35 s with a vertical component of 9.620103 mm. The same
stepped M6 motion under M and E gave 2.667 and 9.017 mm.
Trace motion at the pad contacts separately from a relative
wrist vector. At every 5 ms scored instant in loaded carry,
use [body velocities](https://mujoco.readthedocs.io/en/3.3.7/APIreference/APIfunctions.html#mj-objectvelocity)
at the contact points and subtract the plate velocity,
subtracting the normal component. In the plate frame log
normal-force weighted mean tangential velocity, integrate
signed displacement and absolute path length separately.
Track the share of normal impulse at ≥99% of the elliptic
friction limit including torsion, and minimum contact span.
Decompose vertical wrist drift into separation along world
Z and the projection change due to disc orientation, using
the initial and current wrist-to-center vectors. Keep the
original Euclidean displacement gate.

Use the first 220 mm unload, full M6, stepped M1 and stepped
M6 in M/E/A, cases 133–135, 137–139, 141–143. Rotate only
one factor per comparison. Keep the original F38e wrist and
jaw clocks, original lip offset 28 mm, default ratio 8 of
tangential to normal constraint impedance. Repeat with the
observer, then halve the integration step. Verify identical
observer-only outcomes, all prior metrics and geometry.
At 4 kHz sweep this ratio to 4 and 16 during carry. Set
the ratio just after the scored grasp sample, restore at
the release command and check the hashes of qpos, qvel and
control right before changing it. This affects all contacts
during carry and cannot be a physical cure. Preserve the
friction coefficients, damping and every original gate.
[MuJoCo's contact model](https://mujoco.readthedocs.io/en/3.3.7/modeling.html#preventing-slip)
permits slow drift with soft constraints. The
[constraint assembly](https://github.com/google-deepmind/mujoco/blob/3.3.7/src/engine/engine_core_constraint.c#L1333)
applies the ratio when evaluating the contact regularizer.
Do not enable the post-step slip remover.

Finally lower the reference from 28 to 26 mm at the original
ratio and grid to increase engagement of the heel, without
changing hardware or the guide. This can sacrifice clearance.
Run 45 diagnostic cycles in all. Compare drift over time with
vertical tangential displacement, support, span, solver
sensitivity and dense guide bounds. Preserve the historical
results. Require all gates including 2 mm clearance, with a
development target ≤8 mm drift on the nine before considering
26 mm for more tests. Check both dish sizes, load and unload,
with actual delayed commands before retaining it. If the
target change costs clearance, test further projection of the
heel with its mass and other tool effects. Keep all earlier
plate and guide regressions visible.

#### F35b recordings · 2026-12-13 UTC

Record the first two axial-cap examples on drop one with
the 44 mm R8 and locked roller (1, 3), the same locked
roller at order four (11) and the first completed fine
locked-roller trial (14, drop five). Display running pickup
patch drift at 100 Hz, first crossing count accumulated
over unique triangle and finger pairs at the integration
clock, peak sampled indentation and the shorter of the two
projected hem spans. Record both hand loads, first crossing
time and carry drift in the trace. Use an oblique contact
camera to reveal the flat axial end. Repeat with fixed
accumulation and require identical assets, original metrics,
events and hashes at every 10 ms observation as represented
by the stored trajectory digest. Check the first displayed
event is within one frame after the measured crossing.
Report any mismatch. The rendered frames are at 20 Hz and
cannot independently resolve a microscopic incursion.

### F35e · 2026-12-13 UTC · residual drop motion

F35b fine cases 13 and 15 measured 0.054620 m/s at the
2 s drop checkpoint, exceeding the existing 0.050 m/s
95th percentile speed criterion. In 15 this was the only
failed gate. Keep the original failure. Test exactly one
second longer in free fall and rest above the same table,
with the same cloth, orientation, gravity, friction, finger
poses and 1.8 s approach. No additional drop, rescaling of
velocity or constraint on the object. Record the original
2 s state, then apply every existing input gate at 3 s.
Log 95th percentile speed at 10 ms intervals between the
two, with the maximum over the last 100 ms. Keep a separate
persistence indicator requiring the final 100 ms to meet
the limit. Do not change legacy scores.

Use all four F35b drops and fingers at order four 48 kHz
10 mm and at order two 96 kHz 5 mm. Eight new starts. Check
the shifted reference, identical initial assets and common
drop state against each finished original. Record stops
including the velocity diagnosis, strain, geometry, pickup,
carry, coverage and release. Plot speed, drift, local pressure,
terminal spread and failures against the two original grids.
Require both arm contacts and all gates, including stable
input at both resolutions, before treating one improvement as
evidence for a gripper. Keep the signed observer on each run.

### F36j · 2026-12-13 UTC · sampled jaw over the shared link

Carry the F38g jaw phase schedule to the staged shaft in the
Warp cloth solver before relying on its driven grip. Preserve
the zero-delay path as a control. Test both available read
slots on one common wire. Read A at the start of each 1 ms
window, B at 250 µs, and apply both pending commands at
750 µs. Keep the previous effort until then. Use the existing
5 ms demand generator and quantized shaft feedback. No real
packets, independent motor delays or added wrist forces.
Check read/write counts, pending duty, applied duty, maximum
duty magnitude and reaction against the rigid implementation.

Use the original two-second approach to a compliant stop at
3 mm on the 155 mm hand with 116.33 g per side. Cross 2.3 N
and 20 N, M1 and M6, 4, 8 and 48 kHz, then all three timing
conditions, 36 CPU Warp and native simulations and 36 matching
CUDA Warp and native ones. Score every comparison with the
existing 10 ms contact and release tolerances, 0.5 mm maximum
position difference, 2 mm/s peak speed differences and
max(0.25 N, 10% of mean seated load) gate. Track independent
drive flags. Compare loaded timing, force, speed and stroke
between clocks separately. Retain any disagreement at 4 kHz,
require both finer rates within bounds before transferring
the clock. Single-thread serial response is a numerical
cross-check only. Keep throughput claims for parallel cloth.

### F36k · 2026-12-13 UTC · light force at the spring transition

F36j on CPU disagrees on nine light-load seats. At 48 kHz
slot A M1 gives 4.617 N in MuJoCo and 3.401 N in Warp at
2.3 N requested. Both read and write counters match. A slide
held below 2.85 mm rounds down to 2.8 mm on the 100 µm
sensor while a position just above it rounds to 2.9 mm.
At 30 N/mm on the stop, the separating reaction at rest is
4.5 N. Compare observed count changes with motion, and
separate a stiffer second stage from sensor resolution.

On the same 155 mm hand retain the weak 1.5 N/mm spring to
1.1 mm as the control. Try extending that stage to 1.7 mm,
using 2.4 N/mm to 1.5 mm, and 3.0 N/mm to 1.1 mm.
Keep 30 N/mm above each knee, total drag, play and control
gain. Keep the measured coordinate separate from the shaft
count. Cross 100 and 25 µm counts. The finer reading is an
idealized alternate sensor with unpriced mounting and accuracy.
At 8 kHz under the shared clock use both read slots, motors
and forces, 64 measured comparisons with native and Warp on
CPU. Each uses the staged-law inverse appropriate for the
tested spring. Check the eight original dynamics and flags
after removing the new seat summaries. Preserve the F36j
agreement gates. Log during the 1.10–1.30 s settled window,
including slide position, quantized reading, deflection,
motion past the knee and reaction extrema.

The candidate must meet the paired agreement gates, all
drive limits and mean reaction within 20% at 2.3 N, 10% at
20 N, in both solvers and both slots. The elastic stroke at
36 N must fit 2.90 mm with no rate term, leaving at least
0.10 mm to the stop. Take the coarser sensor where it passes,
then the smallest worst relative error, then shortest 36 N
travel. No selection if any gate remains open. At 48 kHz
test the chosen mechanism and control at nominal gap and at
±0.025 and ±0.05 mm stop shifts per side. Keep the absolute
encoder origin. Report all counterexamples. If none passes
the initial screen, investigate the worst error and force
phase before proposing a new comparison. Do not suppress
either curve or use physical units to imply a bench test.

### F36l · 2026-12-13 UTC · transfer of the light spring

F36k selects the 2.4 N/mm, 1.5 mm profile called Middle
with 100 µm scale. First verify the F36j controls on CUDA.
Transfer the eight selected 8 kHz and 40 selected 48 kHz
stop commands to CUDA Warp with the native reference.
Check every timing, position, force, release, calibration and
drive gate from F36j and F36k, all CPU and GPU outcomes,
and report absolute paired differences. Do not use timing
agreement on the original spring as a prerequisite to test
its replacement. Require agreement at both finer rates for
the replacement at nominal, and zero missed shifted stops.

For the 12 F36g 96 kHz lifts with material-site tracking,
use the 155 mm package with 116.33 g slides and the shared
clock, slot A. Include both the original and selected spring
on every grid, then repeat with the selected spring in slot B
at the medium contact setting, 28 free cloth pinches. The
actual shaft moves both fingers. Keep the guided wrist load
and 31.5 N effort limit, bare plane, unmarked cotton proxy,
opening, pressure, pad damping, friction and solver settings.
Use unchanged grip and F36d numerical comparisons, including
both 2 mm patch agreement and the 12 mm single-lift limit.
Report all regressions, initial loaded material and load
redistribution. Do not use a stop pass to infer garment
performance. Plot grip and drive behavior beside the older
hardware. If a solver fails at the stop, keep cloth as a
diagnostic with no clearance for a physical build.

### F38j · 2026-12-13 UTC · general manipulation after spring change

Under the exact F38h three-bus commands with the revised
free-arm timing, change only the per-side spring and its
matched inverse law to the F36k choice. Repeat all 240 at
4 kHz and all 80 mechanical commands at 8 kHz. Use unchanged
lip depths even for the marginal 220 mm disc to isolate the
spring. The physical mass and external dimensions are held
constant by assumption. Check all existing wrist, jaw, task
and step criteria. Compare the same command by ordinal, rate,
mode and previous outcome. Report new and cleared failures,
plate drift, spring travel, force, shaft, tip and slide speed,
tracking, duty and wrist margins. No cherry-picking by disc
size or motion. A recommendation for this common spring
requires the F36l stop check, no regressions across tasks
and a feasible mounting. Retain the previous spring and any
failed transfers as controls. Plot drift and spring margin
by task, and replay the worst change with its matched prior
when the physics permits. These remain assisted starts.

### F39a · 2026-12-13 UTC · spring and bearing package

Translate the ideal F36k Middle profile into a proposed
rotary coupling in the packed155 jaw. Compare the small-angle
radius prediction with radii matched at exact 2.3 and 36 N
input angles. Put one bidirectional spring channel above the
shaft and one below. For each active direction one plunger
works in each engaged channel. Keep a 10 mm pitch radius,
bilateral spring stops, working clearance of 30 µm at the
pitch radius after adjustment and a 1.545 mm equivalent
secondary engagement. Model a round pin driving a flat
translating follower, including sine displacement and cosine
moment arm. For the loaded return also consider dry sliding
of the pin on the follower. The torque arm at reversal must
remain positive. This is a component calculation, without
any evidence yet for print tolerance, backdriving or life.

Use 4.60 mm nominal diameter springs from the manufacturer's
[upper](https://www.leespring.com/sites/default/files/2021-02/compression-springs-lee-spring-us.pdf#page=128)
and [lower](https://www.leespring.com/sites/default/files/2021-02/compression-springs-lee-spring-us.pdf#page=129)
tables. Cross LCM055B 04, 05, 06 with LCM080B 01, 02, 03,
both music wire and the 302 conversion, both radius methods.
Round the radii to 0.05 mm. For each of 36 nominal layouts
also check a tolerance set. Cross two rate signs on each
channel (±10% assumed), ±0.05 mm radial locations, equivalent
play 0.015 or 0.045 mm, secondary engagement 1.520 or 1.570
mm and both signs of 0.10 assumed pin friction. This makes
128 combinations per layout. Treat clearances as adjusted
with the actual springs installed. Do not interpret the
corners as a statistical yield or a bound on the interior.

Keep force at the ideal F36k command extension within 20% at
1.07 and 2.3 N, 10% at 20 and 31.5 N, with no 36 N overload
on a 31.5 N command. Require 36 N at or before 2.90 mm. As
exploratory design allowances, use at most 80% of catalog
free-to-solid compression at 36 N and no coil contact at
the modeled 3 mm stop. Screen a 4.9 mm channel, 3 mm pin,
1 mm spring seat and 1.0 mm outer web inside a 25.4 mm
swept radius in the 52 mm guide. Report maximum pin effort,
residual radial force and overhung force on two 6 × 12 × 4 mm
[MR126ZZ bearings](https://www.smbbearings.com/firebrick/ckeditor/plugins/upload/Uploads/Documents/bearingpdfs/MR126ZZ-miniature-bearing-6x12x4mm.pdf).
Screen against half the cited static rating as an initial
allowance. This omits rack imbalance and stress concentrations.
Retain all misses. Among nominal passes prefer the most passing
corners, then smaller worst fractional force error in that
set of 128, then lower compression, then smaller radius.
Use a provisional choice only for a packaging trial when
any corner fails. Plot nominal response, tolerance extrema,
stroke and relative rotation against the ideal target.
Physical acceptance still requires the restrained passive
test and a separate loaded mechanism.

### F39b · 2026-12-13 UTC · calibration and usable resolution

F39a leaves 74/128 passing corners even on the best nominal
cartridge. Eight of its 31.5 N commands exceed 36 N. Compare
all eight nominal passes with the same 128 combinations.
Keep the F39a force, size, bearing and travel gates unchanged.
For each assembly model a restrained static calibration in
both load directions. Use a torque reference equivalent to
0.8, 1.6, 2.7, 3.1, 6, 14, 24, 30 and 32 N per jaw on the
pinion. Record corresponding relative travel with load rising
and falling. Take the mean at each calibration point, then
linearly interpolate on load. The four score loads remain
out of the calibration set. Keep the same curve for both
friction directions. The calibration itself uses an idealized
torque reference and is bounded by the 3 mm stop.

Use mean calibration under exact readings and also test
±0.10 N equivalent load uncertainty and ±0.015 mm measured
travel uncertainty. Use the same error bounds on each
calibration point. Interpolation is convex, so check low and
high errors across both enclosing points. Verify possible
ordering of the measured knots and monotonicity of the
reaction on both strokes. For each bound add execution
errors of zero, ±0.0125 mm, ±0.025 mm and ±0.050 mm. These
total travel uncertainties are cases for physical testing.
They do not include every potential motor tracking error.
Report the maximum symmetric execution error that still
permits all four held force tolerances and cap. A layout
that already fails the other gates cannot qualify. Preserve
uncalibrated controls and report counts under matched loads.
Choose from the survivors at the largest passing error
allowance, then maximize the worst permitted symmetric error,
then minimize radial envelope and input travel. Plot the
smallest load margin against these errors. Continue the
fit trial as provisional when actuator accuracy or mounting
cannot be verified.

### F39c · 2026-12-13 UTC · the load on each slide

A 36 N jaw with a contact 56 mm ahead of the rack applies
about 2 N m to the slide. Check the full lever arm before
relying on the 18 mm carrier box in the simulator. Compare
MGN7, MGN9, MGN12 and MGW7 in standard and long blocks using
the [HIWIN catalog, printed pp. 88–89](https://s3.amazonaws.com/www.motionusa.com/hiwin/2025/Linear-Guideway-Catalog-2025.pdf#page=91).
Use two longitudinal rails staggered across the shaft. Each
is 100 mm long under one block and sees a 54 mm moving
stroke. Center each stroke on its own rail. Give blocks
a 1 mm separation and end clearance of 1 mm or more.
Leave 4 mm per outside edge for the rack connection in
the 52 mm tall guide. Require at least 11 mm remaining
to the pad rear at x = 126 mm for a front block check
on the original stem. Also test a shorter web reserving
4 mm. Use a 3 mm flange in front of each block and put the
rail base at x = 108.4 mm, after the pinion and front plate.
Check that the axle clears the rails and that both mount
screw patterns and bearing support can be realized in CAD.

At each rail style use both full and stepped 44 mm tip
faces, and 0, 0.35 and 0.85 tangential-to-normal limits.
This gives 48 calculated cases. Sweep both jaws across
the maximum face rectangle and tip strip at 36 N.
Include the rack mesh pressure force at 20°, x = 99.65 mm,
opposite the jaw force. Allow the gear contact to act
at either end of a ±3 mm interval along travel at its pitch
height. Maximize the combined radial and moment use exactly
over the continuous tangential disk by testing the signs
of the terms in a normalized absolute sum. Test corners
of each linear position interval. The combined ratio is a
screening proxy. It is not a manufacturer life method.
Normalize each transverse force by C0 and each moment by
its catalog static rating. Require reciprocal margin ≥2
under regular load and report a 3× impact comparison plus
individual factors. Evaluate maximum block length including
end seals. Exclude tip arcs, friction torque on the normal,
impact, base acceleration, seals, preload, mounting error and
unknown guide friction. Do not transfer a brand rating to a
generic substitute. Retain the lowest rail plus block mass
among all static and dimensional passes for CAD. Report
whether the original clearance survives and compare against
the existing moving mass before a full-robot regression.

### F35f · 2026-12-13 UTC · trace kinetic work into a stopped edge

Both time resolutions in F35d first reject vertex 195.
A single force sample at the stop cannot establish where
the energy originated. Repeat the identical two starts
with read-only buffers for that vertex and all material
points of its incident triangles and hinges. Preserve the
first rejection at the original speed guard. Require every
F35d metric and trace hash to be unchanged when removing
the new observation. Retain any disagreement. Use the last
0.56 s ending at 5.36 s, including every step up to and
including the first proposed velocity above the guard.

Integrate the work of the internal material with drag,
plane and gravity, cloth self-contact, and hand using the
average of the incoming and proposed velocities times the
step. The final update is a proposal only. Check their
sum against change of kinetic energy with tolerance
0.005 µJ plus 0.1% of absolute component work. Follow peak
speeds in the surrounding points and compare their energy
with the single vertex. Report the first 1, 2, 5, 8 and
10 m/s proposals, peak load by component, last direct
hand force, residual, minimum incident triangle area ratio
and maximum local unsigned dihedral. Summarize the final
0.1, 0.5, 1, 5, 20, 100 and 500 ms. Save a compact plot
of speed, kinetic energy and work along with the earlier
first rejection. Discard no records. Keep the observation
in device memory only during the run. A positive component
of local work may transfer energy from other cloth. It
does not prove global numerical energy gain. Retain the
timing difference when comparing potential sources.

### F39d · 2026-12-13 UTC · rack travel, interference and play

Before printing the hub, test the actual 20-tooth pinion
and finite racks through all phases. Use a module 1 spur
profile with 20° reference pressure angle, 10 mm pitch radius,
11 mm tip, 8.75 mm root, symmetric involute flanks, radial
extensions from the base circle and 1.25 mm rack dedendum.
These are design dimensions for a fabricated part. Reference
[spur gears](https://khkgears.net/pdf/2025/spur-gears.pdf#page=32)
and [racks](https://khkgears.net/pdf/2023/gear-rack.pdf#page=6)
provide commercial comparison geometry. Omit root blends
for this first interference check.

Split 0.02, 0.03, 0.06, 0.10, 0.20 and 0.32 mm total pitch
backlash equally between rack and pinion. Use 12 and 48
straight segments per involute flank. At each geometry
check nominal, ±0.020 mm and ±0.100 mm center distance and
combined horizontal flank error. These are assumed error
budgets. Apply the same error magnitude in each coordinate
at once, in both adverse directions. Thirty-six cases.
Test only rigid, dry, initially centered gear contact.
For each case measure the smallest positive and negative
horizontal travel before interference at 720 phases per
pitch. Include intersections of polygon edges with the
rack tip line. Certify intermediate phases by expanding
the rack horizontally and vertically by bounds on the
relative rigid displacement to the nearest sample. Report
root clearance, end engagement, collision, lost motion,
and sensitivity to polygon resolution. Require both
racks within ±75 mm and continuous tooth coverage through
54 mm per side. For a nonbinding fit use a positive lower
clearance bound. For reproducing the current series model,
add the nominal 30 µm hub play to the worst one-way mesh
play and require ≤45 µm. A bounded gap above this threshold
is a reason to rerun the transmission with measured play.
Keep fit and force fidelity separate.

Use the lowest backlash with certified running clearance
at the intermediate fabrication bound on the finer profile
for the interference prototype. If unavailable, retain
only the closest nominal profile for a fit gauge. Freeze
the profile in the parametric CAD. Cross-check the shape
with an independent polygon collision test before exporting
solids. Plot minimum clearance and maximum opening lost to
play. This geometry comparison omits bearing deflection,
surface wear, tooth strength and lead error.

### F39e · 2026-12-13 UTC · are the clearance bounds too loose?

F39d case 18 misses the one-way limit by 0.53 µm even
though every sampled gap plus 30 µm remains below it.
Case 25 has a positive sampled running gap yet its
continuous bound is negative. Keep case 28 as the frozen
fit coupon. Repeat just these three geometries at 5,760
phases per pitch with the same expansion proof and the
same reference shape. Check the sampled extrema only
tighten and the continuous bounds contract. Preserve the
original classification as well as any changed decisions.

Independently validate the nominal case 28 profile in
CAD with 720 rigid transforms over one pitch at the two
ends and midpoint of travel. Use rack and pinion polygons
from the exact export, including the mating upper teeth.
Check the signed placement at zero, a positive half-gap
and a 0.10 mm phase offset outside the nominal running
interval in both directions. Require zero intersections
at nominal and contact overlap at excessive offsets. This
tests orientation and end support. Use F39d and F39e for
the continuous bound, not the sampled collision count.
Account separately for hub play and downstream tooth
play when testing reversal and measured force.

### F39f · 2026-12-13 UTC · first CAD of the revised jaw

Use the selected F39a–b cartridge, long 9 mm guide format
from F39c and conservative 0.10 mm F39d rack coupon. Treat
the later F39e classification separately. Model both front
pads at the existing x = 155 mm center, original rear face
and reach. Include the input disk, two pins, follower pockets,
free-to-compressed spring envelopes, passive stop clearance,
output pinion, axle, bearing seats, two profiled rails and
blocks, rack connection, opposing fingers and servo keep-outs.
Use the larger measured motor envelope with the STEP horn
axis offset. Reserve the first release for **unpowered fit**.
Do not claim torque capacity from STL export.

Check independent polygon intersection before extrusion.
Test both signs through ±0.30 rad in the active channel
and compute the adverse bound on the throat edge and coil
stroke. Check axial stacks, slots, plate edges, cross-screw
access, and sleeve fit separately. Check actual solids at
one assembled mid-gap on the stepped hand. Also move the
brackets and racks through the closed and fully open states
and inspect both end floats. The angular drive and guide
are separate subassemblies. An envelope is acceptable only
when explicitly labeled, its space is reserved and it
does not count as a manufactured part. Report interferent
solid volumes, unresolved face clearances and excluded
pairs. A positive overlap above 0.001 mm³ outside a
declared sliding or fastened interface rejects that model.
Require nondegenerate watertight CAD parts, millimetric
scale, positive assembly clearances except at mating
faces and positive web around spring seats. Validate at
least one exported printable piece by reading it back.
Preserve failed versions and measurements locally. Use
the measured CAD bounds to plan rigid collisions. Report
the mass difference and remaining fixture and sensor cost
before changing the platform recommendation.

### F35g · 2026-12-13 UTC · energy at the loaded edge

F35f found positive hand work on a single vertex over
the final 5 ms and negative work over 500 ms. One vertex
can receive energy through a triangle or an interpolated
contact. Repeat just the two edgework starts, without
changing contact, step, initial condition, observation or
score. On the GPU observe all pressure samples incident on
point 195, all four tips and the same neighborhood between
5.325 s and 5.360 s. Check every prior metric and hash for
exact replay. Exclude the rejected update from the new work
integrals. Preserve earlier totals including the proposal.

Reconstruct pressure and friction outside the device from
the exact relative sample coordinates, velocities and shear
histories. Compare to the applied hand load at this vertex.
Require maximum discrepancy ≤1 mN before interpreting
work. Compute the normal potential of each contact and
the quadratic estimate for stored tangential displacement.
Report the peak overlap including cloth thickness and the
minimum signed distance of the mid-surface samples. Record
which tip and sample reached each extreme and what part
of the tip was loaded. Use the material law to compute
elastic energy of every incident triangle and hinge,
including peak stretch, shear and bend. Compare kinetic,
elastic and contact energy. Give signed work on all
incident samples, direct work on point 195, work from
tip translation, and contact work relative to each tip
plus the change in contact potential. Report these for
0.1, 0.5, 1, 5 and 20 ms ending at the final accepted
update. Preserve all failures, plot energy histories and
compare both integration rates. This local region is an
open system. It cannot establish whole-sheet conservation
or validate a contact model without physical measurements.

### F38k · 2026-12-13 UTC · which delay matters for the wet rim?

F38h changes load 111 from 8.25 to 10.90 mm drift on the
finer mechanical step. F38i loses unload 135 when changing
the step even before the wire model. Use both exact 220 mm
M starts with the stepped 155 mm jaw, M6, 28 mm offset
and the Staged spring. Keep contact, torque, temperature,
motion and tracking limits unchanged. Test 4 and 8 kHz
with neither communication delay, wrist only, shared jaw
pair only, and both. Add one new diagnostic setting with
zero wrist delay and the same 0/250 µs reads and 750 µs
write as the three-bus schedule. All 16 starts include
the F38i carry observer at the original impedance. Check
every available matched control and both 4 kHz zero-delay
cases against F38e with instrumentation removed. Test all
four phases of each pair independently. Report displacement
on the original gate and at the contacts, closure load,
support span, friction saturation, clearance and all
existing drive and grip failures. Graph differences within
each step and the interaction between delays. Regard timing
as a robust improvement only if it improves both motions
at each grid, leaves ≤8 mm drift and passes every gate.
Do not pick a communication scheme by whichever contact
trajectory happened to slip less. Continue investigating
the mechanical grip when sensitivity persists.

#### F38h–i footage · 2026-12-13 UTC

Preserve all four members of the matched pairs that
changed a slip flag. Use case 111 at both grids with
wire timing, case 143 with the F38i observer on the original
command and its F38h three-bus match. No camera result from
these repeats enters the counts. Keep their original modes,
all metrics, events, assets, simulated clocks and setup.
Use the two views, in-frame drive measurements, real-time
20 Hz render and trace. Require exact repeated outcomes,
times and measurements and review the nearest frame at or
after each lost retention flag plus the end of carry.

### F38l and F36m · 2026-12-13 UTC · late release on the stick

While F38j runs, the first E return at ordinal 184 shows
1.970 mm late travel against 1.435 mm in the matched F38h
control. F38j 199 reaches 2.064 mm. Preserve the same 1.8 mm
all-step and 2.0 mm sampled limits beginning 170 ms after
the nominal release. Test the hypothesis that the larger
working deflection delays release. Keep the weak probe and
spring damping fixed. At 31.5 N an ideal Staged coupling
extends 2.140 mm and Middle 2.475 mm. Test one earlier
secondary engagement in Middle at 1.15 mm instead of
1.50 mm. This gives 2.153 mm at load while preserving
light-load stiffness and travel at 1.07 and 2.3 N.
The hardware implication is a different gap to the
second follower. Check stock-spring fit separately.
Also test a command-only change of opening slew from
21 to 24 mm/s on Middle. At 145 ms net opening the extra
0.435 mm can cover the predicted deflection difference.
This is a hypothesis. Do not change the servo clock, lower
hand dwell, path, trigger threshold or any motion limits.

For F36m run the earlier-engagement law, 100 µm output
scale, through all eight F36k 8 kHz commands and the
40 offsets at 48 kHz using Warp CPU and native MuJoCo.
Measure all existing stop, force, correlation and speed
gates. Check exact matching against F36k by initial
command. For F38l use matched cases 183, 187, 191 and
195, 199, 203 covering two failing stick starts under
M, E and A with the stepped M6. At 4 and 8 kHz run all
three spring laws with 21 mm/s opening plus Middle at
24 mm/s. Carry the F38h shared schedule. Keep the same
body, hardware inertia and jaw friction. This makes 48
trials. Observe the first 240 ms of release with the
existing F34d probe every 2.5 ms. Confirm earlier exact
scores, events and assets on the two 4 kHz controls
after removing only the trace. Compare button travel at
the guard, command onset, change in shaft position, time
to unload and residual spring deflection with all peak
motion and safety gates. Plot each release. A candidate
for expanded testing must pass every case, limit both
early and late trigger travel to at most 1.60 mm and
preserve every other gate including the 40 mm/s slider
speed. Prefer retaining 21 mm/s when the mechanical
candidate passes this and the stop controls. If neither
has margin, inspect release timing before any wider
screen. Even if a candidate passes, retest all chores
including the high-load and retrieved-tool regressions.
No material, sensor, price or new-home claim from this
development set.

### F39g · 2026-12-13 UTC · earlier engagement at a physical stop

F38l changes the ideal spring only. The 17.90 mm pin
moves about 0.62 mm farther into the second pocket for
a 0.35 mm change at the 10 mm pitch circle. The
[F39f fit](../evidence/fit.md) has 0.463 mm adverse
compression reserve with the original gap. Test whether
an early follower can fit without contacting solid coils.

Anchor on the F39f hardware and F39b calibration. Compare
the current Middle, the same radii with only the secondary
gap changed to 1.195 mm equivalent travel and Early with
the two radii re-matched by the F39a rule to 2.3 and
36 N. For each use each of three secondary spring lengths
from F39a and hard-stop travels of 3.00, 2.80 and 2.70 mm.
Hold the 12.5 mm primary and M wire. These are 27 layouts.
Test nominal and all 128 F39a corners in each. Keep the
old control, all force limits, calibration knots, bearing
and 80% compression criteria. Verify Middle at the original
gap against F39a–b. Keep the smaller F39f shell radius of
25.37 mm and its channel, 1 mm external web, 10.4 mm
center bore, 1.00 mm shoe, retention necks and full slider
travel. Require at least 1 mm of bore web. Add a ±0.05 mm
equivalent stop-position allowance. Require at least 0.10 mm
remaining travel at 36 N before the earliest stop, positive
coil clearance and feasible pin sweep at the latest stop.
Check for overlap of the drive and follower features at
the new radii. Compute the largest reaction if driven all
the way to the adverse stop separately. A travel stop
cannot enforce a force limit after contact.

For physical screening, demand all geometric corners, an
ordered calibration and the four held-out F39b loads even
with 25 µm extra travel error. Also report 0 and 50 µm
and the uncalibrated comparison. Among Early passes prefer
the same springs and pin radii, then maximize the smaller of
travel and coil reserves, then remaining calibrated error
budget. On failure, report the limiting feature and retain
the ideal-motion trials as sensitivity evidence. Plot
travel margin against compression reserve and calibrated
tolerance. These are analytical development trials with
no credit for manufacturing accuracy, wear or impact.

### F39h · 2026-12-13 UTC · calibrate across the earlier pickup

F39g 14 has 128/128 geometric passes with the same pins,
an earlier follower and 2.70 mm stop. It retains 64/128
passing corners with the nine calibration readings. The
2.7 and 3.1 N travel bands overlap by 24.15 µm. A 30 N/mm
spring moves only 13.33 µm between those loads, less than
the combined ±15 µm reading errors even before load error.
Do not change precision, force, stroke or reliability gates.

On exactly the five 128/128 geometric passes (9, 13, 14,
16 and 17), keep the original F39b knots, move only the
3.1 N reading to 4.4 N or remove it. These fifteen analytical
trials use the same assumptions, force laws and both
directions. A 1.6 N span after the moved knot leaves
roughly 12 µm even after 0.20 N of combined load error
at a high rate of 33 N/mm and 30 µm position error.
Require every initial metric to repeat on controls after
removing new outputs. Repeat the original 25 µm criterion
and pointwise tests with 0, 12.5 and 50 µm additional error.
Rank first by the F39g hardware rule. For that layout
prefer lower worst-case force error over a development
ramp. Break ties in favor of fewer reference points.

Use the interval envelope with ±25 µm extra error on
1.07, then 1.1 through 31.5 N at 0.05 N spacing. Include
2.3, 20 and 31.5 N exactly. Report the largest absolute
and fractional errors, their loads, peak force and number
of sampled commands outside the F39b relative bands. For
this descriptive sweep retain 20% through 2.30 N, 10%
from 20 N, and interpolate the fractional tolerance linearly
between them. Verify monotonicity of the extreme response
curves. Piecewise interpolation is convex between knots,
so evaluating both same-sign measurement errors at each
enclosing pair bounds the displacement. The four official
loads, ordering, stop and 36 N limit remain mandatory.
Report intermediate misses separately and withhold any
full-range claim if even one remains. Keep the full ramp
out of dynamic qualification until checked with realistic
sensing and actual drive feedback. Plot envelopes, required
precision and stop reserves for Middle and Early.

### F36n · 2026-12-13 UTC · refine contact at fixed time resolution

F36h scores 4/10, 7/10 and 10/10 in the three settings.
Pair all ten original M1 perched pinch starts, unchanged
cloth, drive and command. Use 96 kHz at 10 mm with both
orders and 5 mm at order 4 for 30 additional trials. Use
the ten F36h 5 mm order 2 results to complete the 2 × 2
grid. Compare the two 10 mm settings against the same
conditions at 48 kHz. Keep the inside-corner scan, whole
triangle test and all drive and motion gates. Use identical
face IDs and pressure coordinates only where the mesh and
order are unchanged. Compare patch drift, raised fraction,
ridge at lift, and second-layer movement within starts.
Predeclare a development tolerance of 2 mm on paired
displacements and 5 percentage points on lifted fraction.
A missing patch, a changed flag, a failed gate or any
larger discrepancy rejects a stable result for that start.
Plot matched resolution changes in each variable. Recenter
no outcomes. A ten-start result can justify extending the
study, without establishing product reliability.

### F38m · 2026-12-13 UTC · release reserve under a late positive demand

At 4 kHz in F38l case 199, earlier engagement with 21 mm/s
leaves 1.738 mm at the guard and Middle with 24 mm/s leaves
1.762 mm. Neither meets 1.60 mm. The E and A starts first
receive opening demand 25 ms after M. At that late onset
the latest slider peak through 240 ms on these two runs
is below 18 mm/s and the shaft peak at most 29.5 mm/s.
The 25 ms delay is a feature of execution, keep it. F39h
finds a geometric possibility at either spring setting.

Test a further 3 mm/s opening slew on each of these two
candidates. Use the F38l six cases at both rates for
24 attempts with release traces. Keep the trajectory,
limits, sensors, trigger geometry and lower-hand dwell.
This buys at most 0.435 mm at the shaft after the
delayed onsets. Plot both button and speed envelopes.
Retain the 1.60 mm development threshold for both early
and late switch travel. Also require all ordinary gates
and at most 36 mm/s on either slider and the motor
throughout the attempt for reserve. Prefer retaining
the existing Middle cartridge if both configurations
clear these requirements. Retest the choice on all 96
stick cases at both rates before considering transfer,
including M1 and full faces with other tools separately.
Keep the same mechanical spring across every chore.
Use the chosen opening only during positive stick grip
demand to isolate the trigger change. Keep previous
positive drive rates for other tasks unless separately
tested. No change to the original criteria or holdouts.

### F38n · 2026-12-13 UTC · stick regression at two grids

F38l left the E 199 button displaced by 1.811 and 1.809 mm
on two revised laws at 8 kHz. F38m tests larger slew
on the same six approaches. For a choice that clears
F38m, run all 96 assisted stick cases from F38j at
4 and 8 kHz in M, E and A, both motor models and both
pads. Only the spring family, its inverse, and the
positive opening rate for stick handling may change from
F38h. Preserve all seeds and failure flags on the controls.
Use the 12 traced F38m starts for the selected setting as
paired checks. The new repeats omit the observer. Require
identical events, metrics and assets after removing only the
trace. Keep all 192 starts as the new regression denominator.

Report both fast and sampled button travel before contact and
after release, margin to 1.60 mm and to the original 1.80 mm,
tip and base drift, park error, floor contact, duty, wrist
and motion limits. Graph maxima by seed at both rates.
Keep any observed late press even if the button later returns.
Require every original gate plus the F38m grip and 36 mm/s
reserve thresholds for the full set. No relaxation if a
different motor or pad exposes a failure. On a miss separate
the first positive demand time, motion clock and deflection
from regulator effects. Check physical force transfer and
other tasks under the same spring before promotion. This is
a development screen with an assumed trigger and parking
support. Hold actual vacuum claims for physical measurements.

### F38o · 2026-12-13 UTC · a single Early spring across chores

F38m chose Early at 24 mm/s for stick opening. In parallel
with F38n, use the same spring for every other motion,
preserving the original opening command of 21 mm/s. Compare
the identical non-stick starts in F38h and F38j. Keep the
original 4 kHz trials in M, E and A, with 8 kHz repeats
of M. This yields 64 Swiffer, 32 counter, 64 transfers and
32 sink motions. Preserve both tested motors, the 155 mm
palm, full pad and 14 mm stepped pad. Retain the original
dish, tool and switch assumptions, guide and drive limits
including the 36 N and 40 mm/s gates. No reclassification
of untested arrangements.

For the route into the dishwasher and back enable only
the F38i contact observer at the original ratio of 8.
Check the onset of loss with the already recorded span of
contacts transmitting over 0.05 N on each side at 100 ms
intervals. Report the smaller vertical span at the first
recorded point, the mean for the first 0.5 s, drift by
that time, drift at the maximum and the corresponding rim
forces. Check the integral of contact displacement and
guide clearance. Plot paired deltas, changed flags and
limiting drive margins for every task. Apply the 8 mm
development target to the rack study. Retain any other
failure separately. A transfer recommendation also needs
the same spring on laundry without a prepared point.

### F38p · 2026-12-13 UTC · increase the wet load-bearing surface

On F38j starts 110, 111 and 134 the 14 mm projection lost
retention at 8 kHz. The two rates changed the score despite
identical timing. Compare two shorter projections (12 mm and
10 mm) to both the 14 mm and the full-width face from F38o.
Keep the same tip reach, 44 mm nose width, 104 mm heel and
8 mm nose radius for the stepped versions. Use the same mass
allowance of 65 g per pad with shape-dependent inertia for
this isolation screen. Additional heel volume would require
a corresponding adjustment to the core or a mass retest.

Use all eight stepped M starts from loads 23000/23001 and
unloads 24000/24001 across both motors at 4 and 8 kHz, with
the F38o carry observer. This makes 32 new trials. Retain
the 240 mm diameter cases because the 10 mm projection
touched behind the grip in earlier work. Preserve the
28 mm aim and every F38o gate. Apply a paired 1 mm drift
change limit between rates, plus 8 mm development drift,
2 mm minimum guide clearance, no unintended contacts and
all drive gates. Require all starts at both rates before
extending a new geometry. Prefer the longest projection
that passes to retain access at the cloth. Keep the full
face as an alternative and review cloth performance for
any change. Show support and drift at the start and end
of carry. This screen cannot establish wet friction,
retention of actual dishware or safe operation.

### F36o · 2026-12-13 UTC · phase of the triangle diagonals

In F36f the 81 and 101 mm insets have under 0.2 mm reported
travel, while 91 and 111 have over 11 mm in every case.
Missed single-sheet lifts occur at 66 and 86 mm but none at
56 and 76. The mesh repeats its diagonal pattern every
20 mm. Test the effect of changing the discrete triangulation
at the exact same physical point. Keep vertex locations,
size, total mass, free edges, hand motion, distribution of
pressure points, clock, hardware, layer alignment and surface
unchanged. Reverse all alternating diagonals. This changes
connectivity, quadrature weights, individual lumped masses,
contact stencils, hinge directions and strain sampling
together. It cannot distinguish those mechanisms by itself.

Run the M1 22 mm opening with one and two sheets at 56,
61, 66, 71, 76, 81, 86, 91, 101 and 111 mm for both phases,
40 new 48 kHz attempts. Repeat F36e/f controls at the same
mesh with observer-only first triangle and material tracking.
Require exact agreement for the common measurements, events
and geometry hashes. Keep solver stops. Compare pre-lift
ridge, dwell, mass, flags, initial patch, legacy displacement,
common material sites, lower drift and release. At a position
with no patch report missing drift. Keep a zero mass miss.
The 2 mm agreement criterion applies to paired nonempty
legacy patches as in F36d. Report per-sheet paired differences
and the effect on the 20 mm contrast between 81/101 and
91/111. Keep candidates blocked for physical transfer if the
decision changes or drift disagrees. Plot both phases at
identical positions. No motion or article selection from
this study.

### F36p · 2026-12-13 UTC · four starts on two pitches and both phases

Keep the F36o single layer at 76, 81, 86 and 91 mm for
the lowest and highest drift groups, a shorter free edge
and the lost grip. At a single 96 kHz step compare each
triangulation on 10 mm order two, 10 mm order four and
5 mm order two, 24 attempts. Compare to F36o for the
10 mm rate change. Report the same gates, pressure and
motion extrema. Use patches initialized at the same
material coordinates and common sites as secondary
measurements. Hold a position unless the grip is valid
on both meshes and both phase choices, passes every gate,
the change in lifted fraction stays within two points,
slide stays within 2 mm, and peak grip and support force
change by at most 20 percent between matched phases,
steps and grids. Retain original numerical and task
flags separately. Further test material parameters,
orientation and free shape before crediting a grasp.

### F36q · 2026-12-13 UTC · Early across native and Warp CUDA

Test all 48 F36m CPU stops with the same Warp kernels
on CUDA and the same native integrator. Keep contact
commands, acquisition clock, 100 µm output scale and
the original shifts. Check all F36m limits and report
paired discrepancies from the CPU and F36l Middle.
Carry Early into the 16 Middle lifts in F36l. Keep the
21 mm/s opening for cloth. Use exactly the same mesh,
pressure, mass, motion, servo slots and drive commands
as that comparison. These 16 tests do not add repeats
to the Staged or Middle denominators. Apply the F36l
grip and stop requirements unchanged. Plot retained
mass, force and displacement against the other springs,
including all failed starts. Keep all claims limited to
the ideal drive and guide until a physical spring and
load sensor are qualified.

### F36r · 2026-12-13 UTC · arrive at the nip before the lift

In F36i the 36 mm full fold has an actual gap at 1.60 s of
3.45 mm for the local drive and 13.32 and 13.23 mm for M1
and M6. All four fingers contact around 1.26 s for direct
and 1.60 s for the spring drives. At the end of the hold
only direct has lifted material. F36c found little benefit
to a 1.4 s dwell or a gentler approach on single-edge starts.
The original reference has 17.6 mm per rack in one second,
a 33 mm/s quintic peak, but the command limiter allows just
15 mm/s above 1.2 N. Diagnose whether changing this alone
can establish contact sooner within the original motion,
before redesigning the tip or extending the reference time.

Take twohands 0, 1 and 2 unchanged and add a passive
instrument at selected times from 1.2 to 2.40 s. Require
the original sampled-state digest, events, common metrics
and assets on all three repeats. For the two Staged drives
add 18, 21, 24 and 27 mm/s closing limits. Also test each
of 15, 18, 21, 24 and 27 mm/s on the Early spring with
the registered three-bus jaw timing, both M1 and M6.
Keep the 4.5 mm/s touch and 21 mm/s opening caps, shared
mass, preload, pressure, 88 N s/m reference damper, gap,
lift and release. This is 21 free half folds involving
no hand attachments or fixture. The change to Early includes
a clock change. Compare limits within each family.

Measure real gap, minimum tip load over 50 ms on each hand,
contact time, local ridge, material under the jaw, height,
held fraction, patch motion, folding and withdrawal against
the original gates. Include the actual motion and overload
checks for each motor. Require both versions of the motor
to pass at a limit including ≤36 mm/s peak shaft and
slide for reserve and ≤15/30/15 mm median, tail and
stationary alignment for transfer. Preserve faster failures
and rank any qualifying limits by increasing speed. If
neither family clears the grip, examine local geometry,
contact and friction under the same slow lift. Do not
retime the score or accept a later pinch. Plot the gap
at common physical times beside the observed lift and
peak speed.

### F36s · 2026-12-13 UTC · repeatable center stack

The original 36 mm center start in F36i passes on both
motors at 48 kHz and fails direct at 43.39 mm/s. The two
powered versions show ≤7.22 mm patch drift and ≤0.29 mm
center displacement. These are two initially separate flat
160 × 280 mm pieces on a bare plane, 190 mm between centers.
They have neither been folded nor separated from a pile.

Reuse the exact F36i motor inputs at indices 19 and 20.
Run the Staged drive on the original local clock at 96 kHz
with 10 mm order two and four and 5 mm order two. Then use
the shared three-bus clock on Staged and on Early, each at
the original setting and all three of the finer combinations.
This is 22 new powered attempts. Preserve the wrist motion,
material, preload, support, torque limits, complete stack
score and all F31b agreement criteria. Include the F36b
drive gates and require ≤36 mm/s for the motor and slide
as additional reserve before transfer. Report changes per
motor separately for clock, spring, rate, pressure and
mesh. Plot minimum floor clearance, overlap and patch travel
with speed and invalid geometry flags. Hold the result if
any paired comparison disagrees. Even agreement would need
a variation screen and finite arm tracking test.

Capture new recordings for twohands 18, 19 and 20 through
retreat at 20 Hz with the side contact view, full path,
both forces and lower piece offset. Check trace digests
and measurements along with outcomes and all events. Keep
every repeat distinct from the scored set and mark any
differences. Preserve the direct speed failure.

### F38q · 2026-12-13 UTC · release on the other motor

The 8 kHz E start 196 under Early 24 has 1.609362 mm
post-handoff travel in F38n, a miss against the 1.60 mm
reserve. The same ordinal at 4 kHz has 1.515636 mm.
Do not change either clearance or guard. Complete the
whole regression before selecting any follow-up speed.

Trace E commands 196–199 including both motors and both
faces at the two rates under Early 24, 25 and 26 mm/s.
Keep 25 ms command lag, the same actuator and clock
limits and every F38m gate. This is 24 traces with eight
observer-only controls. Verify exact agreement after
removing only the trace, then compare onset, shaft, rack,
center displacement, residual spring reaction and button
at the guard. Plot the paired grid shifts. Test all new
ordinary and reserve flags including peak axis speeds.
A fully passing F38q setting must leave at least 0.10 mm
extra room below 1.60 mm on these four E starts and use
at most 36 mm/s on both shafts and slides. Choose the
slower qualifying new speed and repeat F38n on all 192
cases. Otherwise investigate command onset and regulator
timing. Keep F38n as its own failure. No controller or
hardware claim from simulated release timing.

### F39i · 2026-12-13 UTC · measure the load at each pad

The 2.70 mm Early stop and wide calibration from cellscale 7
left errors at 172 of 610 requested loads. Compare indirect
estimation to one additional four-wire load cell behind
each pad. Reserve the existing axial pickup and slide scales.
A single cell on one of the two moving pads could miss a
one-sided contact. Assume a completely closed local loop
with one bridge per pad. This calculation gives a necessary
error budget for regulation, with no dynamic benefit assumed.
Repeat F39h on all 610 points from 1.07 through 31.5 N.
Use its interpolated fractional tolerance and the 36 N
upper gate. Count failures on the ramp and on the four
original commands separately. No credit for an average
over pads. Do not extend the assumed specifications to
a 20 kg cell with conflicting documentation.

Compare nominal 5 kg and 10 kg cells, a full and a
stepped pad, tangential ratio 0 and 0.78, four service
cases and three residual cross sensitivities. There are
96 deterministic load envelopes. Use the limits from
the [10 kg product drawing](https://cdn-shop.adafruit.com/product-files/4542/C14641+C14642+C14643+datasheet.png)
as a planning hypothesis for both. Sum absolute 0.03%
full-scale nonlinearity, hysteresis and repeatability,
plus 0.05% corner error. Keep 0.02 N added reference and
0.01 N electronics error as development targets. Simulate
fresh horizontal calibration at rest. Then add residual
mass, attitude and acceleration errors of 2 g, one degree
and 0.25 m/s² for a 65 g supported face. For warm service
add three minutes of creep (0.05% full scale) and 5 °C
change at 0.30% and 0.03% full scale per 10 °C for zero
and sensitivity. For a lost compensation estimate keep
those warm errors and allow the full projected weight
and 1 m/s². Treat electronic drift at actual temperature,
contamination, bond loads and shock as unverified.

Take an ideal symmetric load plate centered at X=151,
Z=0 mm. Put the 75 mm bar along Z with a bridge center
11.85 mm behind contact, including 2 mm skin, 3 mm facing
and 0.5 mm stand-off. Bound resultant moments over all
F39c pad corners and every tangent in the stated disk.
The nominal applied end is 27 mm from the bridge center.
Use the greater of direct load and absolute primary
bending divided by this lever as a utilization proxy.
Check nominal rated capacity and the vendor's suggested
factor of two on the 36 N gate and on the earlier 56.92 N
spring load. Include transverse bending and torsion in
the record. There is no published rating for these loads.
Compare ideal rejection with 0.5% and 2% residual response
to transverse force plus moment components referred to
the same 27 mm lever. Include primary moment deviation
from the calibrated loading point. Use sign combinations
and the disk support function for worst-case error.

Plot static true force intervals against the encoder
baseline, component error contributions and load factors.
Require all points in bounds, a 2× single-axis rating
reserve, a fit inside the existing 16 mm pad with a
second 3 mm plate and 0.5 mm clearance, and verified
multiaxis and wet service ratings for promotion. Report
which requirements fail, mass and price impact, and
the smallest bench test before committing to this layout.

### F39j · 2026-12-13 UTC · pressure rise during a blocked approach

Estimate closing distance from first contact until local
stop on the same 128 physical Early 14 spring variants.
Pin the rack, allow the motor to continue at a constant
equivalent shaft speed and stop instantly at the end of
the modeled delay. Retain the positive 18 N s/m damping
term during compression. Account for the largest loss of
force reading from F39i across all corners on the warm
10 kg stepped pad with 0.5% residual coupling. Compare
perfect reading and the 5 kg alternative under identical
conditions. Include 2.30 and 31.5 N trigger levels, 4.5,
15, 24 and 36 mm/s motion and five delays. Use 1 ms as
a hypothetical local stop, 3.125 ms for one 320 SPS period,
5.125 ms with control overhead, 14.5 ms for four periods
plus 2 ms and 27 ms to represent long latency. These are
sensitivity points. The data sheet specifies four cycles
for a fresh conversion. The filter response in continuous
operation remains to be measured. This is 120 envelopes.

Report static deflection, trigger and peak reaction,
latest acceptable delay at 36 N, the lower task ceiling
and compression margin to the first possible hard stop.
Stop counting elastic force at the limit and flag hard
contact as unbounded. Report loss of monitoring separately.
No delay can be promoted from this screen alone. Current,
inertia, controller lag, friction, power interruption,
load bypass and independent overload protection require
separate checks. Plot speed and reaction against delay.
Hold hardware transfer on any hard-stop or limit violation.
The calculation is for an unpowered bench design.

### F26d · 2026-12-13 UTC · loads at the first free step

In F26c the 65 × 97 exact-marker fit reduced total stored
energy but increased local strain and stopped at step 2.
All optimizer residuals reported there excluded the ten
markers released at startup. Use the exact frame-zero
solutions from F26c to isolate this omission. Reconstruct
the first 16 hanginit inputs covering settings 3, 7, 11
and 15 on both pitches with each starting method. Include
both initfine inputs for setting 3. Use the same SciPy,
NumPy and one BLAS thread as F26c. These are eighteen
independent CPU field calculations. Require identical
frame-zero asset digests, optimizer checks and constraints.
Use hanginit 16–23 as rate controls. Keep all original
dynamic aborts in the denominator.

Compute the elastic gradient independently of the Warp
code plus nodal weight. Compare force, lumped mass,
acceleration and first-step speed from rest at previously
constrained marker nodes and the other free nodes. Exclude
the two driven positions. Include the unsigned reactions
there before motion. Report largest local strain, node
category and distance to a released marker. Check net
elastic force and moment equilibrium to 1 µN and 1 µN m,
and that supports and all free nodes exhaust the mesh.
Plot speed versus proposal with the first reported
rejection time. Keep the 10 m/s gate as a bound only
on the first proposal in this diagnostic. Initial velocity,
damping, self-contact and driver feedback are excluded.
A small initial speed cannot certify later integration.

If load is concentrated on the released markers, compare
a finite spatial support for each observation and bounded
uncertainty in its center on this training prefix. Test
changes to geometry before changing stiffness or damping.
Keep all other measured motions closed until the condition
is understood.

### F38r · 2026-12-13 UTC · unload a spring while parked

F38q produced no eligible faster setting at E 196–199.
The delayed first positive command arrives 25 ms after
scheduled release on those starts, with the upper spring
still loaded. Test whether removing some load on the
upright tool during the final stationary pause helps. Keep
the Early 24 drive law, all timing, opening, sensors,
network, force cap, lower hand, switch gates and contacts.
Change the upper request from 36 N to 24 or 18 N by a
quintic ramp from −250 to −100 ms relative to release.
Hold the lower request at 36 N. These are close commands.
31.5 N is still the regulator ceiling. No early open packet.

First replay the eight Early 24 E cases with observers
alone. Require all original outcomes, assets and metrics
unchanged after removing the added hold record. Pair the
two smaller demands on the same starts (24 runs in all).
Sample both upper contacts, trigger, spring and command at
every integration tick in the final 250 ms before release.
Require both pads over 0.05 N on the handle or button,
trigger travel at least 2.00 mm and continuous close
requests up to the last tick, in addition to all prior
gates. The button threshold is a proxy for continued
activation. Read the first positive demand, force reversal,
button travel at the original guard and peak speeds.
Plot residual button travel against held load and compare
the two timesteps. No exclusions.

Take the smallest change with all eight cases passing,
including the 1.50 mm and 36 mm/s F38q selection limits,
to a complete 192-case repeat of F38n with the same
observers. Require every case at both rates to meet
the F38n limits of 1.60 mm and 36 mm/s, the new hold
checks and every original operating gate. Check all eight
matched starts against the abbreviated run including
every hold measurement. Repeat any marginal finding
across parameter uncertainties before a physical test.
These are assisted development runs with a simulated
trigger. Do not use them to qualify household use.

### F26e · 2026-12-13 UTC · sensitivity to marker footprint

The fastest free node of each of nine reconstructed F26d fits
is one of the ten released nodes. At 65 × 97 it reaches
4.538 m/s in a first-step estimate while other free nodes
reach only 0.006 m/s. The original trajectory fails shortly
afterward. Continue using the same frame zero from the
A3 slow training motion. Change only the positional constraint
during reconstruction. Keep both driven corners exact. Never
apply these constraints during the free motion.

Compare a point observation and a Gaussian patch with a 9 mm
standard deviation in the reference cloth plane, truncated at
22.5 mm. Weight by lumped material area. Use the mean
displacement from the bilinear interpolation in each patch to
preserve the initial correspondence, including at the boundary.
Do not force a patch centroid to coincide with its edge node.
Use three coordinate limits of r divided by √3, with r in
0, 0.25, 1 and 2 mm. These are assumed spatial uncertainties,
not published measurement errors. The point with r = 0 is
the original F26d fit. Compare 7 changes × 9 inputs (63 CPU
fits). Preserve the optimizer cap, energy, orientation, mass,
force balance and speed gates. An observation is inconsistent
if either driven point moves over 1 µm or any weighted shift
exceeds r by over 1 µm. Report the largest individual marker
shift separately, including for patch averages. Plot maximum
proposed speed, strain, actual marker shift and load by method.
Keep every failed fit. Treat the iteration cap as unresolved
convergence.

For a dynamic test require all nine new fits to be valid and
each marker to remain within 2.001 mm. Require the worst
free-speed estimate and worst peak strain over the nine inputs
to improve against the exact fit. Among eligible settings,
minimize worst predicted free speed, then worst peak strain,
then r and patch size. Retain a point control at the same
positive r for a patch winner where eligible. For each selected
setting run the previous 13 five-second GPU starts (eight
from the two main grids, four time refinements and one fine
mesh) and repeat the central 33 × 49 setting 3 at 48 kHz
on CPU. Compare startup hashes to the CPU estimates and use
the unchanged guards and motion error from F26c. Require
all 13 motions without guards, no worse mean error on paired
complete motions and stable loads before further calibration.
No held-out motion or material change here.

### F36t · 2026-12-13 UTC · form the crease from the center

F36i retains center stacks on the powered hands but misses
every powered edge half fold. Start at the midline of the
same 240 × 320 mm sheet on the same horizontal surface,
grasp a ridge and raise it until the hems can touch. Lay
the ridge toward the far side. No pins, slits, helpers,
touch decisions or hand-linked cloth. Hold the same 155 mm
hand, stepped pad, 36 and 22 mm openings, both Staged
drives, direct guide, 48 kHz step, order two, fixed
accumulation, 10 mm base mesh and 48 mm release. Reuse
the six edge starts in twohands 0–5. This is a change to
the grasp site and reference, not an isolated pad test.

Keep the same approach, closure, 68 mm lift and 3.05–3.35 s
dwell. Keep the hands at ±104 mm. From 3.8 to 5.4 s raise
the center to 140 mm above the pickup level. Hold 0.4 s,
then lower to 108 mm by 6.8 s. During the following three
seconds move it 108 mm toward the far side and lower to
14 mm with either a straight trajectory or a quarter
ellipse. Release at 9.96 s and retreat vertically. Use
quintic timing and screen reach, speed and bounds at
200 Hz before GPU motion. Compare 2 paths × 2 openings
× 3 drives. No outcome exclusions. Measure contacts,
retention, marked material slip, timing of first hem
recontact, matching of hems in flight, registration and
release. Observe only. Show paired gaps through placement
and the fraction of the grip retained by each side.

Keep all original F36i flags including displacement of
the supposedly stationary half. A center crease can turn
both halves over. Report an additional free-placement
test for the intended orientation, independently of the
old score. Keep every gate except the old stationary-half
displacement for this second score. Also require a median
paired error ≤15 mm, p90 and hem p90 ≤30 mm, ≥85% of
paired points with the near half at least 1.5 mm above
the far half, final height range ≤20 mm and median error
≤15 mm for the far half reflected to x' = 120 mm − x
with unchanged y. Require both hems at least 5 mm above
the table together during the high pause. Require both
motors to clear a setting before a finer repeat. An
alternate placement never replaces an original failure.
If the cloth stays held but the hems separate, investigate
the physical laydown and edge contact before perception.

### F39k · 2026-12-13 UTC · where the rotating energy goes

F39j imposed zero velocity immediately after the selected
delay. Preserve those results. Test the first compression
peak of the Early cartridge against a fixed load. Start
at the F39j trigger or at the end of its prescribed-speed
5.125 ms delay. Use perfect sensing or the earlier warm
10 kg error case as a sensitivity, both 2.3 and 31.5 N
thresholds, all four original speeds, and the same 128
tolerance corners. Log any required drive torque already
above the available envelope during that forced approach.
Keep those trials as conditional impacts. Do not claim
the powered approach could maintain speed there.

Compare the M1 and M6 reflected motor models in three
conditions after the delay. Test zero electrical torque
(coast), a zero effort command retaining speed-dependent
electrical damping and an ideal opposing 1.2 N m brake.
Include mechanical drag, the existing 0.82 transmission
efficiency and the 18 N s/m parallel damper. Include the
rotating mass of a hypothetical disconnect output in the
two disconnected cases only. In this optimistic branch
remove the whole motor inertia, drive, motor friction and
mesh dissipation. Compare 10 and 50 micro kg m² downstream.
The F39f drive plate and four pins total under 8 g inside
25.37 mm. This bounds their combined inertia under
5.2 micro kg m². Additional fasteners and release parts
are unknown. No mechanism or trip delay is implied. The
two lags apply to these cases as well. This gives 256
conditional impact tests, each on two time grids.

Integrate one positive compression stroke, stopping at
the first velocity zero or the earliest possible stop
at 2.65 mm. Include inertia and peak elastic plus viscous
reaction per jaw. Report maximum travel, lag, remaining
kinetic energy at impact, compression time, actuator
work, elastic work and dissipation. A hard hit has no
bounded peak force. Keep task and 36 N limits unchanged.
Compare 100 and 50 µs for the motor, 2 and 1 µs for the
free plate. Require identical per-corner limit decisions,
≤0.02 N and ≤2 µm change in peak reaction and maximum
position respectively and ≤10 µJ energy error against a
separate analytic spring integral. Report any unresolved
numerics. Plot limits by speed and stopping mode. Keep
the physical release open until construction, reaction
under recoil, unloading, holding and fault behavior can
be measured. These are internal machine load constraints
only. No force here is a human exposure criterion.

### F39l · 2026-12-13 UTC · can an overload release pass the normal load

Before packaging a disconnect, derive the static setting
window at the cartridge input. Use a 10 mm pitch radius,
two equally loaded jaws and a 36 N per-side internal
ceiling. Put the unknown loss either upstream (1.00 to
the pad), half downstream (0.91) or all downstream
(0.82) to separate sensor location from actuator demand.
These are bracketing assumptions. Account separately for
both a 31.5 N request and its allowed low end, 28.35 N.
Also test 20 N. Use relative breakaway uncertainty 0,
1, 2, 5 and 10 percent. This is 45 static intervals.
Require the least available grip at the lower trip threshold
and no over-limit spring reaction at the higher threshold.
Plot the available width and maximum fractional tolerance.
The release must work in both directions. This screen
excludes transient overshoot, hysteresis, force imbalance,
re-engagement, slip heating and drop risk. No purchased
component is implied. An empty interval rules that location
out even with immediate braking.

### F39m · 2026-12-13 UTC · follower retention without a spring

The F39f shoe measures 1.00 × 4.80 × 4.88 mm along
the channel, across it and through the plate respectively.
The 4.90 mm slot is nearly as wide as the first diagonal.
The 5.30 mm space from the plate to the floor exceeds the
second diagonal. Test the shoe independently, with no
spring, applied torque or servo. Retain the old CAD. Use
the F39g Early 14 channel centers and shoulder positions.
Model both signs of travel by reflection. Do not mix
Early gaps and the Middle travel limits.

Compare 1.00, 1.25 and 1.50 mm thickness, 4.88 or 5.18 mm
axial length and three inner neck offsets for each track.
Use 1.70, 1.80 and 1.90 for primary and 2.05, 2.15 and
2.25 mm for secondary. Increase the nominal pocket end
distance by the additional shoe thickness to preserve
space for the free spring. Keep the 1.70 mm outer neck
and original radial width. Assume ±0.05 mm error in pin
track radius, ±0.005 mm pin radius and one of 0, 15, 25,
50 and 100 µm independent symmetric errors on the shoulder
and end locations, both necks, slot width and closed depth,
shoe thickness, width and axial length. Evaluate all 2,048
sign assignments per combination, including duplicates at
zero allowance. This is 180 deterministic envelopes.

Require ≥40 µm total sliding clearance on both axes, at
least 0.10 mm overlap at each lip even with a shoe against
the opposite wall, ≥0.05 mm swept pin clearance through
0.275 rad, a radial outer wall of at least 1 mm, positive
clearance to the solid spring stack and the F39g engagement
bounds of ±0.015 and ±0.025 mm equivalent input travel.
A rectangular shoe must be unable to turn fully sideways
in either straight section when the cap is present.
Use its diagonal to test each plane independently. Report
the first wall contact angles, any surviving spring seat
length mismatch and the smallest margins. This necessary
rigid check excludes several-axis binding, actual wire
dimensions, friction, axial cap holes, assembly sequence
and wear. No force or endurance credit.

Plot retained tolerance versus dimensions. Among track
pairs with a common shoe choose the largest shared tolerance,
then the least added thickness, then the larger minimum
of pin and lip margins, then the smaller change from the
old offsets. Deliver a dimensioned unpowered fit strip with
the original and selected channels side by side. Include
both nominal shoes, a gauge for closed depth and a
positive interference control. Test CAD validity, slot
widths, fit at both signs of travel, interference, STEP
round trip and STL topology. Keep binaries local and
the generator, dimensions and hashes under version control.
No publication of a powered component.

### F39n · 2026-12-13 UTC · shoulder contact and first transmitted force

The F39m fit can clear the onset requirement at the pin yet
leave the spring cavity ±45 µm off its intended length. Use
the F39h Early case 7 (wide readings and 2.70 mm stop).
Retain the 128 signed combinations of rate, radius, onset
and sliding friction. For a known positive cavity error the
shoe may move freely until it reaches the coil. For a
negative error a coil presses the shoe against the shoulder
before contact. Transfer the force to the pin only on
contact. At exact contact bracket both sides of the jump.
Allow a static load at the threshold in the inverse map.
Assume rigid seats and no stored kinetic energy. Restrict
this check to one direction with reflection symmetry.

Test the previous zero-gap length and ±45 µm bare seats
on each track. Add independent free spring length error
of 0, ±50 or ±100 µm, keeping solid length unchanged.
These are sensitivity ranges. No vendor length tolerance
is implied. Repeat with measured residual gaps on each
track in [−10, 10], [−20, 0], [0, 10], [0, 20], [10, 30],
or [0, 45] µm. This assumes a selected length, fitted seat
or shim can achieve the assigned gap after measuring the
actual coil. Test all three free lengths on these fits
as well. For a zero gap also include ±50 and ±100 µm
length error with the seat refitted to zero. This makes
24 envelopes with 2,048 corners each including duplicate
signs. Use the earlier independent contact tolerances
even if a given combination cannot be manufactured. Check
motion and load only. Wall thickness and shim access
require a separate drawing and no geometry credit.

Preserve the F39g stroke, solid, fractional compression
and bearing limits with the revised free length. Include
the secondary pickup on either side of a force jump in
the bearing check. Preserve monotone calibration order,
four test forces, ±0.10 N reference, ±15 µm calibration
position and ±25 µm use errors. For a load recommendation
require all four and no misses on the 610 F39h ramp
requests. Score the four separately for diagnostic use.
Record preload step, onset shift, worst position reserve,
force limits on the ramp and per-gate counts. Plot these
against measured seat residual. Compare zero length and
zero gap to F39h before interpreting any difference. For
a first passive fit prefer no preload, then the widest
nonnegative residual covering all three assumed lengths
and four test loads. Do not treat a plausible fit as a
continuous-range force controller or assume rapid contact
is benign.

### F38s · 2026-12-13 UTC · bearing area with one fixed fingertip

F38o found no strip or round end force at peak drift on
the five assisted loads above 8 mm. With the grip center
28 mm above the tangent, the 44 mm nose ends 6 mm above
the plate. F38p case 16 still exceeds 10 mm with the
12 mm projection. Use its parent F38o 14 mm profile and
the full rounded face as matched controls. Hold nominal
mass, 155 mm palm, central reach, R8 nose, 28 mm offset,
24 mm vertical immersion and all other commands fixed.
The F38p 10 mm result is pending and remains in the study.

Compare one heel ending 8.5 mm behind the tip with the
same 44 mm central width, and two 14 mm projections with
a 64 or 80 mm central width. The latter extend 4 and
12 mm below the tangent at nominal aim. Preserve the
104 mm heel. Vary only the specified width or length in
a branch. Keep the two-piece mass split by volume with
65 g total. Test each on 8 M transfers at 4 and 8 kHz
as in F38p, giving 48 new motions. Check mesh and contact
bounds against both widths. Recreate the original 44 mm
profile through the same path before accepting a change.

Score every motion. Retain F38p thresholds including
all drive and collision limits, ≥2 mm guide clearance,
≤8 mm drift and ≤1 mm difference between clocks. Plot
the paired difference, integrated tangential displacement
and share of summed normal force carried beyond the heel
at peak drift. Count contacts disappearing after lift.
Check surface area and core mass assumptions before cloth
testing. Prefer preserving the 44 mm central width, then
more projection for the same width, then a smaller wider
nose. A change also needs matched laundry and tool tests.
No synthetic plate result establishes actual wet handling.

### F36u · 2026-12-13 UTC · isolate pressure integration on a flat sheet

F36h observed missed intersections. F36l observed different
loaded sites on the same material lattice. Before increasing
the number of command parameters, isolate the pressure law
itself. Use the initial flat configuration of a 160 mm square
with the same 1.5 mm contact radius and 50 MN/m³ normal
stiffness as the CUDA grip. Hold the R8 nose stationary at
a known indentation. Set both velocities, deformation and
previous tangential history to zero. No unknown motion,
feedback, cloth dynamics or table contact in this check.
Score force on one finger independently. Use 44 and 104 mm
widths in air with no heel engagement.

For an indentation less than the contact radius, set h
to the distance from the plane to the cylinder axis and
a to the positive transverse edge of contact. Write
R for the nose radius and c for the contact radius.
The central strip integral per unit length and stiffness is
2h [(R+c) asinh(a/h) − a] with a² = (R+c)² − h².
At transverse point x, d = hypot(h,x) − R is positive.
Each flat end beyond the strip adds an integrand
h d / (R+d) [c asinh(b/d) − b], b² = c² − d².
Integrate the latter on both sides by a 96-point
Gauss rule. Check with 192 nodes and an independent
two-dimensional integral. Invert the vertical resultant
at 1.07, 2.30 and 4.50 N, then use the same indentation for
all projected material lattices. Symmetry gives zero lateral
force and a pressure centroid directly below the finger.

Cross 5 and 10 mm elements, alternate and shifted diagonals,
yaw 0, 22.5, 45 and −45°, both widths and three forces with
17 surface rules. The existing shared-node rule uses orders
1, 2, 3, 4 and 6. Extend it to 8 and 12. Also test one
centroid or three symmetric points per subtriangle on
orders 1, 2, 3, 4 and 6. For the latter use cyclic rotations
of a barycentric triple on the incircle, varying its starting
angle by a deterministic index. This preserves total area
and integrates quadratics on each subtriangle. Check force,
moment and reference area numerically. These are new
integration sites only. Leave the inertial mesh unchanged.

Each of the 1,632 static envelopes covers 128 offsets on
a 16 × 8 lattice over two mesh pitches in the two sheet
axes. Count every offset. Require nonzero support on every
offset, vertical error ≤5%, lateral resultant ≤2% of target,
and pressure centroid error ≤1 mm. No exclusions. Plot
force ripple against site count, plus the phase dependence
of the original and best alternatives. If no rule passes,
rank by worst normalized error, then mean squared vertical
error, then cost. Prefer the lowest site count among
complete passes. For an affordable dynamic probe apply
the same ranking separately at ≤24 sites per original
rectangular cell. A static check does not solve crossings,
self-contact, frictional history or actual cloth pickup.

### F36v · 2026-12-13 UTC · dense pressure in actual contact

F36u selects the order-12 shared rule across both pitches
and order four under the 24-site budget. A 5 mm mesh at
order six has the same 0.8333 mm site spacing as a 10 mm
mesh at order twelve. Test that pair on every Middle A
start from F36l. Hold the M1 drive, grip geometry, complete
closure and release schedule, 96 kHz time integration,
pressure law, material parameters, collision detection and
control limits fixed. Compare each against the original
10 mm orders two and four and 5 mm order two. This adds
eight dense CUDA pickups. First repeat the 10 mm two-layer
stepped cases 7 and 18 with the original orders on the
same device. Require identical assets, states where
recorded, measurements and flags for these two controls.
Report any discrepancy before interpreting new differences.

For dense contacts retain the F36l 2.5 mm near-site audit
and original node drift gate. Identify actually loaded
sites on a separate common 0.8333 mm material grid.
Keep the per-site 0.1 mN tagging threshold and report
both initial site sets. Count repeated material positions
at the two pressures only where they really coincide.
Report the effective pressure cut associated with the
tagging threshold as sampling area falls. This diagnostic
must not replace the task criteria. Use F36d cross-grid
agreement without changing thresholds. Report all ten
trials even on loss of lift or numerical rejection.
Plot drift and lift changes by material and integration
grid and report measured cost separately for both.
This is a development check on unmarked flat cloth.

### F38t · 2026-12-13 UTC · show parked release at the guard

Record the highest residual of the eight observation-only
F38r controls. Use the matching contact-preserving command
chosen by F38r on that exact E start. Preserve the original
CPU physics, full 8 kHz and both monitors. Retain two
complete, uninterrupted 20 fps takes. Separately for each
condition record 200 fps from −400 ms inclusive to +800 ms
exclusive relative to planned release, presented at 20 fps.
This gives a view of the upper grip at 1/10 speed.
The switch and hand are subject to occlusion. Compare
measured switch travel to the full-motion result at the
first step of the +170 ms guard. Commands and geometry are
at the start of each step and travel at the end. Display
the relative time of that step and use the same 1.60 mm
development margin. Verify source and recorded assets,
all original metrics, events, clock and encoded timestamps
as well as the outgoing positive request and peak switch
residual. Review camera framing and both guard frames
before citing a clip. These are repeats for illustration,
excluded from independent success counts.

### F39o · 2026-12-13 UTC · transfer the pin coupling to a moving stop

The physical geometry of F39n has only been checked statically.
Replace the ideal Early spring law in the native MuJoCo
stop test with the force generated by 14.55 and 17.90 mm
pin orbits, nominal coil rates 2.24 and 18.38 N/mm, 10 mm
rack radius and direct shoulder contact at 0.030 and
1.195 mm. Set actual force onset by the residual fitted
gap. Retain the 18 N s/m damper per slide, equalized rack,
finite shaft and delays of F36q. At each step compute
the secant through the unloaded endpoint of each active
tendon from the circular sweep. Include the friction torque
opposing relative motion with zero friction at zero speed.
Update both tendon stiffnesses before stepping. Check
the resulting force against the passive forces on both
slides and the rotor at every integration step, with
a tolerance of 0.00001 N referred to one slide. Abort
interpretation on any mismatch. This is a memoryless
contact law with the old damping, no pin impact and no
modeled mass for the floating shoe.

Use six settings. At nominal rate compare 0, 22.5 and
45 µm positive gap with no sliding friction, plus 22.5
µm at coefficient 0.10. Include a softer pair at 90%
rate with 45 µm gap and a harder pair at 110% with
zero gap, both at 0.10. These are deterministic probes.
Keep the F36q controller first. Compare an inverse
computed from the nominal rate, 22.5 µm gap and no
friction on exactly the same six settings. The nominal
inverse has no access to the actual setting, stop or
load signal. Add the original ideal spring with its
own inverse as control. The 13 conditions cross two
motors, both three-bus sample slots, 8 and 48 kHz and
1.07, 2.30, 20 and 31.5 N per jaw for 416 trials.

Retain the 12 mm slide start and the 3 mm stop with
30 kN/m stiffness, 80 N s/m damping. Start closing at
0.15 s, reverse at 1.30 s and open for 0.70 s under
a 2.30 N request. For the slow 1.07 N probe only,
extend closure by 1.55 s to allow the 4.5 mm/s slew
to traverse 9 mm. Average normal reaction over the last
200 ms before opening. Require contact, a clear stop
at finish, mean reaction within ±20% for the two light
loads or ±10% for the others, both peak stop force
and spring load ≤36 N, ≤2.65 mm relative motion before
the earliest possible hard stop and all previous drive
limits. Report the older F36q gates independently.
Compare the 16 matching control records to the original
native Early responses before interpreting a change.
Keep every miss. Plot the paired response by request,
gap and inverse. Withhold a physical controller choice
if behavior changes with the clock or assembly.
Separate motion of the free jaw from accurate loaded
force and from the static force calculation.

### F38u · 2026-12-13 UTC · trigger corners on the parked tool

The supported 24 N parking command passed 192/192 at the
F38r development margins. Keep the E start with the
largest residual for the full pad on M1 and the matching
stepped M1 start, 196 and 198. Retain 24 N on the upper
hand during the final supported hold, the same 0.15 s
ramp and all earlier delays. Use the original handle and
switch assumptions at their bounds. Cross 28 and 36 mm
diameter, ±0.4 mm error in marked diameter, ±20 mm
button offset and 1,200 or 1,700 N/m switch spring rate.
Test all 16 sign combinations at both 4 and 8 kHz on
each start, 64 trials. Do not change wheel resistance,
pose errors, tilt, measured starting station or sleeve.
These are parameter probes at one prepared parking rail.
No physical measurements or held-out qualification.

Require all F38r gates including verified hold until
release, activation, no residual over 1.60 mm, peak axis
speed ≤36 mm/s, the original force limits and completion
without recovery. Preserve earlier aborts. Log the first
event time, observed switch at the guard, pressure and
position extremes plus all attempts to resample. Plot
the error by diameter and marking error. Separate failures
before the 250 ms hold from those at opening. A paired
missing observation cannot count as a release pass.
On a miss test the corresponding known-state reference
with the same physical settings before assigning a cause.

### F39p · 2026-12-13 UTC · bin coils before adding feedback

The 15 failed moving stops in F39o were confined to the two
±10% coil pairs. At 31.5 N, one replacement inverse caused
four new underloads on M6. Keep the simple controller for
a mechanical comparison. Try selecting the two springs to
within ±5% of each nominal rate, with no new sensors.
This is an acceptance interval to test. Availability, yield
and the cost of sorting are unknown. Hold the residual
fitted seat gap to 0–45 µm. Use the previous slow stop
experiment and all gates. Test six signed cases, each
at coefficient 0.10, with both coils at the same rate
extreme. Use 45 µm clearance at the low extreme and zero
at the high one.

1. Original ±10% rate, nominal pins and shoulders.
2. Selected ±5% rate, nominal pins and shoulders.
3. Selected ±5% rate with both radii low by 0.05 mm,
   and primary and secondary shoulders later by 15 and
   25 µm for the low extreme. Reverse all three changes
   on the high extreme.

Cross the two F39o command laws, the original 100 µm slide
scale and the previous 25 µm alternative. Translate the stop
by 0, ±25 and ±50 µm under both scales without telling the
controller. These points include repeated encoder phases on
the finer scale. Use both motor responses, read slot A and the
same four loads at 8 kHz. This gives 960 starts. First match
the 32 original control records with no shift and 100 µm
scales under the unsorted cases. Plot seat force errors by
load, selection, motor and slide scale, including peak loads,
stroke and the previous limits. Declare a screen success
only if every case passes both extremes across all five
stations, requests and motors. Keep the two inverses and
scales separate. Compare a fixed subset at 48 kHz in slot B
before promoting any one setting. If a remaining discrepancy
is larger than 10% above 10 N or 20% below 10 N, first
measure the effective force versus deflection on the actual
assembly or change the transmission. Do not assume matched
coil rates can eliminate position error. A pair of signed
corners is insufficient to bound independent tolerances.

### F39q · 2026-12-13 UTC · match cavity clearance to take-up

The ±5% rate group with nominal geometry passed 320/320 in
F39p. Moving the radii and shoulders by their assumed errors
brought back 25 misses. Instead of always pairing early
engagement with zero clearance, match a late assembly with
zero fitted clearance and an early one with 45 µm. This
inverts the pairing at unchanged ±5% rate, arm and take-up
errors. Keep the same friction and force limits. Test this
passive matching principle before changing the control law.
The two endpoints assume exact sorting, so a pass would
require another test of achievable residual intervals.

Use three contrasts at 0 and ±50 µm stop displacement. Use
both motors, four requests, two inverses, 100 and 25 µm
slide scales, 8 and 48 kHz on slot A and 48 kHz on slot B.
Reuse the A 8 kHz starts with ±5% and with the adverse
radii and shoulders from F39p. Add the reversed fit on all
three grids, 1,344 new stops in total. Prepend the two
B replays from F39o (397 and 413) and 64 controls at the
central stop on the adverse geometry in A at 8 kHz.
Require identical earlier model hashes, indicators and
measurements after omitting only the new encoder trace.
Store all 40 slide counts at the configured resolution in
the observation window beside the older 100 µm diagnostic.
Hold all F39o thresholds. Compare matched errors, first and
last touch, drive limits and decisions. Report separately
any effect of step size and bus slot. No choice without
success at both endpoints across all 144 conditions per
scale and inverse for that fit. No assumption of accuracy
between selected points or of manufacturable seat matching.

### F38w · 2026-12-13 UTC · reference check near the switch margin

All 64 F38u trials meet the registered reserve. Two E 198
trials have less than 0.10 mm additional release margin.
Keep both signs of the marking error on the 36 mm handle
with −20 mm button offset and 1,200 N/m switch stiffness.
Fix the 24 N upper demand and every other setting, including
the timer. Compare E 196 and 198 with their matched M 192
and 194 references. Test both full and stepped faces at
4, 8 and 16 kHz. Reuse all eight covered E settings.
This adds 16 motions. Keep the original scores and report
1.50 mm separately. Check per-tick hold until the lower
and upper close commands change, actual positive request
time, first force reversal, guard travel and difference
between adjacent rates. Trace any disagreement before
drawing conclusions about fit. The 16 kHz check refines
the integrator while keeping the control clocks fixed.
Even identical decisions do not establish measured accuracy.

### F39r · 2026-12-13 UTC · transfer the pin law into Warp

Run the same symmetric stop with the native and reduced
cloth drive. Match F39o at the two light and two heavy
loads for both 8 and 48 kHz, both slots and motor models.
Use all 32 ideal controls, the 32 nominal 22.5 µm no-drag
pins, the 32 with the same gap and 0.10 sliding friction
and both reversed fits with ±5% rates from F39q. Keep the
Early inverse and 100 µm scale. Include separate nominal
inverse cases for codes 397 and 413, which disagreed at
the two clocks. These 162 cases run first on CPU Warp
and then CUDA. Compare every native result with F39o
where identical inputs exist. Use the same explicit
feedback delays and the original 0.70 s opening. Do not
adjust the contact stop or force based on the answers.

Compute two pin torques directly in the cloth shaft update,
including the friction direction and relative damping. Use
a fixed center inverse when requested. Test this expression
separately at rest, during loading and unloading, both signs,
on the two tracks and across the knee. Compare the recorded
absolute peak force against direct evaluation of every
recorded reduced state, with 0.00001 N tolerance. Require
the same native passive-force check as F39o. Keep the
existing F36q model-agreement and drive gates and F39o
load, travel and force gates. Require 0.5 mm maximum
trajectory discrepancy and 10 ms first and last touch
agreement, even for acceptable final positions. Report
model mismatch separately from overload and mean force
error. Pair CPU and GPU responses and check actual CUDA
event time, memory, stability and measured utilization.
This scalar stop is a portability test, unsuitable for
estimating broad GPU throughput. Preserve CPU fallback.
A matched rigid stop cannot establish cloth traction.

### F39s · 2026-12-13 UTC · distinguish slide friction from rotor friction

In F39r CPU case 33 the two solvers both read 30 counts
but the native result is 1.004 N and the reduced stop is
0.750 N. The ideal control also misses at light load.
The reduced solver applies a capped impulse capable of
stopping the carriage outright. An isolated friction-loss
constraint in [MuJoCo](https://mujoco.readthedocs.io/en/stable/modeling.html#friction)
uses a velocity reference and finite impedance. The issue
may therefore lie in the dry friction assumption before
any contact or sensing error. Test that hypothesis on the
same free-to-loaded stops. Keep the original reduced model
as a separate endpoint. Neither endpoint is a measurement.

For one uncoupled scalar degree of freedom with mass m,
velocity v and smooth generalized force F, test whether
the native friction force is the negative of 0.9 times
(F + m b v), clipped at the configured dry limit. Here
b is 2 divided by 0.95 and the time constant, 20 ms for
the slides and 2 ms for the rotor. Read the impedance and
time constants in the actual model, with the dynamic dry
limit set on the rotor. Check against both slides and the
rotor on every step to 0.00001 N per jaw on the symmetric
free-axis bench only. Exclude coupling to wrist or contacts
in that comparison. Report a failure of this scalar
prediction separately. Account for passive damping in F.

Replace only the slide rule, only the rotor rule and then
both, without changing limit magnitudes, encoder, motor
law, stop, regulator, timestep or force demands. For all
three variants compare ideal, nominal center, nominal with
drag, matched low and matched high. Take M1 and M6 in slot
A, 8 and 48 kHz, at 1.07, 2.30, 20 and 31.5 N as in F39r,
giving 240 new CPU runs. Add 16 original hard-rule controls
on the center geometry covering all four requests. Require
that every original metric and all events match on controls
after removing only new observations, all native results
match across variants and all F39r decisions remain visible.
On the last 200 ms, separate the signed contributions from
the pin, joint damping, dry force, stop and residual inertia.
Report force, first and last contact and displacement error
relative to native on every pair. Do not tune parameters to
the stop. Use the two slide endpoints as a sensitivity test
for actual pickup, and retain both failed and passing runs.
Keep the real breakaway force and any driven sliding creep
as physical tests before committing to a controller.

### F39t · 2026-12-13 UTC · independent errors in an assembled pin pair

With the clearance reversal in F39q, all 576 trials pass
at the two signed endpoints. Break the correlation between
rates, radii and take-up. Keep the Early command and 100 µm
slide encoder used in earlier chores, 8 kHz slot A, nominal
3 mm stop, both motor models and all four requests. Test
a passive assembly rule based only on measured engagement.
For an early shoulder fit the seat to 35–45 µm clearance.
For a late shoulder use 0–10 µm. These correspond to 40
and 5 µm nominal targets with ±5 µm achieved error.
This is an assumed tolerance at the measured free length,
with no claim about practicability. Disallow preload.

Vary rate by ±5%, pin radius by ±50 µm, take-up by ±15 µm
at the primary and ±25 µm at the secondary. Independently
choose every sign on both stages, including the residual
gap sign after the fitted target is chosen. This gives
256 mechanical configurations at 0.10 sliding friction.
Run all eight load and motor combinations for each,
2,048 new motions. Include the two F39q exact reversed
corners in these 256 and require 16 corresponding repeats
with identical model hashes and all measured stop quantities.
Retain the F39o passive check and all operating gates.
Plot force error by signed rate pair and request. Record
the worst admissible error margin and fit condition on
each pulse. Count any failure against the assembly screen.
Do not extrapolate from the centered stop to arbitrary
encoder phases, mixed sliding coefficients or dimensions
inside the tested intervals. Use the observed extremes
for the next sensitivity test before proposing a fit.

### F38x · 2026-12-13 UTC · apply the marking error to registration

The F38u and w marker signs have identical assets, events
and metrics in all matched M and E pairs. Code inspection
shows the known diameter enters the station detector only
in mode A. Preserve both signs and every outcome. Count
32 distinct E settings in F38u and eight distinct added
motions in F38w. Use them as exact repeat checks. The
marking error has not yet been varied in an active path.

Now apply all 64 F38u cases to the matching synthetic
registration starts A 200 and 202. Verify that only the
mode and three identity fields change. Read the estimated
pose, any gate, resample or retry, fast and sampled switch
motion, maximum speed and all hold and transfer checks.
Compare mark pairs at fixed physical dimensions to each
other and to E, retaining the full precision simulation
states when available. Count identical dynamic responses
explicitly. A detector abort is an incomplete task with
no measured release. Do not impute zero. Keep the same
1.60 mm and 36 mm/s reserve and 1.50 mm extra margin.
The added sensor is synthetic with known bounds, and
the station is still assisted. No held-out qualification.

### F38v · 2026-12-13 UTC · the same 64 mm end across chores

F38s returns 7/8 qualifying pairs at 8.5 × 44 mm and 8/8
each at 14 × 64 and 14 × 80 mm. Advance the narrower of
the qualifying noses under the declared ordering. Keep
the 155 mm palm, 104 mm heel, fixed R8 end, 14 mm projection,
65 g pad and the existing drive schedule. Use the original
uniform density approximation at this stage. The separate
mass check assumes a 1 mm wrap over the two long sides and
the leading arc, 4 g hardware centered 14 mm toward the
heel, and a core filling enough volume for 65 g. Assess the
resulting center shift separately. No stiffness, grip or
cleanability inference from assumed construction.

Test every stepped input in F38o and F38r with only the
central width changed. Reuse all 16 identical M dishwasher
motions. Add 16 E and A dishwasher cycles, 16 assisted
washes, 48 counter and mop runs, and 96 assisted vacuum
returns. Score every original criterion. Retain the 8 mm
drift, 2 mm guide and 1 mm clock gates for plates where
measured, 1.60 mm and 36 mm/s vacuum gates and all original
wrist, pressure, load and base checks. Confirm that the
expanded grip actually reaches the build and collision
paths. Compare matched M, E and A to both the previous
14 × 44 and the full control. Report cycle and load
failures separately. Clock agreement is only testable
where both rates exist. A failure in a prepared scene
remains a failure. This is a shared development hand,
not a new grip for each chore. Keep the basic handle
and stationary wash assumptions explicit.

### F39u · 2026-12-13 UTC · sensitivity near an encoder boundary

Every one of the F39t cases passed at the central stop in
slot A and 8 kHz. For each request and motor choose the
lowest and highest mean stop force across the 256 error
combinations, taking the first in case order for ties.
Keep these 16 assemblies paired with their original
request, 100 µm slide scale and Early inverse. Shift the
stop from −50 to 50 µm in 12.5 µm steps. This traverses
one nominal scale pitch without informing the controller.

Test these 144 conditions in A at 8 and 48 kHz and B at
48 kHz, 432 motions. Include all 16 covered A 8 kHz records
with the 40-sample encoder trace. Check all earlier assets,
metrics and flags after removing that observer. Keep every
F39o criterion. Plot reaction error by shift and count
any changes in reported slide code or pass status under
clock and slot changes. Require all levels to pass before
a proposed assembly can advance. This is an adversarial
subset selected from central reactions only. It cannot
bound the other combinations away from the centered stop.

### F36w · 2026-12-13 UTC · acquisition with the plate-compatible end

F38s selected a 64 mm wide end with 14 mm projection.
Before attributing any improvement to the transmission,
change only the end width on F36q Early A cases 0, 1,
3, 4, 6, 10, 12, 13 and 15. These are every stepped
A case. Use the uninterrupted table with a flat, unmarked
240 × 180 mm proxy under one unladen hand. The cloth
has no preformed grasp point. Keep one layer with 36
and 22 mm openings and two layers with 36 mm opening.
Compare the original 10 mm Q2, 10 mm Q4 and 5 mm Q2
at 96 kHz. Report acquisition, held mass, lower layer
displacement, slip, loading, speed, separation, release
and retreat where the script observes them. Keep every
existing F36l gate, including the F36d paired numerical
test. Report the width contrast apart from refinement.

For both 36 mm openings at both Q2 pitches, retain this
same controller and use the F39r nominal center pin pair.
Compare the original hard dry impulse to the F39s slide
rule only, with the same rotor friction and force limits.
There are nine width transfers and eight additional fitted
runs. Keep any disagreement as physical uncertainty even
if one rule is closer to a native rigid stop. Require both
rules and both grids to agree before recommending that
contact for hardware. A physical rail test remains necessary.

### F36x · 2026-12-13 UTC · actual folding, spread and stack with one package

Apply the F36w Early M1 center pin pair, 36 mm opening,
64 mm strip and both dry endpoints to the original F36i
half fold, both unrestrained drops, center and leading
stack paths (cases 1, 7, 13, 19, 25) and the two F36t
center lifts (1 and 7). Use both hands with the shared
three-device schedule and jaw slots A and B. This changes
multiple features together. Compare only the friction
endpoints causally here. No opening, travel, shape, cloth
or timing retune. Check every request at 200 Hz before
running the 14 contact simulations. Keep the original
trajectory, motion, grasp, speed, strain, layer, release
and retreat checks per family. Show failed acquisition
separately from transport, shape and release failures.
Keep initial drop failures visible. Use all available
triangle penetration checks and repeat credible outcomes
at higher resolution. No stack of two initially flat pieces
counts toward a continuous fold-to-stack task. All motions
use guided wrists on ordinary continuous support.

### F39v · 2026-12-13 UTC · pair springs from opposite measured rate groups

F39u #393 exceeds the 22 N operating boundary with both
rates at +5%, the largest pin radii, earlier shoulders
and 35 µm gaps. All three final codes are 23. Test a
passive assembly change. Preserve all earlier configurations.
Keep the measured gap rule, Early inverse, 100 µm scale,
friction, commands and shifts. Use primary −5% with
secondary +5%, then primary +5% with secondary −5%.
No finer rate tolerance, added control or new spring.

Within each rate pair reuse the centered F39t group of
512, comprising 64 remaining error combinations for each
of four requests and two motor models. Select both mean
force extrema in each of the eight groups as in F39u.
Test all 32 selected inputs over the same nine shifts,
two clocks and three timing conditions (864 motions).
Require unchanged repeated measurements after removing
the 40 count observer, and all F39u limits without
exception. Compare the minimum margin, clock and slot
changes for each set of 16. If both sets pass, retain
both for a broader check of intermediate spring rates
and additional geometries. This is an endpoint screen.
Slopes near nominal, coil supply and measurement cost
remain open. Do not discard the original failed trial.

### F39w · 2026-12-13 UTC · make the wider end fit the real bracket

F38s checked a 1 mm wrap on a filled envelope. The earlier
F39f fit model had a 2 mm inner face, solid rounded strip
and two relieved mounting screws. These have different
mass distributions. Freeze F39f. Compare two 64 mm ends
at the same outer geometry, R8 and 14 mm projection.
Extend the F39f pad to ±32 mm. Also form a 1 mm continuous
U-shaped cover with a concentric R7 printed core. Retain
the bracket clearance and the original screw centers and
provide a rear relief in the wrap. Intersect each pair
in the previous three assembled poses, using a stepped
end in every pose, plus the aligned reference at zero
gap. Keep the F39f maximum 0.001 mm³ common volume,
single solids, independent STL volume, topology and STEP
read-back tests. Use the existing passive support for the
fit check. Its original Middle spring geometry still
needs a separate change to match Early.

For both concepts fix 65 g per complete end including 4 g
for the two pad fasteners. Represent each fastener by 2 g
at the hole center halfway through the modeled screw path.
Use the F38s densities, now accounting for actual holes,
recess and arc. Reject solid fractions outside (0,1].
Do not derive part stiffness or friction from mass.
Report the implied density, moment tensor and center,
and the contribution of the bracket, asymmetric racks,
guide blocks and remaining fixed solids with known mass.
Use the wrap for the first mass sensitivity if it clears
these tests. Keep measured finished mass, bond life,
assembly access, wear and deflection as bench checks.
Provide unpowered fit parts only. No powered operation.

### F38y · 2026-12-13 UTC · registered release on the shared hand

In F38x the 36 mm, −0.4 mm mark error, +20 mm button,
1,200 N/m stepped A case (#26) left 0.0333 mm to 1.60.
Repeat all 32 stepped A corners with the wider 64 mm end.
Change only strip width. Keep the same uniform 65 g pad
as F38v. Add slot-matched M 194 and E 198 at the original
two clocks for the worst A physical start. Refine all
three modes there at 16 kHz. This adds 39 new motions.
Retain every F38u/x gate, including sensor aborts, hold
and contact. Compare mark signs, all original clock pairs
and the worst A timing contrast. Report 1.50 separately.
Compare the CAD mass distribution in a separate experiment
to distinguish geometry from inertia.

### F38z · 2026-12-13 UTC · measured CAD moments in motion

F39w clears fit at four poses for both candidate ends.
The F38s 14 × 64 mm motion with the largest spring load
was #37, 0.146 N below the limit. The smallest plate
distance bound was 8.934 mm (#19) with the old guide.
Take all 16 matched M records through five changes. Keep
contact shapes, commands and controller unchanged except
for the explicit housing enlargement. Work in the
wrist frame with no hand mass retune in the feedforward.
Compare the two rates on every hardware variant.

1. Use the solid rounded end and two point masses from
   F39w with the original uniform rectangular stem.
2. Substitute the 1 mm wrap and inner R7 core. Both pads
   include the two 2 g attachment allowances within 65 g.
3. On the wrap, replace both ideal moving fingers by
   the unequal block, rack, bracket, core, skin and
   attachment tensors. Replace the modeled carrier by
   the known-mass CAD parts using their pose at zero
   displacement. Keep the separate rotor by subtracting
   its mass and tensor at X = 97 mm. Move the 55 g jaw
   motor out of the old palm estimate. Retain the same
   manufacturing draw on the remaining 200 g structure
   and the 110 g roll pair. No angular motion of internal
   solid mass distributions except the original rotor.
4. Increase the old X = 88–106 mm guide envelope to
   87.2–121.4 mm to cover the plate and bracket clamp.
   Allow ±82 mm laterally for rack and bearing travel.
   Keep ±26 mm height and the existing stem out to X =
   134 mm. All external collision, wrist clearance and
   per-tick wet plate distance checks remain enabled.
   This conservative guard fills free space between
   parts. Inspect any failure against actual geometry.
5. Keep the guard and add a sensitivity allowance of
   75 g at X = 100 mm on the carrier and 10 g per slide
   at X = 124 mm for omitted parts. These values are
   assumptions and do not certify the total build mass.

Use the same 8 mm drift, 2 mm minimum distance, 1 mm
clock agreement and drive limits as F38s for all 80
motions. Log all original events, finger and wrist loads,
clearance and peak spring force. Verify mass and inertia
after model compilation, and that each step changes only
intended parameters. Keep the original marker cases and
the physical pin and gear test separate. All 11 CAD
solids without mass estimates remain unverified.

### F35h · 2026-12-13 UTC · put the locked cylinders on a powered hand

F35e cases 3 and 7 are the only matched pair to pass on
both meshes. Both use the same freely dropped cotton proxy,
seed 55010, start 1 with 44 mm wide stationary cylinders
of 9 mm radius, axial damping 88 N·s/m and 950 N/m tip
support. On locked cylinders #2 and #6 at start 5 fail
the 12 mm slip gate. Preserve both pairs. Compare them
on M1 with the 155 mm palm, original 116.33 g slide,
nominal Early center pins and slots A and B. Use both
slide friction hypotheses, eight new motions. Require
a feasible 200 Hz check before running the actual grip.

F35e checks for early hand contact during the first 2 s,
then records speed through 3 s while the reference stays
aloft. In F35h add a separate observation over the entire
additional second, applying the same 0.001 N early-touch
limit. Keep timing, width, friction, starting poses and
all previous gates. Check the same projection, lift,
drift, pressure, strain, release and retreat. Require
the full mechanical gates and persistence at both grid
settings and both friction hypotheses. Separate changes
in trajectory, geometry or power from convergence. This
is a specialist contact option, without dish or tool
qualification. For F35e capture original guided #2, #3
and #7 in that order, illustrating the other drop miss,
the shared success and its resolution repeat. Verify
outcome, state digest and event agreement independently.

### F26f · 2026-12-13 UTC · diagnose motion error without changing material

After F26e the selected 2 mm point bound clears the startup
guards but the mean RMS error increases on matched completions
by 0.003891 mm. Keep this negative result. Use the existing
five-second training prefix only, without changing supports,
trajectory, timing, solver, initial reconstruction, material,
observer points or 0.5 s exclusion. There is no further fit
to the material. Audit residuals at setting 3 across all
four F26e grids, the other three 33 × 49 48 kHz settings,
and one CPU repeat of setting 3 at 17 × 25 24 kHz. Use
the original gates. Compare with uninstrumented F26e values
including all failed returns. Allow CPU and GPU floating
differences and disclose them. Never add measured tracks
to version control or public recordings.

Subtract the same translation and yaw of the initial
marker field used in the rigid baseline. Express both
motions in the moving horizontal support frame, parallel,
perpendicular and up. Preserve all ten free markers, and
all 541 scored timestamps. For each point and axis split
mean squared error into squared difference of means,
squared difference of standard deviations and twice
the product of standard deviations less twice covariance.
The last term can reflect timing or shape errors. Require
closure to the original MSE within 0.0001 mm². Report
unshifted errors and the three row totals in all cases.
Check chord lengths between neighboring measured markers
against the nominal grid rest distances at frame zero
and later. Chords cannot give the full membrane strain.

As a diagnostic only, compare centered motion in the
common 493-frame interior after shifting prediction by
integer offsets from −24 to +24 frames (±200 ms). Keep
the scoring window fixed on the measurements. Compare
the best centered error with the unshifted value on the
same window. A positive shift means sampling a later
prediction. This cannot repair the score. Label a term
dominant only if it exceeds half the original squared
error and keeps that classification on all four grids.
Use the split to choose a separate physical test. Do
not train on another motion during this diagnosis.

### F39x · 2026-12-13 UTC · relaxed fit and intermediate coils

Two opposite endpoint pairs tolerate the stop shifts in
F39v. Check what happens between the endpoints. Keep the
Early inverse, 100 µm slide scale, 0.10 friction and all
F39u checks unchanged. For each track evaluate rate
errors −5, −2.5, 0, 2.5 and 5 percent. Keep combinations
with product of errors at most zero (17 pairs). Also
evaluate the subset with equal and opposite errors
(5 pairs including both nominal). Independently sample
radius error −50, 0 and 50 µm and early, nominal and late
take-up per track at the F39t limits (±15 or ±25 µm).
Use three possible residual gaps per track. Compare

- T, free gap from 0 to 45 µm with midpoint 22.5 µm.
- U, fitted gap from 25 to 45 µm on an early shoulder,
  12.5 to 32.5 µm on nominal and 0 to 20 µm on late.
  Include each midpoint. Allow ±10 µm after sorting.

Enumerate the 12,393 static geometries per gap rule.
Estimate each jaw load at the unchanged nominal commanded
travel for 1.07, 2.3, 20 and 31.5 N. No stiction, contact
compliance, motor response or damping in this ranking.
Select the lowest and highest predictions for each gap
rule, rate subset and load. Break ties by lowest code.
Run these predictions through native MuJoCo at both motors,
nine 12.5 µm shifts over a full 100 µm pitch, A at 8 and
48 kHz, B at 48 kHz. Run each unique input once and link
the same records where subsets overlap. Compare predicted
and actual loads and gate reversals. Differences between
subsets may include geometry. A sampled pass cannot bound
unselected cases or establish the yield of real coils.

Challenge interiors separately on 12 new combinations
per gap rule with both signs of ±2.5%, mixed inclinations,
radius and gap levels, some nominal rates, and shifts of
±6.25 and ±31.25 µm. Freeze the combinations before the
first dynamic score. Use both motors, all loads, slot B
at 48 kHz and pair the two gap rules. Prefer free gaps
over post-fit matching, and the wider rate rule over
equal opposite pairs, only if every selected movement
for that rule passes. A miss rules out that assembly
rule with the current regulator. Do not choose a new
limit using the same data. Inspect unresolved static
and dynamic sensitivity before costing an adjustment.

### F39y · 2026-12-13 UTC · design a passive slide falsification

F39s isolates the change to how the slide handles forces
below 0.28 N. Ask whether the two equations predict
measurably different displacement on an unpowered
isolated slide. No robot, spring, cable, powered drive,
cloth or fixture force on the moving mass. Incline a
captive guide with its own hard stops, on a rigid base.
Use the assembled moving masses from F39w without
putting loads on printed fit pieces. Consider equivalent
inert masses and a straight horizontal level check.

For the design calculation compare 0°, 5° and 10° in
both guide directions. Score travel from 0.25 to 2.25 s
after a release from rest. Include accelerations from
the start in simulation. Use constant gravity 9.81 m/s²,
18 N s/m damping, 0.28 N dry limit and F39s nominal
constants. Compare both scalar update rules at 8 and
48 kHz, the exact continuous limit and isolated native
MuJoCo. Do not fit those constants. Require the native
time trace to agree with the soft update within 0.01 mm
and net motions to be within 0.01 mm of the continuous
limits. Compare two moving masses. Emit compact reference
predictions. This is a calculated test design.

For future physical data predefine five independent
releases per direction and angle. Use simultaneous
reference marks, interval bounds on mass, actual tilt,
time and displacement, explicit rejected and stopped
attempts and local files only. Report all readings.
Require the entire input range below 0.28 N for both
model predictions. Compare signed displacement intervals.
Reject a model on a condition when all five observed
intervals exclude it in the same direction. Never count
a stopped, incomplete or ambiguous series as a fit.
Dropping a predicted endpoint cannot validate the other.
Reject a level series that excludes zero before interpreting
inclines. Test analysis on synthetic data separately.
No actual release, order or motor operation is authorized.

### F40a · 2026-12-13 UTC · transfer the wet housing to tracking and sensing

The 64 mm end gives 1.21 mm maximum drift on all 32 F38v
rack cases. The 4 kHz E return 150 leaves about 0.064 N
of drive headroom. The minimum A distance at 154 is only
4.224 mm, below the worst M distance of 8.934 mm. F38z
also extends the actual guard 15.4 mm. A change of housing
can invalidate an otherwise successful manipulation.

Freeze the 16 E and A load and unload states at 4 kHz
in F38v. Repeat without any hardware change at 8 kHz.
Then use assembly moments alone, the same moments with
the actual conservative housing, and the housing plus the
F38z unknown mass allowances, each at both 4 and 8 kHz.
This adds 112 motions to the 16 original controls. Keep
registration, limits, object state, shoe, motor, gains
and assistance unchanged. Require no original flags, no
new retries or interventions, 8 mm drift, 2 mm modeled
distance over the full plate trajectory, at most 1 mm
drift disagreement within each clock pair, 36 N spring,
40 mm/s shaft and slide limits and the original wrist,
contact, pressure and base checks. Keep false detections
and aborts, including those without a completed carry.
Report the first failing component of each comparison
including isolated loss of the guard margin. Show actual
positive clearance separately from the modeling threshold.
Compare to M from F38z on the corresponding start only
after all complete. Retain previous endpoints. Do not
change the carrying pose to earn a pass.

### F39z · 2026-12-13 UTC · finite intervals for selecting springs

In F39x both free and fitted misses require a +5% secondary.
Exact opposite rates in the fitted case survive the selected
motions but are impractical as a sorting rule. Try a primary
at nominal through +5% paired with a secondary at −5% through
nominal. A measured acceptance interval, including errors,
must lie wholly inside its bin. Keep the fitted and free
gap ranges with all other F39x errors and controller settings.

Rank 6,561 cases per gap rule, three levels on all eight
inputs, by the same predicted per-jaw load at all four
commands. Use both extrema at every motor, request, rate,
slot and phase as in F39x, 432 selections per gap rule.
Reuse all exact F39x inputs. Freeze 18 additional assemblies
per rule. For each primary / secondary combination include
two balanced three-level schedules on the remaining six
dimensions. Exercise both motors and all loads, 48 kHz
slot B, offsets cycling through −43.75, −18.75, 18.75
and 43.75 µm, split evenly between signs for each rate
pair. Compare each directly with the other gap rule.
Keep duplicate inputs identified in all counts. Require
all F39x gates, no changes to the clocks or commands and
no inference of continuous parameter coverage. Prefer
the free gap only if all sampled motions meet the gates.
The free gap already requires 0 to 45 µm residual cavity
clearance. It does not imply uncontrolled stock length.

These are measured-rate bins for a possible build. Do
not infer availability of matched parts. Compute the
largest permissible measurement error at the center of
each rate band. Preserve actual rate spread, hysteresis,
centering, contact losses and pair yield as physical
questions. Propose a draw from the opposite side of
the same intervals or an interior challenge only on
a newly frozen test set.

### F41a · 2026-12-13 UTC · the Early cartridge in the complete passive assembly

The earlier F39f stock drum still accepts 0.30 rad.
Keep it separate. Apply the existing F39g option 14 with
stop at 0.270 rad (2.70 mm equivalent), 14.55 and 17.90 mm
pin radii, first take-up 0.030 mm and second 1.195 mm.
Use the B and D followers from F39m, 1.50 × 4.80 × 5.18 mm.
Set the nominal spring pocket depth to the catalog free
length plus 22.5 µm, centered within the unselected
F39x range. Maintain positive restraint under the lid.
Align the shoe axially between the plate at X = 88.7
and the pocket floor at 94.0 mm. Check spring space with
a free axial gap to the shoe when it is unloaded. Stop
window dimensions must refer to the pin center sweep
plus its radius. No angular scaling of the earlier part.

In the exact 64 mm wrap assembly, test both twist signs
at take-up of each pin and at the hard stops, plus neutral,
both 0 and 54 mm jaw travel endpoints and both ±3.5 mm
carrier extremes. Use at least seven poses and include
both axial extremes of the shoe travel. Require the F39f
single-solid, ≤0.001 mm³ overlap gate on all pairs.
Check through a full twist sweep separately in the
drum frame. Bound pin clearance to slot edges, minimum
pin overlap through the shoes, side and end play,
lip retention, separation between pockets, outer shell
wall, axial floor and coil room. Keep the existing fit
gates. Compare the nominal pin force at each requested
travel to the direct transmission model. Include two
virtual negative controls, the previous 0.30 rad limit
with early springs and attempting to rotate past the
new stops by 0.005 rad. Both must be rejected. Do not
try these combinations physically.

Compare the changed fixed mass to F39w. Export revision
specific local STEP and STL geometry on passing, with
non-overwrite checks and independent validation. Preserve
the old fit models, measurements and evidence. Keep the
assembly a passive model with dummy spring spaces and
the dangerous overload identified in F39g unresolved.
A passing model confers no strength, fatigue, dynamic,
sensor, safe use or household qualification.

### F36y · 2026-12-13 UTC · check the unchanged pressure rules again

The F36v controls copied the physical inputs from F36l
cases 7 and 18. Both matched assets, environment and
decisions but differed in recorded trajectories on the
later source. Original drift was 0.472705 and 10.236879 mm.
The new runs gave 0.472685 and 10.541471 mm. Preserve the
failure of exact agreement. The stepped contact kernel
now reads width from an argument. There are also other
source changes. No cause is established. Mark F36q
spring contrasts across revisions as descriptive only.
Within Early the solver is unchanged.

Replay those two original IDs from their own verified
snapshots. Record matched metrics or the error. Run
all 28 F36l starts again on the exact source of Early
and F36v. Also repeat dense cases 8 and 9 on this source.
Preserve inherited commands and orders. No tuning.
Require exact equality of stored initial data, asset
hashes, events and measurements within each revision
for each repeated pair. Compare to F36l using both the
original numeric criteria and exact equality on every
case. Report drift, reaction, tags, loaded point changes
and acquisition. Repeat F36q spring contrasts on this
common revision with the old results still visible.
A failed exact replay on the same source means retain
comparisons only as diagnostics. Keep the new controls
out of all original task denominators.

### F40b · 2026-12-13 UTC · carry the enlarged guard through the other chores

Extend F38z beyond the plate trials without modifying
an earlier scene, palm pose, gain, force target, drive,
timing or tolerance. F41a changes modeled carrier mass
by 0.1084 g. Keep the earlier fixed tensors here to match
F38z and F40a. Repeat all 96 vacuum returns, 48 Swiffer
and counter cases, 16 prepared washes and 39 additional
switch cases from F38v and F38y. Add the missing 8 kHz
tracking and registration controls for Swiffer, counter
and wash (32). Expand the resulting 231 base motions
with full wrap assembly masses, then masses plus the
guard, then guard plus the unknown mass allowances.
The original comparison uses the old estimate on the
same inputs. This adds 725 motions in total.

Keep the separate registered button panel including
the 16 kHz cases. Use the same unassisted, assisted and
limited-registration labels. Keep the original gates,
8 mm grip drift where applicable, 36 N spring and
40 mm/s jaw limits. Also check the prior 1.60 mm and
36 mm/s vacuum reserves and the tighter 1.50 mm switch
test. Check drift differences within 1 mm at 4 and
8 kHz. Report the 16 kHz residual for each of the three
worst switch settings. Report any new detection, support,
transfer, pressure, stroke, coverage or release failure
on its first appearance. No retries or interventions.
Keep fixed implement washing as the assisted comparison.
Retain failures even if a heavier guard later passes.
Check identical geometry across mass changes and
identical controller parameters at compilation. Verify
the changed guide envelope in each task builder.

### F26g · 2026-12-13 UTC · sensitivity to initial curvature

The F26f normal offset alone exceeds half the original
mean squared error across four grids. Gravity and the
unknown grasp boundary can affect the initial shape.
As a diagnostic, test retaining a smooth component of
that shape as a stress-free bending reference. This is
an inferred prior from a loaded observation, with no
measurement of natural curvature. Keep membrane rest
lengths, bending coefficient, supports, forces, air,
contact, integration and the initialized states unchanged.
Do not prescribe another marker or use later data to
estimate this reference. Never export the trajectories
or the reconstructed geometry.

Use only the original first 3 × 4 marker field of the
same F26f five-second training prefix. Interpolate the
positions over normalized material coordinates using
tensor-product natural cubic splines. Measure the signed
dihedral at each interior edge using the same ordering
as F23. Compare a flat bending reference, the interpolated
angles and their negatives. Place the new rest angle
inside the bending torque only. Keep the viscous moment
unchanged. Reject degenerate faces, reorientation or
initial rest dihedrals above 0.35 rad. Stay on the
original signed angle branch. Treat a jump through the
branch boundary as an invalid result. Test rigid
invariance, zero correction on a plane, force and moment
balance and agreement with independent energy differences.
Require <2 µN absolute force error and <2 µN m moment
residual on the small prescribed sheet. Check equilibrium
of bending alone when the posed and rest shapes coincide.

Use integer accumulation for repeatability. Include
weight in the force count, with the added hinge terms.
Run the three conditions at setting 3 on 17 × 25 at
24 kHz, 33 × 49 at 48 and 96 kHz, and 65 × 97 at
96 kHz on CUDA. Repeat all three on the first CPU grid.
Repeat the first three CUDA trials exactly on the same
revision. Require all inputs, saved states, measurements,
events and decisions identical within each CUDA repeat.
Match original F26f assets and unshifted results for
all flat controls. Require the same flags and at most
0.25 mm RMSE change from floating accumulation for
these controls. Report that difference separately.
Keep every F26f measurement and quality criterion,
including the 0.0001 mm² decomposition tolerance and
all failed runs. A positive result requires every
positive-reference run to pass, improve unshifted RMSE
by ≥1 mm over the corresponding flat control, reduce
normal bias and beat the opposite reference on every
grid. No inference on new motions. No re-ranking
material settings. Continue using a flat reference for
ordinary laundry until physical evidence supports a change.

### F42a · 2026-12-13 UTC · separate release drag from the center laydown

On F36t line 36, M1 and M6 retain both sides throughout
the carry. At 9.8 s the hem planar p90 is 11.56 and
10.91 mm. After opening both exceed 17 mm, with the
height range over 24 mm. Every other original drive and
opening also fails. Keep those outcomes. Test the same
two powered 36 mm line cases without a new fixture.
A high free crest can persist after a clean opening.

Cross three changes with both drives. First carry the
midline to 108 or 120 mm from center. Second lower it
to a commanded lift of 14 or 4 mm before release. This
puts the bottom of each uncompressed pad nominally 17
or 7 mm above the plane. Use the same quintic through
6.8–9.8 s. Third translate each palm forward during
the requested opening by zero or half the requested
gap change, 23.6 mm from 9.96 through 11.18 s. This
keeps the nominal trailing pad in place while the
opposing pad clears. Measure the actual response with
finite shaft speed. Do not constrain the fabric or
increase preload. Maintain all F36t parameters otherwise.
Preserve two exact command controls out of 16 motions.
Check each reference at 200 Hz. Keep any rejected path
in the denominator.

Require the F36t controls to repeat their trace digest,
source measurements and flags exactly. Report any
mismatch before interpreting comparisons. Score every
F36t criterion and the original anchored placement gate
separately. Log hem gap, median paired deviation, layer
order, crease position, vertical range, actual finger
positions, gap and commanded versus actual trailing
movement every 50 ms from 8.8 s. Include the planned
end of carry, release and retreat samples and final rest.
A recipe must clear the free placement rule on both
drives before a refinement. Prefer fewer changed factors,
then the smaller maximum median pair error. Otherwise
assess post-release height and shape recovery before
proposing another intervention. No physical force or
laundry qualification from this development case.

### F41b · 2026-12-13 UTC · read both faces around the dead axle

Attempt to measure twist where the springs act, without
requiring a centered magnet, a slide estimate or motion to
initialize at an end stop. Preserve F41a and all its fit
results. Test an alternate uniform rear shoulder extended
to radius 23.3 mm through the original 1 mm recess depth.
Keep the front lip. On each free end face reserve a
0.10 mm optical annulus from 19.8 to 22.8 mm. The code
is ten sinusoidal periods, indexed in the common YZ frame.
A relative angle is unique over ±0.270 rad, with a
separate check on the phase margin.

Place three VCNT2020 keepouts on 21.3 mm at −12°, 0°
and +12° around each of two opposite diameters. The
input reads at +Z and −Z and the output at +Y and −Y.
Use a 0.5 mm optical gap, allow 0.1 mm solder under the
0.8 mm package. Include boards, standoffs, the jaw
motor and both roll motor boxes. Use full carriage
travel in the front board clearance argument. Test
all nine F41a poses with the 64 mm wrap. Retain the
0.001 mm³ solid intersection limit. Check the housing
union from F38z and moving float. Intersect one
deliberately shifted reader with each label as rejection
controls. Independently try the original shoulder with
the same label and record unsupported area. Inspect
the neutral STEP file after export and repeat the build.
Account for additional mass and cost in the hand budget.
Cable bends, fastening, optical response, seals and
strength remain open. No powered or physical test.

### F41c · 2026-12-13 UTC · torsion readout before control

Compare one and two opposed triplets per rotating face.
Compute phase by three-component projection with equal
spacing in code angle. Average opposing complex readings
before evaluating phase. Work in one stationary axis
convention. Compare the faces directly and wrap into a
single period. Sweep relative displacement across both
F41a stops at 25 µm intervals and common angle across
one full turn. Report maximum absolute displacement
error in µm at a 10 mm gear radius, calibration residual
budgets and unambiguous range. Use the prior ±25 µm
screen for four dry setpoints only. Use worst-case
absolute error addition as well as sampled runs.

Evaluate zero error, reversing 25, 50 and 100 µm lateral
center offsets on the two faces, differential optical
signal residuals up to 2% of AC amplitude and finite
ADC resolution. Verify a 12-period ambiguity control.
At 36 mm/s each way, include delay, inter-channel skew
and a missed update. State how much remains available for
elastic deformation and phase registration. Keep the
chip datasheet timings separate from assumed electronics.
A single silently aliased reading, loss of signal
or a maximum error above the allowance prevents
qualification in that condition. Investigate printed
tracks with explicit aperture and calibration perturbations
separately before any control change.

### F42b · 2026-12-13 UTC · where does the loose edge land?

On the partially completed F36r screen cases 13 and 14
both carry through a half fold within 36 mm/s. Their
mean near edges end at X = 147.05 and 145.20 mm
compared with 116.85 and 116.86 mm at the far edge.
Both miss 15 mm median pairing. Freeze the 18 mm/s Early
condition for diagnosis. F36r remains a separate study
over all 21 settings. Keep every F36r result.

Repeat both F36r controls and back up the wrist targets
by 16, 32 and 48 mm before opening, relative to the
108 mm approach endpoint. Retain the original wrist
blend, 18 mm retreat during opening, actuator command,
spring, pose, timing, 44 mm grip and all scoring. Verify
reach and speed of the original and three shorter moves
at 200 Hz. Require the same measured samples through
the lift within each drive on this source. Check prior
control equality separately. Test the signed X offset
as well as placement. Require an original pass on both
M1 and M6, ≤36 mm/s on shaft and slides and the same
15/30/15 mm thresholds as F36r. Report residual ridge
height, projection and face failures even with alignment.
Prioritize a pair with the lowest worst median mismatch,
breaking ties by smaller wrist change. Run a numerical
and contact sensitivity check before broader transfer.

### F42c · 2026-12-13 UTC · separate command timing and spring response

The 21 F36r starts keep all earlier control events. Both
powered controls change their sampled digests across source
revisions. A successful edge lift on Early also changes
the actuator bus. Resolve both issues before attribution.

For one frozen revision repeat all three 36 mm F36i
half folds. Add the passive F36r instrument to each on
that same revision. Require identical initial assets,
state digest, events and all pre-existing metrics before
using it to diagnose the difference. In the powered cases
form the full set of M1 and M6, 15 and 18 mm/s closing,
Early and Staged, with the original local clock and
the serialized three-bus jaw clock. This totals twenty
starts counting shared controls once. Compare final
height at the hold, first contact, paired contact time,
peak aperture speed, interference and signed hem errors.
Use F36r's original and stricter outcomes. Do not pool
springs or clocks. Preserve the earlier source drift and
check exact-source replays separately.

### F41b.2 · fit the rotated packages on the board

All nine F41b poses clear the volume check but the
axis-aligned bounds of four angled output readers
overhang their boards by 0.00349 mm. Retain this
attempt as a packaging failure. Extend only the
pinion-facing edge of both output boards by 0.8 mm,
keeping optical centers, fasteners' reserved spaces
and supports unchanged. Require ≥0.5 mm between each
chip body and every in-plane board edge, repeat all
nine intersections and both deliberately invalid
label tests, and recheck the assembly after STEP
export. This leaves routing and land pattern open.
Rebuild the corrected model twice.

### F40c · 2026-12-13 UTC · how much of the closest corner is necessary?

Interim F40a E unload 139 at 8 kHz has a discrete
minimum in 1.3395–1.3477 mm, below 2 mm, near 69.645 s.
At 4 kHz the minimum is in 5.8038–5.8118 mm near
69.420 s. At the reported 8 kHz pose alone, moving
the front outer wall from 26 to 25 mm predicts
2.327–2.335 mm using rounded measurements. A new
minimum may occur elsewhere.

Keep the original contact model, motion, absolute
position checks, control errors, mass, E and A flags,
2 mm threshold, safety and numerical gates. Collect
the relative transform from every existing transfer
sample. At completion test a rear enclosure from X =
87.2 to 97.4 mm at 26 mm half-height and a front box
from X = 97.4 to 121.4 mm with 24.8, 25.0 and 25.2 mm
half-heights. Both span ±82 mm in Y. Reconstruct the
26 mm box as a partition check. Preserve each lower and
upper bound, normal, witness, nearest time and sample
count. Bracket the minimum of each union to 10 µm.
Choose **25.0 mm** as the primary diagnostic. Do not
relabel the original task. No change to the individual
finger stems or rim. Check all four profiles over the
entire transfer, retaining a compact 10 ms transform
trace from 68 through 71 s within transfer. A projection at
the original nearest pose is insufficient.

Use the same eight E and A unload states × guard and
additional mass. Compare 4, 8 and 16 kHz. Repeat the
first 32 controls from F40a on identical assets and
require equality apart from the observer. Require the
original paired slip test and independently check 1 mm
between gap bounds across adjacent rates. Flag any
interval straddling the limit as uncertain. Keep failure
histories, including the full guard misses. No clearance
credit for any bracket or seal outside the envelope.
Require separate explicit geometry tests after this
diagnostic, including fit and interaction with the rack.
Do not speed up the reference or shrink any required
part to pass.

### F41d · 2026-12-13 UTC · can a paper pattern carry the signal?

This is an optical sampling model. No near-infrared
response measurements are available. Keep the two
10-period tracks and reader positions from F41b.2.
Compare a continuous sinusoidal intensity reference,
600 and 1,200 dpi ordered black/white halftones and
a 600 dpi binary square-wave rejection control. Draw
a 10–90% radiance target inside the annulus and assume
10% outside. Preserve the physical 19.8 and 22.8 mm
radii. Use a two-dimensional Gaussian footprint with
standard deviation 0.50 mm as a hypothesis. Test
0.40, 0.50 and 0.60 mm separately. No inference about
spot size or gain from appearance.

Calibrate each of 12 idealized channels on one
360° sweep at 0.5° intervals at 0.50 mm spot width.
Use one affine projection per face removing constant
channel bias and fitting the fundamental sine and
cosine. Preserve the fitted coefficients at every
test. Include the 0.035 mm midpoint displacement
of the nominal emitter and detector. Test held-out
angles at the midpoint of the calibration grid.
Record peak and RMS phase-derived error at R10
on each face, range of gains, minimum contrast and
the sum of both absolute peaks. Sample 12-bit readings
with nominal 1,536 counts at peak. Compare centered,
opposed 50 µm bearing shifts, and an independent
50 µm label offset rotating with each disc. Add a
25 µm tangential shift at one board as an
uncalibrated mounting error and a single obscured
channel. Keep the contrast failure. Flag residual
errors after a loss even if amplitude remains high.

Require both the sampled sum and that sum plus the
F41c fast temporal contribution within 25 µm, no
contrast below half nominal and no clipping. Keep
a separate 0.5% per-channel additive error bound.
Require room for that bound too before design transfer.
Never pool the fault injections with good starts.
Preserve a repeatable artifact with the calibration
target, scale check, print settings, dimensions and
both faces. No experiment with an actual emitter,
ink, motor or spring has been carried out.

### F40d · 2026-12-13 UTC · separate the handle from the plate

F40a identifies the maximum spring force on hand B
in the closing handle grasp in 128/128 cycles. Four
overloads occur at 240 mm unload, M1 with added mass,
on starts 150 and 154. None begin on the plate.
Keep these two starts, the original reserve and
hardware, and collect the entire cycle without resets.
Change the commanded force ceiling on B only in the
final closing grip, leaving the 36 N ramp before
saturation, every other stage and every servo gain
unchanged. Compare the original 31.5 N internal cap
with 30 N and 28 N ceilings. Use 4, 8 and 16 kHz,
original count feedback and the three-segment bus.
Include the Early ideal cartridge and the center pin
cartridge, with the original linear inverse and
0.1 mm slide readings. This is a 36-cycle comparison.
The uncapped command runs retain the regulator cap.
Keep the original guard, collect F40c pose probes and
do not apply their output to the trajectory.

Log peak spring loads for each stage, latch state,
counts above 36 N, first excursions and a 5 ms trace
from 1.20 to 1.65 s after the final handle closing
command. Require identical XML and identical original
observations with F40a at 4 and 8 kHz under the original
drive. For each cap compare the pre-handle state digest
to its control at each clock and cartridge. Check actual
force rather than inferring it from the cap. Keep the
36 N limit on both hands, 40 mm/s slide and shaft,
2.65 mm pin hard stop, speed and RMS gates, bilateral
grip, controlled panel speed, handle drift, final
latching, drift and clock agreement as in F40a.
Report any remaining clearance rejection even if the
handle grip passes. Prefer the largest tested cap that
eliminates overloads and retains the complete handle
task across all clocks and drives. No extrapolation
to a naked handle or to other dishwasher geometries.

### F43a · 2026-12-13 UTC · cut patterns and seam mechanics before garment handling

The earlier rectangles remain evidence for their original
tasks. Add two small symmetric two-panel patterns in their
own series. They represent a T-shirt and pants with open
sleeve mouths, neck, hem or waist and leg openings. Use
flat material coordinates in X and Y. On each item two
independent meshes share the same outline. Sew selected
edges only. Allow free relative motion elsewhere with
face and edge self contact. Both panels have mass, bending
and membrane elasticity. No node constraints or world
attachments. Leave seam allowance, ribbing, waist elastic,
stitch tear, printed details, buttons and fabric variation
for separate questions. These are controlled proxies.

Use metres in simulation. The tee spans 320 × 400 mm
including sleeves, body width 240, sleeves over the
last 100 mm and a 100 × 30 neck cutout. Sew shoulders,
underarms and sides. The pants span 400 × 280 mm with
a 40 × 260 cutout between the legs. Sew the inner crotch
and both outer seams. Orient hem and feet at negative X.
Test regular mesh pitch 10 and 5 mm and both alternating
diagonal phases. Preserve two independent panels with
no stitches as a control. Record planar area, boundary
length by feature, closed and open segments, connected
components and exposed ports. Require unchanged physical
dimensions and area under refinement and a reproducible
identity for the cut and seam topology.

Use massless tensile links integrated with the panel
forces. For each boundary node the tributary length is
half each incident sewn segment. Set free length to the
effective interlayer distance (3 mm for the original
cotton proxy). Use 80 kN/m² distributed stiffness and
40 µs damping time, with 40 and 160 kN/m² sensitivity
cases. These are declared hypotheses. No compression
and no load inside the slack interval. Apply equal and
opposite forces along the link. No special collision
exclusions. Require zero load at rest, zero resultant
and torque, nonpositive damping power and agreement with
the potential gradient away from slack. At uniform
0.25 mm extension verify total 20 N/m of sewn line,
invariant to pitch up to numerical rounding. Retain the
same checks at 0.5 and 1 mm and the two rate endpoints.
Check the actual Warp kernel, isolated CPU and CUDA,
including fixed reductions. Require relative force error
below 0.0001, residual force below 0.00001 N and moment
below 0.000001 N m. Keep an overstretch flag above
1.5 mm extra length, half the effective layer spacing.
It rejects a simulation screen. It does not measure
failure strength of a real seam. Keep the cleared metric
separate from pressure, interlayer penetration and task
acquisition. Check the limit itself with a 2 mm control.

### F43b · 2026-12-13 UTC · acquire two free panels or a connected item?

Use the two F43a cuts and their unjoined controls with
the F36x two-hand rig, 64 mm end, M1 Early center pin,
hard sliding rule, bus slots A/B, 155 mm hand and
reference positions. Start flat with the lower surface
0.35 mm above the uninterrupted plane. No fixtures,
attachments, object recognition or intervening resets.
Model both panels under gravity even when one is
intended to stay behind. Preserve the nominal F36x
material and numerical guards. Track interlayer and
finger intrusion in all cases.

Use a 36 mm approach, 1 or 48 mm inset, lateral centers
at ±88 mm for the tee and ±90 mm for the pants. Include
the ±82 mm housing in the commanded lateral check.
Compare a nominal contact surface at 6 mm (two effective
thicknesses) and 3 mm (single-thickness command). Keep
1.8 N preload by nominal tip spring response. Include
both seam conditions at both heights. Register all
16 combinations with 10 mm pitch, Q2 pressure, 48 kHz,
even if a device or trajectory gate rejects them. The
hands lift together to 68 mm, hold at least 0.30 s and
return to the same planar location before opening and
retreat. Kinematics require 200 Hz reach, gear angles,
joint rate, jaw rate and approach speed as in F36r.
This is a guided mechanical test only.

Require ≥0.05 N on all four contacts for ≥90% of each
hand's dwell (3.05–3.35 s) and carry (3.35 s through
50 ms before opening) with no carry gap ≥60 ms. Require
two material neighborhoods at 2.08 s, 90th percentile
relative motion ≤12 mm through 3.35 s. On connected
items require ≥40 mm crest in each lateral half of each
panel throughout dwell and ≥5% mass above a 25 mm rise
on each panel. Also report the lower 10th percentile
height of the leading edge on each side, side-specific
seam heights, fraction of each hem clear and whole
article clearance. Two crests cannot establish complete
extraction. Use both panels' per-step force magnitudes
on sewn items and score direct top contact on separated
ones. On the latter apply the same lift criteria only
to the upper panel. Demand less than 0.05 N on any lower
channel during dwell and lower material peak rise under
8 mm and horizontal center displacement under 10 mm
over the full trajectory. Preserve these metrics in
both conditions.

Require less than or equal to 1 mN per contact for the
last half second, at least 80 mm withdrawal, final 95th
percentile material speed ≤0.05 m/s and the original
velocity, contact, strain, solver, seam and drive limits.
Sample geometry at 100 Hz. Require all vertices inside
±300 × ±400 mm. Compare final projected area at 0.5 and
0.25 mm pixel size relative to the initially flat union
and reject disagreement above 0.01. Keep the entire
motion digest and individual flags. A loose control
means two matching cuts, not a mixed pile of garments.
Preserve all outcomes. Test pressure, time, pitch and
seam rates separately before design transfer.

### F43c · 2026-12-13 UTC · return speed correction

At 200 Hz F43b fails before dynamics on every case. Its
58 mm descent uses only half of a 1.4 s motion interval,
peaking at 155.34 mm/s against the existing 120 mm/s
limit. Retain all 16 planned scenarios in garmentlift.
Use 2.0 s in garmentslow, for a predicted 108.74 mm/s.
Shift opening and retreat with the end of the return.
Keep every other input and all F43b tests. A rejected
reference consumes no GPU simulation and cannot count
as a pickup failure. Compare 4 early cases on the
reference and implementation paths before interpretation.

### F40e · 2026-12-13 UTC · move clearance from the front to the rear

F40a recorded the worst gap in A 155, allowance at
4 kHz. A 1.8 mm trim cannot be applied to the original
bracket. Its rack tab spans Z = −24.2 to −21.2 mm,
with an opposing part 180° away. At the rounded
original closest pose alone, two boxes to X = 108.4
and 121.4 mm at half-heights 26.4 and 23.8 give
2.595 and 2.557 mm respectively. These figures select
a trial, never a transfer verdict.

Keep all F41b.2 dimensions, components and kinematic
limits except the two moving stem brackets. Retain full
tab thickness, rack and countersinks over the drive to
X = 104.4 mm. Ramp the outer surface to 22.8 at 107.4 mm,
leaving 1.6 mm of the 3 mm tab through X = 121.4 mm.
Keep both end pads unchanged and preserve reach. Add two
0.6 mm shield blanks at ±26.4 in the rear, ±23.8 in
front, ±82 mm wide with a connecting wall at X = 107.8
to 108.4. Model density as 1.20 g/cm³ provisionally.
Check neutral and the original eight moving poses, the
uncut bracket with the new shield as a negative control,
all solid overlaps above 0.001 mm³, minimum panel gap,
moving mass and tensor. Require 0.35 mm nominal clearance
to either shield, with 0.15 mm left under a 0.20 mm
inward shift. Check the physical distances to a translated
shield as well as the nominal subtraction. Verify unchanged
drive and guide holes, one solid per component, STEP
import and a second local rebuild. No assumptions about
fasteners, stiffness or splash protection from a fit pass.
Publish the dry fit even on failure, and preserve the
earlier housing and fits. A later active transfer requires
a cover and stem assessment before selection.

### F40f · 2026-12-13 UTC · load paths through the thinner tab

Compare both original and revised brackets from their
own STEP solids. Use a linear small-strain isotropic
tetrahedral model with an assumed 2,000 N/mm² modulus
and Poisson ratio 0.35. Compare equal and opposite
36 N transverse line-of-action loads through a defined
drive contact and the shoe. Treat X = 130 and X = 155 mm
as separate resultant locations. Compare full bearing
land restraint with local restraints near the four
fastener holes on X = 118.4 mm. Include a drive-only
control. Keep the loads distributed over finite patches,
use consistent units, check force, moment and work
balance, and distinguish convergence of motion from
singular peak stresses. Validate the solver on rigid
motion and a constant strain field first. Use three
or more mesh pitches and at least one refinement of
the thin section. Require relative change ≤10% on the
last displacement pair and absolute change ≤0.025 mm.
Keep stress ranges as diagnostics without a coupon-based
allowable. Require the inward 0.20 mm profile case to
leave 0.15 mm static clearance and positive margin
under modeled outward displacement. Use 0.10 mm relative
drive deflection as a screen against one nominal slide
count. Check load transfer before accepting a thinner
section. Document the minimum elastic modulus suggested
by linear scaling at unchanged Poisson ratio. These
hypotheses do not qualify any particular material,
fastener, impact, layer orientation, fatigue or wet use.

### F40g · 2026-12-13 UTC · isolate the plate state before transfer

At E 139 with housing, the F40c state-based rack
correction changes from −8.735 to −1.331 to +15.735 mm
in X across 4, 8 and 16 kHz. The plate is about to be
picked up. Test the complete motion from rest through
the original observation at rack withdrawal. Freeze the trace at the original check time and let
the last 240 ms of the rack stage run for exact final
stage comparisons. Exit before the next transit. This is a truncated diagnostic
and cannot earn a completed manipulation pass.

Use E and A on 139 and 143, guard, all three rates,
the original oscillating door and moving basket, full
two-arm dynamics, and the same reference path.
The original plate has higher contact priority and
four-dimensional friction. Verify the active dimensions
in the actual contacts. [MuJoCo contact model](https://mujoco.readthedocs.io/en/3.3.7/computation/index.html)
separates torsion at dimension four and rolling at six.
Repeat with dimension six and assumed rolling lengths
0, 0.10 and 0.50 mm on the plate. Include a zero-input
control to detect the combined change of adding
directions and the solver's observed positive friction
floor (0.010 mm on a stationary deck test).
Use the existing tangential and torsional settings.
The nonzero values are assumptions, not measurements.
Use no supplemental rack, pin or grasp fixture.

Decompose final X adjustment into rack translation
error, plate position relative to its deck and the
depth contribution. Keep observed and underlying plate
pose separate on A. Record deck-relative speed and
the tangential velocity estimate using cylinder radius
and absolute angular velocity. Label the latter as
a proxy when tilted. Record deck and rolling-stop
contacts, active dimension and coefficient as available.
Check the decomposition to 0.01 mm and require original
XML, corrections and stage results against F40c at
each matching rate under the four-dimensional law.
Retain states at 50 ms intervals before 30 s and at
10 ms through the end snapshot. Find the first sampled
time the deck-relative locations differ by 1 mm or
more and identify whether the rate pairs separate
before or after basket motion. Retain the 1 mm
criterion for the final underlying position across
clocks. Report the range over laws without choosing
rolling friction by which one helps the robot.
Determine whether any change needs measured rolling
or impact behavior on the user's rack before further
optimization. No result here can change the F40a
or F40c verdicts.

### F40f refinement · 2026-12-13 UTC

At 0.8 mm both brackets move >10% more at the drive
than at 1.1 mm with the far load and screw restraints.
Keep all original pairs and settings. Extend both
solid meshes to 0.64 and 0.58 mm with the same
element type, loading, tolerances and 60,000 node limit.
Apply the two displacement change thresholds to both
drive travel and the norm in the outer band on each
load separately. Report any unresolved outputs, including
sensitivity to the area selected by the fastener mask.
Treat 2 GPa as an estimate. Test alternative load paths
if the bracket would depend on rigid clamping. Archive
compressed fields locally and preserve numeric responses,
fingerprints and regeneration commands in Git.

### F35i · 2026-12-13 UTC · explain lift displacement and test the common end

F35h #7 has a 12.100016 mm 90th-percentile lift
displacement on hand A. Both hands keep continuous
contact while carrying and the full 2–3 s delay has
zero grip force. Preserve the 12 mm gate on all runs.
Repeat all eight F35h conditions unchanged except for
a passive observer. Then repeat those conditions with
the 64 × 14 mm shared stepped ends, μ = 0.78 and
standard stepped support, keeping wrist timing, dropped
sheet, friction endpoint, motor, projection, penetration,
rest and release checks. Match the physical opening,
not the center spacing. Cylinder contact uses μ = 1.10
and 950 N/m, the stepped end 6,500 N/m. This compares
complete contact packages. Screen trajectories at 200 Hz
and retain rejected commands. Do not call this new
validation data.

For both hands, anchor the original material samples at
2.08 s relative to descent end. At 100 Hz through 3.35 s
reconstruct their 90th percentile shift in the original
pair frame. Require agreement within 0.001 mm with the
existing metric. Also record patch translation, residual
after a best rigid fit, motion relative to the initially
nearest finger, motion in its initial tangent plane, and
how many initial samples stay within the original 2 mm
skin allowance of the same finger. Estimate normals by
centered finite differences of the tip distance and
separate degenerate normals. Report consistency with
the hold threshold and changes across mesh. A curved
surface, local compression and rolling change these
kinematic proxies. They cannot on their own prove
sliding contact. Compare unchanged attempts' state,
signals and decisions before interpreting the added
measurement. Include time histories and results of
all attempts even when acquisition or pressure fails.
Require both starts at both resolutions and friction
endpoints before advancing a shared-end claim.

### F40h · 2026-12-13 UTC · loaded shield through the entire return cycle

Use the eight assisted E and A rack returns from F40c across
4, 8 and 16 kHz. Start with the guard mass, then repeat
with the existing per-hand 75 g and per-slide 10 g allowances.
Compare against each F40c original. Introduce the new cold-fit
stem, board and shield inertias with both 64 × 14 mm tips
and all previous control, gear, perception and load thresholds.
Use the discrete boxes on both hands as active collision
geometry. Enclose X = 87.2–108.4 at ±26.4 mm and X =
108.4–121.4 at ±23.8 mm, both at ±82 in Y. Test the
same final door command as F40a, leaving F40d separate.

To isolate mass and geometry, for the matched 139, 143, 151
and 155 returns at all three rates include both a partition
of the old 26 mm shell with old guard inertias and the new
shell with those exact same inertias. This adds 24 cycles
to 48 physical envelope cases. Same actuator and contact
solver settings as before. Keep both panels collidable
even on the parked hand. Check assembled masses and full
tensors, transform separation on both hands and model
reaction to synthetic contact on each half before running.
Record interruptions and all sparse or incomplete results.

Require all original cycle gates including ≥2 mm gap
and no guide contact. Evaluate both box distances on
every transfer step and bound their minimum within 0.01 mm.
Compare every split control's plate pose, torque, events
and closest approach against F40c before attributing effects
to shape. Record changes from the geometry partition, even
without active contact. On the split profile also estimate
the minimum after growing both half-heights by 0.20 mm on
the same discrete path. Require ≥2 mm there too before a
tolerance claim. That diagnostic excludes resulting motion,
loaded shield deflection, interior openings and fasteners.
Report occupancy and clearance independently of F40f
structural qualification and F40g rack dynamics.
No validation credit for a favorable clock alone.

### F40i · 2026-12-13 UTC · where to reinforce the bracket

At 0.64 mm the relieved part deflects about 109 µm with
full reach and the four local restraints, the original
about 96 µm. Before adding stock, post-process the
unmodified F40f fields. Partition by element centroid
into the end of the rack tab (X < 104.4), the relieved
bridge (104.4 to 118.4), web (118.4 to 121.4) and shoe
stem (remaining X). At fixed support, use the drive-only
solution as a virtual load. Sum ε_drive · σ_working
times element volume divided by the 36 N virtual force
to reconstruct displacement at the drive. Require
agreement to 0.001 mm including sign. Report both that
decomposition and the directly computed work fractions.
Retain negative terms. This estimates sensitivity to
local modulus at fixed geometry. It does not predict
the effect of adding a rib or changing the support.
Check both solids, both support conditions and every
completed mesh. Select any new geometry tests based
on the dominant contribution, moving clearances and
the opportunity to remove the dependency on local
rigidity. Keep the 0.10 mm screen.

### F40j · 2026-12-13 UTC · add stock inside the gripper

At the 0.64 mm mesh the four-restraint F40e bracket
gives approximately 7, 43, 55 and 3 µm contributions
to drive movement in the four F40i bands. Full bearing
land restraint changes the web contribution from 55
to 18 µm. Keep the external shield, pad and carriage
locations. Examine a two-factor set with the F40e
taper as control.

- Add 0.35 mm to the inner surface of the tab, from
  X = 103.9 to 118.4 mm. Preserve the full-depth
  countersinks and the existing taper. Require at least
  0.30 mm separation from the modeled bearing block.
- Extend the front of the web by 3 mm to X = 124.4 mm
  over Y = −14 to 17 and Z = −21.2 to −0.12 mm.
  Carry 3.05 mm radius straight access holes forward
  from all four prior recessed seats. Keep the seat
  depths and screw lengths. Check the pad and the
  opposite slide at minimum opening. This surface
  lies past the shield and would need a new collision
  envelope for the moving stem on both arms.
- Combine the two changes. Account for each new
  volume at 1.24 g/cm³. Screen the separate designs
  on their STEP solids. Verify all nine assembled
  poses for any selected design before another
  arm-level trial. Require no solid overlaps above
  0.001 mm³, no loss of the previous 0.35/0.15 mm
  cover gates, no loss of access to the original bores,
  and no more than 10 g of extra moving stock per
  slide relative to the old assembly.

Use the F40f mesh, 36 N loads, support and motion limits.
Screen the three new cases at 1.1, 0.8, 0.64 and 0.58 mm.
For the denser variants allow up to 80,000 nodes.
Prefer the least added stock which meets both joint
restraints at both finest resolutions, the same ≤10%
and 0.025 mm change screens and positive modeled gap
under the 0.20 mm inward condition. Preserve the shoe
motion, strain and stress diagnostics. If none meets the
criteria, report the best remaining candidate for higher
fidelity testing only. Defer allowable stress and stiffness
claims pending representative loaded assemblies.

Use [PyMetis](https://documen.tician.de/pymetis/functionality.html)
to order the free nodes by nested dissection before
direct factorization. This changes only the order of the
unknowns. Compare original and reordered results at
0.80 and 0.64 mm for both prior solids with the same
force, moment, patch and energy checks. Require every
displacement field within 0.000001 mm and equal fixture
and geometry hashes. Retain the earlier results. Record
time, storage and resident memory for both methods.
If a finer original solve is interrupted, the validated
ordering may serve as the independent repeat.

### F36z · 2026-12-13 UTC · refine every two-hand transfer

Keep all 14 F36x motions including the two edge losses,
both loose starts, both stacks and the center pickups.
Run the same M1 controller at both friction endpoints
with 5 mm nominal mesh instead of 10 mm and 96 kHz
instead of 48. Keep pressure order two and refit interval
five. This changes the physical time between refits.
Check that identical wrist requests pass at 200 Hz. Use
the unchanged full mechanical, geometry and scoring rules.
Check both speed maxima within 2 mm/s, lift heights and
tracked displacement within 2 mm, peak closing and
downward loads within 0.5 N or 20% of the original
(whichever is larger), hold and carry fractions within
0.05 and resulting overlap or projection within 0.02.
For each task also compare reported median fold error
or center error within 2 mm. Require identical event
sets, no numerical rejection and both motion passes
for agreement credit. Preserve every mismatch. Use
only mesh-consistent results for claims beyond a
single configuration. Repeated passes on initially
flat sheets cannot qualify an already folded stack.

### F44a · 2026-12-13 UTC · which hand properties matter at the edge?

The first two F36x folds show contact near 1.61 s
then no opposing force over the hold interval. This is
before the long wrist sweep. At 1 mm inset one finger
begins beyond the hem. Keep that hard start, 36 mm
opening, powered Early M1 with nominal center pin,
three-bus timing, dry hard slide endpoint, 15 mm/s
close and identical 240 × 320 mm, 10 mm grid, 48 kHz
and Q2 pressure. Hold all lateral targets, fold and
release unchanged. Run the full two-level comparison
on both matched hands, 16 unassisted starts.

- End width 44 or 64 mm, with 14 mm projection.
- Vertical support 6,500 or 950 N/m. Apply the model's
  standard damping for each. This is series compliance
  of a supported end, distinct from soft contact skin.
- Assumed dry coefficient 0.78 or 1.10 for the finger
  against fabric and table. Keep cloth-table friction.
- Static approach command 1.8 or 2.62 N per finger.
  The latter approximately preserves 1.8 N per 44 mm
  across 64 mm. Preload divided by the support rate
  changes the vertical request. Measure realized forces.

Capture gap, edge rise and local ridge at both hands,
opposing force over 50 ms and the original carry, slip,
placement, 36 mm/s reserve and numerical checks. Use
actual contact width for the observation band. Count
successful lift and transport separately. Retain early
rejections. Compare the wide stiff low-force, low-μ
control to F36x #0 including all previous metrics.
Rank complete passes first, then full transport without
numerical or drive-speed failures and within the 12 mm
lift threshold. Break ties by smaller median fold error,
then lower peak vertical force. Repeat promising shapes
under both losses and finer meshes before changing
the shared end. Grade these paired design comparisons
as development only. No geometry or pressure choice
here establishes compatibility with a wet rim.

### F40k · 2026-12-13 UTC · assemble the lowest-mass reinforcement

The F40j tab alone adds 0.170 g to the taper and saves
0.577 g relative to the uncut slide. It already meets
the dual-restraint load and change screens over the
0.64 and 0.58 mm meshes. The two alternatives are heavier
whatever their final response. Keep all results.
Use `tab` unchanged in both mirrored positions. Rebuild
the F40e 65-body hand and test every body pair at the
same nine poses and static limits. Repeat minimum
shield clearance nominally and 0.20 mm inward. Include
explicit measurements of each added pad of stock to
the associated bearing block, rack and rail, and
check mass conservation across both slides. Export
a normalized STEP assembly and local inspection kit.
No motion, support strength or water qualification.

The first F40j access script extended a 3.04 mm
radius tool to X = 118.3 through its conical seat and
into the carriage. That reported 0.02697 mm³ overlap
with new stock for two holes. A shank, cone and access
tool with their actual separate extents are now checked
on all candidates at unchanged tolerances. No stock
was removed to fit the erroneous access path.

### F40l · 2026-12-13 UTC · load-dependent compliance at the shoe

F40j's selected tab estimates 0.090 mm under 36 N at
the drive but −0.720 mm at the virtual X = 155 mm load,
with the four screw restraints. The shoe motion could
affect gripping. Build a small-displacement compliance on
the 0.64 and 0.58 mm meshes. Keep the same 2 GPa and
Poisson ratio, tooth area and two boundary hypotheses.
Repeat a uniform scale check at the two nominal moduli
reported for [printed PETG coupons](https://wiki.polymaker.com/polymaker-products/more-about-our-products/documents/technical-data-sheets/petg-pet/polylite-tm-petg)
as an indication of sensitivity. Actual printed stiffness,
orthotropy and layer bonding are unmeasured.

Use three work-conjugate coordinates of an assumed rigid
shoe at X = 130, Y = 5, Z = 0 relative to the drive.
Use Y translation, 25 mm times rotation about Z, and
−25 mm times rotation about X. Keep the opposite shoe
as a rotation of the first about X. Use the original
seat patch for three distributions with unit resultant.
Match (X,Z) in mm of (130,0), (155,0) and (130,25).
Subtract the drive load from the first and subtract
the first seat distribution from the second and third
to generate two pure moments. Identify the 3 × 3
static compliance by virtual work. Require symmetry
to 0.000001 mm/N, positive definiteness, static force
and moment residuals no greater than F40f, and signed
field agreement to 0.000001 mm for both original
responses. Check the predicted displacement for forces
at X = 130, 155 and 176 mm at Z = 0, ±25 and ±52 mm.
Report any response beyond 1 mm as a warning relative
to a 2 mm clearance, without extending a strength claim.
Compare the final two matrices and directional responses
within 10% and changes in predicted displacement within
0.025 mm. Do not assume a point contact can impose the
required tension on a nonbonded seat.

Represent the three coupled coordinates with
[MuJoCo fixed tendons](https://mujoco.readthedocs.io/en/3.3.7/XMLreference.html#tendon-fixed).
Use an explicit rigid shoe with the full CAD mass,
center and tensor. Check the free dynamics on a rigidly
supported base first. Compare a slow force ramp and
hold, rapid removal and free settling to 50 ms, with
gravity off and with no actuator on the shoe. Check
both mirrored hands, both mounting limits, 4, 8, 16
and 32 kHz, provisional modal damping ratios 0.05
and 0.20, loads of 10 and 36 N at X = 155 mm plus
a 10 N eccentric check at X = 176 and Z = 25 mm.
Require the compiled generalized mass, elastic and
viscous response to reproduce analytical targets
within 0.01%, all final hold translation components
within 0.01 mm and release within 0.01 mm.
Record overshoot, decay, maximum angle and first
instability. Stop each synthetic test above 10 mm
generalized travel, nonfinite state or any engine
warning. Compare peak motion within 5% and 0.025 mm
between consecutive clocks. This evaluates passive
joint representation only. No arm-level use before
kinematic and integration checks. Compare with a
rigid baseline in each subsequent repair study.

F40l implementation detail before the dynamic cases.
Apply a work-conjugate generalized load in the linear
joint coordinates. Use a 20 ms raised-cosine rise,
20 ms hold, removal in one clock tick, then 50 ms
unforced. Use the last 5 ms of each plateau for
the position checks. Include the peak generalized
motion and the peak displacement at the force point.
Record a 4 kHz release window plus a sparse full
trace. Force signs are mirrored with the jaw. This
probe is distinct from a nonlinear contact solve.

F40l independent diagnostic. Compare the recorded
transient against an exact modal solution of the
linearized forced oscillator at the same physical
sample times. Keep the nonlinear MuJoCo kinematics.
Report peak time-series error over the removal
window as a sensitivity reading only. Keep the
static, release and clock gates unchanged.

F40l geometric qualification. The registered X = 176,
|Z| = 52 mm combination lies outside the projecting
64 mm nose. Keep it as a virtual extrapolation only.
Add X = 169 mm at the same five Z offsets for the
104 mm heel. At X = 176 use both 25 mm offsets on
the physical span. In the 36 N screening table report
changes and maxima for real and virtual points separately.
A shoe-travel warning does not itself establish that the
housing contacts a plate.

### F40m · 2026-12-13 UTC · settle the released shoe

F40l had 24 short-window misses, all at 5% damping
on the screw supports. Extend each matched run from
50 to 200 ms after removal. Reproduce the 90 ms
prefix, same asset and clock including all three
original tests. Keep the original 50 ms result.
Check generalized lengths, the force point and the
first-order Y motion at every extreme of the physical
shoe projection separately. Bound the whole shoe by
the eight (X, Z) corner combinations at 126 and 170 mm
with ±52 mm, and at 170 and 184 mm with ±32 mm.
This covers the rounded end including its axial tip.
Evaluate each clock tick. Define settling as the first
sample following the last excursion above 0.01 mm
with at least five more milliseconds observed.
A still unresolved trace fails. Compare the full
shoe time with an analytical, linear 128 kHz history.
Require agreement within one slowest mode period
to transfer a predicted dwell from that linear model.
Also compare the last two MuJoCo clocks at that
tolerance. Check phase error against the short trace,
which includes the rapid drop. Keep any late residual,
warning, change in peak and discrepancy with the short
case. Zero gravity, modal damping and a hard support
are assumptions. Treat a longer hold as a diagnostic.
Do not extend robot commands to make the check pass.

### F40n · 2026-12-13 UTC · let the contact move relative to the slide

Carry the selected F40k masses, split cover and unchanged
64 × 14 mm end into all eight F38z plate starts at both
4 and 8 kHz. Use M, the full control path from the
closed appliance through door and basket return,
the known starting state, the original remote wrist,
actual geared drives and unmodified wet contact rules.
This includes the existing rack and handle aids. It is
a mechanical development comparison. Keep the old
guard runs for context. Do not change the hand path
or tactile policy as the contact moves.

Run a rigid reinforced assembly and four load-dependent
variants per start. Compare full land and local clamp
compliance at 5% and 20% modal damping. Use the same
independent three-mode F40l spring on each of the four
ends. Remove each CAD tip mass, first moment and inertia
from its slide, then return the same tip as a child
carrying all four visual and collision primitives.
Match total mass, center and tensor in the unstrained
position. Keep all actuator and slide friction values.
Retain the stem on the slide. Allow the carrier and
end to collide under separation loss. Their original
parent-child filter no longer applies. Retain ordinary
parent filtering between the slotted heel and the
stem inside it. Check both handed transforms, energy
and generalized response in the complete compiled model
before starting, including a driven-contact unit test.

Save peak rotation, contact-point displacement at
X = 155 mm, bounded Y error over the entire shoe,
spring energy, independent generalized contact force
and moment extremes per phase and jaw. Compare exact
two-hinge kinematics with their linear projection.
Bound the support of the heel and nose with X ranges
126–170 and 170–184, half widths 52 and 32 along Z,
and local Y between 0 and 16 mm. Use all eight
corners per box, including corners outside the round.
Compute the axial gap to X = 121.4 as a conservative
diagnostic. Flag extrapolation above 36 N or 1 mm
without calling it structural failure. Reject nonlinear
Y correction above 0.025 mm, a contact with the cover,
a solver warning or nonfinite state. Stop a run above
10 mm generalized travel. Keep transient flags as
well as all earlier cycle gates. A small gap bound
alone does not prove contact.

Compare 4 and 8 kHz first, then 16 kHz on disagreements.
Check identical events, both outcomes, peak shoe travel
within 5% and 0.025 mm, plate housing clearance and
final center offsets within 2 mm, peak spring force
within 1 N and corresponding clock-stable rigid cases.
Report successes and agreement separately. Do not
credit a completion that requires an unstable clock.
If the isolated test is stable but the assembly is
not, estimate the coupled frequencies and test the
discretization before altering the stiffness.

### F43d · 2026-12-13 UTC · does the deeper bite survive refinement?

Keep all 16 F43c outcomes. Refine the only four
starts with both deep (48 mm) and high (6 mm)
contact. These include the single pass, the 1.582 mm
seam extension and the two loose cuts with slide
overspeed. Keep the 1.5 mm extension gate and
the 40 mm/s hardware limit. Execute the following
separate comparisons at the original 10 mm pitch
and Q2 pressure unless stated otherwise.

- Change only the clock from 48 to 96 kHz. Compare
  each of these four cases with the same 96 kHz
  clock at 5 mm. Keep refit interval five steps.
  The interval in seconds changes with the clock.
- Shift the diagonal on both charts at 48 kHz.
  Separately raise pressure integration to Q3 on
  the original 48 kHz triangulation.
- Change the stitched cases alone to the two prior
  line stiffness endpoints, 40 and 160 kN/m² with
  the same 40 µs loss constant. This is a mechanical
  uncertainty comparison. Keep the free gap as before.
  Retain the loose controls without spurious springs.

Score every trial under the original checks even
if the final decision is unchanged. For convergence
require both motion checks, identical event sets,
no numerical flags, tracking displacements and
minimum left/right crests within 2 mm, both dwell
and carry fractions within 0.05, raised mass fraction
within 0.05, lower displacement within 2 mm,
maximum drive and slide speeds within 2 mm/s,
peak contact loads within the greater of 20% and
0.5 N, projection within 0.02, and peak seam extension
within 0.25 mm when present. Use the upper panel
alone for separation and both for a sewn item,
with the same lower panel guard throughout.
Keep seam behavior, numerical defects and mechanical
failure separate. A crest above the table cannot grade
complete extraction if the remainder still touches.
Select footage of F43c in registered order 0, 8, 9,
10, 11, 15. This covers initial loss, both connected
outcomes and both loose speed events plus a lower
contact-height slip. Require matching histories,
contact decisions and endpoint hashes. Hold the
same camera and geometry for the four paired 6 mm
cases except for framing to the article.

### F45a · 2026-12-13 UTC · seat the core before transferring load

The shelf on the F40k stem starts at Y = 5 mm. The shoe
slot in the unfastened F39w wrap ends at 4.8. The 0.20 mm
fit clearance carries no normal pressure until it closes.
The F40l–n cases assume that it is already seated with no
motion at the mount. Keep their results as a conditional
comparison. Do not spend that clearance twice. Test
whether a moment can be supported by the intended joint.
Do not change either exterior contact surface.

Consider only normal forces on the local +Y jaw. Assume
a rigid core, flat seat with compression only and pilot
centers capable of applying tensile force only. Minimize
the total tensile force subject to force and moment
balance about X and Z. Permit a compression resultant
anywhere in the bounding rectangle from X = 126 to the
end of the stem and Z = ±19. This optimistic relaxation
includes voids and access grooves. Separately remove the
bottom span inaccessible along the Y = 5 plane due to
the 3.05 mm radius X access bore centered at Z = −18,
Y = 6. Retain only material beyond its boundary.
Compute at 10 and 36 N, X = 130, 155, 169, 176, 184,
Z = 0, ±25 and ±52. Exclude the two 52 mm offsets
beyond X = 170 from the physical span. Include the
four physical extrema at X = 170, 184 and Z = ±52,
±32 respectively. Include X = 126, Z = 0 and ±52.
These are projections of a normal wrench. A rounded
end also transmits other components. Solve equilibrium
within 0.000001 N and 0.0001 N mm. Cross-check independent
lever-arm lower bounds and zero moment. These are lower
bounds on tension, never a suggested preload, torque
or rating.

Compare a seated version of the existing two-hole joint
to a longer seat through X = 164, with additional pilots
at X = 158. Both pairs use Z = ±11 mm. A worthwhile
change must remove the need for tension under a 36 N
central load at X = 155 mm and reduce the worst required
total across physical probes by at least half. Also report
the actual gap in the old assembly and how a 0.20 mm
translation of each shoe would affect opening.

### F45b · 2026-12-13 UTC · preserve the smooth outer face

Keep the 0.35 mm F40k internal tab buildup and the outer
profile. Compare the existing nominal F39w slot as an
unseated control to two seated core alternatives. End
the pocket at Y = 5 mm without translating the pad. Keep
0.20 mm side and end relief in both. The short version
retains the existing two centers. Extend the other stem
to X = 164 over Y = 5–12.5, Z = ±19. The new pilots at
158 have at least 6 mm modeled engagement available.
Relieve the extension for straight access to both
positive-Y carriage screws. Use the original wrap
thickness and mass fractions and add 2 g per new
fastener. Keep original carriage and shoe service paths.
Use the original dimensions, panel and nine positions.
Run a negative test with the short pocket on the longer
support. Require detection of interference. Require every
candidate solid valid, STEP and STL agreement, actual
zero nominal seating gap, positive common face area,
65 separate nominal parts and no overlaps over 0.001 mm³
for every selected layout. Check loose X and Z clearances,
pilot access, complete 64 mm projected tip and heel,
mounting envelopes, nominal and inward cover gates and
0.30 mm around the buildup as before. Reject additional
mass over 10 g per slide relative to F40k. Keep the
fasteners represented by their occupied paths and point
mass only. No strength, preload or waterproofing credit.
Export a passive local comparison kit with original
source hashes. Retain a heavier web option as a separate
path if the principal remaining response is root flex.

#### F40n extension · 2026-12-13 UTC · repeat the full block

At six completed 4 and 8 kHz records, start 110 has a
1.30 mm slip disagreement for the two local clamps at
5% damping. Activate 16 kHz for the entire panel,
including all rigid and same-start controls. Keep the
first two rates in the decision. Report 1 mm slip
agreement in addition to the existing criteria.
No retuning between clocks.

### F45c · 2026-12-13 UTC · let the core leave the seat

Freeze the two short and long F45b shapes, support axes
and assembly mass models. Replace F40l's signed traction
over an ideal rigidly attached region with compression-only
contact and tension confined to the pilot bores. Preserve
the rigid core for now. Use small-strain stem elasticity
at the F40k constants, same clamp options and same rack
force location. Compare normal force at X = 130, 155,
170 and 184 mm on center. Add Z = ±25 and ±52 at X = 155
and ±32 at 184. Report the curved-tip inputs as projected
wrenches. Use the right jaw's coordinates and +Y toward
the support with equal rack reaction at X = 99.65, Z = −21.2.
Use 10 N and 36 N cases, independent unloaded reference,
all dry and quasistatic. No lateral traction, seal,
core or fastener flex beyond the springs specified here.

Use uniform nominal quadrature on the common plane,
excluding access bores and all core holes. Distribute
samples with nonnegative linear shape functions on
the contact triangles. Refine the pressure partition
over both continuous strips. Use 2, 4 and 8 cells along
X for the short support, 4, 8 and 16 for long. Use
1, 2 and 4 across the lower strip, 2, 4 and 8 across
the upper strip. Average tractions in each occupied
cell. Include empty cells only in accounting. Use
area-weighted forces on the modeled straight barrel
of each pilot with first moments corrected to the axis.
No distributed tensile pressure on the flat seat.
Keep the drive and barrel resultants at their nominal
locations. Use the same first-order tetrahedra as F40k
with nominal pitches 1.10, 0.80, 0.64 and 0.58 mm.
Preserve failure data if a fine solution exceeds local
memory limits. Do not infer contact from appearance.

Condense normal compliance with a sparse direct solve per
clamp and mesh. Use an independent equilibrium and work
check and an exact symmetric rigid-foundation test.
Use linear compression stiffness 500 N/mm³ over the area
of a patch as an order-of-magnitude E/h screen. Use 5000
N/mm per tensile anchor as an assumed effective stiffness
including seat and thread. Vary each tenfold softer and
compare a nominal zero pre-extension with an assumed
0.020 mm interference at the anchors. Report all eight
combinations. No suggested preload or material rating.
Solve for the nonnegative compression and tension forces
that minimize complementary energy at prescribed total
force and two moments. Include the prescribed drive load
in the potential. Use an independent constrained solve
on the coarsest mesh at the central load.

Check free residuals under 0.000001 N, moments under
0.0001 N mm, relative work error under 1e−6, symmetry
error under 1e−7 mm/N, solid volume error under 1.2%,
loaded patch area error under 1%, no missed quadrature
area without reporting, signed gap violation under 1e−6 mm
and negative force under 1e−6 N. Compare the effective
change from zero force, peak mean gap, sum and largest
individual anchor tension and highest mean pressure.
Check normal force balance at the screw and strip moment
arms against the F45a lower bound. A motion above 1 mm or
rotation above 0.02 rad leaves the small-displacement
screen. Compare against 0.10 mm for seating or datum
loss and report clamp sensitivity. Keep the 36 N force
as a simulation input only.

For the nominal 36 N central case require differences
of at most 0.025 mm and 10% in relative loaded motion,
at most 0.025 mm in peak opening and at most max(1 N,
10%) in total spring tension at the two finest meshes
and the two finest contact grids. Use the finer value
as denominator. Treat pressure peaks as discretization
diagnostics. Track the four extremal starts separately.
Reject a change that gains moment arm at the cost of
higher central tension or increased relative displacement
beyond the numerical tolerance. Retain unresolved outcomes
for a finer grid or direct dry measurement. Plot loaded
travel, gaps and tension against bearing length and clamp.
Keep F40n separate from this unilateral interface result.

### F40p · 2026-12-13 UTC · refine the new release misses

F40b found four excursions above the extra 1.50 mm limit.
Keep the 1.60 mm reserve unchanged. Use identical starts from
the A mark panel at 36 mm diameter, −20 mm offset and 1,200 N/m
button, both ±0.40 mm mark errors, all four mass profiles. Add
16 kHz to those 16 earlier observations. Move the corresponding
M and E controls to the same offset for both marks at all
three clocks. Keep all other settings fixed. This adds 56 new
runs. The original +20 mm comparison remains separate.

Retain all earlier task, drive and button checks, including
36 mm/s for the vacuum reserve and 1 mm slip agreement between
adjacent clocks. Compare every repeat even if a lower rate
fails the extra check. Show early and late peaks, event
times, hold and activation, final button position and
registration residual. Use the larger early or late peak
including the rapid trace. Compare changes from each mark's
matched M and E run. Test whether the label enters the
unobserved paths by looking for identical measurements
under the two marks. A 16 kHz result inside the extra
band with a slower miss does not clear the feature. Distinguish
waveform sensitivity from a mechanical miss. Show each offset
and build on one figure without a new parameter search.

### F35j · 2026-12-13 UTC · what changes the first crossing?

F35i repeated all original lift metrics. The first three
64 mm stepped cases fail with a face at the nose perimeter
5.211–5.218 seconds into the dropped-sheet test. Keep all
of F35i as the control including its finer repeats. The
two opposed free drops on the coarse mesh at hard friction
are the primary starts. Retain their complete free motion
through lift, spread, release, withdrawal and rest. Change
only the contact package below. Keep the 200 Hz arm,
velocity and clearance checks. Full carrier pose and arm
tracking remain assumptions. Use the same one millimeter
inset, 0.25 mm raster and unbroken table.

1. Change the 6,500 N/m stepped support to the drum's
   950 N/m, then independently change μ from 0.78 to 1.10,
   then combine. Keep preload, width and cutback unchanged.
   Softer support requires more vertical motion for the same
   preload, so do not attribute this difference exclusively
   to material response.
2. On the 64 mm tip, remove the 104 mm heel and preserve
   the 8 mm radius and square ends. Next round all perimeter
   edges to 8 mm radius. Compare both profiles with the two
   original stiffnesses at μ = 0.78. Add μ = 1.10 on the soft
   fully rounded version. The two constant-width geometries
   are isolation models. Their narrower heel has no credit
   for ordinary dishes or tools.
3. Restore a 64 mm straight cylindrical package with 8 mm
   radius at 950 N/m and μ = 1.10, then round its ends. Match
   the working end at the table. The prior 44 × 18 mm fixed
   cylinder remains the successful development reference.
   As a separate test change only strip width from 64 to
   44 mm on the stiff step.

Use both starts at each of 11 conditions. Require the F35i
contact, lift, displacement, pressure, release, drive,
stability and final span and coverage gates without
retuning. Assess first contact timing, witnesses within
1 mm of each end, face, triangle and sampled depths,
initial patch retention and start-of-lift alignment.
The crossing test is above 0.50 mm. Never infer a completed
trajectory through a failed collision. The independent
coarse fit screen can identify a next mechanism. Repeat
the best fully passing hardware candidates on the fine
mesh and soft friction law before any selection. Rank by
number of strict passes, number clear of all penetration
flags, worst lift motion and lower peak shaft speed,
in that order. Retain all failures, and show width and
compliance separately in the comparison.

### F43e · 2026-12-13 UTC · passive output drag during unloading

Use F43c cases 8–11, with a 48 mm inset, a 6 mm approach
height, the 64 mm step, unchanged M1 drive and open table.
Keep both garments, both layer conditions and both hard and
regularized slide friction. Compare no added drag and two
bidirectional damper curves for each, 24 complete trajectories.
Reproduce the four original hard-friction cases under the new
code. Preserve all contact and seam limits and the complete
return. No fabric constraint, sensors, actuation cap or higher
grip friction. The first four judge any implementation shift.

Apply the [catalog drag model](../hardware/drag.md) at the
10 mm output pinion, independent of the motor and upstream
compliance. Interpolate opposing force against the new
velocity inside the dissipative step. Use nonnegative,
monotone piecewise linear forces, continuous through zero.
At 20 rpm verify 1.0 N per slide for 201 and 1.5 N for
301. Test both directions including zero and saturation,
moment balance, positive dissipated work and numerical
agreement with a separate scalar solve to 0.000001 m/s.
Preserve the original hard and regularized updates with
zero damping. Mass, coupling and sealing are unchanged
assumptions. Report peak damper torque, power, work,
revolutions and speed on both jaws. Above 50 rpm is out of
model. Do not cap physical velocity. Count overspeed.

Require all previous local acquisition, dwell, separation,
seam, numerical, travel and release checks. Compare individual
profiles with and without the added resistance at identical
settings. Record new failures even if the overspeed disappears.
Inspect drive and slide 40 mm/s limits separately. A candidate
must remove both loose-layer misses at both friction laws
and introduce no new failure on either connected garment to
advance. If both advance, try the lower torque first. Require
repeat at 96 kHz, lower and upper torque, and across available
contact and sewn controls before considering any installation.
If neither advances, isolate release timing and contact geometry
without raising the allowable speed. Plot both layers, slide
and drive peaks and extra tracking error.

### G1 · 2026-12-13 UTC · whole-machine opportunities and execution

Freeze one architecture family before optimizing another component.
Use a common fixture-free household benchmark. Start with the F40b
rigid 155 mm paired-wrist machine, linked opposing 64 mm steps,
spring drives, enclosure and both lifts on a free rolling base.
No hidden hand extensions, fixed chassis, object welds, object
controls or pose resets. Begin open and empty. Use accurate layout
and reference geometry first. Keep prior assisted chore controls.
Compare the estimated AhaRobot kinematics on the same end poses.
Keep payload, friction, collision and sensing uncertainty explicit.

Include a floor sock, mixed pile, thin table towel, plate, cup,
mug, bowl, flat utensil, small item, handheld scrub implement,
drawer, cupboard, shelf retrieval, handoff, large two-hand load,
standalone tool operation and return, sink and dishwasher rack.
Vary support height and depth, aisle, wall and adjacent obstruction,
object dimensions, yaw, nominal mass and friction. First use one
development home and targeted alternative arrangements for debugging.
Before transfer, freeze generator and controller. Keep distinct
home and item seed streams and separate novel-shape and room
families. Score familiar repeats, novel item only, novel layout
only and both new. Previously exposed starts are development
cases. Use 100 fresh starts per family for geometry screening.
Report uncertainty on the exact screen. Reaching a target is
insufficient for a dynamic result. Reserve fresh groups after
tuning. Require at least 100 previously unseen complete physical
simulations per task before an initial qualification claim.

Compare standoff, support approach and actual lift travel with
tool center, finger and base envelopes. Account for the full
tip length in a floor reach upper bound. Keep impossible
requests as reference failures, record the first cause and try
a feasible alternate for any uncertain bound. Use 200 Hz inverse
kinematics on all waypoint blends and geared joint ranges. Make
commands velocity feasible before diagnosing manipulation. Keep
the dynamic effort, wrist, shaft and base limits in F40b. Measure
all three wheel loads, unintended contacts, grip drift, wrist
torque, arm duty, measured reorientation, pickup and drop height,
release, retreat, elapsed time and object motion. Keep collision
contacts longer than 20 ms, cumulative wheel slip above 30 mm,
support margin below 30 mm and solver or actuator flags as misses.
Use the earlier 4 kHz rigid implementation at the serial timing grid,
then repeat representative successes and failures at 8 kHz.
Compare events, task state, grasp drift within 1 mm and final
rigid placement within 5 mm or two degrees. Hold unresolved
cases out of any claim of repeatable execution.

For ground-truth M use actual start geometry and a prescribed
feasible path. E uses bounded delayed encoder feedback. A must
estimate target pose from synthetic measurements. Keep any map,
label or category priors visible. Do not replace a missed detection
with ground truth. Test a displaced object and an intentionally
blocked route. Report initial success apart from a bounded
re-observation and retry. A stop, a forced release, reset or
manual intervention remains a failure. Do not conflate local
staging or a cloth-only control with whole-robot execution.

The next major demonstration should include differing tasks,
real contact or failure and a complete moving chassis. Save
original continuous attempts from start through stop, including
the hard cases. Try multiple actions in one uncut simulation
with the same robot and room. Score each action and the whole
sequence independently. Use a plot of stage coverage, terminal
error and first failure by category. Use the resulting failure
map to choose the lowest-cost architecture change or physical
test with the largest plausible cross-task gain.

#### G1a · 2026-12-13 UTC · development endpoints

Use the rigid common machine above. Include a straight, traction-limited
approach and a stationary manipulation phase. Require the base at the
first grasp within 15 mm and 2° of the work pose. All objects start
supported, empty hands at least 60 mm from the intended contact.
For movable articles require ≥40 mm rise, opposing pad contact for
at least 90% of the scored carry, ≤8 mm grip drift in the grasp frame,
no unsupported rise achieved by impact, and no other hand furniture
contact. Score a 30° or larger commanded change in heading on dishes
to within 10°. Require setdown within 25 mm, final tilt ≤12°, final
speed ≤50 mm/s and hand withdrawal by 60 mm or more from release
with no pad contact in the last 0.3 s. Require clear shelf, basin or
basket extraction. A handoff requires simultaneous opposition before
donor release and a receiver-only carry. The bin needs both arms
throughout transfer. Keep the edges of all furniture active.

On the drawer require ≥120 mm open travel and on a cupboard ≥24°
opening retained after release. Require paired grasp and ≤8 mm
drift through at least 90% of the pull. For a free scrubber require
pickup, deliberate motion on the work surface for ≥120 mm under
2–18 N normal contact, then return and empty retreat. Flag peaks over
30 N during scrubbing. Interpret loaded contact as an operation
proxy. Use the separate full prior vacuum/Swiffer sequences as
controls and retest the common machine on household implements.
These are development thresholds for the present objects and clearances.
Retain whole-body failures even if the object reaches its target.
A floor reach upper bound includes a fully open slide and all tip
corners. Keep comparisons to cloth dynamic trials separate.

In `homepilot` use one nominal case for each of 14 rigid actions.
Use friction between the article and worktop independently of jaw
friction. Set the acquisition window to the last 120 ms of closing
and score at least 90% opposed samples. Limit movement before closing
to 8 mm. Require at least 50 ms above 40 mm with opposition and no
support and 250 ms of the final 300 ms with support. Use 3D position
error. For exchange require opposition in both hands during 90% of the
last 150 ms before donor opening. Record stage data every 250 ms,
aggregate contacts every 5 ms and drive dynamics every 250 µs.
A single development case per action cannot estimate reliability.

#### G1b · same hardware after eight nominal passes

The idle hand hit the shelf cabinet and the yaw housing contacted
the shelf above. Move the parked hand from 335 to 261 mm forward
and grasp the jar lower. The wrist cases collided during a carton
exchange. Move the donor to 14 mm below the top. Change the spoon
contact from the stem to the scoop. After excessive counter loads
and tilt on the flared dishes test shallow insertion (12.5 mm of
the distal nose) at a 51 mm opening. Compare a single rim and two
opposed rims. Keep both hands engaged on the latter. For the
scrubber compare the failed fixed approach to a wrist-Z loop at
100 Hz, 4.2 N target, ±12 mm trim and maximum 12 mm/s. Tare with
the load in the air, including its mass. The dynamic sensor model
inherits the counter study's white noise and quantization.
Use the same scoring. These are development cases. Afterward repeat
all 14 with the chosen variant and compare timestep sensitivity.
Keep direct-path failures and any new interference visible.

#### G1c · preserve separation, compare clocks and ordinary tools

The first two-hand plate rotation followed two straight chords. At
mid-turn this shortens a 190 mm span by 10.25 mm. Carry via a
common center with rotating grasp offsets. On the bowl allow
168 mm center spacing so the 160 mm cases start apart. Keep the
same article and scores. After the lower yaw case struck the higher
pad, put the top of the carton 9 mm below donor pad center and the
lower grasp at 56 mm. Move up 5.5 mm on the rigid sponge to give the
fingers room and reduce load integrator gain from 1.5 to 0.24 mm/s/N
after oscillation. Retain the fixed and first feedback results.

Add an ordinary palm brush pickup, operation and return to the 14
existing cases. Use the OXO 36481 nominal 101.6 × 63.5 mm retail
envelope from [Staples](https://www.staples.com/oxo-good-grips-multicolor-soap-brush-36481/product_683572)
and [Everything Kitchens](https://www.everythingkitchens.com/oxo-soap-dispensing-palm-brush.html).
Start at 118 g after a [retailer listing](https://www.canadiantire.ca/en/pdp/oxo-refillable-no-mess-soap-dispensing-palm-cleaning-brush-2425938p.html)
of 0.26 lb assembled. These are listings, not measurements. Model a
straight rubber-like grip, seven independent normal sliders, total
2,450 N/m stiffness and 9.45 N s/m damping as assumptions. The true
profile, contents, drag, bristle bending and stiffness require
measurement. Count contact outside the grip as interference.
Apply the same 120 mm loaded wiping and return test. Run all 15
at 4 and 8 kHz with the same close, effort and endpoint criteria.
Keep convergence on terminal task metrics separate from overall pass.

#### G1d · three actions, one room and one robot

The donor housing conflict now appears during the receiver's
departure. Keep the donor high, separate laterally before sending
the receiving arm away and repeat the carton at both rates. Test
all 15 nominal actions in E using the same commands, bounded
encoder and wheel errors, packet loss and delays. Ground-truth
scenes still supply the target frames.

Also test a new continuous interaction. Roll up to a kitchen
drawer, pull with A, open and withdraw, clear the handle and
descend into the drawer with B for a small block. Place the block
on the worktop, then use A to move and rotate a free cup. Use the
predicted drawer travel only for block targeting. Keep the same
physics data, wheel state, contacts, actuators, controller queues,
audit, support surfaces and free objects from start to finish.
Check hand-object stages for each action and all hardware gates
for the full run. Restrict block displacement relative to drawer
to 8 mm during pull. Require the other article to stay within
8 mm at each action boundary, and drawer still ≥120 mm open
after the third. Record hashes on both sides of each boundary and
require exact state continuity. Test M and E at both step sizes.
The entire sequence must pass for a demonstration success.

#### G1e · keep drawer entry clear

The guide of the descending hand hits the side rail with both
feedback modes. The target center is 35 mm above the tray floor.
Raise the grasp and carry by 13 mm relative to the same 52 mm
object, preserving all starts, materials, furniture and placement
targets. Check the same four sequence cases. No scene edits,
helpers, pose snapshots or object position resets during execution.
Preserve successes and failures in the footage and verify pose
hashes and metrics against the originals.

Film all fifteen G1d E controls in their original order. Include the
four matched kitchen takes at 4 kHz, before and after the 13 mm grasp
change with both M and E. These are repeated simulations for display,
excluded from sample counts. Require a match on input, generated scene
bytes, all event times, metrics and final state. Check the renderer,
thermal and memory limits, complete frame counts, timestamps and both
SHA-256 digests. Keep videos and sampled paths private.

#### G1f · respect the assembled guide envelope

The first raised command still produced a rail strike. In an
independent posed copy the underside of the assembled guide
stands 33.6 mm above the hand center, versus 49 mm for the
early rail. A target center at 48 mm above the tray floor
would geometrically overlap its 90 mm side by 8.4 mm. Select
63 mm to leave 6.6 mm reference clearance. The 52 mm block
then has only 18 mm tip overlap. Test this once at both rates
and modes, holding the entire scene and target placements fixed.
Require the same gates as G1d. Before recording the sequence
gallery add the two 4 kHz runs to the four G1d–e originals,
including all misses.

### G2a · 2026-12-13 UTC · unfamiliar homes, endpoint comparison

Anchor the comparison on the [common actions](../evidence/home.md)
and three fabric contact requests. Freeze 100 seed indices
810410–810509 per each of 18 tasks. Give each index four exposures
from the same underlying room and item streams. The four cells use
the training-like ranges, a new item family, a new room family or
both. This is a distribution shift in geometry and friction.
None of these specific starts were used to design G1. Reserve
different seeds for actual contact tests. The same seed links
cells, so use within-index differences. Compute 95% Wilson
intervals per task and cell. Report paired gains and losses.
Keep each case, including negative margins and blocked starts.

The unfamiliar object scales horizontal length 1.13–1.29,
changes aspect to 0.78–0.90 and sets jaw friction to 0.22–0.39,
versus 0.94–1.065, 0.96–1.05 and 0.48–0.85 in the familiar
family. Non-furniture yaw spans 0.28–0.55 rad either way
versus ±0.21. Alternate vessel walls taper and the mug handle
changes side. The unfamiliar room increases setback and changes
support height, adds a side return, narrows the aisle and varies
clutter. Keep enough initial support independent of the item
draw. Use the exact procedural input generators and scene
digest. Materials, clutter and furniture collisions which
do not affect a test endpoint are for the subsequent contact
study. Include a human-readable mapping to all case records.

Compare the [AhaRobot reconstruction](../design/baseline.md),
the fitted Twin, the same Twin with a 290 mm minimum lift to
clear the base, a fixed 115 mm lower wrist using that limit,
outboard shoulders at ±235 mm with a 170 mm minimum lift, and
405 mm instead of 365 mm links. The last three are geometric
alternatives without a mass or stiffness claim. Use identical
task frames and ignore speed and contact in this screen. At the
nominal height limit and on a level base, bound the deepest tip
by the radius to the corners including full jaw travel, center
slide and even the heel width at the nose. Separately count
every failed end frame, including clearance of 2 mm per side
on aperture with each architecture's declared opening. Use the
same outward inverse branch throughout. Register the clear Twin
outcome in the ledger. Every variant has its own complete flags.

Compare the designated parking pose with three stops in order.
First try the original. Next use the forward room available
to 277 mm minimum base-center standoff, capped at 122 mm of
advance, with a separate handle allowance and a floor cap of
128 mm. Last try 70 mm farther back. Preserve the world scene
by changing drive length and local coordinates together. If none
work report the reasons at the stop with fewest failed limit
classes. Report advisory case-to-case and upper shelf clearance
separately. This screen cannot establish collision-free ingress,
mobility, fabric interaction, dynamics or end-to-end success.

#### G2b · same stowed pose in every room

Remove the per-task starting posture. Open both empty jaws to
92 mm. Use identical joint positions, base and orientation at time
zero. Travel before unfolding, with manual task selection and
accurate initial target frames. Separate all 15 nominal tasks
under M and E. Keep G1 load, contact and scoring. Record 200 Hz
joint limits, velocity feasibility and joint-indexed reasons for
stopping. Choose the designated stop and only if infeasible try
the two alternative X offsets from G2a. Never use outcomes in
standoff selection. A start rejected before dynamics counts as
an incomplete request. Keep that rate independent of the
conditional execution score.

#### G2c · move the horizontal deployment away from the mast

In G2b the common horizontal approach on drawer, cupboard,
shelf and carton hits the vertical post with the upper arm.
Move the rotation request to X = 274 mm, 34 mm outside the
shoulder center. Keep the same folded start. Compare the
original arms with the G2a outboard variant at ±235 mm,
lower limit 170 mm, extending each post down 105 mm.
Include a 526 mm fixed cross tie, 0.68 kg including fittings,
and 0.13 kg extra per post. Keep all other links, masses,
contacts and controller timing fixed. Use the same full-hand
assembly with the CAD mass correction. Probe all 15 nominal
cases in M and E and one independent development set per task
across the four home and object strata, M only, seed 610420.
The end state and stage thresholds are unchanged. Check for a
lost nominal capability before considering outboard hardware.
Inspect floor travel independently of this rigid table series.
Aperture misses still attempt contact if the commanded poses
are feasible. Keep infeasible poses in the denominator.

## G3a · Can the ordinary-surface pickup result withstand contact refinement?

F36d lost classifications between 10 and 5 mm. Before choosing a
hardware change for floor pickup or two-layer separation, hold the
155 mm hand, 64 mm stepped strip, spring, finite drive, serial timing,
pressure, approach, full 240 × 180 mm free sheet and isotropic cotton
proxy fixed. In `micropick`, run a single-layer near-edge pinch and
a two-layer center pinch at 4 and locally 2 mm with 240 kHz integration.
Also compare 2 and locally 1 mm near the edge at 768 kHz. This separates
time resolution from mesh resolution at 2 mm. The 76 × 80 mm material
window intersects the free boundary in the edge case. A static quadtree
adds an 8 mm transition band at 1 mm. Use shared nodes, consistent winding,
area lumping and order-2 surface quadrature including edge midpoints.
This is local h-refinement, without state transfer or moving remeshing.
Retain face and edge self contact with a 0.6 mm search skin refit every
ten steps. Reject buffer overflow, stale searches or solver violations.

Score the full approach, nip, hold and release against the existing pinch
gates including lower layer contact and movement. Declare only local
agreement if valid paired runs agree on pass/fail and differ by at most
5 mm in minimum peak lift, five percentage points in raised area and
5 mm in patch drift. Inspect pre-lift contact and ridge height for
earlier divergence. A center result has only two spatial resolutions.
A positive result here cannot validate a material or the physical hand.
Use the physical sheet and surface before promoting either solution.
Reserve 48 MB per batch in addition to the standard run budget.

## G2d · Does the outboard carriage actually descend?

Follow G2a endpoint gains and the G2c nominal tie with `flooraccess`.
Deploy from one stowed state with both complete arms, on driven wheels.
Run the nominal floor and development seeds 610420–610422 with familiar
and shifted room plus item streams. Test both columns and M and E.
Register every invalid pose as a failed access attempt. Face along the
item's long axis, jaws open to 36 mm, at 1 mm in from the near end.
No cloth forces in this test. Target the top plane of the uncompressed
article, then raise the empty hand 68 mm. Preserve collision and drive
gates. At 200 Hz add explicit nearest distances from carriage, arm and
wrist housings to the chassis, including parent links, and analytic
finger-to-floor distances. Require 5 mm chassis gap, strictly positive
finger clearance and ≤2 mm worst 3-D TCP error over the last 300 ms of
the 650 ms hover, and ≤15 mm longitudinal base error there. Inspect
tracking, tipping and transient contact separately. Nominal aperture,
load and detection are unproven until the fabric trial. These cases
are development comparisons, excluded from generalization estimates.

## G2e · Cable return and the floor clearance witness

All 14 G2d outboard descents missed the approach. The coupled 1.63 m
sum and 1.41 m upper return stop imply a 220 mm carriage floor, about
32 mm too high. A query of the parallel carriage and deck boxes also
returned zero despite known lateral separation. Retain these raw runs.
In `floorreturn` repeat the same 14 conditions with the old coupling
and the proposed 1.44 m sum, 130–1280 mm guides. In both arms of the
comparison use exact aligned-box distances for carriage to deck and
tie in the chassis frame, unchanged MuJoCo distance elsewhere. Add a
5 mm minimum return-stop margin, measuring the actual slide trajectory.
Compare end trajectories with G2d. Test the new coupling only with the
±235 mm columns. No lift, motor, controller, load or floor scoring
changes. Any gain is an unloaded access result.

## G2f · Decide which arm to deploy before changing the base

G2e leaves one E tire contact and an M clearance below 1 mm. Repeat
the revised return with and without endpoint-based selection of arm A
or B and three parking stops. Retain the original spherical traction
contact. In both variants guard the descending arm against two finite
cylinders, an assumed 170 × 54 mm tire and the modeled 138 × 54 mm
hub 44 mm outboard of the wheel center. Bound distance to the upper-arm
capsule at 200 Hz from 731 centerline points minus radius and half a
sample spacing. Require at least 5 mm on the guard as well as prior gates.
Rank requests with at least 10 mm reach margin first, then those giving
at least 7 mm predicted gap, then clearance capped at 12 mm penalized by
0.9 mm per 100 mm travel, then reach and arm A. Skip infeasible paths.
Do not inspect simulated trials in selection. The width is an assumption
to measure before fabrication. No motor, body or control tuning.

## G4a · Reroute the same robot in the same rooms

The G2c pilot lost the shelf, drawer, cupboard and block to observed
obstacles. Keep the outboard columns, lower counterweight return,
92 mm empty stow, spring drive, actuator limits and monitoring.
Repeat the 15 nominal actions in M and E with planning. Pair the
60 M pilot requests of seed 610420 with and without planning on
this one robot, including every previous failure. Isolate the effect
of the return from G2c on the no-planning arm. These are development
regressions. No new generalization claim.

Try the original approach, alternative single arms for free objects
and doors, then compatible sidewall grips, a pull stroke on deep
counters, and a grasp offset on small blocks. Reduce vertical travel
near the lift limit. Allow a 17 mm displacement within the unchanged
25 mm placement tolerance for an obstructed block. Try original,
closer and two more distant parking stops without moving the room.
For each feasible program use a separate planning model with 4 mm
static-obstacle margins, ideal seated jaw widths, ideal furniture
opening and stage endpoints plus at most 75 ms between samples.
Use the first clear sample set, otherwise the least intrusive feasible
one. Record all tested paths. Free payload motion during carry,
finger compression, tire drift and execution errors are absent from
this screen. Never substitute it for full dynamics. Keep every event
threshold, actual support, grip, destination and control score fixed.
Report paired gains, losses, timing, execution starts and distinct
new failure modes. Only a later disjoint series can test transfer.

## G5a · Can a smaller working radius get beneath a spoon side?

A 5 mm high spoon repeatedly escaped the 8 mm radius terminal
surface in G1 and G2. This could require an interchangeable end,
a complementary hand or a new grasp. Compare an R2, 4 mm thick
terminal on the same 64 mm wide footprint and a 16 mm thick R8
terminal. Preserve their inner grasp plane, 58 mm reach from the
back of the pad, 104 mm heel, 14 mm projection, mounts and 1 mm
skin. Keep the same material density and update inertias. Validate
the dry CAD and generate a guided, hand-operated pair for a
passive test before committing to either. Do not buy, print, fit
or operate equipment. Separate the fit mock from powered hardware.
Compare acquisition, held movement and release of a thin utensil,
two layers and a cup. Any apparent gain that loses ordinary tool or
vessel retention needs a complementary or replaceable design.

## G5b · Can thin ends recover the spoon without losing general work?

In `shortstow` and `shortrooms` compare G5a R2 pairs on both hands
with G4a `stowroute` and the planned half of `roomroute`. Preserve
commands, planning law, contact coefficients, cable, clock and score.
The screen sees the new collision geometry and may choose a new route.
Record any such changes. Preserve the entire rear block and replace the
last 14 mm with an analytically rounded 4 mm wide terminal, including
the revised rigid CAD mass and tensor. The moving tip is 59.31536 g
instead of 65 g. No compliant core model. Require gains on the
unmodified thin spoon or dishes and no regression of general
capability before considering a permanent switch. Reconfirm with
the original tool tasks, free fabric and the physical bench before
freezing a hand. The 15 tasks × 2 nominal modes and 60 development
M cases are paired regressions. Preserve all failures.

### G4a recording selection

In `routefilm` record both reference programs from the first
paired executable block recovery (22), the first paired executable
cupboard recovery (34) and the first shelf obstruction (36).
Use 20 Hz offscreen cameras and the unchanged CPU solver. Require
exact scene, event, metric and final-state matches. No clips for
failed preflight requests with no dynamics.

## G3b · Does the moving robot acquire the fabric?

G2f reaches a plane without load. Move to two-way native MuJoCo
contact with free 2D flex elements and the same outboard robot,
return path, elastic jaw drive and wheel model. Use a flat, tapered
single-sheet representation of a collapsed sock on a continuous floor,
a two-hand ordinary towel and an overlapping pile of towel, skewed
cloth and sock. No pins, slots, attachments or scripted cloth
movement. All layers start free and settle during the approach.
Choose the top layer and near edge by known state. This is a
prepared overlap, not a randomly crumpled pile. Keep any contact
before closing. Record unplanned collisions, grasp acquisition,
trajectory tracking, peak and minimum sustained lift, fraction
raised, lower-layer transport and competing grasps, release and
retreat. Count every drop.

Use nominal M on both G5 ends first. The initial ≤25 mm nominal
cell pitch is a CPU coupling check. Use self contact, 0.5 mm
elastic thickness for bending, nominal D = 40 µN m, independent
contact radii and compliant edge equalities. The effective tensile
response depends on the time step and solver. Do not infer
qualification from these meshes. Keep G3a and further GPU
comparisons independent. Report step time, integration age,
strain, indentation, force and solver warnings. Require pad
contact on every commanded finger at ≥0.05 N for 90% of the
last 120 ms of grip and 350 ms hold, ≥40 mm sustained maximum rise
and ≥5% area raised 25 mm in hold. Demand hand-relative patch
drift ≤12 mm, no competing ≥0.05 N grasp in hold, lower rise <8 mm
and lower planar drift <10 mm. Require a clear opening and no
terminal hand load, a 40 mm retreat, a settled article, ≤25%
edge strain and no gross penetration. Preserve the 5 mm full
wheel guard, normal machine gates and actual upper and lower
grasp forces. Run a time-step or mesh check before accepting
a change in outcome.

## G5c · Use the wrist before commissioning another end

The four vertical rim attempts per dish and nominal cases remain
unreliable with both available profiles. The R2 grasp moves the spoon
but slides 10.7 mm in the nominal M scene. Before adding a mechanism,
use the same G4 robot and controller. Align both closing axes to the
actual wall normals. Aim a 6 N reference 26 mm along the bowl wall
or min(12 mm, 48% of height) along the plate wall, with 18 mm initial
opening. Preserve the two grip locations relative to a single rotating
payload. For spoons choose the straight handle, 5% of overall length
toward the end opposite the scoop, above the same surface. Freeze
`rimreach` and `rimrooms` with both end sets, 3 tasks, nominal M and E
and all four M development strata. Compare to G4a and G5b. Report
acquisition, carry, slip, rotation, release, base load and new collisions.
No changes in object, success rule or support. Keep a novel confirmation
set separate before any investment.

## G5d · Approach the surface along its slope

A G5c bowl trace shows 129 N summed support normal during descent,
before closing. A vertical translation crosses the wall of a
tilted article. Compare a 39 mm insertion parallel to that wall
with the original vertical descent. Retract on the same axis after
release. Hold all earlier commands from grip through placement.
Pair both end types and a complementary A R2 / B R8 arrangement,
nominal bowl and plate in M and E. Also repeat both spoon handle
attempts in M and E at 4 and 8 kHz. Log peak support normal minus
weight after 300 ms, before closure and overall, and cumulative
time above 10 N excess at 200 Hz. Use 10 N as a diagnostic screen
on unintended pressing, without changing G1 scoring. It is not
a physical safety rating. Demand no new pass credit for a pressed
article, no decision changes across the two spoon clocks and at
most 1 mm difference in spoon drift and placement error. Keep all
earlier runs including collisions in the comparison.

## G5e · Find the interference before modifying a finger

G5d still shows more than 100 N excess pressing during bowl entry.
Use the exact analytic reference pose at the beginning of Grip,
with ideal joint centers and the intended open aperture. Inspect
contacts with the nominal, undisturbed vessel. This static geometry
query cannot count as a performance attempt. Identify which part of
each finger overlaps which facet. Compare the projected shoulder
and strip chord at the actual depth. Prefer a shallower insertion,
radial offset and gap that avoid interference at the wide shoulder
if a useful opposing contact span remains. Repeat the paired
integrated program before any change to clearance hardware.

### G5e integrated follow-up

With an open 18 mm gap the ideal pose already has 3.56 mm of
penetration on each side of the nominal bowl against the broad
heel. The ideal plate has no such overlap. Keep tangential insertion
and use only the first 10 mm of a 14 mm projection (42% of height
if smaller). Shift 3 mm inward along the closing axis for the arc
of the inner face. Use a 26 mm entry gap. Verify the open pose against
the stationary nominal dish in `scripts.lip_trials.witness` and repeat
all nominal G5d pairs plus the two symmetric end choices on G5c's
development rooms. Leave tip force, robot pose, timing, aperture at
reset, object and pass thresholds unchanged. Continue to apply the
10 N excess screen to candidate selection.

### G5f · Set a fragile article down

All twelve nominal shallow grasps passed the original score but
pressed the support more than 10 N above the dish weight. Determine
whether the same robot can place gently before considering new
fingers. In `landseat` keep the G5e nominal objects, both symmetric
ends and both modes. Stage a hover 8 mm high for 400 ms after
approach, descend to 1.5 mm above the original target in 1.4 s
and hold 880 ms. Cross with feedback off/on. Tare the combined
vertical wrist signal in the last 250 ms of hover. Starting 500 ms
before the end of descent, sample at 100 Hz with 0.21 N Gaussian
noise and 0.1 N quantization. Use a 0.30 input weight, 3 N apparent
unloading target and 0.4 mm/s per N gain, bounded to −1.8/+4 mm/s
and −1.75/+2.5 mm. Fade correction over 600 ms as jaws open.
Use support truth for scoring only. Preserve the 10 N diagnostic
exclusion and all existing gates. Repeat the R2 feedback pair in
both modes at half step (`landclock`) and on the same eight G5e
varied M starts (`landrooms`). These are development comparisons.
Measure peak and phase, duration of excess, slide and release.
Neither a force limit for tableware nor a breakage model is known.

### G5 recorded controls

Re-execute three nominal spoon E cases in order (R8 scoop, R2 scoop,
R2 stem), four R2 bowl E cases (deep along the wall, shallow, staged,
wrist), the R2 wrist plate E and the failed varied-item M plate.
Check identity of the complete program inputs, original events,
states and scores. In the audited runs show maximum excess to date,
not the 20 Hz sample peak. Include wrist unloading and applied common
height correction in the local traces where available. None of these
recordings contributes another start. Plot paired spoon drift and
the range of peak support loads at each dish stage.

## 2026-12-13 · G6a · Which spaces admit the complete arm?

Hold the outboard R2 machine, exact articles, support positions,
transfer requirements and parking options fixed. Compare 12 nominal
M/E and 24 varied M starts on six tasks. Use previous shortstow and
shortrooms as controls, substituting G5f R2 wrist for dishes. Pair on
world hash. Keep all collisions, inaccessible starts and regressions.
Preserve original gates. Require ≤10 N peak excess for additional dish
credit. Show paired changes by task and room with earliest blockage,
arm, stop, stability, motion time and maximum load where audited.
This comparison selects routes. It cannot separate every waypoint.

Move the horizontal hand along its own approach on rotated handoffs
and use 54 mm free lift. Slide a shelf jar forward after 6–14 mm lift
depending on headroom. Still require the actual 40 mm free lift after
clearing the opening. For high racks leave 5 mm nominal margin at
the tines, adapt the grip height and exit forward along X after release.
Raise the elbow during lateral movement near a side return. For circular
dishes divide the .66 rad reorientation between grasp and release
azimuths, use a 54 mm lift and limit the hand incline to .775 rad
from vertical for low guide clearance. Neither world heading nor the
goal changes. Use the same 6 N force and wrist landing. Count a miss
caused by loss of slope alignment. Resolve results before changing arm
geometry or prioritizing a new component.

### G6b–c · The driven carrier and grasp direction

All four G6a rack attempts collided. G6a assumed 49 mm of unobstructed
depth behind the tool center, using the nominal guide. Direct projection
of the assembled series drive gives 33.6 mm in both hands. The affected
tall handoff boxes and large jar require a 6.6 mm allowance. Keep the
offset in the article frame for both sender and receiver. This is a
command correction on identical hardware. Record a regression test
against the actual collision volumes.

Before dynamics on the shifted rack, checking the center approach
at .56 rad pitch exposed a 20.6 mm gear conflict. Rotating 45° in
plan exposed 17.1 mm carrier interference with a tine. Include both
conflicts in the logged geometry options when needed. A steeper .935 rad
approach at 64 mm grip height and 31 mm setback retained 4 mm nominal
high stop allowance and removed the guide overlap on the shorter
vessel. These static probes used the same development draws. Prefer
the original G4 vertical path when clear. Otherwise try four angled
options and keep the best clearance as before. For a circular dish
try opposing hands at −.33, 0, .33 and −.66 rad in plan. Keep yaw change
and world targets fixed. Fold no outcomes into the chooser.

Compare M and E on five nominal actions plus 20 M room requests to
G6a (`homecarrier` and `roomcarrier`). Keep G6a for bins. No changes
to gates, no manual retry. The E G6a plate still pressed above the
10 N screen during closure. On dishes test a single lower force command
(`homeforce` and `roomforce`). Use 1.6 × weight at 10.7 m/s² divided
by four contacts and estimated friction, clipped to 4.5–6 N per face.
Use known mass and friction for this reference test. Record endpoint
loads, support excess and lost grip. This equal-load approximation has
no physical rating. Check room identity and chosen paths. Plot the
paired gains and regressions with each prior intervention visible.
Keep results separate from unseen tests.

## 2026-12-13 · G3c · Does the free finger still gather under arm load?

Both coarse free sock and both table towel G3b attempts lose the
fabric. The empty jaws meet during the attempted lift. G3a's guided
ends hold a separate sheet across the local mesh changes. Neither
experiment resolves the combined question. Preserve the exact G3b
arm, drive, wrist, base, support and motions. Use an isolated MuJoCo
4.1 rigid world with no internal cloth, coupled to the Warp shell
each 250 µs. Use a 240 kHz cloth integrator and compare 125 µs
exchange on R2. Use 4 mm background on the full pattern and refine a
material strip at the cuff to nominal 2 mm. Map the grid to the same
tapered, collapsed outline. Use exact input mass divided by meshed
area. This gives a heavy sock surrogate and a much lighter towel.
These are unmeasured homogeneous proxies. No hollow sock, loop pile,
seams, fiber extraction or air film. The isolated reference cloth
and the robot tests have different materials, motion and controls.

- `socklink` compares R8 and R2 at 4 mm. `socklocal` repeats both
  with refinement. `sockclock` checks the R2 finer mesh at half rigid
  step. `towelink` compares both full two-hand pickups at 4 mm after
  validating the interface. Record attempts including no lift.
- Sample positions and linear and angular velocities of the actual
  slides before each step. Advance shell forces against the predicted
  rigid twist. Apply the opposing average force and moment at the
  original body point before completing the same arm step. The two
  integrators do not iterate to implicit equilibrium. Compare force,
  torque and rigid generalized power on an isolated patch first.
  Accumulate edge and face quadrature at order 2 with contact memory.
  Repeat broad phase every 10 substeps. Monitor max indentation,
  time step, face entries, force range, strain and self collision.
- Hold a free flat initial state above support until 160 ms before
  the last 20 mm approach. Simulate the robot from reset. Invalidate
  if early clearance is under 5 mm, per-step centroid motion exceeds
  0.5 mm, rotation exceeds .01 rad, power residual exceeds 0.1 µW,
  cloth leaves the plane region or collision checks fail. Model sheet
  contact with active fingers and the plane only. Retain geometric
  limits on extrapolation to unmodeled surfaces. Hardware compliance
  outside the rigid model and missing links in the cloth collision
  model require independent checks.
- Same lift, contact duration, area, drift, release, support, robot
  collision and retreat gates as G3b. Use normal force from each
  exchange at the 200 Hz observation. Require agreement in decision,
  ≤5 mm difference in sustained height and patch drift and ≤5 percentage
  points in held area. Inspect force separately, rejecting sizing
  inferences for >10% changes. Show peak and sustained lift, not
  just touch. Use measured CPU/GPU times with checks and host stepping
  included. Do not treat the speed as a standalone solver benchmark.

The first `socklink` initialization stopped at the planar contact
kernel. Its area-density ratio was a NumPy scalar. Convert the same
ratio to a Python float and retain the interruption. `sockpair` is the
registered successor with identical inputs. A full 60-step cloth and
one-step rigid CPU exchange then completed without a solver event.

## G6d · Single-platform demonstration from common stow

Freeze `scripts.house_trials.robot`. Keep both outboard posts, the
1.44 m counterweight sum, R2 on both hands, remote yaw, finite series
jaw drives and the same unloaded joint start. Use G4 routes, G5 stem,
G6a bins, G6b handoff, rack and shelf options and G6c dish force.
G6b cases 13 and 15 put the unloaded donor through the receiving
arm's belt case on horizontal separation. Lift the open donor up
to 72 mm, stopping 6 mm before the upper limit. Leave the same
meeting and final positions. Do not change the sponge representation.

Rerun all 15 nominal requests in M and E (`twinhome`), and all 60
varied development requests in M (`twinrooms`). Keep the G1 gates
and include every task. Report the separate audited count excluding
plate, bowl and utensil support excess above 10 N. Preserve all
attempts including planner refusals. Pair on actual world hash.
Show changes by task and cell, with press exclusions and lost routes.
Known scene state throughout. No inference about fresh homes.
In `twintray` run the G1 drawer, loose block and cup consecutively
in the same world from common stow at 4 and 8 kHz in both modes.
Verify every final and next initial state hash at the action boundaries.
Report each hand and whole-sequence outcome. No resets or retries.

Register as recordings the entire 4 kHz E sequence, all 15 nominal
E actions, four varied M starts (first combined plate, combined rack,
combined handover and familiar-article new-room shelf if executable,
otherwise first executable shelf). Retain the first failed varied
case even if already selected. Show contact, transfer, release and
withdrawal at true time. Keep the continuous sequence separate from
the montage. Compare every re-execution before using footage.

### G3c presentation and repeatability

Record one coupled floor attempt per end using the full program.
Use the finer spacing if the same classification holds and drift
agrees. If it does not, show both outcomes on the differing end.
Use 20 Hz continuous frames with no interpolation or shape smoothing
in the geometry. Keep the real shell vertices and triangles in the
rigid world frame, including each step's actual joint and base states.
Use full physics re-executions, test hashes, scores and events, and
identify any discrepancy explicitly. The visualized middle surface
has no extruded thickness. Color and surface normals are display aids.
Material substrate and its physical transfer remain unmeasured.

### G6e · Transfer of reference commands to delayed control

Score `twincontrol` at the same 60 G6d development starts, switching
only M to E. No route changes based on execution. Require identical
stops, program duration and feasibility at each pair. Count shared
failures and improvements as well as control losses, including any
load exclusions. Compare both on all requests and on commandable
starts. Keep completion, unplanned contact and tipping separate.
This conditional test is a regression on inspected starts. Preserve
unseen seeds for a frozen controller.

### G3c time-step extension

The first coupled R8 lifted, unlike the coarse flex. Include the
same 125 µs time check on R8 (`sockround`) as on R2 at 2 mm nominal
local spacing before using this difference in an architecture decision.
Keep the original motion, material, timing, scoring and exclusions.

### G6f. Counter work with a free implement

The rigid dry sponge missed the work gate in both modes while a handled
palm brush travelled over 200 mm. Before changing a wrist or expecting
success with a bare sponge, compare compliance and the measurement rate.
Freeze `wipeload` on the same nominal and four development starts per
implement and mode. Compare rigid, nine independent normal springs under
a rigid carrier (2.2 N/mm total, 60% critical damping, bottom 20% of mass,
60% pad travel) at the same 0.6 mm press, then 1.8 mm on the same spring
model. This last command supplies roughly 4 N in the static idealization.
Keep mass, envelope, controller and two 109 mm strokes. Keep the unchanged
palm brush as a commercially available geometry control.

Retain the old 200 Hz score and measure both sections of Wipe every
250 µs. Count x travel only over adjacent samples with bilateral handle
contact and 2–18 N work contact. Demand ≥120 mm and ≤30 N peak at
**both** rates plus the full acquire, release, clearance and actuator
gates. Report contact loss, time above 30 N and peak pad compression.
Do not generalize from assumed dry springs to wet foam, brush bristles,
cleanliness or surface damage. If the decision turns on compliance, first
measure household implements on a scale before redesigning the wrist.

## G7 · First rigid transfer evaluation

Freeze `scripts.transfer_set` and `robot.home_holdout` before opening
the first block. Use exactly the G6 approach, both R2 hands, outboard
posts, same stow, drive model, wrist and all fifteen action programs.
In particular retain the rigid sponge. No answer-dependent controller
choice or early stopping. `homesone` through `homesfive` each contain
five draws per action per stratum and two modes. Total 100 requests
per task, 1,500 unique target scenes, 3,000 attempts. Held-out from
trajectory development. This is a simulation test of individual rigid
actions under exact scene knowledge. Do not use it to qualify a full
chore, sensing, other platform variants or cloth.

Use seed 12,420,000 + 100 × draw + 4 × action index + cell index in
`home_layout.FULL` and `home_domain.CELLS` order. Draw 0–24. Article
seed is room seed + 700,000 with independent shape, layout and execution
streams. No action or cell shares a seed. Pair M and E within a request.
Check room, reference pose knots including phase times and grip commands,
chosen stop and execution eligibility. Retain sensor latency, packet loss,
peak encoder tracking errors and stop margin. Report both all-request and
commandable performance. Controller differences include feedback-driven
motion changes. M is a reference for a specific policy. A failure need
not be a fundamental mechanism limit.

Use the registered G2 bounds for new familiar samples. The four cells
are familiar object and room, changed object, changed room, both. Changed
objects use the shifted dimensions (scale 1.13–1.29 and aspect .78–.90),
material (.22–.39 friction), mass, angle and handedness. For vessels add
12 or 20 wall facets, a sampled base-to-rim ratio of .66–.745 for bowls,
.815–.88 for plates or .774–.846 for drinking vessels. Use the supplied
slope with the same wrist tilt limit. For the brush use 1.55–3.35 N/mm.
For other objects these are new dimensions and starts within known
primitive families. Changed rooms have both side returns, jitter fixed
canisters by up to 8 mm per axis and add .217–.349 m deep overhead
units above open counters, sink and rack. Leave .323–.548 m vertical
room, at least .375 m above the wet-area support. Shelf recesses get
at least 1.10 m aisle width for the actual cabinet. No cabinetry is a
pickup aid. Tire, work surface and grasp friction have separate roles.

Check the initial geometric margins and the actual pre-step contacts
without resampling. Flag negative construction margins or article
penetration greater than .01 mm. Preserve invalid scenes as uncredited
and report separately. Robot overlap is a robot failure. Keep original
events, 200 Hz 10 N excess support screen on bowl, plate and spoon,
the original approach and release gates including 60 mm withdrawal,
and report every predicted overlap separately. Never send an unsafe
simulated path to hardware. Credit only valid, collision-free starts
that pass the registered action and load gates. Count refusals as
incomplete. Report negative predicted gaps as an additional safety exclusion.
No interventions or retries. Also report sensitivity to
requiring 4 mm screened clearance. Use 95% Wilson intervals per action
and stratum for descriptive uncertainty. Report equal-weight rates,
item, room and combined percentage-point gaps from new familiar
draws, paired gains and losses, worst loads, sensor behavior, narrowest
margins, and observed causes. The mixtures are designed, not estimates
of prevalence. Inspect all 100 per task before choosing revisions.
Any retune requires fresh seeds for further transfer claims.

The predetermined recording selection uses the first executed
E success and failure (if present) in each of item, room and both
in block and case order, first E-only loss and first E-only gain,
then the first completed two-hand move. Deduplicate without replacement.
Always show the complete recording and aggregate results separately.

## G8a · Onboard depth coverage from stow

The known-scene trials give no information about occlusion by the
deployed machine. Before estimating a grasp on the robot, mount the
one supplied depth camera over each post in turn, then over the center.
An open cupboard, a shelf cavity or the arm itself can hide frames
or handles. A tie above both posts costs mass and parts. Prefer a
single-post mount unless the center recovers at least two otherwise
missing observations across the same starts.

Run `onboard` on 75 reused development scenes at each of three
mounts. Motion is disabled. Use the same calibrated 512 × 384 rays,
1 mm depth coding, nominal focal length 375 pixels, 0.28–3 m range,
5.5% random dropout, 1.5 mm per-axis origin and 0.7 mrad rotation
error bounds, range-dependent noise and fixed stowed robot.
Origins are x 2 mm, y ±235 or 0 mm, z 1,475 mm on the chassis.
Look toward (.873, .074, .807) m. Install the 108 × 34 × 34 mm,
116 g assumed package plus bracket, riser and optional top tie as
colliding masses. Static exposure at reset cannot prove swept clearance
or operation between lift extremes. No offboard or second camera.

For scoring only, recast the calibrated noisy rays with and without the
robot and measure lost coverage. Require ≥40 measured pixels spanning
at least four pixels on each axis and ten on the longer axis. Count
vessel walls, utensil stem, bar, jar body, brush grip, bin long sides
or whole object for the remaining shapes. Report zero-view failures,
weak views and occlusion fractions. A static hit has no motion or
autonomy credit. Break mount ties by larger 10th percentile target
pixel count then lower median occlusion. Never provide renderer labels,
noise parameters tied to an episode or hidden pixels to the estimator.
Keep target and support estimates, commandability and actual execution
as separate stages. No dynamic tuning on G7 starts.

### G8b–c · From pixels to contact on the same robot

Both center and right mounts show enough sampled surface in all
75 static views. The right mount saves 265 g. Use it in all three
motion modes. The 75 scenes used while developing the estimator are
regression inputs. No tuning to G7. Repeat the locked G8 pipeline on
separate unseen starts after debugging.

Give the estimator a requested task category, calibrated camera and
one uint16 depth frame only. Supply a broad forward work region and
nominal category priors. Estimate support levels or cabinet facade,
cluster higher returns, fit boxes, utensil axis, walls and handle
sections. Select a stop relative to the observed front. Infer clutter
from approximate standing cylinders. Assume standard proportions when
unseen, nominal category mass and friction .50. No appearance model,
camera localization across rooms, identification among arbitrary
duplicates, real transparency or unseen obstruction guarantees.
Calibrate from fixed synthetic intrinsics and extrinsics only. Use
the supplied mounted sensor origin before any movement.

In `eyefit` repeat all 75 right images and check their digests. In
the initial base frame require ≤10 mm horizontal position error,
≤5 mm support or opening center height error, ≤5 mm external width
error (bar diameter for doors and drawers), ≤6 mm target height
error for free objects. Also require ≤6° axis error modulo 180° on
rectangular objects, utensil and bin. Measure apparent rotation of
handled vessels separately. The circular grip test does not require
identification of an occluded mug handle. These are development
thresholds. Keep errors out of the controller. Include fits that miss
these thresholds in the subsequent motion tests.

In `sightmove` repeat the 75 same starts, first M and E with exact
scene data, then A with the estimated scene. Start from identical
models, masses, stow and initial-state hashes. Generate paths from
the supplied or estimated scene before evaluating against state.
Give E and A the same delayed sensor model, including wrist readings
and binary contact strips. Require all previous task and load gates.
Abstain if the target fit is unavailable, no reference fits limits
or every selectable motion has predicted overlap. Count abstentions
in the denominator. Record warnings if the gap on the last 120 ms
before lift or pull has median below 2 mm, if both pads are sensed
for under 90% of that period, or during less than 90% of carry.
Track release separately. Warnings do not alter this motion. Compare
to actual grasp and retention, including false assurances when touch
comes from a different object. A closed-loop self-check and recovery
remain separate deliverables. No autonomy qualification yet.

Show per-task counts, pose and motion disagreement, the transition
from nominal to varied, planning and control losses and gains, and
contact, interference and motion errors. Select the first executable
nominal depth transfer, first successful and failed depth-guided
contact with varied geometry, first aperture or carry warning, first
successful handoff, and first mismatch with E. Include paired E
when executable. Preserve uncut originals and deduplicate starts.

### G3b–c · Continuation after external interruptions

Preserve every attempt. Both pile inputs lost three native solves each
before completion. At full size the first 64 native steps on a loaded
host took 18.44 s out of 71,720 steps requested per case. Register
`flexresume` with unchanged inputs and gates, explicitly retaining
the four finished cases from `flexpickup`. Save each pile solver at
0.1 s control boundaries with integration state, warm start, last bias,
jaw loss, delayed controller data, wrist traces and all observers. Check
that a cold rebuild and restart yield identical states, contact counts
and recorded values in short tests. Exclude gaps between sessions from
compute time. Keep interrupted work beyond the last save separately.
Any changed observations or unmatched reference hashes invalidate the
corresponding restarted trial.

For long new two-way shell attempts allow a checked checkpoint on a
sampled exchange. Restore the particle, contact, task and time states
only after a reduced-force replay through the actual robot reproduces
its saved state. Record prefix length, source attempt and file digest.
Compute throughput on new solver steps including any cost of reintegration.
When filming or replaying a case, always start at simulation time zero.
All checkpoints are local and specific to the frozen inputs and revision.
Apply storage reservations to simultaneous saves.

#### Native flex contact correction before continuing G3b

A full-size restart at step 60 disproved the first continuation.
The actual contacts, initial states and commanded inputs agreed exactly.
After one step, 308 rows of the constraint reference acceleration and
2,772 entries of its Jacobian differed. The affected rows were the
fourth, rotational row of table contacts with a triangular element.
The table cannot move and the vertices have only translational degrees
of freedom. This row should be zero. The first post-restart position
difference was 5.36 nm. State divergence was measurable forty steps later.
See MuJoCo 3.3.7 [contact assembly](https://github.com/google-deepmind/mujoco/blob/3.3.7/src/engine/engine_core_constraint.c#L794-L841)
and [sparse combination](https://github.com/google-deepmind/mujoco/blob/3.3.7/src/engine/engine_core_util.c#L480-L525).
The sparse case stores the angular terms at the full system stride but
combines a shorter chain. Restrict this observation to the actual native
version, geometry and contact type. Do not generalize it to rigid contacts
or Warp.

Retain `flexpickup` as executed, including all four outcomes, with
this caveat. Use three-dimensional point contact (normal plus the
two sliding tangents) in the native textile scene. This also changes
torsion for rigid fingertip contacts in that scene. Leave every other
task unchanged. Rerun the four completed inputs in `flexplane` and
use the corrected contact in the two replacement pile cases `flexresume`.
Always report which contact model was used. Verify the integration hash,
wrist history, observer values, contact count and fabric coordinates after
a full-size forced restart before resuming. The replacement is a model
revision, not a continuation from the incorrect numerical state.

Run `FLEX_NATIVE_25=1 python -m unittest discover -s tests -p test_laundry_contact.py`
for the 340-vertex check. The routine test uses a smaller pile.
Restore at step 60 and compare step 100 to an uninterrupted trajectory.
The native checkpoint reserve includes two 30 MB copies per solver.

#### Time limit of the coarse check

The updated full-size 25 mm restart test matched in 159.795 s for
100 steps plus the last 40 repeated on the shared laptop. The direct
solver cannot finish a 71,720-step contact trial at this rate within
an ordinary development day. Use sparse conjugate gradients for the
two corrected pile trials. A short free-settling check hit 35 and 200
iterations under these caps. At a cap of 800, the peak over 150 steps
was 376 and the elapsed time was 8.97 s. Keep the same 10⁻⁹ tolerance.
Record actual step counts, observed maximum iterations across all
integration steps and any cap hits as a numerical exclusion. Retain
the default Newton solver for the other four. These are model checks.
Do not compare speed without reporting the different solver, size,
contacts and clock. Check the 25 mm restart under both solvers.

The same full-size check with CG passed in 13.550 s. To run Newton
again prepend `FLEX_METHOD=Newton` to the full-size check. The cap
test applies to both methods on every native step.

### G8d · Side clearance from the same frame

Five of nine A-only losses versus known-scene E in G8c first
contacted a side return with a wrist housing. The commanded aperture
check on the plate would have warned only after contact with the wall.
Before adding cameras, actuators or a new wrist, test whether one
existing frame can veto a collision or select a better arm or path.
Use only the development starts. No access to G7 outcomes.

In `sidescan` run the same 75 A motions from the same right camera.
Keep the fitted target, phase library, actuator limits, gripper,
initial poses, noise and thresholds fixed. Find lateral planes by
voting for a vertical face ahead of the estimated work surface,
checking span on two axes and looking for an exposed top cap or
farther observations. For a censored top, model occupancy up to
1.65 m. Extend the face 6 mm inwards, at least 14 mm towards the
base and to the estimated rear. Preserve the observed world position
under a change of stop. This local rule assumes roughly perpendicular
walls. A missing feature or a single clearance sample does not prove
safety. Pass a detected side into the existing high-approach rule
and screen motions against the fitted faces. Keep the no-overlap
veto and all motion and force limits. No online correction or retry.

The development camera fits found 28/30 near walls and zero in
the other 45 during implementation. Both misses share a spoon layout.
Verify the realized count and inferred volumes in the registered runs.
Report missed faces, spurious faces, signed edge errors, contacts,
changed commands, accepted versus refused, gains and regressions on
identical poses and grip alerts. Retain all errors including any
wall missed despite success. Do not credit simply avoiding a command.
Recheck the same approach on an independently locked cohort before
claiming transfer.

### G3c · Record the two scales and compare the same two-hand command

Record `joinfilm` using the complete R2 sock at 2 mm and R8 towel
at 4 mm. Confirm motion states and metrics against `socklocal` and
`towelink`. Include the R2 25 mm native floor attempt from `flexplane`
as `loosefilm`. Verify the common phase order and recording duration.
Reject labeling as an exact reproduction if a digest differs. If
numerical agreement fails, quantify it for each original and reclassify.
Keep films local.

Before extending from lift to folding, repeat the loaded R2 towel from
`towelink` with a 2 mm near-edge band in `towelfine`. Apply the same
paired criteria as G3c. Keep the 4 mm background, 250 µs exchange and
240 kHz solver fixed. Record the peak and one-step reaction, force
balance, area, clearance, wrist duty and failure flags. Permit the
verified rigid prefix restart for this run only. A retained pinch
still needs to transport the free edge under arm and fabric load.

The completed R2 towel trial missed the drift limit by 0.302 mm,
while R8 passed. Include this failure as `tipfilm` and run the
matching 2 mm R8 trial `towelwide` under the same checkpoint rule.
This comparison decides whether edge capture justifies a complementary
end. Require repeatable agreement in the two scales and the manual
surface trial before changing hardware.

#### G3c · Preserve the force bound on the refined towel

`towelfine` stopped before the first solve. `towelwide` was reserved
but never run. Keep the interruption and both input descriptions.
`towelband` repeats the exact R2 case as a registered successor,
`towelmate` the matched R8 case. No change to quadrature, time,
contact, material or summation arithmetic. For 7,147 vertices,
21,090 edges and 28,237 quadrature points the old global count
was 11,327,439 terms. The limit concerns one scalar at one vertex.
In each edge pair the four endpoints are distinct by construction
and by the search predicate. At most one of its four contributions
can address a particular scalar. This gives a conservative bound of
3,228,879 terms. Retain the strict 2²³ term cap, 128 input norm
guard, 2³² signed fixed-point scale and 64-bit accumulator. The
maximum absolute integer sum remains below 2⁶². Keep failed guards
as errors and check an oversized candidate count in the isolated suite.

### G3c · Render the compiled broad ends

The R2 sock film completed. The R8 towel failed before its first
frame because the rendering code only handled rigid primitives.
Retain the original records and exactly the same simulation inputs.
Use `joinmesh` for case 1 only, retaining `joinfilm` case 0, and
`tipmesh` for the planned `tipfilm` scene that had yet to start.
Draw the compiled vertices, faces and current geometry transforms.
Compare world vertices with MuJoCo in a regression test before
recording. Check the per-frame phase order and full motion digests
against the uncaptured source attempts as before.

### G8e · Separate delayed actuation and delayed observation

2026-12-13 UTC protocol correction. In G8c and G8d the 20 ms queue and
packet losses affected motor commands. Both local contact flags and
the vertical force controller read current instrument values. This
differs from the specified delayed readings. Keep G8c and G8d and
all movies. Clarify the report and test the missing condition directly.

Run `readback` over 75 E and 75 A from G8c and 75 A from G8d, including
every refusal. Insert a second 20 ms channel for the local strip and
opening samples and for wrist normal force readings used at landing.
Buffer four samples at 200 Hz. Keep the inner encoder and jaw loops
local, the existing command queue, packet loss, all scene inputs,
estimated pose, planned commands, touchdown regulator, loads and task
criteria unchanged. No regrasp. Compare delayed alerts with physical
contact in the original 120 ms, carry and separation windows. Report
missed alarms, false alarms and effects on drift, force and completed
requests separately. Require identical end states wherever wrist
feedback is inactive. On the two rim tasks check if regulator changes
alter any decision. Show a paired force plot including the threshold.
None of the development shots contributes to a held-out estimate.

## G9 · What happens if the object moves after the camera frame?

Development trial, 2026-12-13. In G8 the aperture identified three
empty grips disguised by bilateral contact. Warnings had no control
authority. Test whether a measured early stop plus withdrawal and
one new observation can recover an empty grasp. Repeat on a small
block, a spoon and a cup on the ordinary flat counter. The same
outboard mobile base, both arms, R2 ends, onboard camera, stow,
measurement, drive and contact models are present in every run.
No fixed socket, prepared landing point or virtual hold.

**Disturbance.** During a common 3.5 s wait apply a horizontal force
at the free object's center of mass in world −Y for 120 ms, starting
at 0.42 or 2.23 s. Force equals the actual mass times 8.6 m/s².
Retain no-force controls. This magnitude aims to move the grasp point
past the closing envelope. It represents a bump, not an estimate
of the distribution of household disturbances. Log actual shift, tilt
and speed. No position or velocity reset. Reference and controller
start from the same initial object, robot, noise seed and disturbance
command. The requested placement offset is relative to the physical
pose after this wait, fixed through any subsequent retry. Preserve
the original 8 mm disturbance test from that point to the first grip.

**Five policies.** Use the post-bump state for a single M plan and a
single E plan. The third policy, A, plans once from the frame at t=0.
The fourth, A with another look, uses the frame at 1.75 s. This
observation can miss late motion. The last policy uses the first
frame and permits one extra look and attempt only on measured grip
failure. No shift time, direction, force, contacting body identity,
scoring geometry or other privileged signal enters A. The sensor
moves with the base. It reports in the calibrated chassis frame.
The second observation reuses mounting error and independent pixel
noise. E and A have the original command lag and loss plus 20 ms
of readout delay. M retains the known-scene reference loop.

**Recovery.** Compare delayed aperture to the nominal object width
at grasp. Stop closing if below width by more than the larger of
4 mm and 7%, or if the final 120 ms fail the original local contact
or opening tests. Check before any lift. Reverse the jaw command
through the same delayed drive, hold the pre-lift pose for 1.6 s
and reverse the empty approach, including base travel. Return to
stow, wait 0.6 s and take the next frame. Allow one additional grasp.
Keep control, drive and mechanical history continuous. A second
warning terminates with an empty retreat. The flags are a simulated
policy experiment. They do not constitute a safety system.

Use the original motion and force criteria, including the spoon's
10 N excess threshold, across the full attempt. Preserve any physical
collision, stroke, load or stability failure. A failed first pickup
can earn recovery credit only with no such violation and no more
than 8 mm induced motion or 12° target tilt. Require supported rest
at the retry decision. Keep any refused action in the denominator.
Require 60 mm release clearance, final pose within 25 mm of the
fixed destination, ≤8 mm slip, no interventions, at most two grasps
and ≤80 s of simulation time. Report first-try and final outcomes,
contact, stop times, commanded and measured minimum opening, retreat,
retries and controller history separately. Measure planning wall
time outside the physics clock. A simulated pause for computation
does not qualify real-time planning or a safe physical retry.

Start with `bumpblock` covering an early disturbance and all five
policies. Preserve any failed policy. Expand to all three objects,
both timings and no disturbance. Plot elapsed time and object motion
by policy, label each warning, failed retreat and pass, and compare
against known-scene control. If a failed empty close exposes a
mechanical problem, document it before any change. Use new starts
to test transfer.

## G3d · Can the moving jaw leave the lower textiles behind?

2026-12-13 UTC. G3c's single-sheet hand tests cannot establish
singulation. The R2 edge drift also changed its decision at 2 mm.
Test whether the current general-purpose R2 or broad R8 works on
the G3b pile, keeping the base, drive, limit checks, estimated
friction, stiffness, free article outlines, relative heights and
motions. No shaped fixtures, prepared ridge, kinematic hold,
adhesion or fixed nodes. Known cuff location. No perception score.
Three initially flat separated layers are far easier than crumpled
laundry. The upper shape is a single sheet representing a collapsed
sock. The input materials remain estimates.

Run `pilelift` then `pileband`, R2 and R8 at 4 mm and with 2 mm
local refinement around the target cuff and its footprint projected
onto each lower piece. Use the registered 240 kHz cloth integrator,
4 kHz two-way exchange, 200 Hz monitor, ten-step search refresh and
order-two surface contact for each trial. Limit to this paired test
before deciding whether to investigate another hand or first change
the approach. If the registered safety guards fire, retain the run
as a numerical failure. Restart only from the authenticated prefix
and compare post-resume histories when possible.

Use a 38.7 g towel, 21.5 g skew cloth and 25.8 g sock, thicknesses
3, 2 and 4 mm. The three rest charts share no edges or elements.
Separate charts along the rest Z axis for neighbor exclusion. Include
every layer in support, self, interlayer and jaw reactions. Use the
sum of local radii for vertex–face and interior edge contact. The
closest facet on each side is selected by penetration, with a
deterministic tie break and tangential history cleared on an article
change. Scale normal force by local area using the actual areal
mass. Separate top from non-target jaw loads before the rigid update.
Check loaded-plane force, the known pair of touching sheets and the
identity and reaction sum of a loaded layer on CPU. Common estimated
elastic law and friction across the three layers limit transfer.

Use G3b–c gates including 40 mm sustained height and 5% of top
area raised, 90% contact during acquisition, lift and hold, ≤12 mm
slip, no ≥0.05 N simultaneous lower-layer purchase during hold, no
8 mm lift or 10 mm center drag on either lower article, release,
retreat, settling, full-machine gates and solver checks. Keep the
stricter absolute indentation bound from the thinnest layer. Count
a penetration beyond 50% of either local pair thickness, search
overflow or stale contacts as numerical failure. Compare top lift,
area, slip, lower interaction and peak load at both resolutions,
using G3c's convergence tests. Show all four outcomes and the first
eligible R2 and R8 originals, reporting a rejection separately from
a mechanical loss. Reserve the manual unpowered test as the physical
decision. No ranking by appearance.

## G9b · Check from the parked base before lowering the hand

2026-12-13. In G9 the cup lost wheel support reserve before the
first close. A delayed aperture check cannot prevent this. Test
the existing camera in a moving frame before paying for a wrist
camera or changing the end. Keep the 9 G9 conditions, times, full
dynamics and force screens. Pair to M, E and all 3 A policies by
initial and disturbed state. This is development only.

Use the first view for an approach to the original stop with
retracted arms. At the end of Park take a range image, register it
using the commanded base displacement and fixed calibration only,
hold position for 1.0 s of simulation and fit the article again.
Plan from the second observation with that stop fixed. The initial
hand poses and base speed at the join must match to roundoff.
Reject missing fits, impossible joins or predicted collisions and
count them as failures. Run through pickup and release with the
same guard. A warning reopens and withdraws once to stow. Stop
there and count the aborted transfer as a failure. Keep the same
25 mm terminal error, 8 mm pre-grip displacement and 10 N spoon
excess gates. The normal force and support screens remain scoring
signals only. No changes to the arm, controller delay or wheel model.

First run the early cup. Proceed to all nine before selecting a
method. Compare initial and revised pose errors, reference hashes,
observed timing, planning wall time versus the simulated hold,
placement, warnings, peak excess, slider speed and support margin.
Plot all three moving-view pairs including the still controls.
A late disturbance after the parked image remains untested by
this protocol. Follow with new starts including direction and timing
changes. No claim of safe motion or real-time control.

## G3e · Can the common mobile robot actually fold a towel?

2026-12-13 UTC. The G3c R8 pair held a raised edge at both
resolutions. The R2 pair straddled the drift threshold. A held
edge is insufficient for a useful fold. Attempt one complete
ordinary-table half fold, empty stow through release and retreat,
on the G8 robot including its right camera mass. Use the same
240 × 320 mm, 26 g G3c towel, first with R8, then with R2.
Compare 4 mm background to 2 mm local discretization on each.
If a commanded path is invalid, log a refusal. If a solver gate
fails, keep the attempt and distinguish the numerical outcome.
No fixtures, scripted cloth motion, assistance or perception.
Use the G3c/G3d material prior, two-way exchange, startup, thermal
and storage rules. Physical material calibration remains missing.

Keep both closed hands through the original lift and 350 ms hold,
then move in four smooth stages over the centerline. Approach the
far edge with vertical jaws, release at a nominal 10 mm above the
grasp height and open to 36 mm. Keep the base parked. Withdraw
at least 80 mm. The motion deliberately avoids an extra wrist turn
to test what the present wrists can accomplish. Use the same
force, joint, drive, stability, collision, pickup and release
screens over the entire motion. During transport additionally
require both sides of both grips loaded ≥0.05 N for ≥90% of
the interval and no continuous miss ≥60 ms at 200 Hz. Record
transport patch drift separately from the 12 mm initial slip
gate because the material must turn.

Apply the F24a placement tests. Use the common 4 mm grid nodes
on both meshes to eliminate weighting by local refinement.
Require ≥85% of the near half across center, ≥85% above its
material mate, median and p90 mismatch ≤45 and ≤80 mm, far-half
median drift ≤45 mm, projected union 43–62% of rest area and
<1 percentage point raster discrepancy at 0.50 versus 0.25 mm.
Record the tighter 15 / 30 / 15 mm useful alignment test even
on failures. Report footprint, retained force, both outer hems,
crest and crease cross sections. Plot the material positions
through pickup, turnover, opening and settling. A geometrically
successful drape cannot override a failed acquisition or unstable
integration. G3e does not establish handling of full-size towels
or a complete laundry chore. Use these results to choose between
a turn of the wrist, a second purchase and a different hand.
Defer any tip optimization pending a physical test.

## G7 closeout · 13 December 2026 UTC

The primary protocol above and all five source configurations are
at `b3352b2b18d5489bda3f264fc9da125be9541c67`. All 3,000 terminal runs
used that revision. Record 36 interrupted attempts separately, 18 in
each of blocks two and three. Every requested case has a terminal
result. A progress display exposed a raw aggregate from the second
block before completion. No command, case, seed, stopping rule or
selection criterion was changed. This was a frozen test with a visible
progress measure, without full blinding. The analysis code was
prepared during execution. A display-field mismatch for the 4 mm
denominator was corrected after completion. It did not affect scoring.

The breakdown by first interference, 20 ms event and any disallowed
touch is exploratory. Keep the original gate, 4 mm sensitivity,
measured load screen and all raw events. The first observed pair
may precede or differ from the sustained contact. Match all recorded
repeat inputs, physics, actions and traces separately from evaluation.
These requests now form a public regression set.

## Phase 2 · 16 December 2026 UTC

The G7 regression rows are now development data. Preserve the original
checkpoint and report every change relative to both lines. The specialist
[cxcloth01 protocol](../cxcloth/protocol.md) registers the first numerical
check. Use the public measured fabric table and frozen fxcloth02 data,
separating local geometry remeasurement from a new solve. The paired
cylinder energy test isolates the proposed change in directional rigidity.
This batch has no robot motion or household task credit.

### cxarchive01 · independent rescore, 16 December 2026 UTC

This is retrospective. Some supplied totals, partial rows and likely
confounds were known before writing the checker. Read the checkpoint
and 9824e719022a6a34198d291a9e92998af14a4aaa directly as Git objects.
Rescore G7 (15 tasks × 4 cells × 25 draws, M and E separately) on
the checkpoint and all rows of fxdev06, fxbimanual03, fxhandoff03 and
fxwipe03. Require unique keys, original room hashes, matching source
digests and all measured load gates. Independently check the committed
fxrecover07 claim, placement and alarm outcomes on its full set.
Keep the hardware-only cell, rejected free-heading screen and recovery
retry comparison in an optional second analysis of locally preserved
observations. Use only named development batches. Never execute local
research code or read reserved evaluation data.

Match all four G7 strata. Recompute the original gate, inspect initial
state equality on jointly executed cases and separate hardware screen
witnesses from simulated collisions. Refusal counts as failure. Preserve
every error as a blocked audit. Report gains and losses, absolute Wilson
95% intervals, and conservative paired differences using simultaneous
97.5% exact binomial limits on the two discordant proportions. These are
descriptive summaries conditional on the inspected development design.
Display paired changes by task. No independent household sampling claim.
Group the four recovery disturbances by each of 28 requests when
resampling recovery differences. Distinguish an appropriate declaration
on removal from physical placement and the adapted strict score. Keep
the 28 undisturbed conditions separate. A replay of dynamics, including
single-source validation, requires a separate record. No new motion here.

### cxcloth02 · 16 December 2026 UTC

[Residual and hanging tests](../cxcloth/protocol02.md) use the saved
cxcloth01 inputs. Check the static gradients against independent finite
differences, compare energy on irregular and clamp elements, and test
whether reflection or swing explains the pinched hang. Keep the original
deviation scores. Figure plan compares residual acceleration to radius,
and raw to rotated and reflected RMS. No new robot or solver trajectories.

### cxview01 · 16 December 2026 UTC

[Camera observation screen](../cxsense/protocol.md) compares the right
post, repeated exposure and opposite views at fixed physical geometry.
Use only the 75 G8 development cases for the six specified optical
profiles. Report per-profile paired decisions, including refusals,
bad accepted estimates, timings and the scene and target endpoints.
Planned figure compares missed targets against accepted errors for the
six estimators. No motion credit or camera purchase decision.

### cxcontrol01, cxg701 and cxrecover01 · 16 December 2026 UTC

[Controller protocol](../cx/PROTOCOL.md) fixes A and C checks, B and D
mechanical and delayed development panels, and the admitted recovery
requests. Distinguish targeted diagnostics from complete panels. Use
identical original requests and preflight, report timing and paired
regressions, keep interrupted starts and separate any future controller.
The preliminary [compiled audit](../cx/results/cxmodel01.json) and
missing optional feature probe are unscored.

### cxcloth03 · 16 December 2026 UTC

[Independent equilibrium study](../cxcloth/protocol03.md) compares four
cloth rules on nine public drape measurements. Register the four F5
solves first and include them once in the primary panel. Preserve
numerically invalid or intersecting states as failures. Compare
the clamped edge and mesh sensitivity on three fabrics. Plot predicted
against measured drape and the paired change with refinement. No
gripper or robot capability is inferred from a static projection.

### cxview02 · 16 December 2026 UTC

[The one-frame execution pilot](../cxsense/action_protocol.md) keeps
the frozen A and S controls, adds the single-camera R estimator and
tests one explicit hidden-handle hypothesis H. Score all nine selected
requests, including refusals and shared deterministic outcomes. Preserve
20 Hz state recordings of executed trials locally for continuous replay.
Compare directed grasp failures, contact events and the support gate
before recommending a broader evaluation.

### cxcloth04 · 16 December 2026 UTC

[First cuff contact](../cxcloth/protocol04.md) compares the inherited
lumped nodes to a clipped pressure integral on 432 controls per rule.
Test access separately from integration accuracy and check recorded
initial positions. Plot pressure and tilting error against pitch and
aim. The proposed [passive test](../cxcloth/passive.md) has no measured
samples. Do not interpret a numerical correction as a grasp.
