# Which design changes improve reliable household tool use at a fixed cost?

## Motivation and hypotheses

A machine that can lift a vacuum may still lose it on the first reversal.
Study a USD 2,500 delivered build with two independent hands and reusable tools.
Keep time, task completion, interventions and cost visible together.

1. Spacing two contacts along the shaft should reduce the largest wrist
   moment for the same stroke. Reject if the paired peak does not decrease
   or the second hand causes more grasp losses.
2. Moving the base along the stroke should preserve joint reserve. Reject
   if reach improves at the expense of traction, stability or path completion.
3. A longer bearing span and output feedback should reduce opposite-direction
   loaded endpoint spread enough for a wet rack insertion. Reject if the
   clearance budget is still exceeded, or another cheaper architecture meets
   all tasks with equal or lower failure rates.
4. A removable grip aid should recover failures from small friction margins.
   Include acquisition, alignment, release, return and expense. Reject if
   added steps erase the benefit.

## Related work

[Cui et al., AhaRobot](https://aha-robot.github.io/static/videos/AhaRobot__IROS_2025_20250301_.pdf)
informs the lift, horizontal arm and control baseline. [Reconstruction notes](../design/baseline.md)
identify assumptions. [Fu et al., Mobile ALOHA](https://mobile-aloha.github.io/)
motivates coordinated motion. [Avigal et al., SpeedFolding](https://pantor.github.io/speedfolding/)
and [Cloth Funnels](https://clothfunnels.cs.columbia.edu/) separate preparation
from folding. Compare protocols before relating task scores.

## Methods and planned results

Define the home and input distributions, driven contact models, hardware
budgets, observations and recovery limits. Use [MuJoCo 3.3.7](https://mujoco.readthedocs.io/en/3.3.7/modeling.html)
where suitable and label analytical screens. Show path and loads by resistance
(F1), matched workspace failures (F2), household trials and failure taxonomy
(T1), duty and repeatability (F3), and a delivered BOM (T2).
Freeze before holdout. Use paired scenarios and Wilson 95% intervals.
[Experiment registry](experiments.md) and [evidence map](../evidence/index.md)
govern claims. Results open.

## Threats to validity

No tool or kitchen measurements yet. Contact models, cloth mechanics, actuator
duty, water, contamination, soil/debris, wear and actual delivered prices
require independent validation. Report incomplete chores and observed limits
before any autonomy or deployment claim.

## Interim result F1

The [matched sweep](../evidence/floor.md) separates material slip from finger
motion. A synchronized finger pair prevented common-mode travel under lateral
load. Two hands reduced peak moment at low drag, but coordinated motion
occasionally increased the peak relative to fixed two-hand strokes. Ground
contact proved sensitive to edge compliance. These findings motivate wider
hand spacing and force bias before hardware selection. No household completion
rate follows from a deterministic grid.

The [follow-up](../evidence/extension.md) identified a strong station-height
effect and a time-scale interaction with floor compliance. The lowest station passed all its
tested diameter, friction and resistance cells at fixed squeeze. No separate force ablation
has been made. A square lip blocked the assumed mop even with assisted
steering. Neither the spring nor ramp is included in unassisted results.

## F2. Workspace and mechanical tradeoffs

The [paired screen](../evidence/architecture.md) found identical nominal
and stress counts for the retimed Twin and boom variants. The result
reversed a one-case advantage for Twin before common retiming. Fixed rail
width in a constrained doorway broke the tie. The cost and repeatability
ranking requires a priced candidate and bench measurements.

## F3 and T2

[Drive tests](../evidence/drives.md) show that reducing transmission play
alone did not meet the loaded spread criterion. Timestamped marker feedback
recovered positioning under simulated noise at the [lower estimated
cost](../hardware/BOM.md). This is partial evidence for the third hypothesis.
Insertion and home-camera visibility remain open. Estimated cost uncertainty
exceeds the nominal amount left below the target.

## F4. Moving the plate

The [contact sensitivity comparison](../evidence/dish.md) isolates a solver
effect larger than the measured tray-height effect. With distributed
contact a shared slot setting passed 32 motions, but the 900 g group
fell below the assumed 1.30 reserve at μ = 0.15. Test a low lift before
transit, with slip detection and a return to support. Unresolved items
include curved rims, a full door cycle and breakage. The results are
development trials with a staged plate and a stationary open rack.

F4 correction. The force extractor had deleted the wheel pairs before
indexing contact forces. Repeating every transfer with one index per
contact changed only the weaker-pad reaction statistic. Retain v2 and
the paired comparison, count each starting condition once.

## F5. Pressure versus clearance

[Counter trials](../evidence/counter.md) found that estimated height alone
left corners underloaded. Feedback passed 6/6 initial trials. The ±6 mm
and deeper surface comparison showed that a finger can touch the cleaning
backing while maintaining a good force band. The obstacle test requires
a collision-free path for every link. Test whether moving the grasp
upwards helps both at an acceptable moment penalty.

The 165 mm grip cleared the forearm but the original route still touched
the cup in 13/32 adverse runs. A 130 mm symmetric detour with 55 mm
depth inset passed 32/32 at 660 mm depth and a further 12/12 at 610 mm.
Minimum whole-zone coverage was 96.2% in the former group. All positions
are known. No confidence bound from these development grids.

## F6. What counts as a fold

The initial [towel trials](../evidence/runs/towel.0000.jsonl) show both
a support obstruction and a failure after acquisition. A useful metric
must penalize whole-piece drag, missed release and a bunched final shape.
Compare an altered wrist orientation and shallower insertion under
self-contact. Track numerical instability separately from grasp loss.

## F7. What happens when the laptop disappears

Pair [stream outcomes](../evidence/link.md) with [inertial travel](../evidence/stop.md).
At 10% simulated independent packet loss, the original 50 Hz controller
interrupted 53/100 short jobs. The revised 200 Hz gate sustained all 100
fresh 40 s runs at this loss. At 40% loss 33 interrupted. Trace the two
release sequences on the same time axis. Keeping the brake released through
deceleration failed all eight first link-loss stops. Ordering the brake
first cleared 12/12 in the new grid. A 70 ms brake still failed every hard
trip there. Evaluate $63.03 in proposed additional parts against the drop
and rotation limits. Host tests and proof loads cannot qualify machinery.

### F6b–i. Fold shape and model resolution

[The full sequence](../evidence/fold.md) identifies a failure beyond
the pickup itself. At 9 × 7 nodes and 1 ms, the moving edge stayed
75 mm above the board after a nominal release. Alignment had a 4.2 mm
median error. Opening the hands before sweeping the edge cleared the
board and alignment gates. At 11 × 9 nodes the crease moved, yielding
79.1 mm median and 90.7 mm p90. The 8/9 mesh and placement result is a
development grid with one material assumption. Keep the 11 × 9 failure
in the [figure](../evidence/figures/fold.svg). Test shortening the carry.

### F7 correction and F8. Whole-appliance sequences

Contact-only ground reactions correct eight F7 lift-crash estimates.
No pass counts changed. [Full table](../evidence/stop.md).

Stock-rail access failed in both directions. The fitted sleeve recovered
all six paired latch trials, but the stiffest spring defeated the approach.
An extra 3 mm of commanded pull recovered the 16 N rack endpoint. The
first completed transfer hit the bar on repositioning. A clearance leg
fixed the nominal cycles. A flat support and tighter stops each failed
one of 24 trials at different wet friction settings. V supports alone
did not clear the palm. Raising the grasp 5 mm gave 24/24 on both
trays in the [matched comparison](../evidence/appliance.md). Only the V
tray centered the disc after unload. Quantify the dependence on staging,
brake speed, grip and ideal geometric symmetry. No inference of household
completion probability from paired grids.

### F9. Wet grip, sink and simultaneous use of both hands

[Separate transfer from wash contact](../evidence/sink.md). The 250 g
constant hold failed at 1 ms under low friction but passed at 0.5 ms.
The overloaded control failed at both. Raising the pinch, reducing
descent speed, lowering the clean tray 32 mm and clearing the wall before
pitching the spare wrist allowed both pressure rails and a passive rinse
button to operate in 8/8 final cases. The lowest geometric proxies
were 92.9% brushed and 91.3% rinsed. They assume continuous bristle
coverage and symmetric fans. Require physical marked-area and water
tests before any cleaning claim.

### F10. From a standing tool to its return

[Report the working interval and full-cycle RMS separately](../evidence/stand.md).
At 20 N the rate-limited stroke passed the full trajectory but exceeded
the assumed yaw and roll duty. Retain 15 N pending endurance measurements.
The 95 mm trigger offset failed for three return springs. A corrected
pressure reference and longer alignment recovered a level-floor mop
without extra swivel stiffness. No 4 mm square lip passed. A floor bevel
passed five of eight cases with a free swivel, and a stiffer swivel on that
bevel with the same commands achieved five as well. Evaluate with actual
tool dimensions, pickup pose error and repeated changes in direction.

### F6j–k and F11 · 2026-12-12

Does a second driven fold preserve the first crease? Reject the current
perpendicular panel. [The shorter carry](../evidence/fold.md) passed at
all three mesh sizes at nominal placement. Every one of the 42 completed
[panel integrations](../evidence/panel.md) met the first shape and
release conditions and failed the complete sequence. Another four
suffered solver instability. A support hand reduced movement of the
receiving layer but also jammed the fold. Compare parallel folds with
two single layers next. No claim for fabric-model convergence.

### F12 · 2026-12-12 · local feedback and observed position

[Static range test](../evidence/registration.md). A rectangular outline
reduced the median stick heading error from 7.53° to 0.15° on the same
94 accepted images. Report six rejected starts. The early fault experiment
passed a parked tool with an unpressed trigger. A two-stage grip added
a measurable 1.4–1.8 mm aperture change on three centered controls at a
1.6 N probe load. Rejected all six displaced switches in the next test.
The delayed jaw still reactivated the switch after release. Moving only
the aperture regulator to the local side improved matched development
scores from 49/54 to 54/54 and preserved every M metric. F13 asks if
this sequence generalizes to new physical draws. Include original
late presses, the data precision correction, failures after release and
the stationary camera assumption in limitations.

### F13a–e · 2026-12-12 · the last contact

[Matched held-out estimates](../evidence/flooreval.md) and
[parking regressions](../evidence/parking.md). The 4 mm stick and
low-drag beveled mop cleared each mode on 100 starts. Level mop M/E/A
scored 99/99/95 per hundred. The A sensor flagged every failed return.
All five were physical parking failures, four with a successful known
pose twin. Repeat five starts with the rail alone changed. Score rose
from 8/15 to 15/15 including one shared failure. Show the shaft lean
and head motion separately. These selected cases motivate a support,
with the effect on previously unseen starts still open. Neither
prepared storage nor this narrow route establishes household coverage.

### F13f–h, j · 2026-12-12 · separating a short park from storage

[Figure and evidence](../evidence/rail.md). With 0.65 rad permitted
forward rotation and a rail, each mop route passed M and E on 100
new starts. A scored 99/100 on level flooring and 93/100 on the
lower-resistance bevel. All eight missed the final shape test twice.
A selected follow-up without the robot found all six unbumped tools
crossing 12° by 31.64 s, although the short-cycle physical tests had
passed on the mop. A 2 mm heel gap retained them throughout 120 s.
The smooth drag law can exaggerate creep. Show sensitivity to the
regularization speed and require unpowered overnight tests. The stop
added contact risk in motion. A 17 mm departure cleared all selected
starts with a smaller park error. Mark the two changes as a package.

## F14 and F18 · why simulation agreement matters

Moving a row of a coarse mesh by 15 mm, reducing the carry and
aligning the pivot admitted two simulated folds, both on the
same prepared towel geometry. Changing collision radius invalidated
the motion. The 10 × 7 screen addressed earlier raised pivot paths
and failed four times. Do not generalize the 7 × 5 passes to a real
textile. A 0.161 m/s recorded unsigned lift peak also leaves the
later 0.12 m/s downward constraint unverified. See [sections](../evidence/thirds.md).

Add a falsification test for the simulator itself. If changing the
backend or refining the surface changes the nominal grip height by
more than 3 mm, suspend the old open-loop grip. The same slotted-board
Euler XML yielded 0.814 mm, 17.400 mm and 17.604 mm maximum motion in
3.3.7, CPU v4 and Warp v4. Host/device agreement within one release
did not establish cross-release validity. Keep gravity, slots and
hand clearances in the cross-solver experiment. [Measured GPU rates](../evidence/compute.md)
support batched screens. One world may lose to the host. Compare
convergence against contact uncertainty before increasing sample size.

For measured trajectories use the [Coltraro et al. archive](https://fcoltraro.github.io/projects/dataset/)
and [published sample characteristics](https://www.iri.upc.edu/files/scidoc/2996-Tracking-cloth-deformation%3A-a-novel-dataset-for-closing-the-sim-to-real-gap-for-robotic-cloth-manipulation-learning.pdf).
Follow the [Garcia-Camacho et al. procedures](https://arxiv.org/abs/2403.04608)
when relating force, elongation, drape and friction. A paper friction
test cannot substitute for rubber pads or a wet fold.

### Contact before perception

The [combined station study](../evidence/press.md) separates three
execution failures on the vacuum. Trigger timing, a missing sample
in a retry and sensitivity to camera-guided seating require different
checks. The two mop routes with passive supports completed all
fresh trials in each mode. The fresh vacuum series with exact timing
had 100, 100 and 99 completions out of 100 per mode. At seed 31098
the reference and delayed case both confirmed contact throughout.
After measured registration only 2/20 readings confirmed both pads.
Do not infer a specific perception fault from the final binary signal.

The [cloth comparison](../evidence/slots.md) rejects the old
unsupported-edge assumption. At 1,200 Hz and 12 iterations, changing
pitch from 10 to 5 mm moved a pickup point by 18.37 mm. Narrower slots
interfere with the hand and a shallower notch still misses the nominal
plane. These fixtures remain assisted controls only. The main hardware
hypothesis is now that a retractable gathering surface or a compliant
pinch can initiate and retain a fold on a continuous tabletop while
the same hand still grips tools and dishes. Failure to acquire from a
flush surface, separate layers, maintain grip or release without drag
rejects an apparent lift. Test on mechanics first, using identical
surface, material and grasp location distributions across hands.

### Separating dynamics error from an inadequate hand

The [geometric audit](../evidence/faces.md) finds board penetration
between vertices in 2/26 runs. Full-surface contact removed the
observed overlap. Both apparent passes on the shorter relief
failed on the next mesh. For the observed marker field of a
different [stiff cotton specimen](https://fcoltraro.github.io/projects/dataset/),
both fitted models failed all [held-out motions](../evidence/markers.md).
Explain the 15 mm gate, the 3 mm aim and the simpler rigid-motion
control. The same observed corner motion drives both comparisons.
F21a and F23a [contact and force checks](../evidence/coupons.md)
show that a solver can recover analytical tractions while missing
the experimental strain. Preserve the two criteria. A model that
cannot reproduce slip onset with a known coefficient or the same
lift after discretization changes cannot decide a hardware winner.
Reassess with measured clamps, end mass, orthotropic fabric and
the surface finish of the actual hand. No marker clip tests actual
robot acquisition.

### F22 / F23b–c · which grip survives a second layer?

The independent [interlayer test](../evidence/layer.md) was
sensitive to losing support at the leading edge. Extending the
lower sheet recovered the analytic travel within 0.026 mm in all
eight frictionless-interface controls. That extension is confined
to calibration. [Free acquisition](../evidence/grip.md) used
same-size pieces fully on an ordinary surface. Four of sixteen
upper-layer trials passed, three also met the speed screen.
Powered rollers improved rise over locked ones at the interior.
Both missed the two-layer edge. At that edge the compliant flat
passed where the rigid flat failed. The inverse result at the
interior argues against any simple stiffness ranking. Neither
model is calibrated for the actual cloth. Report the device
disagreement for the locked wheel and the effect of resolving
whole triangles at narrow tips. Test width-preserving geometry
and patch migration before adding more mechanisms or perception.

### F15–17 · camera-guided kitchen trials

[Kitchen comparison](../evidence/kitchen.md). Score the entire lift
motion. Adding approach speed exposed a failure on all 15 pad
pilots despite coverage, resolved by a 1.7 s approach. The fresh
counter, loading and unloading trials passed on each of 100 paired
starts, with Wilson lower limits of 96.3% per mode. The single
disc loading margin reached only 0.79 mm in x. Disclose the
sleeves, tray, prescribed vacancy and calibrated camera. Release
has a separate 250 ms verification interval. A physical spill,
wet grip and removal of soil are untested.

Two failures in the fresh sink set were paired on one seed.
The E violation was absent from 5 ms samples of instantaneous
force but present with 1 ms and 0.5 ms integration. Friction and
bristle compliance are assumptions. Isolating slider inertia by
reducing moving mass from 111 to 51.06 g cleared all six matched
replays at unchanged descent. Compare before and after on measured
wet moving mass and stiffness. Record rim interference and station
clearance independently of brush overload.

### When does a fold count?

[Two hands and a free edge](../evidence/free.md). Separate paired
contact, stationary-half translation, final layering, coverage and
withdrawal. A pose with 2.9 mm median in-plane error left the hem
over 100 mm above the table. On one 240 × 320 mm flat sheet, a
56 mm inward feed while lifting the known edge reduced median far
drift from 49 to 10 mm with fixed cylinders. The only basic pass
exceeded the target jaw speed. Keep the unassisted comparison
distinct from slotted and board results. Test a dual-purpose tip
through contact release, a contracted start, a second layer and
loaded robot replay before making any hardware claim.

### Multi-use contact span

[Full matrix](../evidence/patch.md). Identical R8 exterior shapes
gave one or two shaft contacts per finger depending on the rigid
collision representation. Grip force alone concealed the change.
Once axial support was restored, a 72 mm strip kept all stick and
both mop controls but lost every sink cycle. At 44 mm the dishwasher
control also failed. Retain the broad backing and measure contact
distribution. Compare the width result with an unpowered handle
and a plastic disc, including torque about the pad normal. Require
the same physical nose to pass cloth release and rigid transport.

### Sink station geometry

The [second sink study](../evidence/basin.md) isolated the front
rim from the brushes. One 240 mm disc contacted the rim despite
acceptable brush force. Moving the rinse station back by 17 mm
and the brushes an additional 11 mm left at least 14.67 mm to
any measured obstacle on 100 new matched inputs per mode.
These runs used the previous fixed hand. A subsequent swept
housing test exposed an adjacent-link collision, limiting these
results to fixture design. Keep brush exposure, placement and
simulated valve operation separate from actual washing.

### Seating, switch travel and hard stops

[Development and independent attempts](../evidence/centering.md).
At the nominal guide loss a 200 ms longer hold still missed two
camera starts. Lowering the initial probe force left 12/24 of
a deliberately hard subset unseated. Transverse compliance moved
the linked jaws together without additional observations. It
recovered all 24 decisions under each of two spring assumptions.
The softer spring reduced uncommanded switch travel more, but
reached its mechanical stop during probing. The stiffer spring
avoided that event in all 24 probes and reached the stop during
19 loaded transfers. Compare stop compliance and reaction at a
finer step. Verify fatigue and button mechanics before selecting
the spring. Preserve the original assisted station designation.

### What the adjacent arm hides · F25e and F28a–b

The link carrying the fingers sat inside the original forearm
envelope on every one of 120 audited development routes. A
raised beam and a 40 mm spindle with a lowered backplate
cleared the [housing audit](../evidence/bridge.md) in all 60
commands on the transverse guide. Ten fixed-palm controls
stopped on the trigger check. This revises the interpretation
of the earlier grasp-only results. The 11 mm backplate alone
cannot contain the selected drives. Require a packaged repeat
and resolve the 25.44 N simulated guide reaction before proposing
a full build. The control and autonomy samples share the same
physical starts and do not add independent mechanical trials.

### Future question · ordinary homes

How much assisted performance survives a change of kitchen, tool
and object family? Match handheld cleaning and direct transfer with
the previous stationary controls. Reject a generality claim if it
depends on precise setup or if unseen homes reveal repeatable
hardware failures. Report task completion and modifications by home,
object and assistance. [Qualification plan](../design/roadmap.md).

### Two separate functions of the hand · F28d and F29a

With the original 104 mm face, adding 24 N/mm only beyond 2 mm
preserved the probe behavior and avoided all forty-one simulated
stop contacts. The [matched tests](../evidence/float.md) also
isolate the cost of reducing finger width. At fixed mass and
pressure command the narrow end needs a broad support behind
it to lift a wet rim. At 18 mm cutback there was still a
reproducible unload drift across all three modes. Check depth
of engagement and motion along the contact patch.

### A successful path can exceed the drive envelope

Measure a counterfactual with the same actuator forces and only
additional logging. The [F30/F32a comparison](../evidence/package.md)
matches ten simulations exactly under both logging schemes. Peak
jaw speeds in those runs were 589–736 mm/s per active pair after
rounding the per-case maxima. At 47 mm/s nominal unloaded speed
this falsifies the speed assumption. Report the 60 original task
checks as workspace and contact screens. Keep the earlier trials
as studies of the respective proxies, including holdouts. Revisit
the loaded tasks after enforcing timing and torque. Register
whether the measured inertia supports the light simulated rack.

### Drive state and the transfer clock

The [timing experiments](../evidence/rack.md) include five
mistimed kitchen references. Correcting the planner and waiting at
rest recovered the unload but a delayed heavy load still stopped.
Four of six paired wet transfers agreed at 0.25 and 0.125 ms.
Two had materially different slip or clearance despite meeting
task gates. A shorter 10 mm projection also exposed a guide
collision. Keep the 14 mm alternative on both surfaces.

In [encoder replay](../evidence/pendulum.md), the unpowered
measurement rejected the 40 g slider substitution on all 24
starts. Regressing the weak equation of motion on short-arm
drops gave 0.0282–0.0327 kg m² of apparent inertia. The
[identification sources](../design/pendulum.md) include a better
load-dependent fit. Since different commercial units can differ,
move the compliance downstream of the gearbox and test both
friction models. Repeat both weak and strong contact tasks.

### F34 · loaded release

The [series coupling](../design/transmission.md) isolates the
first touch from the gearbox friction. The two linear springs
seated 0/24 switch probes. The progressive spring seated 12/12
but exceeded the force gate on the second hand. Slowing the
demand to 15 mm/s retained 31.5 N working effort and passed
12/12, repeated at twice the integration rate. In the
[loaded comparison](../evidence/series.md) ten of forty failed.
Record the six late switch releases as timing regressions and
the four fast wet releases as unresolved. A 21 mm/s opening
request restored the two selected switch commands. Faster
opening or a sprung contact shoe alone did not remove the wet
overspeed at 0.5 ms. At 0.25 ms all four F34d wash repeats
passed. Check narrow-phase contact depth and step refinement
before assigning a mechanical cause. Include the entire
failed-contact interval when comparing controller changes.

### F28c–d · what one surveyed setup can hide

In [700 paired starts](../evidence/unified.md) on the earlier
direct-force design both reference and delayed controls
completed all starts. Camera operation cleared 696 on first
observations and three after a repeat image. The sole veto
stopped a load before transfer. Matched replays show a 6.6 mm
camera underestimate versus a 0.41 mm plate settling offset.
Loading 99/100 has Wilson 95% limits 94.6–99.8%. Even 100/100
has a 96.3% lower limit. Compare the complete stop loads with
the later secondary springs. The seven scenes share surveyed
geometry and aids. These counts cannot qualify the motorized
hand or generalize across unseen kitchens.

### F24c–e · pressure discretization and pickup

On a 240 × 320 mm freely moving sheet, moving the wrist back
during opening reduced one R8 median mismatch from 41.2 to
5.6 mm. Both contacts exceeded the rate gate earlier. Increasing
damping recovered three nominal tests. No perturbation met
the complete tighter screen. Of 12 mesh and time comparisons
only three met the stricter task gates. Denser pressure sampling
alone changed a successful fold to a missed grasp. See the
[placement figure and table](../evidence/placement.md). Test
contact discretization, material fit and transmission dynamics
independently. The three recorded repeats met their tolerances
but showed small variation. Separate repeated sampling from
hold-out counts and quantitative physical validation.

### F30 and F32 recordings · effect of selection

All eight [preselected comparison shots](../video/hand.md) match
the source task measurements and event order. Three passed their
original gates. In one early switch pass the 20 Hz overlay
understates the peak by 0.014 mm. In the failed dish transfer,
the last video frame precedes the abort decision by 40 ms.
Use integration-rate records to adjudicate timing. The two
unload examples use the earlier belt layout. The piecewise
series drive is a separate experiment.

### F27 · separating free relaxation from the effect of a hand

[Free falls and matched pulls](../evidence/spread.md) reject a
simple wave as an adequate stress test of spreading. Twelve
ungrasped sheets relaxed to nearly their full area. Of 16 drops
with genuine overlap, 13 passed the input gates. Six of eight
active pulls reached 90% area, one passed all checks. Only
two of fifteen active refinements passed. The two untouched
and two lift-only controls were kept separate. Even the reverse
untouched projection moved by over five percentage points when
the time step was halved. Four filmed repeats failed numerical
agreement, motivating controlled changes to summation order
before ranking the mechanics. The new tests compare feedback
timing and shaft response separately.

### F34f–i and F37b · two different contact failures

The [pose perturbation study](../evidence/contact.md) reconstructed
a 26.000342 mm pad contact for which 0.000245 mm translation
sufficed to separate the bodies. The resulting 30.24 kN readout
cannot size the hand. The 1 nm 3.3.7 solver passed both saved pad
grids yet created a reversed normal at a sprung rail. Depth at that
brush pose matched the analytic value. The offending contact carried
13.18 N in a 28.49 N spike. One newer CPU stack cleared the selected
native pose tests. Translation checks, normal checks and step
refinement remain independent. The right response to an invalid
force is to repeat the physical trajectory with verified contacts.
Do not erase the event or reduce the nominal load margin.

### Endpoint recovery and wash convergence

[F34k](../evidence/wash.md) recovers signed tray positions
after 38 exact prior-score repeats. A 24/24 screen of four
4.1.0 trajectories at two tolerances and three steps has only
8/16 agreement between adjacent steps. All eight disagreements
involve release timing alone. On 3.3.7 the corresponding rate
is 2/16 with several types of disagreement. Report solver
versions separately. Neither establishes hardware repeatability.
Use integration-step contact direction and later recontact in
F37c to interpret how the reported endpoint is reached.

### One hand across the existing assisted tasks

[F34j](../evidence/loaded.md) crosses two pad shapes and two
drive assumptions on 20 starts in three modes. Known state
passed all 80. Execution error lost five pairs and simulated
depth lost two more. The loss is concentrated in two paths.
Both faces passed 114/120. The 14 mm shoulder recovers four
wash starts and loses four rack returns. This reversal of
task ranking motivates a mass-accounted stem test before
further precision tuning. We report descriptive paired counts
because repetitions of each environment share the same seed.

### Does force summation affect conclusions about the fingertip?

[F35a](../evidence/repeat.md) reproduces all sampled motion,
flags and scores on four of four triples after accumulating
integer contributions. FP32 accumulation reproduces zero
triples on the same starts. Median throughput was 10,262 and
10,187 steps/s respectively under concurrent jobs. No speed
claim follows from this interleaving. The only passing FP32
attempt failed to repeat. None of the fixed-order runs passed
all task checks. These two tests address numerical repeatability
and simulated mechanical performance separately.

### Transfer only the motion fidelity we tested

[F36a](../evidence/shaft.md) places the same opposed slides,
shaft, staged springs and load pulse in MuJoCo and Warp. All
24 numerical motion screens passed. The maximum difference was
0.1012 mm. Cross-step and cross-device differences are bounded
using velocity maxima. A blocked M6 drive at 20 N differs
by about 19% in RMS torque despite this motion agreement.
Preserve both loads. Move to cloth using the same motor plant
but qualify retention and force independently.

### A 4 mm mechanical change

[Clearance intervals](../evidence/stem.md) across 3,398,400
transfer samples bound minimum plate-to-guide distance to
within 9.322 µm for the computed poses. The shortest stem
violated margin in six of twelve motions. Both extensions
passed all twelve on the same selected unload. At the first
passing reach the full-width contact remains preferable on
rim slip alone. The next matrix tests whether that advantage
survives other objects and directions. Do not interpret this
numerical bound as manufacturing precision.

### Where the brush contact changes the wash verdict

On the assisted disc, the multi-contact solver at 4.1.0
produced 39,742 oblique brush contacts over 24 paths with
a minimum direction cosine of 0.570. Restricting the change
to two brush pairs preserved plate retention and removed
all observed direction flags. The global change lost every
plate grasp. In the scoped condition all 24 met the existing
criteria, yet every first unloading was followed by a later
contact. Endpoint shift stayed below 0.01 mm while release
timing failed three of eight adjacent refinements. All eight
comparisons used signed endpoints. Retest sustained
separation and measured compliance before drawing conclusions
about safe release. No soil, water or handheld implement was
modeled.

[F37c, d, f tables and plot](../evidence/wet.md).

### Finite gripper dynamics alter acquisition

On 240 by 180 mm pieces the two stepped drives together passed
8/8 center picks and 0/8 edge picks. Full faces passed 3/8
at center and 0/8 at the edge. At 36 mm with two layers the
full face dropped the ridge on M1 yet retained it on M6.
Both a 1.4 s dwell and a slower close recovered this center
start. Neither recovered an edge. One edge comparator passed
the differential opening gate with an individual speed of
43.85 mm/s. A separate per-finger check rejects that example.

About 46–54% of the mass cleared 25 mm in the successful
stepped center holds. Mean pad force reached 6.22 N under a
2.3 N command. These data describe a local pinch on a flat
aligned sample. The cited videos reproduce the task scores.
Test mesh and material sensitivity and the unassisted two-hand
transfer before extrapolating to garments.

[F36b and c](../evidence/bite.md).

### Visual supplement

[Paired recorded examples](../video/paired.md) show local
acquisition, the different motor outcomes and two assisted
plate motions. Pair by source time and retain timestamps
for the shifted unload. The original wash includes a known
bad force direction. Reference the numerical audit alongside
these selected examples. No independent trial weight.

### The stem changes where the minimum occurs

Increasing reach from 151 to 155 mm recovered every previously
failed unload and lost one previously passing start. The 200 Hz
bound changed by −1.79 to +7.87 mm despite the same extension.
At the new failure the integration-step geometric bracket was
1.618–1.620 mm. No force was detected at that guide. The
stepped face passed both unloads in all twelve combinations
but reached 6.37 mm grip displacement. The full face reached
1.19 mm. The working compromise for further tests is the
stepped 155 mm hand. Preserve the broad control.

The 168 floor and counter motions and 24 loading paths passed
their existing gates in 3.3.7. Peak sampled wrist pitch effort
was 4.927 N m on a level mop path. The 5 N m assumed limit
leaves little unmodeled capacity. In the separate 4.1.0 brush
model, all 24 wash motions passed, with recontacts as high as
13.72 N. Neither this contact result nor a peak torque estimate
validates the drive.

[F37g results](../evidence/reach.md).

### 2026-12-13 · F38a, task pass versus command feasibility

[Figure](../evidence/figures/wrist.svg) and [drive audit](../evidence/wrist.md).
Every one of 36 matched trajectories reproduced its historical
task measurements. Correcting a counter for installed actuator
limits and examining 38.92 million axis samples revealed 24
clipped trajectories during mop return. The high-resistance
vacuum group stayed below the simulated torque limit but
would require near-equal sharing on the two roll motors.
Separate the torque-speed envelope and share assumptions from
the actual solver clamp. Demonstrate the inertia transfer
before choosing a physical wrist. Keep the 24 ceiling matches
and 216 unobserved intervals in the historical table.

### F36d and F37h · 2026-12-13 UTC

Compare [material and load sensitivity](../evidence/mesh.md)
with [assisted release](../evidence/withdraw.md). Holding a
piece or withdrawing unloaded can be robust under a change in
integration rate while the force estimate changes materially.
A pressure sample change alone flipped a full-width two-piece
start. Seven of eleven cloth cases passed at every setting.
No case met all numerical criteria. Only four of ten plate
refinement comparisons agreed on the extended criteria.
Separate development examples, model validation and held-out
performance. Quantify patch selection in rest coordinates next.

### F38b–c · 2026-12-13 UTC

A passive motor substitution increased parking saturation.
Changing the three gear ratios restored torque but the
upper yaw ran out of voltage on the bevel mop. A 20% longer
stroke met every M gate on twelve starts. Four subsequent
E or A vacuum turns clipped. With 40% more stroke time all
36 cleared the development checks on a rail and heel.
Show [the two yaw demands](../evidence/figures/turnload.svg)
beside [all gate counts](../evidence/plant.md). Reusing the
motor fit on both drives bounds a design choice. It cannot
establish production variation. Test held voltage and the
same assisted setup before moving to unseen layouts.

### F37i · 2026-12-13 UTC

Use the [assisted rim comparison](../evidence/rim.md) to
separate a command change from added hand length. Moving
the target improved all 48 sampled lower bounds with no
change in measured center correction. Added reach also
changed the correction after the rack pull. Report the
2.631 mm worst slip increase beside the minimum gap gain.
Carry 155 mm to the next revision and retest off-axis dishes.

### F38d and F26a–b · 2026-12-13 UTC

[Voltage loop](../evidence/pwm.md). Show the equivalent
pair assumption, sample intervals and estimated armature peaks
beside joint loads. Isolate integration step, quantization
and outer-loop delay. All 84 assisted starts passed. Report
the narrowest reserve of 0.0597 N m at the proposed 5 ms
controller and 4 kHz integration clock.

[Cotton](../evidence/cotton.md). The shell beat the initial
rigid motion on 12 of 15 new movements, cleared three and
missed all three common VBD controls despite lower RMS.
Report the failed intermediate mesh, localized pull error
and incomplete measured track beside the CUDA comparison.
No strong self-contact in these transfers. The driven marker
forces do not qualify an ordinary grip.

### F36e · 2026-12-13 UTC

[Placement](../evidence/inset.md). Keep the missed pickups,
four isolated drift flags and ten geometry flags visible
beside the raised mass. The 16 matches to the older hand
preserved outcomes, but changing inset by 10 mm reversed
the passing aperture. Resolve a possible interaction with
mesh registration separately. A successful central pinch
does not locate either corner for a controlled fold.

### F38f · Timing beside a loaded arm

The assisting arm used more voltage while reaching for a
valve than during the press. F38e reported 18/24 complete
assisted washes with 24/24 task motions. The first command
requested up to 79.8% against a 79% ceiling. A 250 ms
advance chosen on known scenes lowered the maximum to 72%
and gave [24/24](../evidence/valve.md) including 16 E and
A repeats. The same 8 M starts passed with half the step.
Disc drift changed by at most 0.006 mm at fixed step. Keep
wet recontact, transmission validation and independently
timed feedback as live risks. Do not count the same two
scenes as different homes or identify cleaning from
exposure.

### F35b · penetration between pressure sites

All four original signed spreads reproduced their sampled
positions and scores. Refit every two steps kept the same
position digests. One stale search flag cleared. In three
of the four originals a first fingertip entry occurred on a
triangle whose pressure samples lay entirely outside the
finger. Independent bounds confirmed all seven observed
first crossings over the [16 starts](../evidence/intrusion.md).
The orders and grids reverse which finger crosses. Both
denser roller pickups fail drift at order four. The fine
order-two roller on one drop passes every gate except the
input speed. Exclude no failures. Test a later checkpoint,
retaining the same motion, and repeat with rounded ends.
The depth bracket is a numerical property of the recovered
triangle. Six digits in the report imply no metrology claim.

### F38g · time to exchange feedback

In [88 assisted trials](../evidence/wire.md) every command
met the modeled task and drive gates. Four zero-delay
controls matched all earlier scores. Under the three-bus
schedule the peak change of grip drift on 14 matched M
trials was below 0.009 mm. The estimated turn reserve is
0.0629 N m and the jaw drive reaches its 79% software cap.
The six-motor wrist schedule budgets wire time from individual
reads, without assuming synchronous feedback. Fresh encoders
at the commanded rates and electrical integrity remain
bench questions. Delay comparison on the remaining 226
motions and 80 refined M starts is in progress.

### F38e · drive changes transfer unevenly across tasks

[Matched assisted trials](../evidence/transfer.md) fell
from 240/240 to 233/240 with a sampled finite wrist and a
slower floor stroke. The 239 task passes and 234 wrist
passes differ. Six empty-wrist valve approaches exceed
the voltage budget and one stepped grip drifts 10.037 mm
while the plate reaches its tray. Counts by evaluation are
78/80 M, 78/80 E and 77/80 A. Floor timing changed alongside
the wrist, precluding attribution to the actuator alone.
Retain that first result when showing the subsequent valve
fix. Probe plate travel before inferring a perception
failure from a slip observed only in A. The comparison
reuses matched starts and provides no new population
success estimate.

### F36g · location of apparent grip drift

[Material tracking](../evidence/sites.md) reproduces 12
selected CUDA lifts exactly. On the middle setting in
two-layer case 40, the original vertex metric is 9.96 mm,
an interpolated material neighborhood moves 8.18 mm and
the larger loaded-site P90 in its pad frame is 0.18 mm.
Restricting both coarse pressure orders to common loaded
locations leaves only two samples per pad, with substantially
different excursions. Sampling density and actual load
redistribution each contribute to the comparison. All
prior acceptance gates remain. The mechanism cannot be
qualified by redefining a patch after observing failures.

### F36j and F36k · coupling stiffness and read phase

Nine of 36 reference [stop comparisons](../evidence/knee.md)
disagree under the original low-force law. The force error
at 2.3 N is also large in cases in which both solvers agree.
An eight-way screen at 8 kHz selects a 3.60 N transition
and the current modeled 100 µm encoder. At 48 kHz the
selected spring passes 40/40 centered or shifted comparisons,
versus 20/40 for the control. The price is 0.335 mm more
static wind-up at 36 N. These deterministic checks concern
a single symmetric stop on CPU. A common gripper still needs
measured engagement, CUDA comparison, passive contact and
bimanual motion evidence.

### F39 · tolerance and calibration in a candidate hand

[Static cartridge calculation](../evidence/hub.md) gives
eight nominal layouts in 36. None passes all 128 tolerance
and friction combinations at fixed travel. With individual
calibration of rising and falling loads, two layouts clear
every corner including ±25 µm travel error. The best
case loses that result at ±50 µm, despite the same 31.5 N
request staying below 36 N. Reaction precision at 1.07 and
20 N is then the limiting property. Subsequent tests must
separate scale linearity, actual tracking, placement of the
springs and torque lost to the transmission.

### F35b · motion evidence

All four selected [recorded spreads](../video/contact.md)
reproduce the underlying failure measurements. Increasing
contact sampling and refresh together removes the observed
crossing on one matched roller command. Drift still exceeds
the existing gate. Keep both changes and the original 16
starts in the discussion of simulation error.

### F39c–e · where does the angle go?

The [slide and mesh calculation](../evidence/gear.md)
predicts a 2.31 combined margin for two 9H blocks with
a 4.6 mm web. Only one of eight guide sizes meets both
fit and load criteria. The 100 µm rack coupon fits the
specified ±20 µm error box, yet permits more than twice
the prior 45 µm aggregate one-way play. Refining phase
sampling recovers an ideal 20 µm gap at zero error.
These results support instrumenting the spring separately
from the output slide. Repeat reversal under a real load
and measure the play distribution before inferring force
from angle. The calculated static margin omits shock,
seal drag and compliance.

### F35d and F35f · proposed edge speed

On a failed 5 mm spread, both 96 and 192 kHz replays reached
the 10 m/s guard at the same material index despite a 4.45 ms
shift. The [energy plot](../evidence/edge.md) uses the four
successive force stages on a 2.54 mg boundary vertex.
At the proposed stop this one point accounts for about
128 of 142–144 µJ of local kinetic energy. The last direct
hand contribution is 130–146 µs earlier. Over the last
5 ms its contribution is positive and over 500 ms negative.
The sum indicates a local transfer problem. Determine
potential in the membrane and bending terms
and estimate work on each incident contact patch. The
observation is insufficient to distinguish real local
release from a numerical artifact.

### F38h–i · a moving rim despite adequate drive margin

The [three-bus comparison](../evidence/serial.md)
recovers the previous unload failure and gives 240/240
under the original 4 kHz grid with revised valve timing.
At 8 kHz one known-state load slips 10.90 mm in 80 trials.
All drive checks pass. Under the earlier commands, a
[separate unload study](../evidence/creep.md) finds that
the vertical component of pointwise integrated tangential
motion follows vertical wrist drift within 0.221 mm at
each trial's peak. Force-weighted path length continues
to grow during seating, as net drift decreases. A result
based on final pose alone would be misleading. Full width
helps on this one setup. Test a longer bearing patch and
loaded clearances and retain the alternative explanations
of torsional contact, feedback phase and regularization.

### F39f · geometric feasibility and cost of a shared hand

Use the [cross section](../evidence/figures/hand_sections.svg)
and [exploded model](../evidence/figures/hand_exploded.svg)
beside [the ledger](../hardware/hand-cost.md). The nominal
packaging model missed three solid collisions in every
pose of the detailed CAD. A recess removes all nine but
leaves a follower clearance of only 50 µm per side. Exact
geometry also adds mass and drives the best current
delivered estimate from $2,491 to $2,693. The inexpensive
guide alternative has no verified moment rating. Test
the motion constraints and investigate lower-cost designs
before retaining this configuration.

### F35g · local energy at separation

The [energy trace](../evidence/region.md) opposes a simple
explanation by injection of energy at the contact. The
change in contact storage plus relative work is negative
in each of ten intervals, yet the edge still exceeds the
velocity guard. At 20 ms even the sign of total work on
the four material samples differs between grids. Include
the failure and compare independent contact models and
a measured load cycle before using rebound as evidence.

### F36h, j, l, m and F39g–h · resolving scale at both interfaces

An [independent triangle test](../evidence/shoulder.md)
confirms five intersections between pressure samples.
Pressure order changes which lifts fail. The success of
all ten finer lifts coincides with a halved time step.
Report F36n before attributing the improvement to pitch.

[Drive agreement](../evidence/seat.md) repeats the same
nine discrepancies on both devices with the original
spring. Revised ideal profiles pass the stop. However,
[physical clearance and calibration](../evidence/cell.md)
constrain this result. Under measured travel uncertainty
assumed at ±15 µm, a pair of weights only 0.4 N apart
cannot order both readings after early pickup. Moving
a weight restores the four test loads but misses part
of the force ramp. Include command-by-command error and
the contaminated sensor path in the limitations.

### F38j–m · force regulation and release can conflict

The [paired regression](../evidence/middle.md) shows that
a spring which recovers light regulation can depress the
vacuum trigger too long in 30/96 trials. The [release
traces](../evidence/trigger.md) identify a mechanism.
Two nearly identical shaft excursions can deliver different
rack travel if stored displacement differs. Advancing the
second spring and adding 3 mm/s of opening at the same
25 ms delayed onset restores a small simulated margin.
Test transfer without moving the guard.

Report [the 17.14 mm delay interaction](../evidence/clock.md)
on the wet load separately. A difference of differences
over one grip does not identify a real favorable latency.
Preserve the stepped geometry regression for any hand
recommended on the basis of cloth regulation.

### F26c and F36f · local and aggregate material errors

Reconstruction on the measured cotton [training prefix](../evidence/startup.md)
reduced elastic energy but increased peak strain on all
grids. All 14 early stops in the new records are finite
velocity violations. The finest fitted shape failed
despite a total initial energy of 8.38 mJ versus 155.91 mJ
for interpolation. Test the previously constrained marker
reactions, their effective mass and the support area of the
measurement. A lower summed error alone cannot validate
the initial condition.

In [the flat-table series](../evidence/band.md), the 40
new starts passed 27 times. A 5 mm shift can coincide
with losing the entire pinch after bilateral preload.
Report both motor assumptions per layer and avoid
interpreting a periodic response near the mesh pitch as
evidence of a physical distance preference. The sparse
marker and pickup checks address different hypotheses.

### F39i–j · a measurement can reduce one error and introduce another

[The pad measurement](../evidence/padsense.md) eliminates
the encoder interpolation error in the ideal-regulator
calculation. At the assumed warm 10 kg response, 33/610
commands remain outside limits compared with 172/610 for
travel estimation. These envelopes use different uncertainty
sources. Eccentric application leaves only a 1.20 ratio
of rated to equivalent load at the high operating limit.
The package also misses depth by 5.7 mm. Keep the adverse
mounting result next to the sensitivity comparison. Test
mechanical force limitation, inertia and local stop timing
independently before any safety or reliability claim.

### F38n and q · sensitivity at two timesteps

[Twenty pairs with and without a trace](../evidence/release_grid.md)
agree exactly at fixed step. The same physical model with
two integration steps changes the inferred available room
at the switch. All 192 assisted returns meet the ordinary
limits. E 196 misses the development target at 8 kHz by
0.009 mm, despite nearly identical mean rack displacement
at both rates. Two faster settings fail a stricter test.
Measure response under reduced parked load. The modeling
uncertainty is large relative to the residual.

### F26d · initial-marker reactions

[Elastic gradients and measured motion](../evidence/marker_load.md)
show that optimizing energy while enforcing point positions
leaves large reactions where constraints are removed. On
the 65 × 97 fit the fastest such node would reach 4.538 m/s
in one step. The original dynamic guard stops on step 2 at
12.927 m/s. Energy, worst strain, first-step estimate and
dynamic rejection are different observables.

### F36i · two guided hands

[Both powered alternatives](../evidence/twohands.md)
stack two initially separated flat pieces at two center
openings, yet both fail the flat half fold and two loose
spreads. One loose spread reaches 99.92% coverage while
the weaker grip retains bilateral contact for only 30.74%
of carry. The guide and drive differ in inertia and
constraints. Avoid attributing transfer loss to a motor
constant. Keep time-resolved contact, grip drift, speed
and final registration as separate requirements.

### F39k–l · uncertainty after a stop request

[Comparing first compression peaks](../evidence/shaft_energy.md)
shows a static window and an energy constraint. Only 65/256
impact conditions meet the two force gates on all 128
tolerance corners. Fifty-five reach a mechanical stop and
lack a bounded peak force. Further experiments must separate
trip error and delay, inertia downstream of the interrupt
and bidirectional torque variation. Conditional impacts
include forced approaches beyond the modeled torque envelope.

### F36l · motion of initially loaded sites

[Acquisition under a new spring](../evidence/midcloth.md)
changes one of twelve matched outcomes. The configuration
that clears all 14 individual checks fails all twelve
between-grid tests. At one stepped contact the two pressure
rules select disjoint left-pad material sets even when
compared on the same reference lattice. Near-grip motion
can exceed drift at initially loaded sites by more than
10 mm. Retain both tests and withhold transfer claims.

[Follower orientation](../evidence/follower.md) is a
necessary hardware check independent of the servo model.
A shared longer shoe blocks two planar turns at ±15 µm
assumed part error. The 45 µm free-length mismatch still
exceeds the nominal primary take-up allowance. Compare
true force onset and sustained response separately before
interpreting the bench strip.

[Common spring transfer](../evidence/early.md) clears
two additional operating failures relative to Middle
but leaves one assisted load above 10 mm. All five 8 mm
misses are on the same plate start with narrow tips.
Contact area during carry and time-step sensitivity remain
a joint test. Matching springs to seats restores four
loads in a [static sensitivity analysis](../evidence/seats.md)
without restoring force accuracy across the ramp.
Retain the four loads as a diagnostic only.

[Static pressure integration](../evidence/flatrule.md)
can explain complete loss of simulated support at fixed
geometry. Of 17 rules, two pass all 12,288 offsets per
rule. The lowest site count covering the whole screen is
144 interior sites per rectangular element. Verify its
dynamic cost and effect on moving material. Keep this
test separate from [shorter wet transfer tips](../evidence/heelspan.md).
The shortest projection tested there stays within 8 mm in
every run but misses agreement in two of eight clock pairs.

### F38r and t · separate parked load from release timing

Eight observed vacuum returns retained a 25 ms delay on the
first opening request. Decreasing only the final parked upper
request from 36 N to 24 N brought first sampled spring reversal
forward from 195–197.5 to 182.5–185 ms. Peak switch travel at
the guard fell from 1.609 to 1.402 mm. All 192 subsequent
[assisted checks](../evidence/parkload.md) met the 1.60 mm
limit. One paired result rose 0.019 mm. The maximum difference
across the two rates was 0.070 mm. Reserve an independent
hardware check of force, hysteresis and button geometry.

### F39o and p · dynamic transfer of the spring model

At 27.81 million integration steps the passive generalized
forces in the native model agreed within 3.6 × 10⁻¹⁴ N
per jaw with the independent virtual-work calculation.
The [simulated stop](../evidence/pinbench.md) then exposed
15 force misses among 416 runs despite every jaw approaching
and reopening. Replacing the original inverse with a nominal
circular model traded five corrected overshoots for four
new undershoots. A step change flipped one outcome with
a one-count slide difference. The precision check addresses
implementation, leaving the model itself unvalidated.

In [960 additional stops](../evidence/pinbins.md), signed
rate sorting at the same pin geometry corrected all 49 misses.
Varying the pin radii and shoulder locations reintroduced
25 misses. Ten persisted with a fourfold reduction of slide
increment. Test whether fitting seat clearance to the measured
contact onset helps at both sample clocks and read slots.

### F35c and d · geometric interference versus grip drift

A [spherical sweep at the axial ends](../evidence/filletload.md)
removed detected cloth face intrusion in 18 completed
two-hand motions. Only four attempts out of 21 passed.
The 62 mm locked drum on drop 5 gave 8.94, 24.17 and
11.66 mm drift across two pressure orders and a refined
mesh. The same specimen can leave a flat final projection
after losing contact. Separate acquisition and retention
gates prevent a high area score from compensating for
failed manipulation. Three solver stops were finite
updates above 10 m/s with no direct hand force on the
rejected node. A local force balance identifies the last
update but cannot identify the original instability.

### F39q · signed errors need a matched gap

[Reversing which pin sees extra clearance](../evidence/pinmatch.md)
eliminated 45 observed mean force misses on the adverse pair.
All 576 cases with the reversed fit passed across motor laws,
two slide scales, three stop positions, two command inverses
and three timing settings. The largest change in mean force
across clocks was 0.279 N on that pair. This comparison assumes
an exactly fitted gap on each side and correlates rate with
geometry. It motivates an independent tolerance screen.

[End width](../evidence/nosearea.md) changed the location of
plate support. At the modeled offset neither 44 mm projection
loaded the end at sampled contacts. The 64 mm end took
62.0–64.2% of impulse and reduced worst drift from 10.919 to
0.668 mm at fixed projection. Both larger ends cleared all
eight pairs. This comparison fixes mass and uses a uniform
density model. A thin cover and fasteners shift the predicted
center 0.509 mm toward the palm on the 64 mm pad.

[Independent fit errors](../evidence/pinwindow.md) left a
minimum 0.080 N mean force margin over 2,048 centered stop
trials. This result conditions on a narrow measured shoulder
gap, one friction value and one clock. Check a shifted stop
at the extremes before extrapolating to the contact sequence.

[Diameter marking](../evidence/switches.md) changes the
observed pose in 32/32 paired A starts. The same perturbation
is inactive under M and E. Treat 40 pairs as repeats. All
144 assisted returns clear the original gates, but 9/64
A returns exceed 1.50 mm. Each of those nine underestimates
diameter. A marking change alone shifts guarded travel by
up to 0.1712 mm in these paired simulations.

[Stop offset](../evidence/pinphase.md) exposes a counterexample
to the centered margin. One 20 N case gives 21.928, 21.975
and 22.106 N while the same final 40 sampled positions
round to 23 counts. The timing change crosses the 22 N
limit. The silent observer samples every 5 ms and cannot
isolate the earlier discrete feedback difference.

The [settled spread](../evidence/spreadwait.md) improves
the count from zero to three on eight guided paths. Only
one tip and drop combination passes both numerical settings.
Peak pressure differs by 45.49 kPa. A full-width pad
still reports intrusion despite nearly complete final
coverage. Keep acquisition, contact and deformation scores.

[Crossed rate errors](../evidence/pinpair.md) recover
the missed stop at the same pin geometry under both
assignments. The centered subset changes with rates.
[The 64 mm CAD revision](../evidence/end64.md) separates
cover shape, mass and housing changes. Both clear the
modeled bracket. Unequal racks change the two slide
masses by 2.58 g. Quantify the difference in motion
using matched load and unload cycles.

### Separating numerical survival from predictive accuracy

[Bounded point observations](../evidence/footprint.md)
recover all five aborted cotton starts. The same changes
slightly worsen the mean paired free-marker error. A
Gaussian constraint on the average over each patch can
move its center marker by over 7 mm. Report all three
findings and the optimizer cap. Measure the residual in
the support frame before another material trial.

[Low-force actuation](../evidence/pinport.md) reproduces
all 162 decisions on both processors. Across 80 paired
states the alternative slide rule clears all 20 light
misses while an intervention on the rotor alone clears
none. Include the signed balance at case 33 and the
[passive gravity prediction](../evidence/tilt.md).
These are correlated solvers. No force trace from an
actual guide is available. Present scalar and parallel
workload timing in separate columns.

### Common hand and limits of passive matching

The assisted [seven motions](../evidence/common.md)
reach the same 192/192 on the 64 mm step and full pad,
187/192 on the narrower step. Compare minimum plate
distances of 8.934, 5.746 and 4.224 mm across M, E and
A before reporting the 80, 56 and 56 passes. Only
0.0645 N remains on the tightest spring. Preserve the
registered switch contrasts and the 16 reused transfers.

In [the rate sweep](../evidence/pingap.md) matching
the seat converts 46 misses to one on 756 motions.
Neither static prediction nor identical late codes can
exclude a dynamic miss. Use finite-width rate bands and
additional stop offsets to probe sensitivity. Keep the
physical selection yield unknown.

### F36q and F41a · what a successful pick cannot validate

In [16 Early cloth lifts](../evidence/earlycloth.md), changing
the read slot preserves the decisions and all four numeric
comparisons. Mesh refinement and denser pressure sampling
each fail all four numeric comparisons. Sets of material
points bearing load retain only 49.5% and 25.2% overlap
respectively when pooled by comparison. Separate loss
of contact correspondences from displacement on surviving
points. Keep release and lower-piece motion in the table.

[The revised stop](../evidence/early_fit.md) rejects both
modeled overtravel controls. A shorter stop preserves
nominal coil room but still admits 47.50 N per jaw. These
two results involve different springs, end widths and
test rigs. Neither validates force regulation in service.

### F39z · a load interval with no exact rate matching

[Dry stops](../evidence/ratewindow.md) accept all 576
motions per seat rule in one finite rectangle. Tightening
the seat improves 418 of 432 matched extreme selections
but worsens 29 of 144 new comparisons. The errors retain
a substantial dependence on the chosen offsets. Emphasize
the 0.07234 N mean margin at 20 N, re-use of 432 motions
across rules and unmeasured rate selection yield.

### F26f and F36v · separating measurements from mechanism

[The offset perpendicular to the hanger](../evidence/residual.md)
alone exceeds half of the position MSE across four settings
of mesh and clock. Centered trajectory comparisons can
hide this. Plot timing as a diagnostic with all accuracy
scores at zero offset. Maintain the original held-out
results. Use a separate physical check of resting shape.

Pressure refinement to 62,713 sites per layer still yields
[no agreeing mesh pair](../evidence/densepick.md). Plot the
tagged site sets for the two-piece stepped grip, including
the 820 unshared locations on the left finger. Note the
per-site tagging threshold in pressure units. Across
sources neither unchanged trajectory repeats exactly.
Keep the two issues separate and audit F36y.

[Center pickup](../evidence/midfold.md) retains
contact on twelve starts. A synthetic perfect
reflection moves the far half 60 mm. Report both
the stationary and reflected criteria. Neither
accepts any measured placement. Isolate opening
motion as a separate cause of misalignment in F42a.

[Plate approach](../evidence/loadprofile.md) separates
the effect of mass from the guide volume with 16
paired paths. Present the raw negative readings
alongside computed upper and lower bounds at each
integrator step. Avoid pooling motion repeats across
mass assumptions as independent episodes.

[Grip through a loose-edge transfer](../evidence/gatheredge.md)
separates initial contact from load through the lift. At
18 mm/s both variants first touch within 2 ms on M1.
Only one lifts. Pair the bus and spring in F42c. Show
both plateaus of post-transfer offset and the four late
face crossings. Report six gross passes and no acceptance
under the paired requirement. Include the failed
cross-revision controls.

[Center stacking](../evidence/stackmotor.md) is a second
check of the release score. The two powered recordings
agree within tolerance but neither matches the original
full measured history. The guided case matches completely
and fails the speed gate. Do not count repeats as extra
task coverage.

[Opposed sensor design](../evidence/opposed.md) directly
observes the twist between driven faces in an ideal
optical model. The 12-period alias and the 3.49 µm PCB
overhang show the roles of indexing and mount geometry.
Keep numerical samples distinct from general worst-case
bounds. Treat the short timing allowance, sealing
problem and extra sensing cost as unresolved.

#### Material identity and sensor placement

[Width controls](../evidence/widecloth.md) distinguish
physical geometry from refinement of both object and
contact discretization. At one opening the common
pressure spacing recovers no common tagged sites.
All eight changes from ideal spring to pin remain within
the comparison bounds. [Printed sensing](../evidence/read_pattern.md)
likewise separates ideal kinematics, sampled target and
file fidelity from measured performance. Disclose the
one-tab and obscured-channel falsifiers alongside the
nominal 1,200 dpi cases.

#### Why a full cycle matters

[Matched trajectories](../evidence/plateguard.md)
show two failure times within the same unloading motion.
All 13 distance misses occur near 69.5 s with no guide
load. Four spring overloads peak near 118.9 s on a
different object. Keep stage-level limits, timing and
paired separation of mechanism, tracking and synthetic
depth. Report the two simultaneous rejections as two
cycles with both issues. A successful plate carry cannot
certify door closure.

#### From rectangles to connected garments

F43a separates controlled pattern cuts, two-sided shells
and tensile seam behavior from the manipulator. Compare
the same material points in the presence and absence of
seams. Report top and underside transport separately,
preserve relative layer motion and score sleeves and
legs individually. Geometry is deliberately simple.
Synthetic stitched garments are distinct from measured
cloth coupons and held-out real garments.

#### Can a housing correction carry the original load?

F40e–f separates a new clearance estimate from internal
fit, bearing reactions and bracket compliance. Keep
old motion and housing as separate controls. State the
bracket thickness and measured or assumed stiffness
with each clearance result. Report the same 36 N drive
with two possible load locations and two support models.

### F35h · final area can hide a grip failure

[Matched transfers from free drops](../evidence/drumload.md)
preserve all 101 pre-approach speed readings per paired
start. Seven of eight powered cases clear the gates,
with one of two starts surviving both discretizations
and both slide-friction assumptions. Start 5 at 5 mm
has projected area >99.98% under either loss model,
yet lift displacement crosses 12 mm. The 10 mm and
5 mm settings change pressure order and timestep too.
Report them as sensitivity, keep physical friction open
and separate deformation of an anchored patch from
finger-relative tangential motion in F35i. The three
filmed repeats reproduce full metric maps and state
digests. Exclude those repeats from performance counts.

### F36x and F43a · distinguish motion and numerical checks

[Hand pair figure](../evidence/figures/widepair.svg).
A single plate-compatible contact package retains both
center folds through transport at 10 mm, but the straight
laydown misses median shape error and height even if the
previous stationary-half rule is replaced by reflection.
All loose spreads register triangle entry, confounding
the mechanical interpretation. Flat stacks alone pass.
Retain every path in F36z. The [seam comparison](../evidence/stitchcuda.md)
uses duplicate pattern hashes and prescribed extensions.
Worst CPU to GPU difference 0.000068 N/m, 0.399 and
0.826 s summed response time respectively. These short
checks do not predict whole-cloth throughput.

### F40e–m · where compliance matters

Introduce the geometric interference control before
the [finite element comparison](../evidence/elastic.md).
The taper loses 0.747 g per side but misses the working
drive limit by 8.6 µm at the local supports. Reinforcing
the inner surface costs 0.170 g and restores that motion
margin. Explain the work split and dual restraint masks.
State the maximum stress drift separately from the 30/30
passing final displacement comparisons. The effective
load at X = 155 requires opposing nodal reactions far
larger than the external force. Joint closure is unknown.

Follow with the [isolated shoe](../evidence/decay.md).
As the metric moves from generalized lengths to the
whole end, 24 short misses become 32. The long-window
repeat preserves every earlier observation. The slowest
corner takes 125.25 ms at the chosen clocks. Compare the
exact transient, steady position, free decay and the
next arm-level tasks separately. Keep assumed support
and damping visible in every figure.

### F43c · local lift on two cut panels

Cross [shape, stitching, approach height and inset](../evidence/cutlift.md)
with two powered hands on a bare table. Six target
lifts, four within the material displacement limit,
one passing local return. Two of the six are sewn.
Four are top-only pickups on loose pairs that leave
the lower piece essentially stationary. All four miss
a drive or tracking limit. Discuss the weak inference
from a hand clear of material at the end, which all
16 cases achieve. The one pass has the whole hem up
and a portion of the rest still down. Include the
separate seam and speed failures. F43d tests the
model before any change to gripper selection.

F40c,g · Use the [clearance minima](../evidence/covercheck.md) to
show why a single worst saved pose does not suffice. Split the
[pickup observation](../evidence/outbound.md) into actual basket
travel, motion relative to the basket and sensing residual. Report
the 24.47 mm spread under the original law and 0.183 mm under the
largest hypothetical rolling length. Neither is a measured plate
property. Include the original 29/48 complete passes separately
from the successful shorter prefixes.

F45a,b · Compare the real [footprints](../evidence/figures/seat_inspection.svg)
and force and moment balance. Show the [lower bounds](../evidence/seated.md)
with unilateral core contact. At X = 155 mm, 36 N requires
at least 189 N in the short joint, although the wider seat
admits compression-only balance. Treat this as geometry.
Contrast the corresponding elastic opening calculation
with pilot loads and restraint uncertainty.

F40b · Add [non-plate comparisons](../evidence/houseguard.md)
beside the plate clearance study. Include computed inertia
and the envelope explicitly. Matched 4 and 8 kHz grip
drift differs at most 0.0653 mm across 456 pairs. A separate
switch criterion fails four times in limited registration.
Separate tool drift from early and late switch travel. No
reliability statement from the correlated repeats.

## Central comparison · one machine across homes

Organize the next paper section around [whole-machine transfer](../design/household.md).
Separate task opportunity from physical execution, observation
and recovery. Publish passed and failed starts side by side.
Stratify by household, object, assistance and controller. Ask
which mechanical change improves the greatest number of unrelated
jobs per additional dollar. Preserve detailed earlier experiments
as supporting evidence and record any discrepancy with the
integrated demonstration.

## G1 · Integrated evidence

[The first integrated set](../evidence/home.md) includes 69
single-action simulations and 12 multi-action attempts. Use
the [stage chart](../evidence/figures/home.svg) for the final
15 paired tasks. Keep 11/15 distinct nominal actions separate
from the three rates or modes of observation and from a new-home
success probability. Show the four persistent misses, sensitivity
of the plate result, donor interference and the rail strike that
propagates into the later cup job. Give the 12 kitchen attempts
their own table. Include all three decision points before
interpreting the final four passes. Test transfer in a fresh
factorial set with separate unfamiliar items and layouts.

## G2 · generalization before refinement

[Common endpoint panel](../evidence/figures/homescope.svg)
with [paired changes](../evidence/homescope.csv). Use Wilson
intervals within the 100 plan indices per task and cell. Distinguish
the floor bound from the sampled upper-arm opportunities. The
best parked current geometry accepts 6,305 of 7,200, versus
5,654 for the AhaRobot reconstruction. Outboard accepts 6,614
but loses 89 prior opportunities. The next question is physical
execution under a common folded start. The first stow loses
four of eleven nominal passes in each mode to mast interference.

### G2b–f · Coupled constraints in common deployment

[Paired data and figure](../evidence/deployment.md) connect
the post collision to 7→11 nominal completions per mode, then
separate the original and outboard columns over 60 development
pairs. Report changed room outcomes and all infeasible requests.
Describe the counterweight stop missed by endpoint IK, the
aligned-box query correction and the full-width wheel check.
Separate 7/7 M and 5/7 E floor access from textile acquisition.
Keep this pilot separate from later held-out transfer estimates.

### Whole-robot routes and the cost of a shared hand

Use [G4 and G5a–b](../evidence/routes.md) for an ordered comparison
on the same 60 starts. Report the eight gains from route choice
and two additional spoons after replacing both ends. Explain the four
unexpected collisions, shelf failures and residual nominal spoon slip.
Keep repeated starts, footage and nominal regressions separate from
independent trials. Describe the unpowered test with a prespecified
non-regression requirement for the other objects.

### Acquisition and unloading

Use [G5c–f](../evidence/entry.md) to show that handle vs scoop,
heel entry depth and touchdown can dominate the end design. Include
G5d's high load despite one task pass, all original scores and the
additional 10 N exclusion. Compare staged descent to the force loop
using the last indicated unloading error and independent peaks. Count
time refinements as numerical checks. Discuss the 200 Hz peak limit,
four infeasible dish references and lack of physical validation.

### Transfer of the common robot

Present the [paired G6 data](../evidence/twin.md) by task and cell.
Separate out-of-range programs, deliberately simulated interference
and clearance-limited successes. Include unchanged score and changed
failure mode on handoff. Report the kitchen boundary hashes, full
duration and controller and time-step controls. None are independent
replicates. Distinguish nominal, reused development and unseen starts.
Discuss the free sponge model as a possible alternative explanation
for apparent wrist-control failure.

For [local refinement](../evidence/micro.md) report motion, force and
time change separately. Resolution sufficient to preserve a threshold
decision may be inadequate for drive sizing or damage estimates.
Use the same-clock edge pair and the two-layer check. Defer transfer
claims until reciprocal contact and measured textiles agree.

Include [G6f](../evidence/wipe.md) as an example of model sensitivity.
Two rates agree in all 40 decisions. Dry compliance reverses all ten
sponge misses at unchanged press. Neither a new controller nor a better
grip has been demonstrated by changing the simulated tool.

### Unfamiliar rigid work

Report 25 independent draws in each of four strata per action and
two control replays per scene. Show exact pairing, timing and unsafe
counterfactuals. Use transfer gaps against new familiar draws. Include
a task × condition heatmap and per-action uncertainty. Distinguish
unknown pose from unseen geometry with known pose. Report action
scores separately from longer sequences and autonomy.

### Onboard range and execution

Pair visibility, coordinate and motion gates on 75 development scenes.
Report unseen surfaces separately from self-occlusion. State the
left-to-right access bias, friction and shape priors, calibration
noise and counterfactual robot-hidden rays. Compare the added camera
mass in M, E and A. Review false positive grip indications before
relying on strip-based recovery. Keep a separate transfer estimate.

[G8a](../evidence/onboard.md) gave 69/75 usable left views and
75/75 center and right. [G8b–c](../evidence/sight.md) gave 73/75
within the pose limits but 54 complete actions from a known category
and one observation. Both known-geometry modes gave 63. Five additional
misses started with wrist strikes on omitted walls. Test the effect of
adding side surfaces from the same observation. State that a grip alert
may arrive after contact and misses a sliding mug. Report the 10 N
screen separately from raw execution and include motion refusals.

### Reactive acquisition under object motion

G9 compares a stale frame, one scheduled refresh and conditional
reacquisition with a single reference using the new physical pose.
Enumerate early and late motion, first-attempt misses, warned and
unwarned mistakes, unsafe first attempts, final clearance and time.
Keep the initial plan, full retreat and second attempt continuous.

### G8d · Acting on the inferred side surface

[The same image](../evidence/sides.md) gave 60/75 when the planner
used side faces. Seven gains and one regression. All 45 scenes with
no near side retained identical trajectories. Include the conservative
veto and both undetected panels. Distinguish 20 ms command latency
from the absence of readout latency in G8c and G8d. The G8e control
adds the intended 20 ms delay to hand and landing readings.

### G3d · Identity of the lifted textile

Compare the two current ends at two resolutions on one stack of
three independent dissimilar shapes. Report the change from isolated
pickup, top contact versus force on the other layers, induced motion,
arm load, mesh sensitivity and any numerical flags. The simulated
materials require the passive tests before hardware selection.

### G9 · Recovery after external motion

[Paired pulse study](../evidence/recovery.md) and [parked second view](../evidence/park_watch.md).
Separate changes in perception and sensing time from changes in
mechanics. M and E completed all nine post-load requests on the
open counter. Conditional reobservation recovered four of six
depth-guided misses, cost about 21–22 extra seconds per retry,
and failed both displaced cups. The support-margin violation preceded
closing. Observing after the drive avoided those events on the same
starts. Include planning compute overruns and static controls in the
result. Disturbances after parking or on unfamiliar surfaces could
reverse the decision.

### G8e · Sensor transport and reaction loads

In the [timing correction](../evidence/readback.md), we delayed
hand and wrist observations by four control samples. We retained the
command path, losses, prior estimates and abort rules. Acceptance
changed on 0/225 comparisons. All 24 motions using wrist regulation
ended at different states. A bowl reached 8.872 N above supported
weight in place of 3.406 N. A sliding object remained undetected
in the one-frame group. Changing read timing therefore affects the
measured load reserve even with the same task count. Detection
windows alone cannot establish a protective response.

### Prior studies · Assisted plate cycles and free textile stages

The [remaining development records](../evidence/earlier.md) extend
the assisted wet plate test to 16 kHz. Across eight starts and five
end variants, 28, 32 and 32 of 40 met the original cycle criteria at
4, 8 and 16 kHz respectively. Only eight combinations met the
additional pairwise agreement and rigid reference checks throughout.
All 96 flexible records exceeded at least one extrapolation flag.
The measurements do not establish end strength. In the guided cloth
work, both half folds completed, yet the crease intervention failed
the stationary-half gate 16/16 and only 3/8 active stacks passed.
Keep the no-contact hover and the assisted stick return outside any
claim of unaided household operation.

### G7 · Household transfer with the target state supplied

[Paired transfer study](../evidence/unseen.md) and
[figure](../evidence/figures/unseen.svg). Report 872/1,500 M and
869/1,500 E on the frozen 15-action suite. The E interval is 55.4–60.4%
under the descriptive Wilson calculation. In familiar, changed item,
changed room and joint shifts E completed 345, 336, 94 and 94 out of
375. With both shifts the difference from familiar is −66.9 percentage
points. The strata have separate draws. The test weights chosen task
families equally and does not estimate prevalence.

The 73 missing paths and 462 negative predicted gaps all occur in the
two room shifts. Of the remaining 965 E motions, 869 completed the
action and load gates. Include failures when comparing designs. With a
4 mm screen the count drops to 784 of the original 1,500. Overhead units
appeared first on 261 of 468 changed-room motions with sustained
collision. All 22 E collision events missed by the clearance threshold
had a saturated 4 mm estimate. Nineteen were handoffs. The route screen
omits robot-to-robot checks. An exploratory exclusion of even brief
disallowed contact removes two credited cupboard actions.

The net three-request M advantage masks five excess-load losses in E
on two bowls and three plates, and two gains on the palm brush. Retain
the 200 Hz sampling limitation. Revisit the envelope and collision
checks before attributing the main losses to sensing or to the
actuators. The public set is now available for reproducible comparison.
Use fresh scenes for further tests of transfer.

### G3b–d · Single-item pickup and layer identity

[Results](../evidence/coupled.md), [comparison](../evidence/figures/coupled.svg)
and [eight paired changes](../evidence/coupled_pairs.csv). The mobile
robot reacted to simulated fabric forces. Four corrected coarse native
single-item controls failed. The model with fine shell contact passed
9/10 single-sheet variants. The coupled system changes integrator,
contact law and rigid engine in addition to mesh. Within the shell
model seven of eight mesh and clock comparisons met pickup agreement,
including two pairs of failures. Only four met both force thresholds.
A 0.965 mm change in tracked patch motion reversed the R2 towel
decision. The sampled peak changed by 14.2%.

Both ends failed to separate the top sheet on the registered
three-body pile at both local pitches. Both corrected 25 mm native
pile runs also failed after completing the full 71,720 rigid steps.
The opposing pads met with
sampled top loads below 0.05 N. The trajectory assumes a nominal
level before settling. The height margin is small relative to
the initial layer separations. This is a contact-finding hypothesis
for future measurement. Empty air between the pads during an upward
move or an untouched lower sheet cannot establish singulation.
No household reliability estimate or physical force rating follows.

### Checkpoint 01 · Interpretation at the pause

The clearest transfer loss concerns access in changed rooms. It
persists with exact article and fixture state. The tests do not
isolate base approach, the arm package or their interaction. Vision
and time-of-observation experiments expose additional losses on
reused development scenes. They do not supply an autonomous score
on the held-out rooms. Clothing trials show model-dependent acquisition
and unsuccessful separation even on a deliberately flat overlap.
The design is provisional, the camera scenario exceeds the target
and no powered hardware has been tested. Link [the frozen inventory](../evidence/checkpoint_01.json),
[protocol and uncertainty](../BENCHMARKS.md) and [alternative hypotheses](../OPEN_QUESTIONS.md).
Keep unpublished manuscript text and original recordings local.

## Phase 2 · 16 December 2026 UTC

Separate the inherited planner contribution from implementation and
hardware effects. The [paired comparison](../CROSS_BRANCH_COMPARISON.md)
conditions on the original request identities. Falsify a single-source
replication if any room, score, timing definition or controller default
differs and explain it at case level. Report regressions as well as
successes, planning tails and refused motion. Distinguish correct refusal
after removal from delivery. Show [cloth stiffness and
drape](../cxcloth/README.md) on separate axes. A numerical gain cannot
establish physical transfer. New evaluation scenes stay sealed until
the designs, metrics and analysis have been frozen.
