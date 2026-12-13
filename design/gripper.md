# How to start a fold on an ordinary surface

Use the existing parallel jaw slides as a comparison rig. Retain
the 120 mm opening and flat tool faces. Every laundry test below
starts with both fingers above the cloth on an uninterrupted plane.
The articles are loose. The nominal dimensions and thickness are
known in these reference tests. Nothing is inserted underneath,
tied to a jaw, pinned, elevated at a corner or attached to a table.
The [slots](../evidence/slots.md) and [folding leaves](../evidence/thirds.md)
remain separate assisted configurations.

## What the hand has to do

1. Drag material into compression faster than the lower interface
   can carry it away. For a first estimate, under the same local
   normal force P the traction left for wrinkling can be as little as
   (μtip − μsupport) P. With P = 1.8 N and friction 0.85 versus
   0.35 that is 0.90 N per side. With support friction 0.60 and tip
   friction 0.78 it is 0.32 N. This ignores pressure redistribution,
   bending, adhesion, thread direction, folds and differential motion.
   A second cloth layer can move along with the first.
2. Admit the wrinkle into the jaws. With a 36 mm opening, each
   jaw can feed only 17.6 mm before the nominal 0.8 mm target.
   Pinching a displaced patch is a failure if the intended edge
   is left behind. Test on an unmodified interior and 1 mm inside
   the free end. Test unaligned and crumpled starts separately.
3. Support the load and keep the intended patch during transport.
   Under symmetric hang, coefficient 0.78, a 0.30 kg towel needs
   at least 0.94 N normal per jaw shared among four faces for pure
   gravity. With only one pair carrying it the minimum doubles.
   This ideal lower bound ignores peel, transient drag and moments.
   Compare actuator effort, interface load and slip separately.
4. Deposit without dragging the other half away. Opening alone
   can leave a fold wrapped around the toe. Check remaining force,
   opening, tip clearance and geometry after withdrawal. A wide
   release sweep can undo registration. Follow both hems.
5. Leave force, aperture, contact area and cleanability available
   for [floor tools](floor.md), [dishes](appliance.md) and the
   countertop pad. Separate washable food-contact skins from the
   floor set. Changing skins or fixtures is a manual intervention
   until the change has been demonstrated and costed.

## Candidate hardware

| Geometry in F22 | What changes | Likely cost of the change |
|---|---|---|
| Rigid flat | Existing 104 × 58 mm pad, 16 mm thick | Square lower corner can snag or create high local pressure |
| Compliant flat | Same shape, 950 instead of 6,500 N/m vertical guide | More motion under tool loads, needs a travel stop and a way to support lateral load |
| Narrow pinch | 44 × 24 mm high-friction face, 10 mm thick | Smaller moment arm for tool retention |
| Taper | Inclined 18 × 2.5 mm strip, 44 mm wide | Thin edge magnifies contact and numerical errors |
| Locked roller | Fixed 18 mm round section, 44 mm wide | Can press material against the table while closing |
| Powered roller | Same cylinder, finite axle torque and inertia | Bearings, guards, sealing, drive and cables at the wrist |
| Mixed pair | One taper plus powered cylinder or narrow pinch | Different reactions, offsets and access on each side |
| Fixed round nose, F25 | Retains 50 mm of straight engagement, R8 leading end | Removes 8 mm of flat contact at the end |

The guide compliance represents a moving shoe. The skin itself
has distributed normal and tangential compliance in the shell.
This is neither a resolved elastomer model nor a measured material.
The locked and driven rollers isolate motor action. The new fixed
nose isolates geometry on the original width. The narrower pad
also changes friction and length. Comparing it to the broad pad
does not isolate width. The cylinders and mixed pairs are probes,
not yet compatible replacements on the other tasks.

[Wiping deformation](https://www.mdpi.com/2218-6581/5/2/10) motivates
testing friction and bending together. The [variable-friction
thumb](https://www.iri.upc.edu/files/scidoc/2360-A-Versatile-Gripper-for-Cloth-Manipulation.pdf)
suggests a way to separate gathering from release. [RollUP](https://d197for5662m48.cloudfront.net/documents/publicationstatus/258096/preprint_pdf/b36f6b09132f9460c73f2b7d5fa62c84.pdf)
fits 0.775 for cotton poplin on its roller with suction. We use
0.78 only as a sensitivity value. No suction in F22 or F25.
[Weng, chapter 5](https://www.ri.cmu.edu/app/uploads/2023/09/tweng_phd_ri_2023.pdf)
addresses layer selection with tactile feedback. First determine
whether a reference motion separates a known layer at all.

## Decision and cheapest discriminating test

[Eight-way comparison](../evidence/grip.md). Keep the broad face
and compare a passive nose before committing to a motor. Locked
and driven cylinders have no consensus at the free edge between
solvers or between CPU and GPU. F22 uses 109 g per carriage.
The rigid robot also has 40 g reflected slide inertia and a link
between jaws. Include these before selecting a final guide. Drive
sizing, cost and washable cover design depend on that result.

Use two 240 × 180 mm offcuts from the same source and an ordinary
unmodified counter. Weigh and measure compressed thickness. Measure
sliding thresholds on that counter and against the other piece.
With an existing clamp and two printed inserts, compare one
104 mm straight face to the same face on a compliant guide and
then an R8 nose. A rigid yoke over the clamp and a scale below
the free table sample can set the total preload. Check left and
right loads separately on the empty test setup. Keep the article
flat and unstretched, hands clear of closure. A ruler at the side
and an overhead phone can resolve the two moving perimeters. Use
existing fabric features to track the patch, with no raised tabs.
A straight guide at 950 N/m would deflect about 1.90 mm under 1.8 N.
Verify actual load versus stroke before and after the test.

Close from 36 mm, raise 68 mm, hold 0.30 s and open without
repositioning the cloth. Record the displacement of both layers,
misses, release and tip force. Repeat the flush edge and interior
five times per insert as a cheap disproof, with a single-sheet
control. A repeated failure to lift exactly one sheet by 40 mm,
>12 mm patch motion, ≥8 mm lower rise, ≥10 mm lower translation,
snag, damage or inability to release blocks the design. Stop at
the first sign of damage, a jam, unsafe loading or a loose mount.
Use a manual clamp and scrap first. These are screening trials,
not a motor build or a claim about whole towels.

## Release under gravity

The [guided comparison](../evidence/free.md) exposes a second
requirement. Both surfaces must shed the material at low tension.
Roller radius, exposed circumference and roughness that favor
pickup can defeat withdrawal. At 32 mm inset a powered roller
left a loop around a finger even after the jaw opened. In the
manual setup measure residual wrap while withdrawing an open
clamp. Record the lowest opening that clears, hem shift during
release and whether either finger drags the lower face. Repeat
with a passive rounded nose. If release is still unreliable,
test a sprung stripper around each tip with the same gap and pad.
Avoid exposed hooks, adhesives and treatments on the fabric.

## Keep the full working width for dish loads

[Eight representations and widths](../evidence/patch.md)
separate two questions. For a tube the shape representation can
change the loaded support length from 104 to 0 mm. With two
loaded points even a 20 mm strip carried the three known-state
stick cycles. For a plate, reducing width from 104 to 72 mm lost
all six sink cycles. At 44 and 20 mm both dishwasher routes also
failed. Keep continuous 104 mm bearing area behind a modified
lower edge. Preserve well-separated contacts on the tube and
sufficient overlap on a disc. The actual normal distribution
under compressed pads remains unknown.

A second candidate puts both linked slides of the upper hand
on a spring-centered transverse guide. It can seat the opposing
pad without pushing the entire stick. The moving block is allocated
120 g of the existing palm. It needs ±3 mm stroke and two guarded
stops. The pilot uses 680 N/m centering and passive 8 N s/m damping.
It may compromise dish and textile placement. Compare a rigid
palm with exactly the same shape and probe before committing to
a guide. Do not count nominal guide mass as a completed design.

## A passive centering test on the upper wrist

[Matched probes and transfers](../evidence/centering.md) show that
more waiting alone can leave the far jaw unloaded. Retain the
680 N/m candidate for the next complete regression. At 1.07 N the
fixed jaw pair seated in 12 of 24 difficult probes. The two sliding
pairs each seated in all 24. Peak early travel was 1.389 mm on the
stiffer spring and 1.167 mm on the softer spring against a 1.8 mm
limit. The softer arrangement ran against a stop during the probe.
The stiffer one still reached a stop on 19 of 24 loaded cycles.

Before increasing preload, measure both pad forces and the common
transverse displacement against a spring button on an inert tube.
Check breakaway, drift and straight travel with opposing springs
installed. Repeat with both orientations of gravity. The 41066
recording on a simulated 680 N/m guide reached a 12.71 N stop
load at 12.23 s. This is a calculated constraint reaction and
depends on the time step and stop model. Treat ±3 mm travel and
the allowable force in the stop as independent requirements.
The guide still needs a cleanable mechanical package. Confirm
whether the extra degree of freedom compromises garment pickup.

### Space behind the grip

The first credible grip trials require a second test with the
mechanism that carries it. [F28](../evidence/bridge.md) measures
working-housing clearance separately because adjacent links
can be excluded by the contact solver. Use the fixed and moving
body volumes even for an inactive arm. Check the spindle,
actuator and transmission envelopes, the shaft swept by the
other hand and both mounting faces. An external clearance gate
cannot certify a bearing or its mating gears.

The gravity load of the 338 g moving group exceeds the 680 N/m
spring force at 3 mm when the opening axis is vertical. Test
secondary springs outside a central free zone. Read both stop
force and time spent at full travel, and compare time steps
before turning a transient into a design load.

### A quiet center and a stiffer outer stroke

[Candidate F28d](../evidence/float.md) adds a compression spring
in each direction on the moving hand. Keep a 2.0 mm gap from
center to each stop spring. At displacement d in mm the target
elastic force magnitude in N is 0.68 |d| + 24 max(|d| − 2, 0).
Only one helper acts at a time. This needs a bench check of
preload and contact timing. At full nominal travel the combined
elastic target is 26.04 N. The maximum simulated transient was
16.50 N on the quarter-step repeat, with about 0.39 mm left.
A 0.15 mm error in engagement alone changes force by 3.6 N at
a fixed compressed position. Do not print the spring or order
a motor based on the unconstrained volume estimate. Measure
the displacement and both pad forces with the stroke vertical,
then horizontal, then vertical in the other direction.

An entirely 44 mm wide face lost dish coverage. A wide shoulder
behind a narrow end avoids some of that loss. Monitor whether
the rim actually bears on the straight section. Do not infer
wet retention from grip force alone.

### Physical packaging and speed

The [R1.3 comparison](../evidence/package.md) ranks the 10 mm
narrow end ahead of 14 mm on the initial rim test. The overload
audit rejects moving directly to production. Check the complete
palm including the rear guide against the plate, measure trigger
compression and jaw speed at contact, and replace the 40 g
reflected inertia assumption. A cylinder or tapered nose may
need separate support behind it. Keep the tool face available
when evaluating ordinary cloth acquisition.

### Grip forces below motor breakaway

[Measured apparent inertia](pendulum.md) and dry torque change
the choice of transmission. Model one shaft with paired slides
and a progressive spring after the gear train. Use a 14 mm
projection and full face in matched rigid and deformable trials
after the 10 mm projection contacted a plate behind the working
surface. Keep plate wear, backlash, soft contact and slip under
reversal open. A fixture-free hand must handle thin folds without
sacrificing its backing surface for wet rims.

### One compliant drive for the whole hand

[Hub sizing and measurements](transmission.md) ·
[190 development results](../evidence/series.md). Retain the
two-stage lead spring and fixed backing. Adding 40 or 80 N/mm
seat compliance did not resolve wet slider speed at the same
step. Test 15 mm/s closing and 21 mm/s opening before relying on
a fitted release. Motion on a light cloth rig remains evidence
about the fingertip geometry only until the common shaft and
timing are tested. Preserve an ordinary, unmodified tabletop
in that comparison.

### The retreat cannot rescue a missed edge

In the [bare fold refinement](../evidence/placement.md), a
backward release corrected overtravel on the wide R8 geometry.
Pickup still failed when the pressure pitch changed. A locked
18 mm cylinder lost its margin against the 12 mm drift gate.
Both guides omit the measured reflected inertia. Keep pressure
sampling and the loaded shaft as independent comparisons. Before
a design can advance it must also pick up on an unmodified plane
under offset, friction and cloth variation. Avoid treating a
1 mm approach offset as a usable manufacturing tolerance.

### Spreading after a loose drop

[Grip and refinement](../evidence/spread.md) favor keeping the
passive 18 mm cylinder and the shorter 44 mm R8 as comparisons.
The powered roller stopped at 5.33 s twice. The full R8 put the
cloth almost flat in both orientations but exceeded the allowed
pickup motion by over a factor of two. Width matters at the
folded ridge. Keep a broad back for plates, shorten the first
contact region and measure whether one compact design preserves
both tasks. Before choosing the depth, separate the starting
state, contact resolution and shaft dynamics. None of these
variants has demonstrated reliable spreading.

### Reusing the contact drive on cleaning tools

The [loaded regression](../evidence/loaded.md) keeps the rail
and heel, calibrated counter and assisted kitchen setups. On
the fixed 151 mm stem configuration the two faces each pass
114/120. The shoulder recovers four sink motions and loses
four unloads. In 20 of 24 matched rack transfers the stepped
face reduces the guide clearance bound. Its narrower end
cannot be recommended on slider speed alone. Measure 155
and 159 mm wrist-to-grasp options before freezing the wrist.
These contact surfaces still require food and floor isolation.

### Deterministic contact accumulation

[F35a](../evidence/repeat.md) recovers identical sampled paths
on the RTX 4070 Laptop for the four previous spread starts with
64-bit fixed-point force sums. Preserve this baseline for
mechanical changes. The locked cylinder on start 4 stays at
8.56 mm patch motion but a triangle enters the eroded finger
volume. On start 10 a contact candidate search may also be
stale. Do not certify the bite from area or pressure samples.
Inspect the time of the first entering face relative to the
first sampled indentation limit and neighbor update.

### Provisional reach of 155 mm

The [gap study](../evidence/stem.md) extends the 24 mm stem
to 28 mm while preserving 8 mm pad overlap. Add 7.33 g
per slide and 0.0241 N m of horizontal static pitch moment
per hand before payload. The rear guide and racks stay put.
Check this new mass in the cloth carriage before ranking
the hands. All 12 pilot motions at this reach cleared their
gates. The stepped face showed up to 6.37 mm slip. Keep
both variants until unassisted pinching is understood.
The 32 mm stem remains an option if slip persists. In
the full-width variant it also reduced the worst gap bound
from 6.63 to 4.22 mm compared with the 28 mm stem.

### Hold on a single ridge

The [first loaded comparison](../evidence/bite.md) makes
a 22 mm opening with a 44 mm forward strip worth testing.
At the single-layer center the two simulated motor models
both keep grip-point drift below 0.14 mm versus 8.56–8.60 mm
at 36 mm. The narrower start reduces measured mean force
to about 2.7 N. Retain 36 mm as a control. A 1 mm inset along
the picking direction misses every motorized edge. Try both
fingers on the material at measurable insets before revising
the drive. Add an individual axial pad speed diagnostic to
the opening and rotor checks. Do not approach an edge by
presupposing overhang. Require actual layer separation and
margin after retreat.

### Keep the stepped 155 mm candidate in the next comparisons

[The wider matrix](../evidence/reach.md) leaves 12/12
stepped unloads, 11/12 full width. The worst stepped
unload slip was 6.37 mm versus 1.19 mm full width.
The wear surface and slope of real rims remain unknown.
A stronger hand could increase the peak rebound. Retest
spring and pad dynamics before adding squeeze. The new
working candidate uses the same stem mass in the cloth
calculation, with 14 mm of cutback and a 44 mm leading
strip. The 104 mm heel remains essential for tool support.
Retain both nose geometries and the 159 mm control.

### F38a · wrist implications

Keep the 155 mm stepped end provisional. All 36 selected
floor runs reproduced the old task measurements. Twenty-four
mop returns demanded excess torque on the upper hand. The
vacuum exceeded the per-motor pulse screen with unequal load
sharing. Check the [wrist](../evidence/wrist.md) under actual
gear inertia before crediting grip or tool compatibility.
Changing only the cloth contact strip cannot fix these loads.

### Load and material sensitivity · F36d and F37h

Keep the 44 mm nose and rigid backing as working candidates.
A [changing material patch](../evidence/mesh.md) can move the
estimated drift by almost 10 mm even when the instantaneous
force remains concentrated on the initial contact material.
Track the same rest locations on both sides before altering
the toe. Test distance to a free hem at equal slide mass.
Never credit the two-piece runs as an unseen laundry pile.

The [plate release comparison](../evidence/withdraw.md)
rules out treating the speed of the shaft as the speed of
an independently suspended pad. The moving shoe failed five
times on speed even with a compliant drive. Keep flexibility
in the surface and shaft coupling for now. A simulated
increase in damping to 64 N s/m reduced the largest return
impulse 30% at 4 kHz. Measure spring force, hand opening and
the supported unbreakable disc together. The predicted peak
is too dependent on integration rate to select a damper.

### F38b–c · retain clearance through a gear change

Use [44/36, 44/20 and 44/34](../evidence/plant.md) for
the next resistance checks, in yaw, pitch, roll order.
The stick vacuum turn has only 0.0193 N m of yaw allowance
on one lower hand. A heavier tip or changing hand placement
requires another drive test on the same starts. Preserve
the 155 mm layout and compare a full-width face with the
stepped version. Do not spend that reserve on a separate
roller drive without checking the arm and wrist loads.

### F37i · save 4 mm of reach

Keep the [155 mm hand](../evidence/rim.md) and aim 28 mm
above the rigid rim. The goal change gained at least 3.206 mm
of guide clearance on every start. Check centering on the
worst drift increase, case 114, and keep a representative
220 mm plate for the narrowest unload, case 153. Treat the
minimum 5.389 mm gap as sampled clearance under the original
drive only. Test varied curved dishes and height estimates.

### F26a–b · cloth used for screening

[Marker transfer](../evidence/cotton.md) improved all three
common A3 hanger RMS errors relative to the VBD fits, yet
all three miss at least one absolute or relative gate.
Fast A2 shaking remains above 42 mm RMS in both setups.
The 33 × 49 early stops and the failure of every localized
40 mm bias pull to reach the measurement band rule out using
these runs to size a grip by millimetres. Check starting
strain between measured points. Preserve the ordinary-table
runs on their original material for matched comparisons.

### F36e · aperture depends on the position

The [inset study](../evidence/inset.md) gives no site with
passing neighbors on either side for both layer counts
and both motor descriptions at a single aperture. Increasing
slide mass to 116.333 g preserved all 16 edge and center
statuses. A 22 mm opening retained both layer counts at 21 mm
from the free edge and failed every geometry check at 31 mm.
A 36 mm opening did the reverse, with two drift and two
geometry failures at 21 mm. Do not prescribe a precise table
position. Test locations 5 mm apart around plausible insets
and independently measure the material between pressure
samples. Keep the 155 mm hand for now.

### Axial ends and a check on the plate task

The staged hand retained the two assisted discs for the
[earlier approach](../evidence/valve.md) with both the full
face and the narrow stepped variant. The 44 mm contact strip
leaves an abrupt end in the direction of spread. In F35c
retain the same overall nose and roller envelopes, then
restore straight contact length by increasing width where
there is room. Check against the original flat caps. Films
use inscribed facets and dynamics use the ball sweep.
F36h separately corrects the region tested near the inside
step. Prior [placement](../evidence/inset.md) counts remain
as measured with the old check.

### F35b · measuring the cap

In [16 trials](../evidence/intrusion.md) the 44 mm R8 and
the two locked drums first entered near an axial end. All
seven traced first incursions in completed simulations were
independently confirmed. The pressure grid alone can miss
an entire event. Preserve the eroded solid and actual loaded
sample tests on every new shape. Use the straight engagement
length, lifting drift and pressure as separate criteria.
The fine drum on drop one passed the grip gates but its
input was moving at 2 s. Keep a fixed free-settling extension
as a separate comparison before attributing its advantage
to a drum. Qualify the staged drive separately.

The 5 mm drop-five drum result is a warning for scoring.
It had 99.98% coverage and zero final force, while pickup
motion reached 12.804 mm and failed. The monitored 90th
percentile follows nearby material in the hand frame during
lift. Compare against actual force-bearing patches before
interpreting that displacement as interface slip.

### F38e · hold under a sampled wrist

Both finger shapes pass all 168 prepared tool and scrub
starts. Only the stepped M6 exceeds the 10 mm plate limit
in [48 assisted cycles](../evidence/transfer.md). Keep both
shapes in the comparison. Pair the worst 220 mm transfer
with its known-center and control cases before selecting
the tip. Do not count placement alone as retention.

### 2026-12-13 · grip material and force regulation

Use [material coordinates](../evidence/sites.md) to
separate the motion of a wrinkle from migration at a
loaded site. Only two sites per pad are shared across the
coarse contact grids on case 40. A small weighted path
can coincide with changes in which material carries load.
Keep the visual patch metric and all current thresholds.
Measure external cloth markings on a separate validation
piece along with load distribution. Ordinary grasps must
work without a marking or setup aid.

The [spring comparison](../evidence/knee.md) moves secondary
engagement from 1.65 to 3.60 N. Both force requests passed
on both read slots and motor models over ±50 µm offsets
with the 100 µm scale in the selected variant. Carry that
mechanism, the same timing and its inverse calibration to
fabric, dishes and tools. Keep the staged control and
avoid specifying a finer scale before the cheaper option
is tested under asymmetric load and real backlash.

### F39 · measure the cartridge separately

At a 1.07 N probe the [bounded static calibration](../evidence/hub.md)
allows only 25.78 µm additional error at a 10 mm pitch radius.
Treat relative motion as a measurement requirement. A finer
code alone does not establish that accuracy. Retain the
current hand as a control and validate the relative spring
angle and tracking on a restrained assembly first.

The [continuous spread comparison](../video/contact.md)
shows different limits at the contact grid settings. Keep
the physical tip decision open through the signed penetration
and settled-start checks.

### F39c–e · allow for tooth clearance

Use the long 9 mm guide and the 0.10 mm rack coupon in
the unpowered fit model. See the [drive calculations](transmission.md)
and [results](../evidence/gear.md). Confirm the front
bracket, water cover and full tool clearance. Keep the
old control model as the reference pending dynamic tests
with the measured mesh and pad travel.

### F35d and F35f · the last contact near the hem

Keep the 10 m/s guard on a loose spread. The [local work
calculation](../evidence/edge.md) finds a large positive
contribution from contact over 5 ms followed by fast
conversion from the material. Resolve what the loaded
interpolated region does before declaring a real snap.
A vertex without direct contact can feel a force from
the adjacent loaded midpoint.

### F38h–i · width at the wet rim

The [three-bus trials](../evidence/serial.md) leave
one known-state plate load outside 10 mm at the finer
step. The [unload observer](../evidence/creep.md) finds
10.31 mm signed vertical contact travel on a different
failed grip with the earlier bus model. All fifteen full
M6 comparisons under these unload variations have less
than 1.38 mm drift. Contact span drops with slip on the
14 mm projection. Avoid simply shifting the wrist, which
reduces clearance. Compare width in the loaded region,
accounting for available tray depth and the ordinary
surface requirement. Keep the narrow leading portion as
a control. Retain 28 mm for comparison. Test both delays
independently before assigning cause.

### F39f · physical envelope

The [first opposed-slide CAD](../hardware/cad/README.md)
retains the two 155 mm ends and the 108 mm aperture. The
recessed case fits three modeled poses. A narrow lateral
follower gap and added weight remain open. The [new cost
estimate](../hardware/hand-cost.md) exceeds target even with
low-cost guides. Keep tool, fabric and wet-load trials coupled
to both candidate pads. Test the wider package around racks
and tables before assigning any motion result to these parts.

During [F35g](../evidence/region.md) all three local extrema
are on the round surface at tip 3 on both grids. A single
sample's center remains outside the hand as the effective
contact thickness compresses by more than a millimetre.
Measure the loading and unloading curve of the actual tip
with fabric at the edge before transferring those forces.

### F36h, j, l and m · what the contact actually sees

[Stepped tip](../evidence/shoulder.md) crossings are
confirmed at both the ends of the strip and the sides
of the heel. The changed pressure order loses one patch
altogether. F36n separates spatial and time refinement.
Keep both ends under scrutiny. Do not credit the ten
fine successes as proof of acquisition or separation.

The [seated load comparison](../evidence/seat.md) clears
Middle at all 48 CUDA starts, while the original misses
2.3 N regulation at all 18 settings on the GPU. Early
passes the 48 CPU controls. The [physical error band](../evidence/cell.md)
still excludes intermediate force control and the stop
cannot prevent overload. Preserve the original spring in
comparisons. Compare direct load measurement at the pads
with the indirect path through motor travel.

### F38j–m · reserve travel at handoff

Changing the drive spring to fix weak closure can delay
release. In [the traced E 199 return](../evidence/trigger.md),
at 24 mm/s the two springs give almost identical travel
at the shaft. Less stored flex in Early leaves 0.872 mm
of opening per rack by the guard, up from 0.684 mm with
Middle. This removes 0.294 mm of simulated button travel.
Retest Early across both motors, pads and the full task
set before considering any part change. Keep the earlier
2.70 mm limit and the measurement problem visible.

[Wet drift](../evidence/clock.md) can exceed 10 mm even
at the immediate command and the same spring. Do not tune
communication timing to pass contact tests. Increase the
broad support behind the narrow tip. Retain the full pad
and both diameters as mechanical clearance controls.

### F36f · failures between successful placements

[27 of 40 additional CUDA placements](../evidence/band.md)
pass on an unbroken surface. A hand which feels material
on both sides before lift can still lose the pinch. Four
starts have a ridge below 6 mm and no patch left to track.
Alternating low and high displacement on the 10 mm grid
calls for a change in the mesh at fixed physical locations.
Use the phase and pitch controls before changing the hand
based on those positions. Keep the unrestricted table.

The [measured motion comparison](../evidence/startup.md)
shows that the reconstructed shape can concentrate strain.
A finger moving over a single node and a point constraint
at a marker both require load-resolution checks. Keep
contact, patch displacement and mass gates separate.

### F38n and q · keep the lower hand loaded

[The assisted returns](../evidence/release_grid.md) clear the
ordinary limits but leave insufficient room for switch variation.
Rate alone does not resolve the release. At 26 mm/s on 41095
the two M1 pad shapes both cross 1.50 mm at 8 kHz after
clearing it at 4 kHz. Do not increase drive speed again on
this evidence. During the final stationary dwell, keep one
hand fully loaded and ease just the second spring. Verify
surface loads and continued activation until release.
A measured switch curve, mounting clearance and return delay
on the household vacuum are prerequisites to transfer.

### F36i · keep a powered center grasp in the comparison

[Thirty CUDA starts](../evidence/twohands.md) leave the
stepped 155 mm hand as a center-grasp candidate on one
material. It stacks two separate flat articles from the
middle on both tested motors, at both 22 and 36 mm.
The leading-edge alternative works only at 36 mm with
little room to the 15 mm center gate. The same powered
drive cannot retain the flat edge for a half fold or
finish either loose spread. At 1.60 s the 36 mm opening
has closed to about 13.3 mm compared with 3.45 mm under
the direct guide. Keep the constrained approach, investigate
when the wrinkle enters the grip and test the center as
a way of starting an inverted V on a flat household
surface. Preserve the old edge motion, actual cloth ordering
and stationary-half requirements in the record.

[Frame-zero loads](../evidence/marker_load.md) on a separate
hanging sample are sensitive to point constraints. No
mechanical limit follows from a single uncalibrated cloth
model. Keep both motion and physical material checks open.

### F36l · separate retention and rearrangement

[Middle on the longer slides](../evidence/midcloth.md)
acquires 14/14 starts on one motor. Neither the prior nor
the longer arrangement agrees across contact refinement.
A 10.24 mm drift on the stepped two-layer sample concerns
nearby vertices. Initially loaded points move only 0.15 mm
on the left pad in that run. Changing quadrature brings
the drift under 0.5 mm but replaces all initially loaded
left sites on the 5 mm comparison lattice. Test contact
sampling and mesh phase as separate causes. Do not discard
the old 12 mm threshold or use an apparent two-layer
success as evidence of a controlled grasp on a garment.

An unloaded slide can tip even at nominal dimensions.
[Two longer followers](../evidence/follower.md) share
one block size. Measure both with the passive coupon,
including motion in both directions, before relying on
the spring model for a low-force cloth pinch.

[One spring across the rigid motions](../evidence/early.md)
passes 191/192 on the non-stick assisted set. The full-width
contact controls the plate better. The narrow tip sits above
the nominal wet contact band. Keep the center narrow for
cloth testing and assess the outboard bearing surface under
both time steps. Peak grip load leaves just 0.071 N to
the spring limit on unload. The [seat study](../evidence/seats.md)
rules out a claim of force accuracy between the four test
loads even with a measured fit.

### F36u / F38p · changes in contact area

The [pressure reference](../evidence/flatrule.md) gives a
transverse band just 2.855 mm wide at 1.07 N on a 104 mm
nose. It can miss a 5 mm lattice entirely. Even samples
2.5 mm apart leave up to 40.9% vertical error in the matrix.
Use order 12 on 10 mm triangles and order six on 5 mm
triangles to check a common 0.833 mm spacing. Preserve
the original slip and release gates, with separate
reporting of initially loaded material.

[Shortening the narrow part](../evidence/heelspan.md)
to 10 mm clears 16/16 operating tests. Only six of the
eight matched pairs meet the clock agreement test.
The 44 mm nose itself carried zero impulse on all
48 stepped transfers here. Check a width beyond the
plate tangent. Identical dimensions now reach the
cloth contact, signed distance, crossing monitor and
video model. No revised-width acquisition result yet.

### F38r · release a supported tool

Keep the 36 N lower request and the 31.5 N ceiling. During
the final stationary pause, ramp only upper demand down to
24 N. Eight [paired traces](../evidence/parkload.md) give
25.99–26.50 N of actual spring force immediately before the
scheduled opening. The earlier command kept over 32 N.
All 192 broader simulations retain at least 23.95 N on each
upper contact to rounding. Check dimensions, trigger force
and travel before accepting the command. Do not reduce grip
while moving on the strength of a supported release.

### F39o–p · install the nonlinear cartridge in a moving jaw

The [native moving stop](../evidence/pinbench.md) reaches
and releases at every request. Only 180/192 paired pin
conditions pass both controller laws. A nominal circular
inverse moves four soft M6 cases below the force band,
even while recovering five high M1 readings. At the hard
end one count of slide position changes the decision
between clocks. The stored counts cannot certify grip
or serve as proof of overload protection.

[Sorting both coils](../evidence/pinbins.md) to ±5% gives
320/320 under signed rate and seat errors alone. With
±0.05 mm radial changes and 15/25 µm take-up changes
25 of 320 miss. Both encoders and both command laws
miss the target on the hard end. Investigate matching
the fitted clearance to engagement error before adding
complexity to the controller. Keep the same timing, mass,
stops and unsupported tool tests. The massless shoe and
memoryless sliding law still need a physical reversal
check and independent evaluation of the hard stop.

### F35c · round transverse ends under actual material contact

The [swept R8 and locked R9 surfaces](../evidence/filletload.md)
have no detected mid-surface crossings in the 18 completed
spread trajectories. Enlarging a rounded drum from 44 mm
to 62 mm restores the 44 mm straight land. This passes
coarse and fine on drop 5, yet pressure order four gives
24.17 mm drift against a 12 mm limit. All 18 end at zero
force, including lost cloth. Keep these as controls. A
smooth shape alone cannot establish retention through a fold.
Use the measured pressure sampling discrepancy in F36u
and the stability check in F35e before selecting hardware.

### F39q · fit the seat to the pin

Give the earlier pin a longer empty approach and the later pin
a shorter one. The [signed check](../evidence/pinmatch.md)
reduces 45 misses to zero on 576 pairs. This uses a radial
seat clearance of 0 or 45 µm on each assembly. Direct pin
contact and onset of spring load are separate positions.
Keeping the original 100 µm slide scale and Early command
leaves 0.091 N least room. Each of four scale and inverse
combinations passes all 144 tested movements at this fit.
Check a finite seat allowance and independent coil errors
before seeking a tolerance quote. Retain a separate physical
check for breakaway friction and impact.

### Widen the plate contact and check both seat errors

At 28 mm offset the 44 mm end stops short of the nominal
tangent. Preserve the 14 mm projection for cloth and extend
the end by 10 mm on both sides. [F38s](../evidence/nosearea.md)
recovers all eight wet plate checks while retaining 8.934 mm
minimum guide clearance. Use the smaller of the two passing
widths to reduce the area that can catch an unwanted layer.
The latter advantage is a hypothesis. Test it on fabric.
The illustrative 65 g budget leaves 47.52 g for a PETG core
after covering and attachment. Check its center and inertia
and repeat the worst spring loading.

[F39t](../evidence/pinwindow.md) tolerates independent signed
changes on both pins at one centered stop after fit selection.
The 35–45 and 0–10 µm seat intervals assume measurement
and adjustment after assembly. Include play, actual breakaway
and wear before using this result to specify a build.

### Two narrow margins

[Holding the parked handle](../evidence/switches.md)
requires both hands through a timed release. The known
reference has already reversed the spring by 152.5 ms.
With execution error the first reversal is at 182.5 ms
on that same corner. Keep the final supported hold and
repeat the worst A button with the shared end. Retain
the earlier 44 mm tip as a reference. No recommendation
to alter the household tool or attach a biased label.

[The shifted stop](../evidence/pinphase.md) also depends
on phase. The later read fails #393 despite the same
40 recorded codes. Test passive rate pairing before
increasing resolution. Bench sensing must resolve actual
force over the whole stroke, especially at reversal.

### Keep a locked cylinder comparison

After 3 s passive settling on [loose cloth](../evidence/spreadwait.md),
the same 44 mm fixed cylinders work across two grids on
one drop. Repeat both drops on M1 at equal opening before
deciding whether a compliant insert can preserve this
advantage on an ordinary table. Direct slides, friction
1.10 and 950 N/m support differ from the 64 mm plate
candidate. The large pressure change requires a physical
contact trace. A failed lift can still leave broad final
coverage. Keep both plots.

[Opposing rate errors](../evidence/pinpair.md) reduce
the missed 20 N point to 20.426 N or 21.473 N depending
on assignment. Test the intervals between those values by
changing actual geometry and spring rates. Do not interpolate
a pass. [F39w](../evidence/end64.md) advances the R7
core with a 1 mm wrap to F38z. The 2 mm face with solid
elastomer nose remains a control. Confirm skin removal
and screw access on the [passive parts](../hardware/cad/end64.md).
An actual cover, sealed retention, drive clearances and
safe cleaning remain open.

### Isolated slide at low load

In [F39r–s](../evidence/pinport.md) the same final encoder
count of 30 hides 0.274 N supported by a stationary slide
in the reduced solver. The alternate finite-impedance rule
reduces maximum force disagreement across 80 slot A cases
from 0.332 to 0.068 N. Changing both slide and rotor reduces
it further to 0.015 N. Keep the original and alternate
slide in all decisions about a small pickup. A motor
encoder alone cannot observe an individual friction loss.

[The free guide test](../hardware/slide.md) is a way to
falsify either assumption before an installed test. It
uses only a captive, unpowered rail and a retained inert
mass. Measure each guide under candidate mounting preload.
Keep the strip first and distinguish a geometry failure
from a failure of a force law. An individual guide cannot
bound loaded rack friction, seal drag, drift during dish
rotation or opening behavior with the actual motor.

### Preserve the 64 mm candidate and the full pad

[The same geometry](../evidence/common.md) meets 192 targets
with the ideal Early coupling. Its full-width control also
meets 192. On the wet sink run maximum relative drift is
5.780 versus 3.108 mm with the full control. On a counter
it is 3.231 versus 4.521 mm. Confirm the 64 mm choice on
cloth and with installed drive loads. The largest release
travel on paired markings improves on the wider tip, but
eight of the 32 individual readings get worse. Never
infer the button position on the user's tool from these
assumed corner cases.

[Late force error](../evidence/pingap.md) persists one
step beyond a tighter seat rule. All free-gap errors
involve a +5% secondary. Try finite bins with stronger
primary and softer secondary, keep the same control,
and report which cases are reused. Inexpensive stock is
unverified for this fit. Keep the previous drum for
comparison only. The new stops and followers require
their own assembled geometry check.

### F36q and F41a · separate the lift from the coupling

[Early guided lifts](../evidence/earlycloth.md) pass all
16 interventions with the full and 44 mm ends. The
contact and pressure refinements disagree. Keep both
controls when testing the 64 mm candidate. Report the
change in the loaded regions and the off-hand layer
motion along with the binary decision. A flat two-piece
start is distinct from a mixed pile.

[Geometric fit](../evidence/early_fit.md) includes the
64 mm wrap with a different physical transmission model.
The loaded runs retain their original assumptions. Keep
force measurement and protection separate from the
software estimate. Start with the [fit strip](../hardware/cad/strip.md).

Use the [one-sided rate bands](../evidence/ratewindow.md)
with the free seat in the next shifted-stop challenge.
Keep the fitted seat as a control. A 20 N command in M1
can leave less than 0.073 N of mean force allowance,
and the instantaneous force peaks above 22 N. Do not
infer continuous grip regulation from the four commands.

### F26f and F36v · release the right diagnostic

[Decomposing error](../evidence/residual.md) on the measured
training prefix places over half the squared deviation in
the persistent horizontal offset perpendicular to the
support. Check release from a curved initial form and
corner support conditions. Keep every unshifted score.

[Matching dense pressure positions](../evidence/densepick.md)
is insufficient. On one two-layer grip only 77 of 897
tagged material positions coincide at the left jaw. A
nearby vertex measurement misses much of the moving
cloth. Keep acquisition, retention, site correspondence
and fold geometry as separate quantities. Repeat on the
same solver revision. Do not increase clamping force on
the basis of a single displacement score.

### What to change after contact

In [F36t](../evidence/midfold.md) the two ends of
the center grip stay loaded through transport, yet
the paired hems move apart by another 6.8–7.2 mm on
the two wide powered straight releases. Keep the
fingers and change where they open before increasing
pinch preload. Score residual height after retreat.

[F38z](../evidence/loadprofile.md) gives a separate
packaging constraint. Expanding the guide housing
takes at least 4.17 mm from plate clearance. A
75 g allowance on each carrier plus 10 g on each
slide leaves only 0.83 mm beyond the test threshold
in one commanded transfer. Budget any new sensor
housing against that same volume, then recheck full
trajectories with the new tensors and errors.

### Timing of edge pickup and release

In [F36r](../evidence/gatheredge.md), the Staged spring
on its local clock misses all ten powered edge pickups.
Early on the three-bus schedule lifts all ten. At 18 mm/s
both sets first touch at about 1.50 s but only Early holds
through transport. The change includes timing. Cross the
two clocks and springs. Keep the 18 mm/s pair for placement
tests. Neither meets the 15 mm median threshold. Preserve
four deep face flags even where their first measured
crossings exceed 0.5 mm by less than a micron.

[Both powered stacking recordings](../evidence/stackmotor.md)
meet the development score. Starting with two flat pieces
avoids the next lift of an already folded item. Keep
that acquisition, sheet separation and control under load
as open requirements.

### F36w · keep two end widths in the comparison

[All 17 tests](../evidence/widecloth.md) passed the
flat pickup screen with the 64 mm ends. At one start the
speed increases by 10.53 mm/s from widening and is only
0.42 mm/s below reserve. Mesh refinement changes which
cloth sites make contact in spite of matched starts.
Do not compensate by raising clamp force. Check paired
hands and real contact print width before locking the end.

### F40a · the two grips need different remedies

In the [assisted unload](../evidence/plateguard.md)
the housing approaches the rim at the front, low edge.
With the allowance, A 155 leaves just 0.381 mm at
4 kHz. Verify a local relief of at least 1.62 mm on the
assembly. The peak jaw force comes much later at the
door sleeve. Test a lower force
cap after the return. Keep sensing and plate parameters
fixed and retain this hardware as a negative control.

### F43 · move to cut shapes without changing fingers

The [openings and timing screen](../evidence/stitch.md)
keeps 64 mm stepped ends over two nominal 3 mm layers.
The pair spans the bottom of a tee or two trouser legs.
Report upper and lower contact independently, with and
without the seam. The 1.4 s return fails before motion.
Only the 2.0 s request is eligible for a dynamics test.
[Cut assumptions](garments.md) stay separate from
whole-garment or mixed-pile handling.

### F35h · conditional specialist grip after a free drop

[Locked cylinders](../evidence/drumload.md) retain
the original pair of independently moving powered hands
on the uninterrupted surface. Changing from the guided
model to the motor can move lift displacement in either
direction. At start 5 it moves from 14.16 to 5.74–7.02 mm
on the coarse sheet and from 15.53 to 11.82–12.10 mm
on the finer one. A 0.28 mm model difference crosses
the 12 mm threshold even with full force retention.
Keep the cylinders as a baseline. First measure where
the patch moves relative to each finger in F35i and
test the original shared stepped contact on these
same drops. No new hardware selection or furniture.

### F36x · asymmetric margins across chores

[One powered pair](../evidence/widepair.md) with
nominal center pins and Early passes four of four
flat stack motions under both slide models. The
centered pickup has under 0.4 mm of lift-shift reserve.
The edge pickup leaves about 1.5 mm of placement
reserve. Each of the first six edge or loose starts
has a hold, carry or displacement miss. Keep the
36 mm opening and compare end width, vertical support,
friction and preload before changing the fold policy.
The four center lifts retain contact, with shape
errors after return. Keep all 14 cases for refinement
on the same work surface.

### F40e–m · measure the shoe as well as the transmission

Select the 0.35 mm inner tab buildup for the next
unpowered comparison. The [reinforced assembly](../hardware/fea/README.md)
keeps the split profile and original 64 mm shoes.
Mass assigned to the fixed guide is 248.115 g, with
110.100 and 112.682 g moving including the two 65 g
shoes. Keep the full moving tensors. The mass delta
on each slide from the uncut state is −0.577 g.
The simulation includes separate wrist, rotor and
margin terms. Seals, wiring and mounting features
remain provisional. No budget savings claimed.

The [load comparison](../evidence/elastic.md) separates
0.090 mm of drive travel from up to 0.810 mm including
the remote reaction. The heavier 3 mm web cuts this
to 0.526 mm or 0.506 mm with both changes. Its new
envelope must clear the other hand and the plate before
it can replace the tab. Test the lightest partial fix
first, with [support compliance](../evidence/decay.md)
and the same wrist path. The two assumed mount
conditions cannot model an opening screw joint.
Prioritize a passive low-load differential measurement
over another motor selection. Measure a single joint
before estimating the combined opening error of two
moving shoes. Do not cancel predicted travel in software.

### F43c · adapting to seams and free layers

On an uninterrupted table the common end can lift both
ankle regions and let go at the 48 mm inset. Neither
the cut shape nor the hands can lift the whole piece
clear in this local movement. The single successful
case carries only about a third of the material above
the 25 mm threshold. No 1 mm inset meets the opposing
contact condition. The [matched comparison](../evidence/cutlift.md)
suggests two independent changes to test. The free
panel grip peaks above 40 mm/s during early lift. Try
a physical slide damper and compare a different spring
reaction. The sewn tee needs a seam extension check
and a check on span relative to the side seam before
changing downward force. Keep the identical hand for
tools and washing. A change in slide loss must also
go through those contacts.

### Clearance at pickup · F40c and F40g

Keep front relief separate from acquisition error. The primary
1 mm reduction misses five of 48 times on the original trajectories.
The 1.2 mm trim still misses twice. See the [bounded distances](../evidence/covercheck.md).
Check the split cover under interaction and with the actual compliance.
Even its passing poses need a rate-stable plate location. The
[relative plate motion](../evidence/outbound.md) calls for the same
withdrawal trajectory across contact laws. Keep sensing and clearance
corrections separate. A retuned offset that follows one simulated
clock would hide a possible stop interaction.

### Put load into the shoe · F45

The earlier tab response prescribes the seated position, although
the original unfastened core has 0.20 mm of free space along the
slide. Keep that geometry as a control. Compare the
[seated parts](../hardware/seat.md) without moving the cloth
or dish surface. The 38 mm bearing gains 833.6 mm² of nominal
support over the 8 mm version at a cost of four additional grams
per slide. Under a 36 N wrench the [tension bound](../evidence/seated.md)
at the probe center falls by 189 N. Pilot centers are inside
the pressure hull. Physical load distribution can still require
tension. Keep closure, bending, side load and sealing open.
A short shoe control cannot use the long bracket.

### Cross-check the assembly mass · F40b

At the current masses, the 64 mm end retains the earlier
simulated stick, mop, counter and assisted wash outcomes.
[Household results](../evidence/houseguard.md) keep the
vacuum release margin distinct from the ordinary task gate.
Four of 156 registered switch observations exceed the more
demanding 1.50 mm. All are at −20 mm offset with a 36 mm
handle. Repeat both mark errors with exact reference motion,
execution and synthetic registration. Do not transfer these
results to the seated extension. This check uses the preceding
rigid assembly and fixed housing.

## G1 · whole-robot checks before another part change

The [rigid task comparison](../evidence/home.md) gives the
current mechanism a control role. Realistic clearance around
the complete wrist changed drawer retrieval and handoff.
Avoid reducing finger thickness to fix a wrist or path problem.
The failures warrant a passive comparison on the straight
spoon, rounded flare and flat fabric. Check the same parts on
a graspable cup and tool handle for regressions. A successful
grasp on a prepared fixture remains assisted.

## G5a–b · One change at the end

The [comparison](../evidence/routes.md) keeps the 64 mm width,
104 mm heel and carriage datum. Reducing the end radius to 2 mm
and thickness to 4 mm improved two shifted spoon requests. The
nominal spoon slipped 10.69 mm. Try grasping the straight handle
before changing the rubber. Repeat on both dishes, real tool shapes
and textile contact. Keep interchange provisional until tests justify
the coupling, added mass and cost. The [manual guide](../hardware/surface.md)
checks five object conditions on ordinary surfaces without powered motion.

## Seating and support loads

R2 on the stem now passes both clocks and all development utensil
starts. The nominal bowl passes the excess-load screen in M and E,
while the plate passes only in M. A mixed R2/R8 installation failed
to relieve the original seating problem. Keep both symmetric ends
as controls. The [evidence](../evidence/entry.md) supports changing
the grasp pose and standoff before the next material study.

## Current whole-machine compromise

Keep R2 on both sides for the next common start. With the assembled
carrier envelope, grip offset, shallow contact and bounded closure
effort, [14/15 nominal actions](../evidence/twin.md) pass in both
modes. The spoon nose runs within 0.4 mm of the table. The estimated
plate force leaves 0.63 N to the support screen in E. Either margin
could disappear on the first physical fit. The [manual trials](../hardware/surface.md)
can reject the design before a powered wrist build. Keep R8, the
compliant variants and the roller as comparators. A quick coupling
is still a mass, access and cost risk.

A [local 1 mm study](../evidence/micro.md) found 11% change in edge
peak force with only 0.05 mm change in held height at the same clock.
Do not choose a transition radius, contact pressure or actuator size
from the apparent mesh agreement in transport. Check the complete
robot with reciprocal textile forces and a physical coupon.
