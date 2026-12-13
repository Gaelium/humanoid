# G5a · Will the same end pick up a spoon and a towel?

**Passive comparison only. No parts have been printed or tested.**
This is a design and measurement plan for a later authorized test.
It uses no powered motion, batteries, clamping screw or springs.
Keep it away from the assembled robot. Use only small, dry, unbreakable
samples over an empty low surface. Keep loose parts away from children
and pets. Keep hands on the outer backs, clear of both working faces.
Stop for binding, peeling, cracking, marks, pinching or loss of control.
No glass, wet loads, sharp utensils or overhead handling.

The 8 mm radius of the current finger may expel a low object before
its sides can bear. Compare with a 2 mm radius and a 4 mm thick end.
Both inner gripping planes are unchanged. The last 14 mm spans 64 mm.
The earlier 44 mm spans 104 mm. The active region is 58 mm high.
The thinner end may bend, peel, or miss cloth the wider one catches.
Decide whether a common or complementary pair deserves a powered study.

## What to make after authorization

Use the **manual** files. Print two identical copies of each radius.
The larger end of each mesh is the bed face. Dimensions are mm.
The reference envelope is 104 × 14 × 83 before the covering. The
installed versions have no handle or guide holes and are excluded
from this manual kit. Their assembly still needs a structural review.

| Planning item | Quantity and allowance in USD |
|---|---|
| Printed cores | 4, about 245 g including support at 40% effective solid volume and 15% extra, $5.39 at $22/kg |
| Smooth 6 mm rods, rounded ends | 2 × 180 mm, $5 |
| Removable collars or large soft captive caps | 4, $2 |
| One flexible rubber sheet with adhesive, 1 mm total | 200 × 200 mm, $8 |
| Ruler, calipers, spare kitchen scale, phone, printer, labor | Borrowed or already available, $0 assumed |

December 13, 2026 planning estimates, no supplier quotes. With 8%
planning tax, **$22.02** if obtained locally, $30.81 at 615 g printed
mass. Check an actual slicer and local prices. Filament, rubber and
rod friction are unmeasured. The installed robot BOM excludes this
one-off comparison. A first look with the two free bodies in each
pair can save $7.56 with tax. That unguided screen has no repeatable
parallelism and cannot clear the gate below.

## Check and assemble

1. Use the same dry filament, orientation and settings for all four
   pieces. Try 0.2 mm layers and three walls. The R2 end has only a
   2 mm core. Check the slicer for complete walls and hole bridging.
   Avoid exposed support scars. Rotate a second copy 180° about its
   upright axis to oppose the same faces. The R2 extension is close to
   the gripping face. Never put its 12 mm step inside the nip.
2. Check one 50 mm feature against the scale before comparing. Measure
   the working span, thickness, both hole centers and actual rod
   diameter. Reject errors over 0.3 mm on the contact outline, guide
   spacing outside 70 ± 0.2 mm, rubbing or cracks. Aim for 6.5 mm
   bores and 6.0 mm rods. The modeled radial clearance is 0.25 mm.
3. Use identical 1.0 ± 0.1 mm sheet including adhesive. Cover the
   central 64 mm from the start of the working heel, 26 mm below the
   handle top, around the end to 13 mm above the tip on the back.
   The starting cut lengths along the midplane are 78.6 mm for R8
   and 71.7 mm for R2. Add two 20 × 44 mm side strips per face flush
   with the center. Do not overlap edges. Confirm no wrinkle, ridge,
   exposed glue, loose end or corner lift. If the tight turn opens
   up, log a fabrication failure. Do not test an unbonded cover.
   The manual rear faces and shoulders are uncovered, so this is a
   contact proxy for the installed overmold.
4. Slide the two cheeks onto the two rods, broad covered faces inward.
   Cap the ends, check retention, and limit the working gap to 104 mm.
   No retention force is assumed. The rods lie 72 mm above the tip.
   Ensure neither rod touches the sample. If a rod can escape, stop.
   Check free motion at 0, 36 and 104 mm. Under a light hand squeeze
   on a flat spacer, the difference between left and right and between
   upper and lower face gaps must stay ≤0.5 mm. Record the larger error.
   Remove the spacer. Check again after each paired trial.

## Measurement plan

Use the same untouched specimens for each adjacent pair. Use a blunt
plastic teaspoon with scoop height ≤6 mm, an empty light plastic cup,
one dry sock on the floor, an uncreased thin towel on a table and two
aligned dry pieces. Select pieces small enough to control at low height.
Prefer the 240 × 180 mm sheet and 3 mm effective thickness from the
model if available. Record actual dimensions and dry mass. Never add
a slot, taped edge, clip, ridge, prepared fold or starting overhang.
Leave the relaxed sock as found. A mixed pile needs a separate trial.

- Copy `readings.csv` privately. Keep the paired order. `ticket`
  identifies one sample and `surface` identifies its support. Record
  the total dry mass of the target item in g and local thickness in mm.
  For the cup record the outside diameter as the grasp thickness.
  Use the same nominal entry gap in each pair. Aim for 36 mm on
  fabric, scoop width plus 15 mm on a spoon and diameter plus 20 mm
  on a cup, within the 104 mm limit. Record any fit rejection.
- Approach from above with the opening across the scoop, cup or fabric
  length. Aim at the widest scoop section, cup center, a point 1 mm
  inside the near end of the sock or towel, or the top sheet center
  for separation. Apply the printed yaw relative to that axis and
  offset along it, positive into the cloth. Do not reposition a sample
  after the attempt starts. Any initial crease or offset belongs in
  the notes. The operator can see the scene.
- Place a ruler beside the field outside the grasp region. Use a fixed
  side video with another view or a mirror for lower-layer movement.
  Rest both ends lightly and close by hand once, keeping both faces
  parallel. Raise about 60 mm, hold three seconds, lower and open.
  Keep the rest of the specimen free. Withdraw by at least 40 mm.
  Record the lowest height achieved during the hold by the highest
  lifted part, time held, and worst change in object position relative
  to the fingers. Track a natural edge or texture. For two layers record
  lower-sheet peak rise and planar drift. If an observation is missing,
  mark `stop` with a reason. Do not fill unobserved values as zero.
- Enter `done` for a completed attempt, including misses. Use 1 or 0
  for free release, contact loss and damage. A clear failure to acquire
  has zero lift and hold, and a contact loss. Record drift as zero
  only if there was no held interval or no measured drift. Unknown
  readings are never passes. Damage or excess gap error ends the run.
  Do not skip an awkward start or rerun a failed trial.

## Decision

Require lift ≥40 mm for ≥3 s, no lost grip, free release, drift ≤8 mm
on rigid items or ≤12 mm on fabric. In separation require lower rise
<8 mm and drift <10 mm. After three rounds per item, two misses on
one shape rule out 9/10. Preserve failures. Otherwise finish ten rounds.
Require ≥9/10 **on each item** to retain a shape as a general candidate.
If R2 gains at least two net spoon trials but loses any other item gate,
keep a complementary option. If neither meets the spoon gate, compare
a thin compliant blade or rolling pickup in full-body contact first.
A difference of one trial cannot choose hardware. Ten pairs do not
qualify reliability.

Manual squeeze, applied downward load and alignment differ from robot
control. This can reject poor fit, lack of access or damage. It cannot
prove powered grip strength, calibrate friction or confirm mesh convergence.
Use separate measured force, bend and slip tests before extrapolating.
Regenerate with `.local/cad/bin/python -m hardware.cad.surface_pair`
and `python -m scripts.surface_kit` from the repository root. Score a
private copy with `python -m scripts.surface_readings .local/my-copy.csv`.
The scoring program reads only the specified CSV and writes to the terminal.
