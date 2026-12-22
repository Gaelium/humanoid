# The first measurements worth collecting

Start with **one representative mug and the tightest place it has
to go**. Numbers with units are enough. A rough ruler reading still
helps if you include its resolution. Use existing information or
stationary, accessible objects only. No printing, actuation, lifting
tests, shopping, powered appliances or changes to the home are
requested. Record each unknown as blank, never zero. Keep personal
measurements in a private copy of the blank sheets.

| Priority | What to report | Engineering decision |
|---|---|---|
| 1 · Mug and return path | Outside body width at rim, middle and near base, height, handle projection and clear handle opening. Narrowest side gaps on both sides of the resting mug, headroom, worktop height, lip and distance from front edge. | Test whether 104 mm jaw travel suffices and whether a broad heel can reach and withdraw past the handle, wall or neighbor. |
| 2 · Actual printer limits | Usable bed rectangle, maximum height, nozzle diameter, typical layer height, available material and any known dimensional error over 100 mm. Existing slicer estimates if available. | Decide whether the 164 × 112 mm tray is practical at true size. Set the lateral fit and replace provisional filament costs. |
| 3 · Thin and soft targets | Narrowest flat spoon handle width and thickness, local distance above its support, clearance to neighbors. Resting cuff width and length, flat single and folded thickness without squeezing, and pile height. Dry sample mass if already known. | Check the 4 mm toe, 2 mm radius, 36 mm entry and assumed cuff position. A rigid face test cannot validate the simulated 12 mm slip limit. |
| 4 · Swiffer and vacuum | Tool type, two available straight grip lengths and their separation, minimum and maximum cross section, soft sleeves, button and hose positions. Floor-to-grip heights at rest. | Determine if one or two 104 mm faces can be placed around the actual tools clear of controls. Defer any loaded or powered tests. |
| 5 · Shelf and dish access | Vertical opening, narrowest entry, usable depth, distance to the first side return, plate rim height and thickness. Note whether a side wall runs all the way to the object. | Distinguish a narrow-tip win from a forearm, palm, camera or base reach problem. |

## Screening the geometry

Use the width in the intended closing direction, not necessarily
the largest diameter. Record a second orientation across the handle.
A width above 104 mm rules out an unmodified jaw opening in that
direction. The nominal maximum leaves **104 − width** mm total
entry space, before pose error, pad variation and clearance.
Centered space per side is half this value. A zero or small positive
number cannot confirm reliable grasping. At the heel, the outside
span across the jaws equals opening plus 32 mm. A slimmer nose
reduces the other dimension, which is measured along the pad's
span. It cannot increase the available opening.

For each profile record one of clear, fouled, not measured or
uncertain on approach and on withdrawal. If both broad and slim
would foul at the wrist, keep the broader pad as reference and
resolve that obstruction first. An access improvement must recur
on the same supported proxy in all five paired checks before a
follow-up comparison. Keep failures, near contacts and uncertain
readings. A single household sample cannot establish generalization.

## After a separate bench authorization

Use the [assembly steps](README.md) and the blank fit sheet. Highest
priority is the 16 mm key and three channel widths, then the 104 mm
shoe and guide width at each end and center. Next record corner lift
on a flat surface and the left and right edge gaps at 0, 36, 92 and
104 mm over five repeats. Measure the active section, including heel
and toe thickness, width and the 58 mm working length. Use the same
scale for every variant. Report instrument resolution and a separate
uncertainty estimate. Enter actual dry mass and time separately
from predictions. Do not silently sand or rescale one variant.

## Mechanical decisions still open

| Priority | Blocker | What would resolve it |
|---|---|---|
| A | Broad versus slim versus 64 mm seat with 48 mm toe | Paired access, withdrawal and guide measurements at representative openings. An access gain still needs a material grip and release test. |
| B | The narrow Fable palm cannot house the current drive unchanged | Retain 160 mm palm and 164 mm carrier in estimates. The current roll drives project 8.2 mm past each edge of a 132 mm palm. Resolve a new drive, outer guard, bearings and cabling before narrowing. |
| C | Guide reactions and edge loading | The existing broad-hand analytical guide factor is 2.405 at 36 N, below the required 3. The 48 mm tip reaches 2.648. Keep the 36 N requirement. A guide redesign and actual preload and drag data are needed. These are design numbers, never loads for this fixture. |
| D | Compliant face and seat | Resolve short 0.20 mm seat gap versus longer reinforced support, fastener engagement, skin adhesion, wear, slip and clean release. Printed replicas do not validate the 1 mm grip wrap. |
| E | Sensing and installed motion | Establish real position feedback, contact sensing, protected jaw travel, mechanical stops, guard overhang, connector and cable bend clearance and dry serviceability. Confirm that a failed or unpowered actuator can release. |

The analytical comparisons are local to the repository in
`hardware/cx_cost/hand-fit.md`, `hardware/cx_cost/harness.md`
and `hardware/cx_cost/rollup.md`. No bill credit is assigned for
trimming material. Hardware approval remains open.
