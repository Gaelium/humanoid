# cxguide01 · A longer carriage inside the present palm

The [current guide](hand-fit.md) falls below the project's static
factor of three with the 36 N projected jaw load. Keep the load,
stroke, tooth position, seat, original controller and accepted cost
model fixed. Compare a longer carriage using catalog dimensions,
analytical reactions and an independent dry assembly. This is a
design screen. There is no physical test, procurement request,
load rating for the finished hand or change to the printable jig.

## Constraints and sources

| Per moving side | Original | Proposed |
|---|---:|---:|
| Rail and matched carriage | HIWIN MGN9H | SCHNEEBERGER MN9 with MNNXL9 |
| Width × installed height, mm | 20 × 10 | 20 × 10 |
| Length used, mm | 40.9 maximum | 50 with wipers, nominal |
| Static force, N | 4,020 | 5,270 |
| Roll and longitudinal ratings, N m | 19.60 and 18.62 | 24.50 and 35.10 |
| Block mass and rail linear mass | 26 g and 380 g/m | 40 g and 309 g/m |
| Studied rail length, mm | 100 | 115 |
| Rail limits on positive side Y, mm | −25 to 75 | −40 to 75 |
| Block center Y for half-opening q, mm | q − 2 | q − 7 |
| Rail center Z, mm | −10.5 | −10.8 |

Use the [HIWIN dimension and rating table](https://hiwin.com/wp-content/uploads/2026/08/HIWIN-Linear-Guideway-Catalog-1.pdf#page=91)
and [SCHNEEBERGER MINI-X, standard size 9](https://www.schneeberger.com/fileadmin/documents/downloadcenter/01_product_catalogues_company_brochures/01_Linear-_and_profiled_guideways/02_Miniature_guideways/MINI-X_Product_catalogue_EN.pdf#page=30).
Check the [load direction diagram](https://www.schneeberger.com/fileadmin/documents/downloads/Minirail_EN_low.pdf#page=15).
The proposed parts require their own matched tracks. Accept no rating
for an unspecified substitute. Confirm the exact ordering variant,
preload, lubrication, reference faces, moment convention, edge offsets
and maximum dimensions before relying on a layout.

## Layout changes and decisions

The 50 mm carriage and 54 mm stroke already exceed the 100 mm
rail by 4 mm before end allowances. Moving the inner rail ends
inward 15 mm keeps the existing outer endpoints under the 164 mm
carrier. The positive carriage runs from [−32, 18] to [22, 72] mm.
This leaves 8 and 3 mm at the limiting ends. Mirror about X for
the opposing side. Use six rail holes at 20 mm pitch and 7.5 mm
ends and six carriage holes on a 26 × 15 mm pattern with the
middle row at half pitch. No existing four-hole bracket fits.
Extend the bracket web to Y = −24 mm and recess its rear fastening
face by 0.3 mm to clear the other stem. Keep X = 126 mm at the
gripping face and preserve the jaw travel and pitch mechanism.

The rail shift balances two small nominal margins, 0.40 mm between
block and rack tab and 0.38 mm of web at the inner countersink.
Neither allowance includes tolerances, wiper motion, actual screw
heads or deflection. Keep the head seating, tool access, screw
engagement, locating shoulders and bearing alignment open. The
new rail requires new holes in the spine. Actual installed drag,
cost, serviceability, roll torque, life and preload remain unknown.
Never use a rigid fit model as a fabrication drawing.

## Mechanical tests

Use the [original five simultaneous reactions](../../robot/jaw_guide.py)
with the [current R2 footprint](hand_fit.py). The independent
[calculation](guide_option.py) reconstructs the mapping from the
three contact force components into the two transverse forces and
three moments. Enumerate all 32 signed sums after normalization.
On each rectangular footprint extremum maximize the sum over the
30.6 N tangent disk at 36 N normal. The maximum of these linear
forms equals the sum of absolute normalized reactions. This yields
the reciprocal static factor. Verify the original four results to
1e−12 in utilization.

Use the same ±3 mm mesh travel in the matched comparison. Also
run ±3.5 mm for the protected carrier. For the R2 cap bound every
point by X = 182–184 mm, Y = 0–4 mm relative to the face and the
two nose edges. Allow the resultant to point anywhere inside the
ball of radius √(36² + 30.6²) N and include both signs of tooth
separation. This contains the original force disk for any cap
normal. It can overstate the required reaction. The support bound
is convex in each position variable with the others fixed, so the
box corners suffice. Repeat with all three moment divisors set to
the smaller rating. Neither sensitivity checks a compound contact
couple, a jam, a shock, fatigue, wear or compliance.

The [CAD study](guide_fit.py) checks the nominal broad R2 hand,
modified guide, fitted rack and existing wrist cartridge at five
positions including closed, both comparator stops, full opening
and the protected stroke end. Use both limits of common travel
and angular deflection. Reopen the two interface STEP files and
compare solid count, validity, bounds, centers and volumes. Retain
any overlap. A deliberately shifted carriage must collide with
the tab. These five static poses do not prove swept clearance.
The local fit reference has no fasteners, working raceways, motor
operation or approved manufacturing details.

## Dry assembly result

[Readback and load calculation](guide-fit.json) for the broad
104/64 mm reference. The 41 solids gave 820 pairs per pose.
Across the five specified openings, 481 pairs reached solid
intersection after bounding checks. No tested pair had a resolved
solid overlap. The 1 mm displaced control produced 129.60 mm³
of overlap. Closed and 104 mm interface exports each reopened as
13 valid solids with matching volumes and bounds. Both are local
inspection references. The 108 mm check is for protected stroke
only. Retain the 104 mm maximum usable opening.

| Profile, heel / tip mm | Original | Matched replacement | Protected travel | Rounded end | Lower rating on all axes | Rounded end with lower ratings |
|---|---:|---:|---:|---:|---:|---:|
| 104 / 64 | 2.405 | 3.802 | 3.799 | 3.672 | 3.068 | 2.903 |
| 64 / 64 | 2.502 | 3.971 | 3.968 | 3.672 | 3.214 | 2.903 |
| 48 / 48 | 2.648 | 4.202 | 4.198 | 3.843 | 3.408 | 3.045 |
| 64 / 48 | 2.648 | 4.202 | 4.198 | 3.843 | 3.408 | 3.045 |

These factors are reciprocals of normalized simultaneous reactions.
The alternative passes the original factor-three projection using
the stated catalog axes. Reducing all moment ratings and including
unrestricted tip load directions leaves the wider nose short of
three. Trimming to 48 mm is a poor default. It would remove one
side of the recorded contact set in all 136 opposed frames of the
high-bar −45° [integrated grasp](../../cx/results/cxspan01_view.json).
Check the rating axes and contact direction before changing width.

The guide pair alone adds 23.07 g per hand. Including the modeled
changes to mounting solids gives **24.25 g per hand**, before
changed fasteners. No price, service or load approval. Resolve
the 0.38 mm edge and 0.40 mm tab allowances including actual tool
access and tolerances first. Next verify running drag and moment
ratings, compound loads and moving mass. Require a new continuous
clearance check and a changed-mass task comparison before substituting
these parts in any robot model. The original bill and printable
passive comparator remain unchanged.

### Follow-up on the narrow tip

[Recomputing the cropped contact surfaces](../../cx/FIDELITY.md#correcting-the-inference-from-the-contact-points)
shows that new contacts form along the remaining face. The apparent
loss on all 136 frames at −45° did not survive native collision
recalculation. Instead, both 48 mm tips lost one opposed frame
at −90°. The 64/64 mm profile kept all sampled opposed contacts
and warrants further simulation. It retains the lower-rating
rounded-tip shortfall. Keep the 104/64 mm mechanical reference
and withhold approval pending loads and actual transfer tests.
