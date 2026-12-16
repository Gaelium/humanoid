# cxhand01 · how far can the short hand be trimmed?

Engineering screens on 2026-12-16 UTC. **Retain the 160 mm palm, 164 mm
carrier and both roll servos.** On the fixed A hand, compare 64 mm heel
and nose, 48 mm heel and nose, and a 64 mm heel with 48 mm nose. Keep B
broad. The hybrid restores 8 mm of material beside each slot and presents
26% more flat area than the 48 mm heel. All three fit the existing nominal
mounts. None clears the 36 N tripled guide reaction check.

The motivation is the [Fable development screen, §4d](https://github.com/Gaelium/humanoid/blob/9824e719022a6a34198d291a9e92998af14a4aaa/FABLE_EXPERIMENTS.md)
at `9824e719022a6a34198d291a9e92998af14a4aaa`. It reports 209/350 plans
on the reference, 213 slim, 237 flat forearm and 263 flatmixed. Shelf
alone changed from 17/50 flat forearm to 42/50 flatmixed. Those counts
combine multiple geometry edits. [Hardware-only execution](../../INDEPENDENT_REVIEW.md)
also lost 49 prior E passes. The experiments here isolate the pads and
leave the relocated yaw housing and its transmission for a separate test.
No new household success or physical safety result is claimed.

## Why the original package cannot simply narrow

Coordinates are millimetres from the pitch axis. X is reach, Y is closing
and Z is pad span. G7 uses the visible [R2 tip](../../robot/short_end.py)
specified by the final machine settings. Its three contacting pieces per
finger replace the default stepped R8 tip. A has a fixed carrier. B uses
±3 mm common slide travel and the CAD checks protect ±3.5 mm.

* **Roll drives.** The [two motor boxes](../../robot/package.py) occupy
  Y = ±[28.8, 74.2] and the jaw drive occupies [−24.2, 21.2]. Their X
  and Z projections overlap. The minimum span at zero gaps is 136.2 mm
  for A and 143.2 mm for the protected common design. Original gaps to
  the jaw are 4.6 and 7.6 mm for A, 1.1 and 4.1 mm under protected
  travel. Adding both 5.8 mm outer allowances gives 160 mm either way.
  At unchanged centers each roll unit projects 8.2 mm beyond the Fable
  132 mm palm. The [archived STEP](../cad/servo.json) is 45.2234 mm
  long, so even using the nominal vendor box instead of the CAD
  allowance cannot recover this difference. Cross-check the
  [manufacturer files](https://docs.waveshare.com/ST3215_Servo/Resources-And-Documents).
* **Gear path.** The [44 and 34 tooth roll gears](../../robot/wrist_load.py)
  require 39 mm center distance at module 1. For an unrotated motor
  box and 18 mm pinion tip radius, even letting a pinion touch the
  lower palm boundary at Z = −25 moves its axis inward only
  39 − √(39² − 7²) = 0.633 mm. This also spends jaw clearance. The
  central 23 mm tip radius already reaches the upper palm plane.
  Only 9 mm separates the motor envelope and rear palm face in X.
  Specify bearings, both torque paths, feeds and cover before assigning
  real clearance. An offset gear train or staggered motors would be new
  mechanisms.
* **Guide.** The [spine, yoke and two rails](../cad/parts.py) extend
  to ±75. The [G7 guard](../../robot/cad_load.py) reserves ±82. A 136 mm
  guard misses the bare parts by 7 mm per side. At full nominal 104 mm
  opening the outside of the pads spans 136 mm, the stems 138 mm and
  the most exposed rack reaches 72.52 mm from center. Even when closed,
  one rack projects 5.93 mm outside a 68 mm half-guard. These conflicts
  persist with narrower Z spans.

| Aperture mm | Outer pads mm | Outer stems mm | Max abs rack Y mm | Block end reserve mm | Tooth end reserve mm |
|---|---:|---:|---:|---:|---:|
| 0 | 32 | 34 | 73.93 | 2.55 | 3.10 |
| 92 reset | 124 | 126 | 66.52 | 10.55 | 10.51 |
| 104 nominal limit | 136 | 138 | 72.52 | 4.55 | 4.51 |
| 108 audited stop | 140 | 142 | 74.52 | 2.55 | 2.51 |
| 120 XML joint limit | 152 | 154 | 80.52 | −3.45 | −3.49 |

The last row is a rejection control. [The installed stroke test](../../robot/series.py)
limits each jaw to 54 mm. The [tooth model](../../robot/tooth.py) supplies
the nominal 11 mm addendum circle and the 9 mm closest rack tip. A larger
XML range provides no usable extension. The F40e [two-height shield](../fea/README.md)
also needs a dedicated comparison, since its rear half-height is 26.4 mm
and the G7 box uses 26 mm. Narrowing the 48 mm tip below the guard span
gains access only where the guard itself stays clear.

## What the narrower R2 pads change

| A heel / tip mm | Slot side mm | Flat area mm² per jaw | Mean kPa at 36 N | A mass removed g | 36 N guide factor | N at factor 3 | Long-seat tension lower bound N |
|---|---:|---:|---:|---:|---:|---:|---:|
| 104 / 64 | 32.8 | 5,344 | 6.74 | 0 | 2.405 | 28.86 | 50.83 |
| 64 / 64 | 12.8 | 3,584 | 10.04 | 42.08 | 2.502 | 30.02 | 23.27 |
| 48 / 48 | 4.8 | 2,688 | 13.39 | 60.52 | 2.648 | 31.77 | 21.18 |
| 64 / 48 | 12.8 | 3,392 | 10.61 | 43.69 | 2.648 | 31.77 | 23.27 |

Pressure assumes the entire 44 mm long heel and 12 mm long flat toe contact
a plane uniformly. Local edge pressure can be much higher. The G7 contact
law and friction coefficients remain unchanged. There is no measured
torsional grip, wear, cut resistance, laundry or wet-transfer credit.

**Load support.** Recompute the [F39c simultaneous reaction rule](../../evidence/gear.md)
with the actual R2 footprint, 36 N normal and up to 30.6 N tangent in any
direction. Evaluate the extreme positions and all 32 signs of the normalized
forces and moments. Use [HIWIN MGN9H dimensions and static ratings, printed
pp. 88–89](https://hiwin.com/wp-content/uploads/2026/08/HIWIN-Linear-Guideway-Catalog-1.pdf#page=91)
checked 2026-12-16 UTC. The old full 104 mm face at X = 176 reproduces
0.433687 utilization. Here the table projects the contact out to X = 184
with normal along Y. The flat part ends at X = 182, giving slightly better
limits of 28.86, 30.51, 32.34 and 32.34 N respectively. Actual rounded
contact changes the normal. A 31.5 N command leaves just 0.27 N on the
projected 48 mm tip screen, less than plausible force excursions. Retain
the 36 N gate and require a measured assembly. Generic rails have no
entitlement to the catalogue rating.

**Seat.** Both clipped shapes preserve the original 38.4 mm pocket, screw
axes and contact datum. The G5a short mount retains a 0.20 mm nominal
gap. The [long F45 seat](../../evidence/seated.md) reaches X = 164,
reducing the central X = 155 normal-load tension bound from 189 N to zero.
The table shows the worst projected load for each profile with this seat.
The long R2 variant adopts the reinforced bracket and additional screw
pair behind the 169 mm inner heel step. It closes the gap and adds
3.497 g per slide. A negative control mating the long support and short
pocket overlaps by 7,386.82 mm³. Verify threads, sealing, load sharing,
creep and contact stiffness before relying on those idealized bounds.

**Inertia.** [hand_fit.py](hand_fit.py) subtracts paired wings from each
[calibrated R2 slide](../../robot/surface_data.py). Integrate the outer
volume at 1.18 g/cm³, correct its interior to 0.673879 g/cm³ and include
the 1 mm wrap, shifted rear shoulder and half-disk cap. Combine signed
masses at their own centroids with the parallel-axis theorem. The
[CadQuery cross-check](hand_cad.py) independently clips actual solids,
refits both slides and recomputes all six tensor entries. Four profiles
times two seat options agree within 0.000001 g, 0.000001 mm and
0.000069 g mm². All eight core, cover and stem checks show zero measured
intersection above 0.001 mm³. The trimmed solids are subsets of the old
external shapes. No new tolerances or wall strength follow from that fact.

**Cost.** Preserve the [existing bill](README.md). Trimming leaves the
motors, guide order, gear train, guards and processing unchanged. Savings
in purchased material are unverified. Long supports require four extra
fastenings on A and matching seal and machining work. Prototype and
inspection costs are open.

## Repeat and apply independently

```bash
python -m hardware.cx_cost.hand_fit
python -m unittest tests.test_cx_cost
.local/cad/bin/python -m hardware.cx_cost.hand_cad
```

The third command uses the checkpoint's isolated [CAD environment](../cad/README.md)
with CadQuery 2.6.1 and writes no assets. On a nested development checkout,
invoke that interpreter by absolute path from the development root.

```python
from hardware.cx_cost.hand_fit import trim_a

fixed = trim_a(xml, 64, 48, inertia=False)
lighter = trim_a(xml, 64, 48, inertia=True)
```

Use the same finalized G7 XML input for each transform after the original
builder has installed its inertias and guard. Both functions preserve the
short rigid mount to isolate the pad comparison. Neither changes the input
or a controller default. Recompile the returned XML once, then apply the
same initial state and commands to planning and execution. The tests compare
every body's frame, preserve all explicit inertias for the first control
and reconstruct both changed tensors from compiled principal axes for the
second. Mixed or incompatible hands are rejected. The 104 / 64 control
returns the original XML byte for byte.

Next compare the four span choices in matched shelf, rack, cupboard,
drawer, handoff and floor pickup tasks. Record heel, toe and guard witnesses
separately. Keep refusals, drops, planning time and the unchanged stroke
and load gates. Advance a mount change only as a separate geometry and
mass experiment.
