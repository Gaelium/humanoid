# F41a · the shorter stop fits, overload remains

![Pocket section and axial fit](figures/early_fit.svg)

The [earlier take-up](cell.md) needs the smaller window.
At the old 0.300 rad limit the secondary would require
0.0833 mm **more** compression than room to solid,
even at nominal dimensions. At 0.270 rad the same
coil retains 0.4320 mm, yet the modeled reaction is
**47.50 N per jaw**. The change protects travel only
in the nominal model. Keep the assembly unpowered and
empty. [Overload protection](padsense.md) is open.

## Interference checks

All 9 placements of the [64 mm wrap](end64.md) and
revised coupling pass. Each has 41 solids and 820 pairs.
Across 7,380 pairs the bounding boxes required
884 volume intersections. None exceeded 0.001 mm³.
Check both rotations and the two ends of the sleeve travel.
These discrete tests do not certify the whole sweep.

| Jaw half-gap (mm) | Twist (rad) | Lateral float (mm) | Follower | Intersections evaluated |
|---:|---:|---:|---|---:|
| 0.0 | +0.0000 | +0.0 | Center | 104 |
| 18.0 | -0.0030 | +0.0 | Lid | 99 |
| 18.0 | +0.0030 | +0.0 | Floor | 99 |
| 18.0 | -0.1195 | +0.0 | Floor | 99 |
| 18.0 | +0.1195 | +0.0 | Lid | 99 |
| 0.0 | +0.2700 | +3.5 | Lid | 104 |
| 54.0 | -0.2700 | -3.5 | Floor | 88 |
| 54.0 | +0.2700 | -3.5 | Lid | 88 |
| 0.0 | -0.2700 | +3.5 | Floor | 104 |

The negative control drives each stop pin 0.005 rad too
far in both directions. Predicted window overrun is
0.08186 mm. All 4 intersections trigger, the smallest
0.265017 mm³. Never try either rejected configuration on hardware.

## Nominal clearances in mm

Track B and D use the [long followers](follower.md).
At each pin radius use the distance to the inboard lip
corner along the orbit and the slot floor at the maximum
angle. Evaluate the inactive side too. The dimensions
below assume smooth parts, perfect alignment and no wear.
Side and axial play are full gaps. Pin engagement depths
refer to the most distant axial position.

| Quantity | Primary B | Secondary D |
|---|---:|---:|
| Shell wall | 2.3199 | 1.1375 |
| Bore land | 1.7981 | 5.3500 |
| Track to stop | 6.0656 | 9.4156 |
| Pin inside lip | 0.2069 | 0.2362 |
| Pin outside lip | 0.2000 | 0.2000 |
| Pin to slot edge | 0.4229 | 0.3015 |
| Pin through follower | 5.0200 | 5.0200 |
| Follower axial play | 0.1200 | 0.1200 |
| Follower side play | 0.1000 | 0.1000 |
| Minimum lip overlap | 0.5500 | 0.2000 |
| Coil room at stop | 4.0852 | 0.4320 |
| Coil room if 0.275 rad were reached | 4.0151 | 0.3458 |
| Coil room with old limit, rejected | 3.6663 | -0.0833 |

The rear web is 1.55 mm thick. Pin ends are
0.16 mm clear of the pocket floor. Lid to drum
clearance is 0.20 mm. Calculated carrier mass changes
from 236.133 to 236.242 g (+0.108 g) under the
existing density and drive allowances. Both slides and
both ends retain the F39w masses and moments. Keep
earlier dynamic runs associated with their original mass.

## Pin force computed from the solid layout

At the ideal commanded travel, move both faces by the
projected pin displacement, subtract take-up and the
0.0225 mm free gap and compress only the engaged side.
Sum spring torques with the cosine factor and divide by
twice the pinion pitch radius. The independent signed
load law agrees at each command within 10⁻⁹ N.

| Command (N/jaw) | Travel (mm) | Predicted (N/jaw) |
|---:|---:|---:|
| 1.07 | 0.490833 | 1.05426 |
| 2.30 | 1.003333 | 2.25578 |
| 20.00 | 1.769667 | 20.11072 |
| 31.50 | 2.153000 | 31.64379 |
| 36.00 | 2.303000 | 36.06805 |

Even the last nominal command overshoots 36 N. Keep
the [stored rotation tests](shaft_energy.md) and [delay limits](padsense.md).
The [GPU pickups](earlycloth.md) use an idealized spring
and the earlier tips. They cannot validate this mechanism.

[Fit instructions](../hardware/cad/early.md) ·
[measurements and hashes](../hardware/cad/early.json) ·
[generator](../hardware/cad/early_model.py). Recreate this
page with `python -m scripts.early_fit_report`.
