# One two-arm build, second cost pass · 2026-12-16 UTC

**Keep Fable B at $4,859.92 as the provisional working baseline.** That is a
credible first budget. With five kilograms of printed parts, two independent
lifts, both three-axis wrists, two grippers and a local wired stop, the current
dry design prices at **$5,380.98 expected delivered**. A $4,963.78 alternative
depends on unproven in-house machining and different structural stock.
No configuration establishes a complete household robot under $5,000.

## Like-for-like scope

All figures are USD for one robot. Use the historical 8% merchandise tax and
separate freight for comparability. Actual tax, tariffs, availability and delivery
depend on checkout. These are sourcing scenarios, without probability weights.

| Dry mobile robot with owner camera and computer | Economical | Expected | Conservative |
|---|---:|---:|---:|
| Posted prices × purchased count | 1,600.32 | 1,232.33 | 1,637.02 |
| Prior costs carried without new price verification | 1,756.45 | 1,996.45 | 2,041.13 |
| Engineering estimates | 1,229.68 | 1,552.68 | 1,795.66 |
| Goods and repeat services | 4,586.45 | 4,781.46 | 5,473.81 |
| Tax | 366.92 | 382.52 | 437.90 |
| Freight and uncovered import costs | 189.00 | 217.00 | 266.00 |
| **Delivered** | **5,142.37** | **5,380.98** | **6,177.71** |
| Amount above $5,000 | 142.37 | 380.98 | 1,177.71 |
| First-use fixtures, programming and trial stock delivered | 92.80 | 185.68 | 185.68 |
| First build including that setup | 5,235.17 | 5,566.66 | 6,363.39 |
| Separate reusable tools if absent | 280.80 | 280.80 | 280.80 |
| Separate wear and spare kit | 93.96 | 93.96 | 124.09 |
| Optional prototype rework contingency | 216.00 | 216.00 | 216.00 |

The owner supplies a ZED Mini, RTX laptop, vacuum and Swiffer. The scenarios
assume printer access and owner assembly labor. Existing tools, precision
gauges, a mill and machinist capability are unconfirmed. Tool allowances cover
ordinary assembly, crimping and bench checks. Setup and tool costs can be
shared across builds only if the process is reused. An extra prototype is never
charged as an installed part. Wet isolation, occupied-space and stairs
protection, an independent untethered stop, qualification instruments,
redesign after failure and life-cycle expense remain **unpriced**.
The $55 guarded laptop cradle replaces a $115 relay computer. Laptop battery
life, cooling, mass, vibration and USB3 retention remain open.
[ZED requirements](https://www.stereolabs.com/docs/installation).

## Reconciliation

| Delivered bill | USD | Change from preceding row |
|---|---:|---:|
| [Checkpoint with both hands, optics, cross tie and camera mount](../BOM.md) | 2,777.56 | — |
| [Fable R, original 58 lines repriced](https://github.com/Gaelium/humanoid/blob/9824e719022a6a34198d291a9e92998af14a4aaa/FABLE_COST.md) | 3,894.40 | +1,116.84 |
| [Fable B, 76 active lines](https://github.com/Gaelium/humanoid/blob/9824e719022a6a34198d291a9e92998af14a4aaa/fable/design/bom.json) | 4,859.92 | +965.52 |
| Same B excluding $87 spares and $200 rework, cradle replacing relay computer | 4,485.16 | −374.76 |
| [Earlier dry sensitivity with cradle](README.md) | 6,022.24 | +1,537.08 |
| Reassessed dry expected | 5,380.98 | −641.26 |

The expected revision is $521.06 above reported B, $895.82 above its
scope-matched version and $2,603.42 above the checkpoint. Repricing old parts
and adding missing functions have different meanings. The original changes in
materials, drive prices and spares are visible per part with `--bridge`.

| Before tax | Fable B | Earlier dry | Expected | Expected − B | Expected − earlier |
|---|---:|---:|---:|---:|---:|
| Motion and structure | 1,687.48 | 1,842.06 | 1,704.08 | +16.60 | −137.98 |
| Frame and guards | 600.00 | 606.18 | 606.38 | +6.38 | +0.20 |
| Power and deck | 313.99 | 475.44 | 470.49 | +156.50 | −4.95 |
| Harness | 140.00 | 416.92 | 381.76 | +241.76 | −35.16 |
| Brakes and stops | 335.00 | 841.50 | 694.00 | +359.00 | −147.50 |
| Fabrication and hands | 535.45 | 810.45 | 587.45 | +52.00 | −223.00 |
| Control and fixtures | 282.30 | 282.30 | 282.30 | 0 | 0 |
| Computer mount or relay | 115.00 | 55.00 | 55.00 | −60.00 | 0 |
| Spares and rework | 287.00 | 0 | 0 | −287.00 | 0 |
| Freight and import | 220.00 | 266.00 | 217.00 | −3.00 | −49.00 |

### Which increases buy a capability?

* **Brakes and stops, +$359.** Two catch absorbers add $30 and eight lift
  switches plus alarm add $16. B's two single-NC heads and mast/radio
  allowance total $66. Three [housed two-NC stops](https://www.automationdirect.com/adc/shopping/catalog/pushbuttons_-z-_switches_-z-_indicators/emergency_stop_control_stations/sb115-015-g)
  plus a $20 pendant lead total $128, an increase of $62. The operator stays
  tethered. The six skirt switches, two brake shoes, two pitch brakes and
  existing braked lift motors are each counted once.
* **The other $251 is a fault-tolerance choice.** B's $85 c22 estimated a
  single contactor, feedback, branch protection, disconnect and reset.
  Here $39 covers the manual disconnect, reset, feedback and immediate
  hardware inhibit together, including $16 for two inhibit channels.
  Branch fuses move entirely to n14. Two [WEG contactors](https://www.automationdirect.com/adc/shopping/catalog/motor_controls/iec_magnetic_contactors/iec_contactors/cwb25-11-30c03)
  at $60 each and a $177 [IDEM relay](https://cdn.automationdirect.com/static/specs/viperscr21.pdf)
  price a secondary path that can detect failure to open, interrupt through
  an independent device after one weld and inhibit restart. These are design
  hypotheses. No standard mandates these particular purchases.
  Verify DC switching of electronic loads, coil suppression, inrush,
  contact diagnostics, cross-fault coverage and common-cause failures.
* The [local brake screen](../../design/stops.md) allows 30 ms from fault to
  engagement. The [$143 Dold](https://cdn.automationdirect.com/static/specs/safetyrelay2chestopsafetygates.pdf)
  DC relay alone takes 50 ms to release. IDEM lists 25 ms. Neither
  establishes the complete timing chain. Even the earlier [$298 relay](https://cdn.automationdirect.com/static/manuals/safetyrelays/LG5928.pdf#page=17)
  leaves sensing, switching and actual brake engagement unmeasured.
  Require an independently timed hard brake trip and pulse inhibit in every
  case. A slower secondary device is acceptable only if the complete
  single-fault response still passes. [ISO 13482](https://www.iso.org/standard/53820.html)
  and [ISO 13850](https://www.iso.org/standard/59970.html) guide review.
  No stop or protection level has been demonstrated.
* **Harness, +$241.76.** Ten moving runs cost $221.36 before any carrier.
  Four stepper circuits (6, 6, 8, 8 ft) plus two 9 ft brake/state circuits
  share 46 ft of [CF5](https://www.automationdirect.com/adc/shopping/catalog/bulk_wire_-a-_cable/600v_control_cable/automation/cf5-07-05-1)
  at $2.26/ft. Two separate 9 ft hand supplies and two 9 ft signal runs
  require 20 ft each of [2.5 mm² LUTZE](https://www.automationdirect.com/adc/shopping/catalog/bulk_wire_-a-_cable/600v_control_cable/automation/a1481404-1)
  and [four-pair Q5090](https://www.automationdirect.com/adc/shopping/catalog/bulk_wire_-a-_cable/data_-a-_communication_cable/q5090-1).
  Allow $70 for two carriers, $50.40 for twenty moving-end and twenty-two
  fixed connector pairs, $40 for the fixed loom and strain relief. Header
  pins, internal jumpers, battery leads, USB and pendant are elsewhere.
  The lengths are allowances pending a full route with wrist rotation,
  bend radii, wear, heat and fault separation. A replaceable
  [finite-life feeder](README.md) saves $30.42 before tax. One replacement
  costs more. Require demonstrated endurance and an inspection and retirement
  interval before counting that saving.
* **Power and deck, +$156.50.** Battery and servo converter change by $2.50
  together. Partitions, cooling and DIN mounting add $20 beyond deck stock.
  The $35 distribution line becomes $34 covered branch protection, $35
  restraint, shielding, bus and leads, $20 charging and lockout, adding $54.
  The remaining $80 raises c19 from $40 to $120. It comprises $18 logic
  power, $40 auxiliary rail, six $4 coil switches with suppression and $38
  shared overvoltage, inrush and regenerated-energy provision. These are
  estimates. The [24 V 2.1 A SD-50B-24](https://www.meanwell.com/Upload/PDF/SD-50/SD-50-SPEC.PDF)
  spans 19–36 V input and lists at [$41.90](https://www.trcelectronics.com/collections/dc-dc-converters-chassis-open-frame/products/mean-well-sd-50b-24).
  Two 4.5 W lift brakes leave 41.4 W nominal for four release magnets,
  relay and contactor coils before derating. Check actual combined pull-in,
  hot holding, input sag and dropout. The [12 V supply review](README.md)
  found a 13.2 V factory setpoint above the 12.6 V servo limit. Preserve
  protection until measurements can justify integrating it.

### Procurement and fabrication

* The economical route prices [12 C047 wrist servos](https://www.seeedstudio.com/STS3215-30KG-Serial-Servo-p-6340.html)
  at $22 and two [original jaw servos](https://www.robotshop.com/products/waveshare-30kg-serial-bus-servo-high-precision-torque-w-360-deg-encoder)
  at $28.34. [C047 data](https://files.seeedstudio.com/products/Feetech/108090003_FEETECH_ST-3215-C047-Datasheet.pdf)
  support nominal voltage and rated current. Check firmware, mounts,
  turnaround, load sharing and backlash. A 1 ms update does not establish
  the [750 µs jaw timing](../../evidence/wire.md). Expected carries B's
  $26 estimate. Conservative includes two shortage substitutions. Pool
  six like motors and eight like drivers. Combined US tier discounts and
  import treatment remain estimates.
* Count six pinions and three driven gears per wrist under the shared
  driven-gear hypothesis. Packaging and load sharing are unverified.
  Preserve output bearing support, paired roll drives and both mast
  catches. Only B's floating carriage gets centering springs. A keeps a
  fixed seal. Retain physical fit and inertia checks in [hand fit](hand-fit.md)
  and [tandem](tandem.md). Four installed hand bearings require one ten-pack,
  24 optical sites require 25 sensors, 44 rail nuts require five ten-packs.
  All four skids are in n13, only the caster remains in c12. Full height
  posts include extensions. Guards consume three of five [PETG spools](https://us.elegoo.com/products/rapid-petg-filament-1-75mm-colored-1kg?variant=44479775375463).
* Reconstruct c46's $120 for both hands as $36 stock and two shared $43
  finishing hours. The [$43 external rate](https://services.rpi.edu/TDClient/277/Portal/KB/Article/20271/MultiMedia-Services-Machine-Shop-Fabrication-Machining)
  is a reference, with no quote or eligibility established. The expected
  case adds one hour of joint registration. Economical requires pre-bored
  carriers. Conservative tests extra setups and outside inspection.
  Owner assembly covers ordinary cutting and fitting. The
  [seat residual](../../evidence/pinwindow.md) is a conditional tolerance
  after selection. It provides no basis to order micron machining on all
  parts. Verify alignment, preload, backlash and retention on actual parts.
* Expected freight assumes $32 for long guides, eight $10 ordinary parcels,
  two $26 motor shipments, $35 import handling on the uncovered lift
  order and $18 battery freight. Economical combines one parcel and assumes
  local batteries. Conservative allows higher ordinary postage and import
  cost. No second duty allowance on a price already including tariffs.
  [Seeed's shipping program](https://www.seeedstudio.com/blog/2025/04/16/navigating-u-s-tariff-changes-a-makers-essential-guide/)
  and profile shipping both require actual eligibility.

## Conditional lower-cost structure

| Cumulative replacement | Economical | Expected |
|---|---:|---:|
| Unchanged slotted posts | 5,142.37 | 5,380.98 |
| Closed posts, continuous tapped backing bars and one extra $32 parcel | 5,097.05 | 5,335.66 |
| Co-order four arm blanks | 5,056.66 | 5,295.27 |
| Owner also supplies both hours of qualified hand finishing | **4,963.78** | **5,202.39** |

[6063-T5 tube](https://www.myaluminumsupply.com/cart/index.php?cPath=5&main_page=index)
and [6061-T6 square bar](https://www.myaluminumsupply.com/cart/index.php?cPath=12&main_page=index)
replace the $108.24 mast profiles and $41.25 slot nuts. Two 5 ft lengths
each of 1¾ in square tube with ⅛ in walls and ½ in solid square backer cost
$77.90. Each yields 1,320 mm plus 201 mm after a 3 mm kerf. Keep two rails,
four carriages, end supports, foot reinforcement, guards and the upper tie.
The [supplier policy](https://www.myaluminumsupply.com/cart/returns.php)
permits the proposed parcel lengths. The $32 allowance is unquoted.

The provisional [15 mm rail pattern](https://hiwin.com/wp-content/uploads/2026/08/HIWIN-Linear-Guideway-Catalog-1.pdf#page=45)
has 22 M4 holes per post at 60 mm, leaving 60 mm total end margin.
Budget 44 deburred 4.5 mm front clearances and 44 tapped holes in two
removable backers. Keep continuous support under the rail. With 9.7 mm
of rail under the screw head and 3.175 mm wall, a 16 mm screw reaches
only about 3.1 mm into the backer. A 20 mm candidate reaches about 7.1 mm.
Verify the actual pattern, screw fit, thread strength, straightness,
resistance to slip, bending and local bearing before assuming DIY fit.
No added machining or alignment charge is included.

At the [existing 20.43 N m load](README.md), the ideal tube second moment
drops from 14.97 to 14.35 cm⁴ through a single front hole. Applying that
weak section along the whole cantilever predicts 1.93 mm hand droop versus
2.05 mm with [slotted posts](https://cdn.automationdirect.com/static/specs/sureframe40series.pdf).
Gross tube, backer and guide total 4.36 kg per post versus 5.10 kg, reducing
the pair by 1.49 kg. No stiffness credit for the bar. Corner radii, tolerance,
joint compliance, cutouts and stress concentration are missing. Recheck
rail binding, minimum tip margin with the lighter posts, and clearance at
+2.23 mm each side and 59.45 mm total depth with rail.

One 5 ft stick of 1¼ in square × 1/16 in wall tube costs $10.60. Four
365 mm links leave 52 mm after four 3 mm kerfs. Ideal bending stiffness
falls 1%, each link loses 32 g and needs 0.875 mm more room on each side.
Acceptance requires new clamp, wall-crush, collision, inertia and payload
checks. Changing the mounting stack or adding precision services can consume
the entire **$36.22** remaining in the cheapest route. The same protective
hardware remains throughout. Equal safety and manufacturability are open.

## Replay

[Quantities and assignments](reassessment.csv) use `B` for an unchanged
Fable B unit rate and `L` for the [prior](bom.csv) [lean substitution](substitutions.csv).
`@` names a [reviewed listing](review_sources.csv). Numeric inputs are
engineering estimates. Quantities separated by slashes follow the table
order. A purchase count `=` equals required units. Unit prices retain
precision through calculation. The installed bill includes unavoidable
pack residuals. The 2026-12-16 UTC price snapshots establish asking prices
only. No purchases, physical tests or vendor contacts.

```sh
python -m hardware.cx_cost.reassess
python -m hardware.cx_cost.reassess --items
python -m hardware.cx_cost.reassess --bridge
python -m hardware.cx_cost.reassess --json
python -m hardware.cx_cost.frame_option
python -m unittest discover -s tests -p 'test_cx_reassess.py'
```
