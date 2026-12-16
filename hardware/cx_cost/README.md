# What a two-arm robot would cost to build

Desk audit, 2026-12-16 UTC. **No qualified design under USD 5,000 yet.** I reproduce
Fable's $4,859.92 arithmetic. Changing its wiring assumption alone to a
priced moving harness plus estimated terminations and carriers gives
$5,158.99. My lean dry scenario costs **$6,022.24 delivered** before
wet protection, unrestricted travel, verified fault handling or qualification.
These are purchasing scenarios. None is a quote, an expected cost for a
qualified robot, a physical result or authorization to build.

## Repeat the comparison

From the repository root, with Bash for the optional last command. The first
four commands work without any Fable checkout. The last checks a SHA-256
and all 89 extracted rows against the committed JSON without running Fable.

```bash
python -m hardware.cx_cost.audit
python -m hardware.cx_cost.audit --tax 0.08 --json
python -m hardware.cx_cost.screen
python -m unittest tests.test_cx_cost
python -m hardware.cx_cost.audit --verify-fable <(git show 9824e719022a6a34198d291a9e92998af14a4aaa:fable/design/bom.json)
```

[reference.csv](reference.csv) is a numeric extract from
[Fable's bill](https://github.com/Gaelium/humanoid/blob/9824e719022a6a34198d291a9e92998af14a4aaa/fable/design/bom.json).
[Their scope and engineering assumptions](https://github.com/Gaelium/humanoid/blob/9824e719022a6a34198d291a9e92998af14a4aaa/FABLE_COST.md)
use letters for cost cases independently of the controller comparison matrix.
Their original $2,500 target is obsolete.

* The checkpoint's [pooled belt](../BOM.md) $2,491.30 becomes
  $2,693.06 with two economy hands and $2,736.10 with optical readout.
  Outboard posts add $29.91 and the camera mount adds $11.55, giving
  $2,777.56. The checkpoint rounds after summing unrounded parts.
* Fable R reprices those 58 lines at $3,894.40 delivered. A costs $3,475.58
  for **one** arm. C with CAN, lithium and two views costs $5,907.61.
* Fable B has 76 active lines. Goods $4,296.22 plus $343.70 tax and
  $220 freight leave just $140.08 under the new ceiling. Fable labels
  $1,409.22 public listings, $1,905 catalogue estimates and $1,202 guesses
  including freight. The all-low and all-high totals of $3,139.73 and
  $8,609.06 are scenarios, without probabilities. Removing its $200 rework,
  $87 spare kit and $115 relay computer gives $4,425.76 for a provisional
  tethered repeat build before correcting any of the remaining lines.

## Independent bill in delivered US dollars

[bom.csv](bom.csv) links each replacement to its Fable B ID, with blank IDs
for new scope. [substitutions.csv](substitutions.csv) replaces exact items in
successive layers. Prices and stock are public snapshots on the indicated
UTC date. The lean $5,329.85 goods subtotal consists of $1,605.22 at posted
prices, $1,930.63 in revised estimates and $1,794 carried from Fable. This
last amount has no independent price confirmation. For example, [RobotShop](https://www.robotshop.com/products/waveshare-30kg-serial-bus-servo-high-precision-torque-w-360-deg-encoder)
showed only 12 of 14 required servos at $28.34 with tariffs included.
Two more rely on a $39.95 indexed price. The [braked lifts](https://www.omc-stepperonline.com/nema-23-stepper-motor-2-0nm-283-22oz-in-with-24v-4-5w-electromagnetic-brake-23hs30-5004d-b280)
showed five in China. The 200 N cm torque figure is easy to misread as stock.

| Dry two-arm scope | Tethered repeat | Laptop cradle repeat | First build with cradle | First plus tools and spares |
|---|---:|---:|---:|---:|
| Sensitivity, 80/20, premium cable and generic DC contactor allowance | 6,740.42 | 6,799.82 | 7,290.06 | 7,694.96 |
| Consolidated, SureFrame, continuous bend cable, WEG and 30 A converter | 6,311.92 | 6,371.32 | 6,861.56 | 7,266.46 |
| Lean, same hardware with tier prices and lower shop rate | 5,962.84 | 6,022.24 | 6,423.92 | 6,828.81 |
| Replaceable silicone feeder, unknown flex life | 5,929.98 | 5,989.38 | 6,391.06 | 6,795.96 |

Assume owner laptop, ZED Mini, vacuum, Swiffer, printer access and assembly
labor. Both camera options keep a wired supervisory stop. Lean assumes 8%
tax on goods and machining ($426.39), then $266 untaxed for delivery to
the contiguous US. Allow $32 long rail, $104 small parcels and shop return,
$52 overseas and shortage parcels, $18 battery, $60 uncovered import costs.
No added tariff on prices already including it. Delivery eligibility, duty,
actual tax base, combined quantity tiers and order minimums remain uncertain.
One tax percentage point changes lean by $53.30. First build adds $346 in
rework, fixtures and setup plus $28 freight. Optional basic tools add $260
and spares $114.90 before tax.

| Change from Fable B to lean repeat, before tax and freight | USD |
|---|---:|
| Separate spares and rework, substitute cradle for relay | −347.00 |
| Frame, camera supports and mast revision | +6.18 |
| Moving harness, terminations and two carriers | +276.92 |
| Stops, feedback, limits and catches | +506.50 |
| Shop time, blanks and shims after crediting old fabrication | +275.00 |
| Power, distribution, cooling and enclosure | +161.45 |
| Drives, rails, wheels, reduction parts and skids | +154.58 |
| **Goods difference** | **+1,033.63** |

To clear the strict cap at these rates requires **$946.53 less merchandise**
even before pricing open work. Moving every carried line to Fable's low
gives $5,240.86. Free repeat machining alone gives $5,650.72. Raising
unquoted goods by 25% gives $7,027.88. Restoring an $84 external shop rate
gives $6,376.48. The lean eight repeat hours (two for arm and rail datums,
four for both hands and two for inspection) assume shared setups and
selective fitting. [RPI](https://services.rpi.edu/TDClient/277/Portal/KB/Article/20271/MultiMedia-Services-Machine-Shop-Fabrication-Machining)
lists $43 per outside hour and [Iowa State](https://www.chem.iastate.edu/services/machineshop)
$84. Neither has accepted the job. The [seat study](../../evidence/pinwindow.md)
assumes a ±5 µm residual after measurement. The [MGN9H assessment](../../evidence/gear.md)
fails its impact screen at 0.434 versus 1/3. Longer shop time and redesign
are material risks.

## Mechanical checks that can change the design

1. **Stroke and compliance.** The two [HG15 reference blocks](https://hiwin.com/wp-content/uploads/2026/08/HIWIN-Linear-Guideway-Catalog-1.pdf#page=41)
   occupy 122.8 mm. For a centered carriage travelling from z = 170 to
   1,300 mm on z = 100 to 1,365 mm support, only 8.6 and 3.6 mm remain
   before block separation, buffers or catches. Try 1,320 mm support from
   75 to 1,395 mm, 8 mm block spacing and a 30 mm shorter camera riser.
   That leaves 29.6 mm at either end. Check lower counterweight travel,
   [7.76 mm selected tire gap](../access.md), access and guards in CAD first.
2. **Mast load.** Following Fable §4.2, use 1.93, 0.70, 1.05 and 0.60 kg
   at 0.18, 0.55, 0.80 and 0.85 m. The 20.43 N m pure moment over a free
   1.1 m gives hand droop of 0.85 ML/EI at E = 69 GPa. Using catalogue
   section properties and adding 1.45 kg/m rail mass gives the following.
   Ignore rail stiffening, base flexibility, fasteners and dynamics in this
   first check. Relative to 1.53 kg modeled per post, lean adds about
   7.15 kg across both. Recompute support reactions, collision margins,
   base effort and loaded pose errors with the full moving mass schedule.

| Post | Length mm | Post plus rail kg | Droop at hand, strong / weak mm |
|---|---:|---:|---:|
| [20-2040](https://8020.net/20-2040.html) | 1265 | 2.80 | 6.10 / 22.82 |
| [40-4040](https://8020.net/40-4040.html) | 1265 | 4.82 | 2.01 / 2.01 |
| [SureFrame 40-4040C](https://cdn.automationdirect.com/static/catalog/images/product-pdf/ATR-Aluminum-TSlotted-Rails.pdf#page=93) | 1320 | 5.10 | 2.05 / 2.05 |
| [2 inch square tube, 0.125 inch wall](https://www.aircraftspruce.com/catalog/mepages/alumtubing-sq.php) | 1320 | 4.11 | 1.21 / 1.21 |

The heavier 1.455 kg hand estimate increases lean droop to 2.37 mm.
The closed tube merits a packaging comparison at +$11.62 stock with
finishing still open. Its 50.8 mm section plus 15 mm rail already consumes
65.8 mm versus the 54 mm modeled post.

3. **Deck packing.** A 492 × 360 mm deck with a 30 mm perimeter leaves
   129,600 mm². Two [AGMs](https://www.mightymaxbattery.com/shop/12v-sla-batteries/ml12-12-12v-12ah-f2-battery-replaces-wka12-12f2-genuine/),
   four horizontal motor bodies, converter and eight [DM542T](https://www.omc-stepperonline.com/download/DM542T_V4.0_user_manual.pdf)
   drivers on their broad face exceed that layer by 7,282 mm². Drivers
   mounted on edge with 12 mm allowance each leave 28,590 mm² before
   protection devices, wires, cooling or service space. This area check
   rejects one layout. A valid 3D layout is still missing. Check the
   57 mm square arm motors against the 52 mm nominal collision capsule
   and include 15–20 mm arm padding in future plans.
4. **Palm and forearm.** Fable [flatmixed](https://github.com/Gaelium/humanoid/blob/9824e719022a6a34198d291a9e92998af14a4aaa/fable/hardware.py)
   gives hand A a 48 × 132 × 48 mm palm, 34.2 × 136 × 52 mm carrier and
   44 × 16 × 48 mm pads versus 104 mm deep pads. The [checkpoint boxes](../../robot/package.py)
   for two 45.4 mm roll drives and the 52.4 mm protected jaw sweep need
   143.2 mm even with zero gaps on the floating-carriage envelope.
   Hand A fixes the jaw motor axially. Its three in-plane drive boxes
   still need 136.2 mm with no gaps. Each fixed drive protrudes 8.2 mm beyond
   the slim palm. Relocated yaw housing ends 112 mm before the belt case.
   A new transmission and guard path is needed. Compiling homesone index 2
   leaves forearm mass fixed but changes the center of mass by 38.17 mm
   along x and 26.87 mm along z in magnitude. Two principal inertias
   rise from 0.01119 and 0.01089 to 0.01683 and 0.01679 kg m². No isolated
   geometry benefit or physical interchangeability follows from this edit.
5. **Drive evidence.** Fable's 5.335 N m mop objection refers to a superseded
   drive. The [later 44/20 pitch and 1.4× stroke time](../../design/drives.md)
   pass 36 selected simulated checks at 5 ms, with just 0.0597 N m minimum
   modeled reserve. Unverified paired load sharing, backlash and speed
   still block release. With 20 teeth at 5 mm pitch, 2 to 1 reduction
   and 85% efficiency the lift needs 0.693 / 0.992 N m at 216 rpm for
   74 / 106 N at 180 mm/s. The DM542T's 3.2 A RMS maximum underdrives
   the 5 A lift. Confirm a loaded speed curve. The holding brake rating
   establishes no dynamic stopping performance.

## Wiring, power and fault containment

* The consolidated $234.92 of moving cable covers four 8 ft motor runs
  and two 10 ft brake and state runs of [CF5 0.75 mm²](https://cdn.automationdirect.com/static/catalogs/cbl-cable-and-wire.pdf#page=179),
  two 10 ft [2.5 mm² feeders](https://cdn.automationdirect.com/static/specs/lutzeflexingcable.pdf#page=8)
  and two 10 ft [shielded four-pair Q5090](https://cdn.automationdirect.com/static/specs/q5090cable.pdf)
  signal runs. Add $182 for carriers, connector pairs and fixed wiring.
  The higher-price variant uses $364.52 in moving cable. Lean stock weighs
  2.73 kg, with moving fraction still unknown. A minimum 73.66 mm bend
  radius implies a 147 mm loop centerline diameter. Torsion transitions
  and flex-cycle endurance in the installed routing remain open.
* A replaceable feeder of [12 AWG silicone](https://powerwerx.com/silicone-wire-12-awg-25-ft-red)
  with sleeve and terminals saves only $30.42 before tax. One replacement
  pair exceeds the saving. Keep brake and signal paths separate. There is
  no established service interval. A future comparison would cycle the
  actual bend route under load and inspect for chafing, dropouts and
  resistance drift. A provisional retirement limit of one quarter of the
  shortest demonstrated life would need fleet variability and fault review.
* Three local serial buses remain a hypothesis. [Raw packet times](../../evidence/wire.md)
  allow 1,340 µs per six-servo wrist within 2 ms and 460 µs per two jaws
  within 750 µs. Differential links, local bus conversion and sensor
  transport need a complete pin map, turnaround, latency and retry budget.
* **The converter factory setting exceeds the servo limit.** The
  [Orion 24/12-30](https://www.victronenergy.com/upload/documents/Datasheet-Orion-DC-DC-converters-high-power%2C-non-isolated-latest-models-EN.pdf)
  defaults to 13.2 V against [12.6 V maximum](https://docs.waveshare.com/ST3215_Servo).
  Require a verified 12 V operating range, independent overvoltage protection,
  coordinated branch fusing, measured inrush, brownout response, transients
  and regenerative energy handling. Fourteen servos sum to 12.6 A rated
  and 37.8 A stalled. Neither predicts battery demand. At 55 °C derating,
  30 A continuous falls to 16.5 A. The 40 A maximum has no established
  fault duration. Saving $8.26 via the [discontinued 25 A model](https://shop.pkys.com/Victron-Energy-ORI241225020-Orion-2412-25A-DC-DC-Converter_p_1697.html)
  sacrifices margin. A 10 ft 2.5 mm² copper circuit at 6.3 A drops about
  0.269 V round trip at assumed 0.0175 Ω mm²/m before heat and connectors.
* [Fable fxsafety01](https://github.com/Gaelium/humanoid/blob/9824e719022a6a34198d291a9e92998af14a4aaa/fable/evidence/fxsafety01.json)
  uses simulation and idealized observations. The stepper driver has no
  torque telemetry. Keep the [independent stop and catch requirements](../../design/stops.md).
  Cost three two-channel heads, hardware stop logic, monitored DC
  interruption, guarded catches, spring braking and lockout. The
  [Dold immediate outputs](https://cdn.automationdirect.com/static/manuals/safetyrelays/LG5928.pdf#page=17)
  and [WEG CWB25](https://static.weg.net/medias/downloadcenter/h10/h7f/WEG-CWB-contactors-50041278-en.pdf#page=36)
  are price proxies. DC-3 current ratings alone cannot qualify electronic
  loads or contacts under inrush. Average release times omit other
  delays, including [coil suppression effects](https://www.albrightinternational.com/wpcms/wp-content/uploads/2020/08/SW80-Data-Sheet.pdf).
  At 0.12 m/s downward, free fall takes 8.01 mm in 30 ms and 18.26 mm
  in 50 ms before arrest. The latter already exceeds the 15 mm screen.
  An independent fast brake path and measured worst-case chain are unresolved.
  Use [ISO 13482](https://www.iso.org/standard/53820.html),
  [ISO/TR 23482-1](https://www.iso.org/standard/71564.html) and
  [ISO 13850](https://www.iso.org/standard/59970.html) for review scope.
  No safe contact, certification or occupied-space operation is established.

## Next decisions

Preserve both roll drives, independently supported arm outputs and all
protection objectives. First check a narrower pad with the existing palm
and a complete mast and deck layout including the moving harness. The largest
cost questions are protection, wiring and precision fabrication. Obtain
dimensioned designs and a tolerance budget before assigning savings.

A [10 to 1 planetary gearbox](https://www.omc-stepperonline.com/eg-series-planetary-gearbox-gear-ratio-10-1-backlash-15-arc-min-for-6-35mm-shaft-nema-23-stepper-motor-eg23-g10-d6)
at $34.09 plus $5.97 US surcharge exceeds the $38 belt allowance and its
15 arcminute limit permits 4.36 mrad versus 3.5 modeled. Four [DM4340P](https://www.seeedstudio.com/DM4340P-Actuator-p-6663.html)
CAN drives add $406.43 with output supports and pulse controller retained.
Torque telemetry could improve diagnosis. Fit, real sensing performance,
redesigned wiring and import costs remain open.

The [existing Mini](https://docs.stereolabs.com/docs/products/cameras/zed/specifications)
requires USB 3 and compatible NVIDIA processing. Use the owner's laptop
directly in planning. A $55 cradle presumes the laptop's own battery and
requires fall, vibration, thermal and payload checks. Fable n19 cited a
Gemini 2. The [Gemini 335](https://store.orbbec.com/products/gemini-335)
showed $264 sold out, or +$301.32 with a mount and tax before shipping.
Defer a second view pending camera-guided evidence.

The JSON keeps qualified cost null. Open rows cover wet protection,
remote stops, people and stair hazards, unresolved fault mechanisms,
extra fabrication, lifecycle cost and independent verification. No
supplier contact, purchase or physical work was performed.
