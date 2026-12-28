# One-build cost · 2026-12-12 USD

Planning estimates for US delivery. No purchases, binding quotes or stock reservations.
The belt build with added spring brakes is the working choice. CAN replaces all four horizontal drives.
These figures retain the first jaw allowance. See [F39f hand costs](hand-cost.md) before using these totals.

| Cost | Belt with US stock | Same belt design, pooled import | CAN |
|---|---:|---:|---:|
| Arms | $850.26 | $809.26 | $1,180.82 |
| Lift | $321.70 | $321.70 | $321.70 |
| Base | $225.24 | $194.26 | $225.24 |
| Frame | $192.00 | $192.00 | $192.00 |
| Power | $283.99 | $283.99 | $283.99 |
| Safety | $184.36 | $184.36 | $184.36 |
| Control | $123.30 | $123.30 | $105.30 |
| Fixtures | $59.00 | $59.00 | $59.00 |
| Subtotal | $2,239.85 | $2,167.87 | $2,552.41 |
| Tax | $179.19 | $173.43 | $204.19 |
| Freight | $125.00 | $150.00 | $125.00 |
| Total | $2,544.04 | $2,491.30 | $2,881.60 |
| Of subtotal, estimated lines | $1,170.00 | $1,170.00 | $956.00 |
| Adverse estimate | $2,934.94 | $2,882.20 | $3,214.72 |

CAN adds $337.56 delivered. The US-stock belt case exceeds target by $44.04.
Adding the [holding hardware](../design/stops.md) to the $2,481.01 R1 estimate costs
$63.03 delivered. Do not drop these functions to save money.
Both belt columns specify the same parts. The second substitutes the supplier’s direct
five-unit prices of $14.09 for six 23HE30 motors and $19.02 for eight DM542Ts.
Allow $150 pooled shipping and duties. It fits only up to $158.70
combined freight and duties with all other inputs fixed. The first column uses $125.
Neither allowance is quoted. A higher landed price would erase the savings.

Freight includes a pooled import/warehouse allowance. Tax is an assumed 8% on merchandise.
The adverse column calculation adds 25% to unquoted estimates and $75 to freight before
applying merchandise tax. It is a scenario, not a confidence interval. No allowance
for independent certification or contractor labor. Tools, camera, printer access, laptop
and assembly labor are supplied. The laptop remains offboard. The electronics budget covers
local microcontrollers and a radio link. No onboard GPU or second depth camera.

## Source ledger

Catalog references for estimates identify sourcing channels only. Verify exact fit, pack count,
stock, freight, duties and DC ratings before release. A search or distributor family link
does not constitute a supplier quote. Recalculate with `python -m scripts.bom`.

### Shared parts

| Item | Qty | Each | Extended | Basis | Availability |
|---|---:|---:|---:|---|---|
| [Waveshare ST3215 12 V SKU 22414 two per wrist axis and one per jaw pair](https://www.waveshare.com/st3215-servo.htm?sku=22414) | 14 | $20.63 | $288.82 | listed 4+ tier | variant stock unconfirmed |
| [365 mm pitch links from 30x30x2 mm aluminum square tube](https://www.onlinemetals.com/en/buy/aluminum-square-tube) | 4 | $8.00 | $32.00 | estimate | local metal stock |
| [Wrist gears timing belts pins and bearing pairs per hand](https://www.sdp-si.com/) | 2 | $34.00 | $68.00 | estimate | quote required |
| [6 mm aluminum joint plates and bearing support material hand drilled](https://www.onlinemetals.com/) | 1 | $58.00 | $58.00 | estimate | local cut stock |
| [Jaw racks pinions screw guides pads springs per pair](https://www.mcmaster.com/) | 2 | $17.00 | $34.00 | estimate | print and stock |
| [23HS30-5004D-B280 braked NEMA23 operated below rated current](https://www.omc-stepperonline.com/nema-23-stepper-motor-2-0nm-283-22oz-in-with-24v-4-5w-electromagnetic-brake-23hs30-5004d-b280) | 2 | $40.90 | $81.80 | listed | in stock warehouse surcharge pending |
| [HSR15 1500 mm two profiled rails and four blocks](https://www.vevor.com/linear-guide-rail-c_10531/15-1500mm-2-x-linear-guideway-rail-4-x-square-type-bearing-block-hgh-15ca-p_010407324347) | 1 | $107.90 | $107.90 | listed | verify pack count listing inconsistent |
| [15 mm 5M belt idlers clamps reduction and output per lift](https://www.sdp-si.com/) | 2 | $28.00 | $56.00 | estimate | quote required |
| [Independent carriage catch steel strip pawl and springs](https://www.mcmaster.com/) | 2 | $16.00 | $32.00 | estimate | shop fabricated |
| [23HE30-2804S 2.8 A NEMA23 wheel drive](https://www.omc-stepperonline.com/e-series-nema-23-bipolar-1-8deg-1-9nm-269oz-in-2-8a-3-2v-57x57x76mm-4-wires-23he30-2804s) | 2 | $19.10 | $38.20 | base plus US warehouse | in stock at check |
| [DM542T 18-50 V drivers for both lifts and wheels](https://www.omc-stepperonline.com/digital-stepper-driver-1-0-4-2a-20-50vdc-for-nema-17-23-24-stepper-motor-dm542t) | 4 | $24.26 | $97.04 | listed plus US warehouse | in stock at check |
| [170 mm rubber wheels 4 to 1 reductions stub axles and bearings](https://www.mcmaster.com/) | 2 | $34.00 | $68.00 | estimate | stock sizes need fit check |
| [Rear 100 mm caster and two low anti-tip skids](https://www.harborfreight.com/) | 1 | $22.00 | $22.00 | estimate | local supply |
| [2040 extrusion for base posts and ties 5.6 m](https://www.tnutz.com/product/exm-2040/) | 1 | $89.00 | $89.00 | estimate | cut lengths need quote |
| [Brackets fasteners T nuts inserts standoffs and guards](https://www.tnutz.com/) | 1 | $63.00 | $63.00 | estimate | assorted |
| [PETG 1 kg 1.75 mm](https://us.polymaker.com/) | 2 | $20.00 | $40.00 | estimate | local filament |
| [ML12-12 AGM F2 batteries matched pair 12 V 12 Ah each](https://www.homedepot.com/p/327887659) | 1 | $54.99 | $54.99 | listed pair | location dependent |
| [JAC0224-C 24 V 2 A external AGM charger](https://www.batterystuff.com/battery-chargers/24-volt/schauer-chargers-24v-2-amp-smart-charger-jac0891-34.html) | 1 | $64.00 | $64.00 | regular list | verify connector |
| [Orion 24/12-25 adjustable ORI241225020 set to 12.0 V](https://latam.victronenergy.com/wp-content/uploads/2026/10/Pricelist-Victron-2026-Q4-USD-C.pdf) | 1 | $69.00 | $69.00 | 2026 Q4 USD list | distribution stock unknown |
| [5 V logic regulator regulated brake supply DC switching and transient clamps](https://www.digikey.com/) | 1 | $28.00 | $28.00 | estimate | selection pending |
| [Wire mains-free harness covers chain cable lugs glands connectors and strain relief](https://www.digikey.com/) | 1 | $68.00 | $68.00 | estimate | quote required |
| [GCX3136 latching NC emergency stop on base and wired pendant](https://www.automationdirect.com/adc/shopping/catalog/pushbuttons_-z-_switches_-z-_indicators/emergency_stop_pushbuttons/gcx3136) | 2 | $15.50 | $31.00 | listed | verify stock |
| [24 V coil DC-rated contactor auxiliary feedback reset switch branch protection and disconnect](https://www.digikey.com/) | 1 | $73.00 | $73.00 | estimate | ratings require review |
| [Bumper strip switches redundant end limits and alarm](https://www.digikey.com/) | 1 | $22.00 | $22.00 | estimate | selection pending |
| [ESP32-S3 Feather 5323 local motion and transport](https://www.adafruit.com/product/5323) | 1 | $17.50 | $17.50 | listed | verify stock |
| [CAN TTL step level buffers local watchdog PCBs and connectors](https://www.digikey.com/) | 1 | $32.00 | $32.00 | estimate | selection pending |
| [Magnetic encoder breakout and magnet at each wheel and lift output](https://www.adafruit.com/) | 4 | $5.00 | $20.00 | estimate | commodity |
| [50 kg single point load cell Phidgets 3135 one per wrist](https://www.phidgets.com/?prodid=226) | 2 | $7.00 | $14.00 | listed | 40 in stock 27 December 2026. Totals above still hold $7.90 for the cells of the first design |
| [NAU7802 bridge ADC one per hand](https://www.adafruit.com/product/4538) | 2 | $5.95 | $11.90 | listed | verify stock |
| [Contact switches and pressure strips for two grippers](https://www.digikey.com/) | 1 | $16.00 | $16.00 | estimate | quote required |
| [Dock saddles passive mop spring removable stops and markings](https://www.mcmaster.com/) | 1 | $21.00 | $21.00 | estimate | printer plus stock |
| [Separate food and floor sleeves brush scrubber drip tray rack hooks edge bevel and folding mat](https://www.homedepot.com/) | 1 | $38.00 | $38.00 | estimate | local supply |
| [1.8 kg captive steel counterweight guard sheave and rated secondary cable per lift](https://www.mcmaster.com/) | 2 | $22.00 | $44.00 | estimate | local steel and hardware |

### Added spring brakes

| Item | Qty | Each | Extended | Basis | Availability |
|---|---:|---:|---:|---|---|
| [Baomain BM-P25-20 DC 24 V holding electromagnet for manual release latches](https://baomain.com/products/bm-p-25-20) | 4 | $6.59 | $26.36 | listing family price | 92 shown family verify 24 V price and thermal duty |
| [Spring applied tire shoe and arm with armature spring pad switch and pivot per wheel](https://www.mcmaster.com/) | 2 | $7.00 | $14.00 | estimate | shop-built from stock requires jig test |
| [Pitch holding caliper with two friction faces spring armature position switch and pivot per wrist](https://www.mcmaster.com/) | 2 | $9.00 | $18.00 | estimate | shop-built from stock requires jig test |

### Belt only

| Item | Qty | Each | Extended | Basis | Availability |
|---|---:|---:|---:|---|---|
| [23HE30-2804S horizontal motors](https://www.omc-stepperonline.com/e-series-nema-23-bipolar-1-8deg-1-9nm-269oz-in-2-8a-3-2v-57x57x76mm-4-wires-23he30-2804s) | 4 | $19.10 | $76.40 | base plus US warehouse | in stock at check |
| [DM542T step drives for horizontal motors](https://www.omc-stepperonline.com/digital-stepper-driver-1-0-4-2a-20-50vdc-for-nema-17-23-24-stepper-motor-dm542t) | 4 | $24.26 | $97.04 | listed plus US warehouse | in stock at check |
| [Two-stage HTD 3M pair of 15 mm belts two small alloy pulleys printed large pulleys](https://www.sdp-si.com/) | 4 | $22.00 | $88.00 | estimate | bulk online quote required |
| [Preloaded spindle and jackshaft with steel stock bearings collars and shims](https://www.mcmaster.com/) | 4 | $21.00 | $84.00 | estimate | shop assembly |
| [Output magnetic encoder breakout and magnet](https://www.adafruit.com/) | 4 | $6.00 | $24.00 | estimate | commodity |
| [Extra step buffer and second local pulse processor](https://www.adafruit.com/product/5323) | 1 | $18.00 | $18.00 | estimate | verify stock |

### CAN only

| Item | Qty | Each | Extended | Basis | Availability |
|---|---:|---:|---:|---|---|
| [Damiao DM-J4340P-2EC 24 V CAN dual encoder 100028898](https://www.seeedstudio.com/DM4340P-Actuator-p-6663.html) | 4 | $175.00 | $700.00 | listed | stock not shown |

## Separate expenses

Allow $10–25 for an initial scale if none is available, $15–35 in extra trial filament,
$15–40 in sacrificial belts and pads and $20–60 for a spare test bracket. These are
optional prototype iterations. Reusable build parts stay in the table once.
Plan $4–12 per replacement pad/sleeve set plus ordinary cleaning supplies and the
existing vacuum's consumables. Replacement intervals, electricity and battery life
are unknown pending endurance tests. Optional extra camera and certified safety
equipment have no quote. Safety functions for the proposed supervised prototype
remain in the base subtotal. No consumer deployment is assumed.

See [G2 floor reach](access.md) for the three architecture
changes against the provisional full reader scenario. The
outboard alternative adds $29.91 in estimated frame and loom
cost if it reuses the current drive and rail system.
