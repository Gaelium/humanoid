# Rear cable paths and repeat-build cost · cxloom01 · 2026-12-16 UTC

**Reserve space for flexible leads in every future plan.** The proposed rear
carrier and a moving bracket clear all 26 distinct recorded paths under a
specified interpolation. Two legal joint poses can hit new hardware. Retain
the deck-mounted drives. A driver shelf takes away reach and buys no cable
savings at actual purchase lengths. Defer physical release.

## Cost of routing both arms

This is a sensitivity to the [reassessment](reassessment.md), keeping its
two-arm scope, tax, protective functions, owner laptop and ZED, printer and
assembly assumptions. All USD include 8% tax on merchandise plus $221 or
$249 freight, including the extra long-stock parcel. Freight is estimated.
The [order table](harness_parts.csv) records pack size, US asking prices,
stock notes and links checked 2026-12-16 UTC.

| Cumulative change | Economical | Expected | Economical with owner hand finishing |
|---|---:|---:|---:|
| Closed posts with backers and four link blanks | 5,056.66 | 5,295.27 | 4,963.78 |
| Fixed panels, combined PETG order and cheaper cuts on old lengths | 4,982.27 | 5,220.88 | — |
| Replace that old cable estimate with routed inboard fixed ends | **5,017.86** | **5,256.47** | **4,924.98** |
| Alternative outboard fixed ends | 5,028.61 | 5,267.22 | 4,935.73 |
| Alternative driver shelf with inboard fixed ends | 5,031.04 | 5,269.65 | 4,938.16 |

The expected inboard case includes $4,636.55 goods, $370.92 tax and $249
freight. Even if the owner supplies the $86 finishing operation, expected
delivered is $5,163.59. The $4,924.98 case leaves $75.02 for every uncovered
change. Keep the three original estimates and Fable's $4,859.92 provisional
baseline unchanged. Complete installed cost is unknown. Prototype stock,
tools, spare kit and rework stay outside recurring cost as in the reassessment.

* Use two fixed [GCX3131](https://www.automationdirect.com/pn/GCX3131)
  panel operators, one [two-pack of additional normally closed contacts](https://www.automationdirect.com/pn/ECX1030-2)
  and two [yellow legends](https://www.automationdirect.com/pn/ECX1651) at
  $39.25 in place of two $36 enclosed stations. Retain the enclosed pendant
  and its cable. Verify the [contact arrangement](https://cdn.automationdirect.com/static/specs/gcx22mmreplace.pdf#page=5),
  [operator](https://cdn.automationdirect.com/static/specs/plastic22mmmush.pdf),
  positive opening of **both** circuits, marking, access and sealed backing.
  A 60 mm legend needs a wider panel than the 44.45 mm post. This saving
  assumes panels can be formed from stock already allowed. A new enclosure,
  inaccessible button or loss of direct action invalidates it.
* Combine [five kilograms of PETG](https://us.elegoo.com/products/rapid-petg-filament-1-75mm-colored-1kg?variant=44479775375463)
  into one $62.99 pack in place of $69.95 in singles. Check colors and
  material quality. At the original 46 ft estimate,
  [TKD 1504612](https://www.digikey.com/en/products/detail/tkd-kabel/1504612/28867972)
  at $1.626 per ft appears to save another $29.16 before tax. That length
  is too short even for just the moving 0.75 mm² runs in this design.
* Remove **once** the $261.36 in stepper, brake, hand power, data and
  general fixed wire. Keep the $70 estimated pair of carriers and $50.40
  connector allowance unchanged. Replace the removed lines with the table
  below. This adds $3.79 before tax inboard. A 100 ft spool covers 98 ft,
  retaining four working conductors per 5G cable and reserving green/yellow.
  Outboard requires 101 ft, so buy a supplemental two-foot fixed run.
  No splice in a bend. The price advantage depends on the 100 ft pack.
  The order assumes continuous stock with cuts made at assembly.

| Inboard circuit | Both sides required | Purchase | USD |
|---|---:|---:|---:|
| Two stepper feeds per arm, pitch brake and feedback, plus fixed runs | 55 + 43 ft | 100 ft TKD | 90.45 |
| One shared wrist and jaw servo power lead per arm | 23 ft total | 23 ft [A1481404](https://www.automationdirect.com/adc/shopping/catalog/bulk_wire_-a-_cable/600v_control_cable/automation/a1481404-1) | 93.84 |
| Four twisted pairs per arm | 23 ft total | 23 ft [Q5090](https://www.automationdirect.com/adc/shopping/catalog/bulk_wire_-a-_cable/data_-a-_communication_cable/q5090-1) | 41.17 |
| Eight driver signals and four nearby encoder leads | 24 ft | 25 ft [shielded stock](https://www.monoprice.com/product?p_id=5904) | 12.20 |
| Eight independent driver supply pairs | 16 ft | 25 ft [16 AWG bonded](https://powerwerx.com/red-black-zip-cord-16-awg-25-ft) | 12.49 |
| Glands, relief, jumpers and other fixed distribution | Estimate | Balance | 15.00 |

The 43 fixed ft include 8 ft for motor phases, 8 ft for wheel and lift
brakes plus feedback, 14 ft for lift switch pairs, 7 ft for base and
mast stops and 6 ft for skirt switches. The [cut schedule](harness.py) assumes motors, encoders and
drivers within two feet on deck, and paired contacts returning on separate
cores. For inboard fixed ends the leads follow 612 mm upward from the deck,
945.5 mm of chain and 449 mm crossover. With two 100 mm end tails this
places the shoulder at 2,206.5 mm, elbow at 2,671.5 mm and distal end at
3,391.5 mm per side. The wrist includes two 365 mm links, 155 mm hand and
100 mm allowance each at three regions of rotation. These last allowances
need a dimensioned strain-relief and twist study, including wrist pitch and
roll. Bundled heat, accessibility, protection, isolation, terminations and
connector pin counts are outstanding. Actual leads may push lengths above a
purchase tier.

A shared DigiKey shipment with [hand optics](https://www.digikey.com/en/products/detail/vishay-semiconductor-opto-division/VCNT2020/7560297)
and [controllers](https://www.digikey.com/en/products/detail/stmicroelectronics/STM32G431CBT6/10231567)
is conditional. Verify split shipments, duty, Monoprice and Powerwerx
postage. The shielded cable is a fixed-stock price proxy with listings
from $12.20 to $14.39. Check that usable length survives connector removal.
The [dimensioned chain](https://www.tme.com/us/en-us/details/b15.050.100.0/cable-chains/igus/)
was out of stock at $46 per metre, $22 above the pair allowance **before
tax**. Its brackets, dividers, slots, closures and rear covers remain
unpriced. No purchase or supplier contact.

## Rear channel proposal

The 15 mm side gap between deck and low carriage cannot fit a 23 mm chain.
Instead leave a mirrored pair of protected channels at rear x = −215 mm.
Dimensions below are in chassis coordinates. Use the
[igus B15 geometry](https://www.igus.com/us/pdf/4-b15new.pdf#page=2),
an ideal upward U of radius 100 mm and a 5 mm independent allowance each
for movement and cover. Check [upright guidance](https://toolbox.igus.com/wp-content/uploads/2023/08/3-methods-for-installing-a-cable-carrier-vertically.pdf#page=1)
before assuming real motion remains in those bounds. The proposed channel
occupies most of the rear width. The $55 cradle assumption remains in cost
but needs a distinct, protected laptop location outside the sweep.

* Each channel reserves x = −255.5 to −174.5, absolute y = 13.5 to 256.5,
  z = 240 to 1,560. The envelope stays inside the aft deck edge by only
  5.5 mm. The upper cover projects above the original camera. Recheck
  environment, doors, splash, field of view and service access.
* For the preferred orientation the inner run anchors at |y| = 35,
  z = 835. The outer run attaches at |y| = 235, 100 above a 170–1,300 lift.
  Reverse these y coordinates for the alternative. The
  [middle-anchor estimate](https://www.igus.com/cable-carriers/resources/e-chain-designing-calculation)
  requires 1,130/2 + 375 = 940 mm, covered by 31 links at 30.5 mm.
  The upper tangent lies at half the sum of both endpoint heights and
  the installed straight length (945.5 − 100π). Including sway and wall
  thickness, the bend reaches z = 984.7 to 1,549.7 mm.
* The moving support extends forward at |y| = 178–198, z = lift + 80–100.
  A transverse link reaches the moving leg. A vertical foot seats on the
  carriage top at x = −28 to −12 with 16 × 12 mm overlap at each joint.
  The static [box screen](harness.py) includes the replacement mast depth
  and guard over counterweight travel. Smallest gaps include 9 mm to the
  deck, 10 to a mast and 14 to the weight guard. Attachment holes,
  deflection, backlash, guards, sway limits and fatigue have no fit proof.
  A 20 × 20 support is a structural placeholder. A one-row loom cannot
  pass through it. Design the exit fan, transition bends and protected slot
  before claiming a cable envelope. Any outside routing needs a larger
  model and a repeat of the screen.
* Across the 50 × 17.5 opening, three nominal 7 mm
  [TKD leads](https://shop.tkd-kabel.de/media/dd/22/aa/1752441075/TKD_PFDS_-_04.09.10_-_KAWEFLEX_6110_-_en.pdf#page=1),
  a worst-size 9.47 mm [LUTZE](https://cdn.automationdirect.com/static/specs/lutzeflexingcable.pdf)
  and nominal 7.37 mm [Quabbin](https://cdn.automationdirect.com/static/specs/q5090cable.pdf)
  use 42.84 mm with [free space](https://toolbox.igus.com/wp-content/uploads/2023/08/caring-for-cables.pdf#page=4)
  of 10% or at least 1 mm per cable. That leaves 1.79 mm per divider.
  LUTZE's inside centerline radius is 95.99 mm, exceeding 10 diameters
  (94.72) but falling short of 12 (113.66). Quabbin has 94.93 versus 73.66
  required. Apply travel, acceleration, temperature and lifetime restrictions.
  Flex ratings give no assurance for torsion, turns at exits or this assembly.

## Mass, power and fault response

Using the cable data and charging the carriage for the gross chain pack and
all chain wiring gives 0.419 kg carrier, 0.465 kg loop leads and 0.677 kg
further moving leads per arm. This **stress case** adds 1.562 kg over the
[legacy lumped masses](README.md), which may already include some wiring.
At 600 g payload and the 74 N design limit only 12.96 N remains against
gravity, before extra supports, drag or acceleration. Reweigh the actual
assembly and recompute lift, drop, brake, tip and stopping margins. A cold
2.5 mm² copper round trip over the inboard length (0.0175 Ω mm²/m) drops
0.30 V at 6.3 A and 0.90 V at an illustrative 18.9 A stall sum. These
exclude connector and regulator losses, temperature and dynamic return
currents. The servo pair shares a return on each arm. Keep the marked
ground core reserved. Prove branch protection and voltage transients.

A 200 × 284 × 42 shelf at x = −130, z = 835 could relocate four
[DM542T drivers](https://www.omc-stepperonline.com/download/DM542T_V4.0_user_manual.pdf)
in two rows. This frees a nominal 35,636 mm² on deck, raises 0.92 kg by
682 mm, still needs the same spool and doubles fixed signal stock to 50 ft.
It exposes an arm collision and needs cooling and mounting. Retain separate
DC feeds, shielded control pairs and alarm feedback. Check the manual's
signal routing and separation requirements. An undriven enable input can
leave the driver enabled. Preserve hard pulse inhibit and two monitored
interruption paths independent of any software stop.

Do not substitute ordinary bus traffic for the [local fault response](../../design/stops.md).
Keep the [braking and power allowances](reassessment.md) pending measured
pull-in current, dropout, independent fault diagnostics and the 30 ms
fault-to-engaged-brake test. The 24 V, 2.1 A example leaves only 41.4 W
nominal after the two lift brakes. Raw battery voltage requires rail and
brownout verification even for a [21.6–26.4 V control relay](https://cdn.automationdirect.com/static/specs/safetyrelay2chestopsafetygates.pdf).
Sharing an unverified rail or switch introduces a common failure. A possible
four-pair arm assignment carries wrist data, jaw data, telemetry and local
logic supply. Aggregation would need to collect two arm encoders, the palm
reader and finger-pressure signals on each side. Separate point-to-point
lines or extra concentrators are unpriced. Verify references, isolation,
EMI, idling on a trip and the [control timing](../../evidence/wire.md)
before accepting the conductor count. No wiring release follows.

## What the archived motions show

[Per-execution bounds](harness_evidence.csv) include all eight
[cxplate01](../../cxsense/cxplate01.csv) labels and the 29 executed labels
of 36 in [cxview02](../../cxsense/cxview02.csv). Deduplicate on model XML
digest and joint-position bytes, retaining each tape digest and alias.
There were no usable whole-G7 joint tapes in the reviewed archive. No
new task runs, reserved cases or success credits were generated.

| Task | Unique paths | Credited by source | Unresolved clearances |
|---|---:|---:|---:|
| Mug | 12 | 11 | 0 |
| Plate | 9 | 3 | 0 |
| Bin | 3 | 2 | 0 |
| Bowl | 2 | 2 | 0 |
| **Total** | **26** | **18** | **0** |

**Both orientations** give a minimum 18.00 mm directional separation from
the support arm, 20.14 from the foot, 95.00 from the optional shelf and
142.50 from the protected channels. The check covers 52 arm geoms on
11,871 intervals, including a 15 mm allowance on upper, forearm, riser
and drop capsules. The intentional foot-to-own-carriage seat is exempt.
The 18 mm result is the moving support over its own carriage. Two initial
unresolved comparisons in the uncredited cxview02/plate/room/A disappear
when the same lift translation is kept synchronized.

The [interval test](harness_fit.py) uses **linear joint interpolation**
between consecutive recorded 20 Hz states. Remove rigid chassis motion.
For each arm geometry bound all material points by oriented geometry
transformed to chassis-aligned endpoint boxes. For each axis and direction,
take the smaller of the two simultaneous signed support gaps and subtract

    e = (L Ω² + 2 Δs Ω) / 8

Here Ω sums absolute hinge changes in radians along the chain, Δs sums
absolute slide changes in mm and L bounds the sum of translated vector
lengths including pivot offsets, slide excursions and geometry radius.
On normalized interval [0,1], rotation products contribute at most L Ω²
to the norm of a point's second derivative. Rotated slides add at most
2 Δs Ω. Secant interpolation error is bounded by one eighth of the maximum
second derivative. Obstacle bounds are affine in lift. Any strictly positive
signed gap then separates over the interval. An unresolved box overlap
requires a finer check. Rounding to three decimals occurs after decisions.

The screen cannot recover unsampled excursions or any fractional terminal
interval. The 50 ms chords do not represent actual integration steps.
Arm-to-room, payload, clothing, pressure, speed, acceleration, transport,
sensor, failure and added inertial effects are outside its scope. These
are a small, correlated set of development traces. No population rate,
generalization estimate or confidence interval follows.

### Use in planning

[Planning helpers](harness_proxy.py) make a separate, massless MJCF copy
for existing outboard carriages. Compile that copy **before** building any
collision or geometry indices. Keep the original scene for archived replay.
The basic copy adds two full channels, two moving supports and two feet.
The crossover lies inside the channel and the hidden support is clipped.
Use the optional shelf only to compare packaging.

```python
from hardware.cx_cost import harness_proxy as loom
planning_xml = loom.augment(original_xml, tray=False)
bounds = loom.passive(original_model, consecutive_qpos)["inner_fixed"]
needs_review = [k for k, r in bounds.items() if k != "tray" and r["unresolved"]]
```

Parent-child filtering, planner masks and narrow-phase limitations can
omit contact pairs. Keep the independent interval check. On a planning
model whose geometry has been updated, `capsule_clearance(model, data,
"afore", "cxloom_b_channel")` checks an individual pose. It transforms
the capsule line into box coordinates, splits the segment wherever a face
plane is crossed, minimizes squared distance on each piece and subtracts
the capsule radius. At or below zero the pose must be rejected. Once the
axis enters the box the result saturates at minus the radius. It cannot
measure penetration depth.

### Why the independent rejection matters · cxloom02

Two constructions within the joint limits demonstrate conflicts. They do
not establish a collision-free path from stow to either pose.

* At lift A = 835 mm and shoulder A = −2.187093 rad, the upper-arm axis
  intersects the shelf at (−130, −5, 835) mm. The station is 294.11 mm
  from the shoulder. The compiled 3.3.7 pair reports −6.02 mm.
* At lift A = 1,000 mm, lift B = 473.9094 mm, shoulder A and elbow A
  both −π/2, the forearm axis runs x = −325 to 40 mm at y = −130,
  z = 1,120. This crosses both the B channel and the ideal return bend
  at x = −215. Yet 3.3.7 returned **+46.5 mm** to the far endpoint sphere
  for that pair and generated no forearm/channel contact. The palm, carrier
  and pad did generate contacts with the channel. The independent check
  rejects the actual forearm pair. Its axis intersects the solid.

[One isolated pair](harness_witness.py) contrasts the original and newer
engines. Use a 365 mm centerline and 23 mm radius with an 81 × 243 × 1,320
box. Approach along the end, side, seven face orientations and one edge.
The known supporting plane or edge gives the reference gap up to centerline
entry. After entry compare signs only. No stepping or controls are needed.

| Missing or premature contact | Rows | [3.3.7](cxloom02.csv) | [4.1.0](cxloom02modern.csv) |
|---|---:|---:|---:|
| Separated, 0.001 to 5 mm | 30 | 0 | 0 |
| Surface overlap, 0.001 to 22.9 mm | 60 | 0 | 0 |
| Centerline in the solid | 44 | 4 | 0 |

Distance-sign errors and contact misses coincide. The side −139.5 and
end −173.5 rows intentionally reproduce the same pose. The other misses
are end −150 and face45 −70, giving three distinct misses in 43 deep poses.
No observed miss occurred during a shallow surface approach. These targeted
cases measure a failure mode, never a prevalence. The
[3.3.7 implementation](https://github.com/google-deepmind/mujoco/blob/3.3.7/src/engine/engine_collision_box.c#L107-L557)
and the later [upstream correction](https://github.com/google-deepmind/mujoco/commit/026907613)
support the interpretation. Keep both controls independent. Never infer a
task failure from the diagnostic alone or mix engine versions in a paired
controller score.

## Reproduction

Use the [locked environments](../../LOCAL_ARTIFACTS.md) from the root with
the project's current thermal and worker controls. Both pair tests are CPU
only. The interval replay also needs the original local, checksum-matched
cxplate01 and cxview02 manifests and tapes. The order, primitive tests and
archived row checks do not require those private arrays.

```sh
python -m hardware.cx_cost.harness
python -m hardware.cx_cost.harness_fit > .local/review/loom-repeat.json
python -m hardware.cx_cost.harness_summary .local/review/loom-repeat.json
python -m hardware.cx_cost.harness_witness
CUDA_VISIBLE_DEVICES="" .local/gpu/bin/python -m hardware.cx_cost.harness_witness
python -m unittest discover -s tests -p 'test_cx_harness.py'
```

The CSV summary identifies inboard and outboard fixed ends with i and o.
Each minimum is in millimetres. Unresolved counts sum interval and feature
pairs by side, so a single path could flag several. Only rows without
`same_as` contribute to the unique totals.

### Elbow drive installation · cxloom03 · 16 December 2026 UTC

**Reject both proposed placements as complete packages.** These passive
checks use 26 authenticated plate and bin paths, including 18
previously credited executions. The stored commands, bodies, article
states and scores remain historical controls. The added envelopes
never pushed a simulated article. Sampling a collision is sufficient
to reject an unobstructed route. A nonpositive interval bound between
samples alone is inconclusive.

| Alternative | Direct overlap | On credited paths | Minimum interval bound, mm |
|---|---:|---:|---:|
| Above upper arm, motor against yaw case | 26/26 | 18/18 | −15.416 |
| Below upper arm, guarded belt against room | 10/26 | 3/18 | −23.063 |
| Below upper arm, guarded motor against room | 0/26 | 0/18 | +0.174 |
| Portrait cradle against machine | 0/26 | 0/18 | +72.000 |
| Portrait cradle against room | 0/26 | 0/18 | +227.646 |

The arm check uses a vertical drive centered 200 mm along the upper
arm, with the reduction extending to the 365 mm elbow. Inverting the
package removes the sampled self collision but exposes the belt to
side returns. A 0.174 mm nominal bound is insufficient evidence for
manufacture, especially before assembly and deflection tolerances.
A clear computer envelope still requires measured case size, cooling,
cable service loops and USB 3 integrity. Keep the existing price
categories and unknowns. These results do not justify an automatic
upgrade to outsourced machining or a more expensive drive.

The [machine table](cxloom03_motion.csv) and [room table](cxloom03_rooms.csv)
contain all tested feature groups. On a host with the registered local
tapes use the original native environment, `cx.cool` and the modules
`hardware.cx_cost.loom_motion` and `hardware.cx_cost.loom_room`
to stream the two CSVs. Compare against the preserved files without
overwriting them. Keep the same paths for the next packaging screen,
then check motion, loads and costs after a surviving redesign.
