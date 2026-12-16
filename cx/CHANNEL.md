# cxcase03 · Can a wider yaw guard still clear the walls?

In the [six-pair pilot](CASE02.md), moving the flatmixed yaw case
recovered a drawer and a handoff. The historical screen involved
35 affected paths. Before spending hours on a new controller or
proposing a mechanical change, first check nominal component fit,
inertial consequences and the two most relevant walls. A failure
here can reject a layout cheaply. Passing justifies further study.

## Fixed designs

Use the same A-slim, B-broad hand roles and the Fable flatmixed base
at [9824e71](https://github.com/Gaelium/humanoid/blob/9824e719022a6a34198d291a9e92998af14a4aaa/fable/hardware.py).
All dimensions below are in mm in the local forearm frame. Use each
geometry on **both** arms. Keep the belt guard at x 102–388,
y ±23 and z 85–103. Retain the original riser and drop.

| Tag | Case x, z center | Case length × width × height | Beam width × height, top at z 106 |
|---|---|---|---|
| C | −57, 84 | 94 × 100 × 78 | 60 × 24 |
| J | 110, 84 | 94 × 100 × 78 | 60 × 24 |
| K | 110, 84 | 94 × 124 × 78 | 50.8 × 25.4 |

C and J come from the previous investigation. K is a new Codex
layout. In [the inherited packaging model](../robot/package.py)
translate the remote servo pair down 35, retain the old shaft offsets
for the J fit check and use the original output x 365 − 240 = 125.
This placement tests one interpretation of J. Its motors overlap the
beam laterally by 6.4. With [the 44/36 ratio](../design/drives.md)
and standard full-depth unit addendum, a module 1 pinion outer radius
of 19 at y ±36 exceeds the guard by 5. Other pulley locations or a
different transmission could change these results.

K puts both pinions at x 125 and y ±40 for the same nominal pitch
distance. Model the gear layer within z 109–117. Its 8 mm face width
is a fit assumption. Extend the guard to y ±62. Use a rectangular
tube wall 1.5875 with ideal sharp corners. This leaves only 0.8125
per side to the internal belt envelope and reduces the beam to yoke
vertical gap from 5 to 3.6 at neutral. The case is a volume reserved
for an assembly with a tube pass-through. The belt guard models
space including the end extension, not the belt path or a bearing.

Check both [archived servo envelopes](../hardware/cad/servo.json)
against the [manufacturer resources](https://docs.waveshare.com/ST3215_Servo/Resources-And-Documents)
when choosing a part. The archive records a drawing titled SCS215
and one invalid solid in the vendor STEP. Use the previous 45.4 ×
24.8 × 38 box for screening. Do not infer shaft or hole tolerances
from that proxy. Keep shaft support, belt selection and tension,
bearings, runout, backlash, tooth strength, cable bend and service
access, fastener placement, machining tolerances, heating, dynamic
clearance and the [slim palm problem](../hardware/cx_cost/README.md)
open. A positive nominal gap alone cannot close any of these issues.

## Comparisons registered before running

1. Compile one identical known stow with native MuJoCo 3.3.7 using
   the reviewed [frozen package](frozen.py) and [these edits](channel.py).
   Check reset, component masses, joints, actuators, geometry changes
   and unchanged bodies. Cross-check both composite forearm inertia
   tensors by adding and subtracting changed boxes about the link
   origin and transferring back to the new centroid. Reject a
   centroid discrepancy over 10⁻¹⁰ m or any tensor entry error over
   10⁻⁸ kg m². This tests the modeled mechanical consequences while
   retaining the original assigned masses. A mass estimate for tube
   stock alone does not replace the assembled link mass.
2. Only after this check and positive nominal K gaps, replay the
   [same 135 paths](CASE.md) with no replanning. Evaluate all 147,056
   housing-wall poses with the yaw box, forearm beam and belt guard
   at their actual offsets. Take the smallest separation over all
   three boxes, both sides and both applicable walls. Retain every
   path with no walls as inapplicable. Match each C and J yaw
   minimum to the [previous independent screen](results/cxcase01_full.json)
   to 10⁻⁷ mm. Report failures separately from credit.
3. Compare CPU float64 separating planes to the existing CUDA kernel
   for all six unique box placements. Require ≤10⁻⁹ m absolute error,
   no overlap or 4 mm decision changes including near ties, and
   deterministic bytes over eight warmed alternating pairs. Time
   all six inputs including host transfer and assembly, and record
   summed device events separately.
4. For an independent K motion test require ≥18 of the 35 original
   witnesses crossing from <4 to ≥4 mm versus C, ≤2 historical gain
   paths losing that threshold versus C, and no new overlap versus J.
   Record all regressions versus both. Keep the registered larger J
   pilot gate separate. The screen omits other obstacles, backlash,
   deflection and controller response. Never assign task credit here.

## Material cost sensitivity

The [supplier table](https://www.myaluminumsupply.com/cart/index.php?cPath=5&main_page=index)
lists 6063-T5 1¼ inch square at $2.12/ft and 1 × 2 inch rectangular
at $2.78/ft, each with a 1/16 inch wall, checked December 16 UTC.
The table heading confirms per-foot pricing. Cut sizes and
delivered charges are unconfirmed. Substitute two 3 ft
lengths for the [one 5 ft square length](../hardware/cx_cost/review_sources.csv)
across four links, retaining square stock for both uppers.
Stock would rise from $10.60 to $14.70, a $4.10 increment before
tax with one consolidated order. If 30 inch sticks are billed
proportionally, both pairs fit with 26 mm per stick left after
3 mm cuts. That would cost $12.25, a $1.65 increment.
The [supplier](https://www.myaluminumsupply.com/cart/)
offers cuts and computes shipping separately. No independent
second shipment or automatic machining surcharge is assumed.
[OnlineMetals](https://www.onlinemetals.com/en/buy/aluminum/1-x-2-x-0-065-aluminum-rectangle-tube-6063-t52-extruded/pid/1203)
lists a distinct 0.065 inch wall T52 alternative at $29.71 for 36
inches. That stock changes the clearances. Keep it outside this
calculation. The larger cover and altered supports remain unpriced.
Leave all installed robot totals unchanged until the layout is
credible.

## Reproduction

After preparing the public development panel, run `cx.channel_build`
under the [single-worker CPU wrapper](GPU.md). Compare its JSON with
`cx/results/cxcase03_model.json`. Use `bash cx/gpu.sh channel`
on a fresh Codex run directory with the same input panel. Review
`.local/cxjobs/cxcase03/full.json`. Run `tests.test_cx_channel`
with the guarded native environment. No new private or reserved
household layouts enter this comparison.

## Compiled check before the wall replay

[Native results](results/cxcase03_model.json) match left and right
to the precision reported. Both J and K move the composite center
38.171 mm forward from C. K also lowers it by 0.370 mm. The largest
principal inertia drops from 0.016827 kg m² on C to 0.010252 on J
and 0.010261 on K. All tensor entry errors were below 8 × 10⁻¹⁷
kg m². This confirms that the placement edits also change dynamics.

K passes the listed geometric inequalities. Relative to the economy
square stock, each bare rectangular forearm adds 39.74 g, raises
ideal lateral bending inertia by 166% and **reduces** vertical
bending inertia by 11.4%. The tube weighs 228.49 g against the
370 g assigned to the beam proxy. Fixtures, bearings and fasteners
are unresolved. No mass saving was applied to the simulation or BOM.
The first synthetic lateral-clearance assertion used a wall too short
to reach the moved drive. The retained [tests](../tests/test_cx_channel.py)
now exercise both that corner and a longer wall before replaying
any actual trajectory.
