# Passive height screen for a missed cuff

**Future proposal only. No fabrication, purchase, device operation or
physical test has been authorized or performed.** The powered hand
remains outside this proposal. This low-cost check asks whether the
commanded geometric plane is even compatible with the compressed
height of an ordinary dry specimen.

## Why first contact matters

The [four coupled pile attempts](../evidence/coupled.md) reached only
0.020–0.038 N sampled top loads on a finger. The two ends then met
without securing the top article. Both native controls also failed.
The [nominal laundry controller](../robot/laundry_room.py) uses 3, 2
and 4 mm layers and two 0.30 mm gaps. It aims 0.85 mm below the
9.60 mm starting design plane. In the [initial numerical state](../robot/coupled_room.py)
there is also a 0.35 mm clearance under the bottom layer. Distinguish
the following heights above the table.

| Quantity | Stack, mm | Same nominal sock alone, mm |
|---|---:|---:|
| Initial top, including support clearance | 9.95 | 4.35 |
| Ideal top after closing gaps without compression | 9.00 | 4.00 |
| Nominal bottom of upright end at final descent | 8.75 | 3.15 |
| Remaining geometric overlap under those assumptions | **0.25** | 0.85 |

A quarter millimetre of extra local settlement or tracking error can
consume the stack margin. The table assumes that all three articles
overlap at the probe, and gives no evidence for actual height, pressure,
or arm pose. Never substitute the generic pile bounding-box height
35 mm from [the room layout](../robot/home_layout.py) for the 9.60 mm
controller datum.

## Printed gauges

Three solid gravity-loaded [pucks](coupon_cad.py) have the same flat
10 × 10 mm contact square. Each has an 18 × 18 mm optical datum on
the opposite end and a straight 4.4 mm transition. No moving joints,
metal, adhesives or added mass. The physical footprint can be far
smaller than that of the 64 mm rounded jaw. Nominal pressure is simply
weight divided by projected area.

| Puck | Overall height mm | Approx. mass g | Target mN | Nominal pressure Pa |
|---|---:|---:|---:|---:|
| Light | 7.8 | 2.02 | 20 | 200 |
| Medium | 11.6 | 3.55 | 35 | 350 |
| Heavy | 15.4 | 5.07 | 50 | 500 |

Estimated single prototype cost **$0.32 in plastic**. The 8.581 cm³ of
solid volume at an assumed 1.24 g/cm³ plus 25% process allowance uses
13.3 g. This applies the [earlier material allowance](../hardware/surface.md)
of $22/kg and 8% planning tax and the [strip density assumption](../hardware/cad/strip.md).
No quote or delivered price. Assumes available printer access, filament,
dry samples, calibration standards, scale, optical setup, calipers and
labor. Missing metrology, consumables, failures, shipping and new fixtures
are unknown. No recurring robot BOM change. Reuse the [existing separate
manual jaw proposal](../hardware/surface.md) only after the height screen.

### Digital export only

From the project root with the checkpoint CAD environment already
available, set `CAD_PYTHON` to its Python and choose a fresh local path.

```bash
source scripts/env.sh
"$CAD_PYTHON" -m cxcloth.coupon_cad --out .local/cxcloth/height_screen
(cd .local/cxcloth/height_screen && sha256sum -c SHA256SUMS)
python -m unittest tests.test_cxcloth_coupon
```

The generator checks stock dimensions, two face areas, solid volume,
STEP reimport and the [independent binary mesh checks](../hardware/cad/stl_check.py).
The output holds STEP, binary STL, a digest inventory, numerical checks
and three blank CSVs. Keep all generated files and completed readings
local. Digital topology and units do not validate manufacturing.

## Proposed procedure after separate authorization

1. Limit the study to light, dry, removable samples on a low, rigid
   surface. Keep small parts accounted for and away from children and
   pets. Reject unstable, damaged, sharp, shedding or marking parts and
   any test requiring force or powered motion. Work without the robot.
2. Export units are mm. A future build would place the broad face on
   the bed at 100% scale and solid fill, 0.2 mm layers, narrowing to a
   1.6 mm high end section. Check slicer volume, shrinkage, face span
   and effective contact. Reject a footprint side outside 10 ±0.10 mm,
   rocking on a hard reference, bent corners, roughness that snags a
   sample or a datum that cannot be read to the necessary precision.
3. Weigh each part separately on an independently checked low-range
   scale. Include tare, quantization and repeated reading variation.
   For each target require |9.81 m − target| + 9.81 u ≤2.5 mN where
   m and u are the mass and its positive error bound in grams.
   A 1 g division scale cannot meet this criterion. The very small
   forces make a handheld caliper pressing on the specimen unsuitable.
4. Use a fixed side view and an in-plane vertical reference. Record
   the left and right heights of the broad top face relative to that
   same puck on the bare support. Use no force on the sample during
   the reading. Calibrate before and after the series at the actual
   positions using independently measured rigid steps near 4 and 9 mm
   with known differences bracketing 0.25 mm. Include reference error,
   perspective, placement, pixel readout and baseline variation in
   `height_bound_mm`. A visible edge alone does not establish precision.
   Require opposite readings to differ by ≤0.10 mm. The differential
   error bound plus half that difference must be ≤0.125 mm. If this
   cannot be demonstrated, leave the height question unresolved.
5. Compare the same dry loose sock alone and on a skewed second cloth
   over a larger towel. Record actual dimensions, masses, grain, seams,
   gaps, support overlap, orientation, moisture condition and references
   privately. No tape, preformed ridge, lifted edge or prepared grasp.
   Keep reference positions outside the contact area. Aim the center of
   the foot 6 mm inside the cuff on its midline. Require the whole square
   to lie on the sock. The 6 mm site is as close as a 10 mm footprint
   with 1 mm edge allowance can sit. It cannot measure directly at the
   nominal hand target 1 mm inside the edge.
6. Follow the 30 rows of `readings_6mm.csv`. Five rounds balance order
   across conditions and rotate the first load. Rest the chosen puck
   gently, release completely and read at 2 s. Remove it between trials
   and allow at least 30 s of unloaded recovery. Recreate the original
   support arrangement between conditions without stretching the sock.
   Record left and right **differential** heights, mass and bounds.
   Use `observed` for complete readings, `stop` for rocking, movement,
   obscured contacts, damage or unobservable readings. Keep all unused
   rows and prior failures. No replacement trials. If the first site is
   observable, use independent sheets for 21 and 27 mm. They approximate
   the two inward nose centers at the 36 mm starting gap, with 1 mm
   nominal aim and 2 or 8 mm radius.

## Rejection and next steps

Analyze each private CSV locally with
`python -m cxcloth.coupon .local/cxcloth/height_screen/readings_6mm.csv`.
The scorer never fills missing measurements or sends data externally.
It computes a conservative height interval from the shallower and deeper
sides and the supplied error bound.

- Any missing or imprecise reading leaves that condition unresolved.
  A profile incompatible with nonincreasing height at increasing load
  within any round rejects a simple monotone loading assumption. The
  separate placements cannot measure hysteresis.
- If the upper height bound for the heavy footprint across all five
  rounds lies below the commanded plane, reject that plane as a way
  to reach this loading level on this sample. Prioritize simulated
  surface finding and evaluate feedback delay and overshoot.
- If the lower bound exceeds the commanded plane, geometric overlap
  with that loaded footprint remains possible. Next measure the true
  rounded contact, angular alignment and relative movement of the
  upper edge and its neighbors. Any overlap between the height interval
  and the command plane leaves the comparison unresolved.
- A load near 50 mN on a flat square cannot qualify 50 mN on each
  closing finger, the lower-layer limits, 40 mm lift, release or any
  motion on a mixed pile. Do not select a radius or size a drive from
  this screen. Retain the separate [manual separation gates](../hardware/surface.md)
  and repeat the full coupled study with measured compression before
  interpreting small simulated changes.

## Digital audit

The [three CAD checks](results/height_screen.json) used CadQuery 2.6.1.
All STEP files passed reimport. All three binary meshes had positive
volume, paired oriented edges and Euler characteristic 2. The largest
relative volume disagreement rounded to 10⁻⁸. Nominal estimated loads
were 19.82, 34.79 and 49.77 mN. They still require measurement on
actual printed parts in a separately authorized study.
