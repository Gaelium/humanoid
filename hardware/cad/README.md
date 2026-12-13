# F39f · a hand for bench fitting

Use the files to check the size, part order and interference of a passive jig. **Leave the servos disconnected.** The mounting straps, pin retention, springs, sensors, guide float and guards need engineering tests. The CAD model cannot establish that the robot can lift, press or release an object.

![Exploded view of opposed jaws and the spring cartridge](../../evidence/figures/hand_exploded.svg)

## Rebuild locally

Start with the [CPU setup](../../README.md#local-setup). Run from the root. The CAD environment uses a separate Python 3.12 and a hashed dependency lock. Allow 4 GB during setup and 250 MB for regeneration.

```sh
source scripts/env.sh
python -m hardware.cad.audit
bash scripts/cad-setup.sh
.local/cad/bin/python -m hardware.cad.rack_check
.local/cad/bin/python -m hardware.cad.build
python -m hardware.cad.audit --local
.local/cad/bin/python -m hardware.cad.drawing
```

The first command after environment activation checks the public manifest and source hashes. The build repeats the old collision test, new fit, assembly access and gear check. It writes `.local/fit/cold/hand.step`, `checks.json` and twelve binary STL files there. The assembly uses millimetres. Set the STL importer to millimetres and 100% scale. Keep assembly placement from STEP. Each mesh has its own local lower corner at the origin. Compare STL bytes and the geometry recorded in [fit.json](fit.json). STEP files contain timestamps. Each rebuild reads back the generated solids and checks count, validity and individual volumes. Only the STEP file size and hash can differ between runs. The optional `--write` on the build replaces the reference after a reviewed geometry change.

## Printable and stock pieces

A printed mock-up can check gross fit. The skins describe the outside of the intended flexible material. Hard replicas will give different contact forces. The shoulder and chamfers on the racks, threads, shaft and press fits require further process work. Dimensions below are nominal.

| Export without .stl | Copies per hand | Purpose |
|---|---:|---|
| `yoke`, `spine` | 1 each | Support around motor, guide base |
| `drive_plate`, `drum_pinion` | 1 each | Input and compliant output, integral 20-tooth gear |
| `shoe` | 4 | Opposed sliding followers |
| `0_rack`, `1_rack` | 1 each | Distinct rack phases, keep side identities |
| `0_stem` | 2 | Rotate the second by half a turn about X |
| `step_core`, `step_skin` | 2 each | Short end rail, 44 mm central nose span |
| `full_core`, `full_skin` | 2 each instead of stepped parts | Full 104 mm nose span |

Keep-outs are present only in the assembly. They include the servos, horn and screw heads, profiled carriages, four changing spring cylinders and the axle shoulder. The nominal stock geometry represents two 9 × 100 mm rails, four 3 mm pins, two 6 × 12 × 4 mm bearings and two 0.20 mm shims. The axis is at Y = 11.10 mm in the floating palm. Positive X runs from the wrist toward the fingertip. Slide 0 moves in +Y on the lower rack. Slide 1 moves in −Y. Rotate the drum by q / 10 rad for q mm of travel per jaw. Positive relative rotation puts the drive ahead in opening. At 54 mm half-gap and ±0.30 rad coupling limits the shaft needs a total 6.0 rad including reserves at both ends. Encoder zero and hard stops must fit this range.

![Section and dimensions](../../evidence/figures/hand_sections.svg)

## Assembly sequence to test

1. Check the [motor envelope](servo.json) and actual horn holes against the [vendor resources](https://docs.waveshare.com/ST3215_Servo/Resources-And-Documents). Fit a dummy motor first. One of eight imported solids is invalid. The STEP envelope is 45.2234 × 37.8000 × 24.7234 mm. The drawing labeled SCS215 gives 45.22 × 37.25 × 24.72. The horn face in the STEP has a 19.2 mm outside diameter, four 2.5 mm holes on a 14 mm pitch circle and a 3.2 mm center. Use the larger outer limits and check the installed output offset independently.
2. Fit the horn center and four plate screws from +X. Check front protrusion. Two spring pins and two limit pins are 3 mm cylinders through the plate. Check the housing recess before adding the cartridge. Use inert gauge pins and spacers for the first checks. Pin retention and shaft fixation remain open.
3. With the rails off, fit the shimmed bearing stack, pinion, drum, sliding shoes and dummy springs on the spine. Match the zero of the drum to both racks. Bring the yoke up and fit four recessed ear screws from +X. Check their head height before mounting the rails. There is only 0.15 mm nominal clearance. A rail obscures a head at each end.
4. The rail pattern assumes five holes at 20 mm pitch with a custom 10 mm end offset. Confirm this before drilling. The [MGN9H drawing, pp. 88–89](https://s3.amazonaws.com/www.motionusa.com/hiwin/2025/Linear-Guideway-Catalog-2025.pdf#page=91) has a different standard end condition. Check the installed 6 mm screw length against 3 mm of rail under the head and a 4 mm tapped plate. An 8 mm screw would protrude by 1 mm. Use captive carriages or an approved transfer keeper. Verify access to all rail holes without exposing loose balls.
5. Bring both mirrored brackets up with the rack fasteners accessible along Z. With the jaw open, fasten the blocks to the brackets from +X before fitting the cores. A short driver across the open gap can reach the two recessed sleeve screws from the inside of each core. Check the skin bond line last and keep the food and floor sleeves separate.
6. Check a full slow hand sweep with no spring load. Verify there is no contact at the web, end seals, tab, rack and motor corners throughout the common ±3.5 mm float. Stop on binding, worn edges, lift-off or a lost retainer. Record actual end margins and reversal error before planning any load test.

The [access test](access.py) uses 35 clear tool cylinders against parts present at those steps. It omits the screw bodies, installers' hands and several retaining features. [Results and open checks](../../evidence/fit.md) include the assembly failures, tolerance and mass limits. [Hand cost](../hand-cost.md) supersedes the original jaw allowance for this study.

## F39m · a smaller fit test

Start with the [passive strip](strip.md) before making a drum. Its
[dimensioned drawing](../../evidence/figures/strip.svg) compares the
old shoe shape and the longer one at the earlier spring engagement.
The four channels are a separate test. The original F39f assembly and
record remain unchanged.

## F39w · 64 mm stepped ends

![End sections](../../evidence/figures/end64.svg)

The [fit study](../../evidence/end64.md) keeps the same bracket,
heel, screw path and R8 envelope. It evaluates a solid compliant
end and an R7 printed core with 1 mm cover. Use the
[unpowered kit guide](end64.md) and inspect the countersink
and remaining wall before any investment in the hand. The
original [Middle cassette](fit.json) remains in the cold
assembly. These dimensions do not implement the complete
Early mechanism.

After the F39f rebuild above, run the following from the root.

```sh
source scripts/env.sh
.local/cad/bin/python -m hardware.cad.pad64
python -m hardware.cad.pad_check
python -m scripts.end_report
python -m scripts.end_kit
```

The generated archive is `.local/fit/end64/end64-fit.zip`. The
script reads the original bracket mesh, four new STEP and STL
pairs and the [geometry record](pad64.json). STEP header times
use a common reference date. A second CAD build uses a temporary
directory to compare with the archived measurement. Keep any
measured parts and filled-in forms outside Git. Reconstruct the
MuJoCo mass constants with `python -m hardware.cad.pad_source`.
The base checks compare that output with the version stored
alongside the simulation code.

## Earlier second engagement

Use the [Early assembly and limits](early.md) for F41a.
The wrap, guides and slides carry over. Both slots, four
followers and the stop apertures change. The [nine poses](../../evidence/early_fit.md)
include contact with the two new stops. Preserve the old
coupling unchanged. Local output goes to `.local/fit/early`.
The empty [strip](strip.md) precedes any full fit.
Regenerate `python -m scripts.early_fit_report` after
checking the assembly. Keep the old and new drives isolated.
