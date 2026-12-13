# F41b · optical readout fit

![Both face locations](../../evidence/figures/opposed.svg)

**Use only for a passive fit check.** Begin from the
[early shoulder assembly](early.md).
Retain the old 0.30 rad cartridge only as a control. Never install springs, use on a
powered unit or use printed samples as loaded parts.
No physical assembly has taken place.

## Registering the four reader boards

Use the same X axis as the wrist, pointing at the
fingertips. The nominal shaft center is Y = 11.10,
Z = 0 relative to the floating housing. Dimensions
below are millimeters. Use the extended R23.3 input
shoulder, retaining its R25.37 front lip. Both films
span R19.8 to R22.8. The input film sits at X =
87.10–87.20 and the output film at 95.55–95.65.
Allow for adhesive within the 0.10 total thickness.
The nearest nominal pin has outer radius 19.4 mm.
Clearance for protruding heads, locking and ink
thickness must be checked on the actual plate.

| Group | View direction | Board X | Package and solder X | Station centers in Y–Z |
|---|---|---|---|---|
| Input | +X | 84.70–85.70 | 85.70–86.60 | 90°, 270° |
| Output | −X | 97.05–98.05 | 96.15–97.05 | 0°, 180° |

Each set contains three receivers at R21.30 about the
station center, offset by −12°, 0° and +12° from the
given azimuth. Positive angles go from +Y to +Z.
Align the 2.50 mm side tangent to the track. Use the
[manufacturer drawing, p. 5](https://www.vishay.com/docs/80362/vcnt2020.pdf#page=5)
for the package and individual pad lands. The optical
centers are asymmetric across this side. The two nominal
axis marks measured from one end are 0.69 and 1.88 mm.
Their midpoint lies 0.035 mm from the body center.
A relative tangential error of 0.070 mm at R21.3
corresponds to 32.86 µm at R10. Keep physical handedness
consistent between the two faces and map the installed
optical center. Only the package outline and 0.10 mm
solder allowance are modeled. Copper, connectors,
ambient shielding and strain relief remain open.

### Checks over travel

The front posts occupy X = 98.05–104.40 between the
output PCB and spine. The front boards stay within
|Z| ≤7.4 while the inner tooth tips stay at or beyond
|Z| = 9.0 for every jaw position. Their radial
projection starts at 18.8, beyond the R11 pinion,
and the output annulus starts at 19.8. The front
labels end at X = 95.65 before the rack begins at
95.9. The boards stay behind the moving blocks at
X ≥110.4. The rear pair sits above and below the
roll motor and jaw motor keepouts with |Z| ≥17.1.
The tabs meet the yoke. Thus slide translation from
0 to 54 mm per side does not close these separations.
The input plate turns within its constant outer
envelope and the front and rear labels co-rotate
with their respective surfaces. Test the two extreme
3.5 mm carrier offsets as well as neutral.

The rear upper board ends at Z = 22.9, only 0.10 mm
inside the current palm box. Nominal containment is
insufficient to claim a sealed build. Check board
tolerance, edge clearance, tool access, yoke attachment,
the actual motor connector and wet protection before
relying on that boundary. Use the failed front board
as a separate control. Its four rotated outer packages
overhang by 0.00349 mm. Only the revised board has the
additional 0.8 mm inner margin.

## Repeat without modifying the earlier parts

Use the [locked CAD environment](README.md) from the
project root. The second pass verifies identical assembly
and stored numbers. The normal environment also checks the
control overhang and new inner edge.

```sh
source scripts/env.sh
.local/cad/bin/python -m hardware.cad.optical_fit
.local/cad/bin/python -m hardware.cad.board_fit
.local/cad/bin/python -m hardware.cad.board_fit
python -m hardware.cad.optical_audit --local
python -m scripts.opposed_report
```

Consult the [first](optical.json) and [revised](boards.json)
checksums. The corrected local assembly is
`.local/fit/boards/opposed.step`. The plate shared
by the two records is in `.local/fit/optical/shoulder.step`
with a translated `shoulder.stl` for fit reference.
Use the comparison with the [signal budget](../../evidence/opposed.md)
and [full cost change](../readout.md) before evaluating prototypes.
