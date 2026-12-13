# Can the shoe actually sit on its support?

F45a,b · A static lower bound and 18 digital assembly checks.
The [previous tab](elastic.md) starts at Y = 5.0 mm, while the
rear pocket of the unfastened core ends at Y = 4.8. Taking up
the 0.20 mm gap by moving the shoes would increase
the opposed opening by 0.40 mm at the same carriage
position. The earlier fixed mount imposes seating. Keep that
assumption visible, including in the [dynamic response](decay.md).

Both revised pockets seat without moving the exterior. The 38 mm
support reduces the best possible required tension at X = 155,
Z = 0 under 36 N from 189 N to 0 N.
The largest lower bound falls from 450 N to 50.83 N.
Advance the extended support to joint opening and flexibility tests.
No fastener specification follows from this calculation.

![Normal-force comparison](figures/seated.svg)

## Why the shorter tab needs tension

A central load at 155 mm misses the 134 mm end by 21 mm. The
widest possible reaction couple has just 4 mm between its
compressive edge and tensile pilot. Even perfect edge support
therefore needs at least 36 × 21 / 4 = 189 N in total tension
and 225 N in compression. A general distributed reaction can give
a different answer when it includes tensile tractions away from
the pilot centers. The earlier elastic field applies a prescribed
distribution with no screw constraints.

| X mm | Z mm | Short N | Long N | Long without groove N |
|---:|---:|---:|---:|---:|
| 126 | 0 | 0.00 | 0.00 | 0.00 |
| 130 | 0 | 0.00 | 0.00 | 0.00 |
| 155 | 0 | 189.00 | 0.00 | 0.00 |
| 170 | 0 | 324.00 | 6.35 | 6.35 |
| 184 | 0 | 450.00 | 21.18 | 21.18 |
| 184 | 32 | 450.00 | 21.18 | 21.18 |
| 155 | 52 | 189.00 | 39.60 | 39.60 |
| 155 | -52 | 189.00 | 50.83 | 39.60 |

At 36 N the extended seat admits pressure-only balance on 3/31
positions in the relaxed footprint. The strongest lower bound is
at Z = -52 mm. The access cut reduces the pressure envelope to
Z = -15.119 through 19 mm. Removing the other through-groove
and the holes from the interior does not change the convex hull
because its four extreme points remain. The slot in the shoe has
width 38.4, leaving 0.20 mm per side. The support is 38 mm wide.

The [equilibrium calculation](../hardware/fea/seat_balance.py)
uses compression at the four bounding corners and tensile force
only at two or four pilot centers. Both resultants must balance
normal force and moments around two axes. A nonnegative linear
program and its dual agree with independent moment ratios on
all 248 combinations at 10 and 36 N within 0.000001 N.
Force and moment errors remain below 0.000001 N and 0.0001 N mm.
The control with no groove keeps the full ±19 mm span. Extreme
loads at the curved tip are projected wrenches. Exclude tangential
forces, actual contact location, screw stiffness, preload, yielding,
prying, core flex and bearing pressure from this claim.

## Independent fit checks

| Support | Pilots | Nominal seat mm² | End g | Slide A g | Slide B g | Added per slide g | Fit |
|---|---:|---:|---:|---:|---:|---:|---|
| 8 mm support | 2 | 209.74 | 65.040 | 110.140 | 112.722 | 0.040 | Pass |
| 38 mm support | 4 | 1043.31 | 59.853 | 114.174 | 116.757 | 4.074 | Pass |

Each slide includes its end. Two grams per pilot fastener is an
estimate. The longer pocket removes core stock while the support
and additional fasteners add mass. The [solid model](../hardware/cad/seated.py)
leaves the 64 mm nose, 104 mm heel and inside skin unchanged.
Plane intersection agrees with rectangle area minus the two circular
access cuts through the section and the core's clearance holes.
Moving 0.1999 mm toward the end or either side avoids detectable
overlap. A 0.21 mm displacement in each direction and 0.01 mm
closing displacement all produce overlap. The extended stem in the
short pocket intersects by 7386.824 mm³.

Each of 18 layouts checks 2,080 pairs among 65 parts.
0 layouts exceed 0.001 mm³.
Minimum nominal cover separation is 0.400 mm,
or 0.200 mm after a 0.20 mm inward
shift. Minimum separation of added tab material from block, rack and
rail is 0.350 mm. Access gauges use a bare core and a bare
support. The smooth grip skin covers the heads after installation.
The deeper rear opening still needs a seal. The changes have no
manufacturing, strength, wet handling or durability qualification.

[Fit sheet and passive test](../hardware/seat.md) · [Nominal loads](seat_balance.csv)
· [Assembly](seated.csv) · [All poses](seat_paths.csv) · [CAD manifest](../hardware/cad/seated.json)

```bash
python -m hardware.cad.seated_check
python -m scripts.seated_report
python -m scripts.seat_kit
```

The fit sheet and local verification require the original private
exports. Public tables reproduce from the compact manifest. See
the [protocol](../paper/experiments.md) for prior bounds.
