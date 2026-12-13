# F39w · two 64 mm ends on the original bracket

![Fit and contact sections](figures/end64.svg)

Both versions fit the modeled bracket and clear the
passive assembly in four poses. Advance the wrap to the
load comparison. The solid end remains a reference. Neither
has a tested bond, calibrated force, retention or wash rating.

## Mass from the actual solids

Retain R8, 14 mm projection, 104 mm heel, the same two
countersinks and the recessed seat. The [first envelope](nosearea.md)
ignored holes and put the hardware at X = 141 mm. Here
the two 2 g point masses lie at the pilot centers X = 130
and Z = ±11 mm. Their Y positions bisect the assumed screw
paths. The cover uses the same assumed 1.18 g/cm³ and the
core the same 1.25 g/cm³ solid density. The filled fraction
solves for exactly 65 g including fastener allowance.
These quantities are design estimates.

| End | Core / skin (cm³) | Core / skin (g) | Solid fraction | Center X / Y (mm) | Ixx / Iyy / Izz (g mm²) |
|---|---:|---:|---:|---:|---|
| Solid | 65.837 / 16.354 | 41.702 / 19.298 | 50.67% | 152.846 / 7.337 | 51,971 / 68,115 / 18,935 |
| Wrap | 71.061 / 11.113 | 47.887 / 13.113 | 53.91% | 151.829 / 7.868 | 53,562 / 68,261 / 17,630 |

Moments are about the component center on wrist-parallel
axes. The [full tensors](../hardware/cad/pad64.json) include
products of inertia. The assembly uses the earlier Middle
cassette for cold fitting. Its control law, engagement and
remaining clearances need an Early-specific check.

| Moving unit at zero opening | Mass (g) | Center X / Y / Z (mm) |
|---|---:|---|
| Positive slide | 110.677 | 136.166 / 3.679 / -4.345 |
| Negative slide | 113.260 | 135.334 / -2.145 / 4.602 |
| Carrier with motor | 236.133 | 94.942 / 0.976 / -0.003 |

The slides include the rail block, asymmetric rack,
bracket, wrap end and its attachment. The carrier uses
only components with assigned mass. Eleven other CAD
solids remain unweighed. Count the motor only once in
the wrist. Omitted fasteners, seals, cover hardware,
sensors and cables still need weighing.

## Fit and independent mesh checks

Check all 820 pairs of 41 solids in each pose. Reject
intersections exceeding 0.001 mm³. Bounding boxes avoid
unnecessary solid intersections. Use both end types in
every pose. The solid 44 mm control reproduces the two
original component volumes and their common volumes.

| Opening (mm) | Input lead (rad) | Float (mm) | Solid intersections checked | Wrap intersections checked | Conflicts |
|---:|---:|---:|---:|---:|---:|
| 0 | +0.00 | +0.0 | 105 | 105 | 0 |
| 36 | -0.13 | +0.0 | 99 | 99 | 0 |
| 0 | +0.30 | +3.5 | 104 | 104 | 0 |
| 108 | -0.30 | -3.5 | 88 | 88 | 0 |

Read back each STEP and compare shape validity, volume
and center. Check the binary STL topology, orientation,
volume and size. Reconstruct each tip from signed mesh
tetrahedra with the two point masses, using a separate
[implementation](../hardware/cad/pad_check.py). Require
center differences below 0.01 mm and relative inertia
tensor error below 0.001 by Frobenius norm. Both checks
pass. The solids test just four poses. Driver access with
the cover removed, actual wall thickness, creep and fit
remain bench checks. No assembly was powered.

## Two-hand material estimate

Four wrapped cores, four stems and two yokes need 283.2 g
before waste. Add 20% for provisional print losses, 339.8 g
or $6.80 at the estimated $20/kg. The cover alone requires
52.5 g net. Keep the [2 kg shared allowance](../hardware/BOM.md)
and check its remaining allocation. This revises the old
0.25 kg share, without assuming a separate spool or enough
resin in a particular package. No purchase or order.

[Assembly and setup](../hardware/cad/README.md) · [Kit instructions](../hardware/cad/end64.md) ·
[Generator](../hardware/cad/pad64.py) · [Protocol](../paper/experiments.md).
Regenerate the text with `python -m scripts.end_report`.
