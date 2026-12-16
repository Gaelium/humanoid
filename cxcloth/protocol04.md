# cxcloth04 · First contact at the cuff · 16 December 2026 UTC

## Why this check

In the [moving-arm pile attempts](../evidence/coupled.md), halving
mesh pitch changed the weak sampled top load by about 45% for both
rounded ends. Neither pair acquired the top article. At the nominal
command plane the remaining ideal geometric overlap is only 0.25 mm
once initial clearances close. A smooth cylinder can have a much
narrower pressure band at the edge than one cloth element. Check
where contact can begin and whether surface integration introduces
error large enough to change the apparent onset. This costs far less
than another 18 s coupled simulation.

The [static calculation](cuff.py) tests the existing penalty geometry
under prescribed, zero-velocity contact. Its forces refer to an ideal
rigidly supported patch. They cannot reproduce a vibrating hand, a
locally compressible pile, shear traction, edge peeling, pickup or
layer separation. There is no robot credit.

## Reference and derivation

Keep checkpoint `0db3004dc9689f8f8f0aa4af2199df5ce8d044ee` as the
source of layout, controls and recorded traces. The equations follow
[the hand-to-cloth interface](../robot/coupling.py), the [normal law at
rest](../robot/traction.py) and [rounded nose](../robot/sole.py).
Use the actual order-two [lumped nodes](../robot/quadrature.py) as the
control. The cuff on the [mapped sock](../robot/coupled_room.py) has
constant width over its first 14% of length. On the leading 16 nominal
mm of the material grid the focused pitch applies over the full width,
with alternating triangle diagonals. Preserve the chart rescaling from
4 mm background cells to original material dimensions. This patch is
narrower than the 64 mm straight barrel. Reject any case whose pressure
support extends beyond this region or the lower semi-cylinder.

Use millimetres in this derivation. The free edge is s = 0 and s > 0
runs into the article. Local z is normal to the sheet. Let R be the
end radius, t = 4 the nominal thickness, a the aiming point, g the
opening and d the positive vertical overlap on an initially level
reference. The outboard cylinder center is at x = a − R − g/2 and
height R + t/2 − d in the reference frame. Rotate this center into the
tilted material coordinates (c, h). For r = R + t/2 and u = s − c,

    D = √(u²+h²)
    p = 0.05 max(0, r − D) N/mm²
    traction = p (u, −h)/D.

Integrate over s ≥ 0 intersected with c ± √(r² − h²) when r > h.
Reference values are closed-form integrals for the scalar normal sum,
the two resultant force components and the pressure centroid. Separately
test those integrals against one-dimensional adaptive quadrature on
synthetic examples.

For the new rule split each triangle into up to two intervals at its
middle s coordinate, clip to the **actual pressure support**, then use
six Gauss points in each surviving interval. At each point the slice
length times the midpoint shape functions integrates all three vertex
basis functions exactly across the width. Transfer vectors to the
original vertices with these same shape functions. Check discrete
virtual work on a synthetic irregular patch. This operator currently
requires the barrel axis parallel to the patch and no barrel-end
effect. It is a restricted reference for future general contact.

## Fixed grid and decisions

- R2 and R8, target at the original 1 mm or shifted to
  R + t/2 + 1.5 mm. The latter places the outboard low point 1.5 mm
  inside the material at one thickness of opening. This choice could
  push a loose item away or pinch both layers. Preserve both controls.
- Use gaps 8, 4 and 0 mm. Zero is the limit just as the pads meet.
  For the three-layer cuff use 0.125, 0.25 and 0.375 mm vertical overlap,
  spanning the proposed [height measurement bound](passive.md). For
  the separate single article use its 0.85 mm nominal overlap. Include
  −8°, 0° and 8° material slope as geometric sensitivities and the
  three local pitches 4, 2 and 1 mm. These slopes are probes with no
  measured prevalence.
- Keep all 432 deterministic combinations per rule. Report separated
  and loaded cases, false contacts and missed loads. On separated
  cases require both scalar and resultant force magnitude <10⁻¹² N.
  On active cases require absolute error in scalar normal sum and
  Euclidean resultant error each ≤max(10⁻⁶ N, 0.1% of the true scalar
  load) and pressure center error ≤0.01 mm. Compare the static
  classification at 0.05 N as a diagnostic. Dynamic qualification
  requires bilateral timing, motion and load criteria absent here.
  Adopt the clipped operator as a local reference only if every cell
  meets its limits. Report paired gains and losses. Repeated pitch
  changes do not create independent trials or a confidence interval.
- Separately screen geometric access at a 4 mm opening on the level
  pile. Require nonzero pressure support for every combination of
  ±2 mm and zero longitudinal positioning error and the three pile
  overlaps. Use the same criterion for each aiming option and radius.
  This tests a tolerance envelope. Only candidates clearing it warrant
  a later trial with moving layers and measured arm errors.
- No resampling, tuning, human intervention or replacement of failures.

## Archived approach checks

[Read](access.py) the two completed rows per radius at 4 and 2 mm from
`pilelift` and `pileband`. Keep the first collision and the sampled
top forces intact. Join the 5 Hz logged tool-center positions to
20 Hz half gaps and finger loads during Touch and Grip before that
collision. Use an upright approximation for the nose height, tool
center minus 29 mm. Resolve the horizontal position along and across
the original cuff. These logs omit actual tilt and local cloth motion.
No post-contact reconstruction from pose alone.

The optional local check reads only the two simulation trace CSVs
authenticated in [the clip index](../evidence/contactfilm.json). Its
`top_z` value is the global maximum midsurface elevation in
[the gallery](../robot/coupled_film.py). Add 2 mm for an upper bound
on the sock surface. The `cuff_x` column tracks the first vertex of
the entire stack, so it cannot locate the sock. If the upper bound
falls below the upright nose, prioritize a vertical access check.
Otherwise local access remains open. Save local diagnostics separately
and keep all raw files private.

## Replay

Use the checkpoint Python environment with a single CPU worker. Start
from fresh output paths. The optional source is the original Codex
simulation clips directory.

```bash
source scripts/env.sh
python -m unittest tests.test_cxcloth_cuff
python -m cxcloth.access --out .local/cxcloth/cxcloth04
python -m cxcloth.access --clips "$CODEX_CLIPS" --out .local/cxcloth/cxcloth04_local
```
