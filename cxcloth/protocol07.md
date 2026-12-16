# cxcloth07 · Does the moving pressure band fall between material samples?

## Engineering question

[The two 4 mm pile controls](results05.md) lose the sock before Lift.
The low inboard barrel overlaps the ideal level top throughout closure.
The original exchange nevertheless reports intermittent force. At
the first 8, 4 and 0 mm openings both fingers register zero normal
force. A narrow pressure band can cross a whole row of integration
sites at once and then disappear until the next row arrives.

Reproduce the spatial part of that mechanism at recorded poses with
the settled material held still. Test whether fixed, staggered contact
sites preserve pressure as the band travels. The separate [clipped
operator](results04.md) already solves an idealized parallel-axis
problem but its integration points move with the hand. Applying its
history directly to a different material point each step could create
unphysical tangential forces. The proposed rule attaches each sample
permanently to the same material coordinates and keeps the original
degrees of freedom.

Only prescribed geometry, pressure and computational size are tested
here. The samples do not represent an extra coupled attempt, a change
to either arm's success record, or a grasp on moving cloth.

## Frozen inputs and scope

- Keep checkpoint `0db3004dc9689f8f8f0aa4af2199df5ce8d044ee` and both
  original pilelift rows. Require verified [R2](results/cxcloth05_0.json)
  and [R8](results/cxcloth05_1.json) replay state and local file hashes.
  Reconstruct and verify the intact three-article charts
  from [the original pile generator](../robot/coupled_room.py). Use
  only the top sock for pressure. The other charts are retained for
  site counts.
- Fix the entire top geometry at its saved `w_before` position, 9.55 s,
  and retain the measured cylinder poses. Use the 63 scheduled samples
  from 10.20 s through 11.44 s at 50 Hz, plus the first measured
  openings ≤8, ≤4 and ≤0 mm. The last crossing is the first mapped
  rigid collision at 11.4445 s. This gives 66 poses per control, both
  fingers, 264 evaluations per rule. Use the same poses for every
  method and retain every failure. No new reference points, resampling,
  feedback to the arm or intervention.
- Use zero velocities to isolate geometry and normal elasticity.
  Do not apply damping, tangential force, gravity relaxation or servo
  corrections. Record the original exchange normal at the same tick
  as context. Count inboard poses with a resolved stationary reference
  above 0.001 N and zero dynamic force. Record how many also have zero
  original quadrature force on the stationary geometry. Coincidence
  alone cannot distinguish changing contact shape, damping and slip.

## Finite-barrel reference

[The independent integral](material_sites.py) uses the three-dimensional
piecewise affine geometry of the original triangles and their original
material areas. All queried points must lie on the distal side of the
barrel center plane. For unit axis a, center c, p = x − c, define
z = a·p, r = |p − za|, radial distance r − R and cap distance
max(0, |z| − 32 mm). In this study r must exceed R. Their Euclidean
combination d gives point-to-cylinder distance. Use contact pressure
0.05 max(0, 2 − d) N/mm², with d in mm. Use the signed radial and cap
components to integrate the force vector. Match the checkpoint's
[original rest contact law](../robot/coupling.py) on this domain.

Parameterize a triangle from the distinct longitudinal vertex through
a point along its opposite edge. For each transverse Gauss point,
the ray is p(t) = p₀ + tv. Squared distance to the axis along the ray
is quadratic. Clip the ray to [0,1] and to the interval where r < R+2.
Integrate using the rest-area measure 2 A t dt ds and evaluate full
finite-end distance at every included site. A conservative horizontal
bound skips distant faces. Active points require |z| < 34 and r < R+2,
so a lower bound h on the vertical component of the radial vector
limits longitudinal distance to √((R+2)²−h²) + 34|aₓ|. Obtain h by
subtracting the highest settled vertex and 34|a_z| from center height
and clamping the result to zero.

Check 32 transverse × 16 longitudinal against 64 × 32 points. For
positive reference loads require absolute errors in both scalar and
vector ≤max(0.000025 N, 0.5% of fine load). Above 0.001 N require
pressure centroid differences ≤0.02 mm along and ≤0.25 mm across the
article. On detached cases require both scalar and resultant ≤10⁻¹² N.
Keep unconverged rows and withhold qualification if any reference
fails. The finer integral is a numerical reference. Synthetic tests
compare its level limit against closed form and check a cap normal.

## Fixed contact sites

Preserve the original [order-two rule](../robot/quadrature.py)
everywhere as a control. For the alternatives change only faces on
the top chart whose leading x is within 32 mm of the cuff. Keep the
original node areas contributed by every other face. Preserve all
lower-article sites, force distribution by barycentric weights, and
the full set of material vertices and hinges.

1. **Nodes** uses the original vertices and edge midpoints throughout.
2. **Orbit12** uses the existing order-two orbit rule on the selected
   chart subset. This control has twelve samples per selected triangle.
3. **Aligned** and **staggered** each use 12, 24 or 48 samples per
   selected triangle in the 4 mm chart. Split at the middle longitudinal
   coordinate if necessary. One transverse midpoint integrates the
   affine basis on each section. Along the triangle place two Gauss
   points in each of 6, 12 or 24 intervals. For n+1 intervals the
   internal cuts are (j+φ)/n for j = 0 through n−1. Aligned uses φ=½.
   Staggered adds the golden ratio's fractional part times transverse
   centroid offset divided by the material edge pitch. Wrap to [0,1)
   and use the center of the corresponding one of 32 equal bins to
   limit very small areas. The phase depends only on the material
   chart. This changes the timing of encounters with the traveling
   band across the width. No force-triggered sample reassignment.
4. Each material sample is stored as three vertex IDs, three weights
   and a rest area. Interpolate position and velocity by those weights
   and apply the transpose for load. This preserves force, moment and
   discrete virtual work. Unit tests check mass fractions, virtual
   work, stack isolation and independence from triangle ordering.
   Positive weights cannot by themselves establish dynamic stability.

## Acceptance and decision

On the fine integral, label ≤10⁻¹² N detached and >0.001 N resolved.
At positive loads require scalar and vector errors each ≤max(0.00025 N,
10% of the reference scalar). At resolved loads additionally require
a positive prediction and pressure centroid errors ≤0.10 mm along
and ≤2 mm across the article. On detached cases require scalar and
vector magnitude ≤10⁻¹² N. Report missed resolved loads, spurious
contacts and paired gains and losses separately.

Advance a rule for coupled testing only if **both radii** clear all
reference checks, at least 95% of positive cases pass, no resolved
load is missed, no contact is created on a detached case and the
total site count stays ≤150% of the original across the stack.
Favor the lowest qualifying count. At equal count compare the worse
of the two mean positive-load scalar errors. Report equal-count
aligned and staggered results even if neither qualifies. Do not
interpret repeated time samples as independent trials or estimate
household reliability from them. A site count bounds memory for the
friction histories. It does not establish simulation throughput.

## Reproduction

Use the [same CPU-only environment](protocol05.md#local-reproduction)
and the original read-only progress directory with both original
replay outputs under the local temporary directory. Keep the dense
inputs private. The short table and summaries include every sampled
failure. The table rounds to ten significant figures after scoring.

```bash
taskset -c 20 nice -n 10 "$MJ41_PYTHON" -m cx.cool unittest tests.test_cxcloth_sites
taskset -c 20 nice -n 10 "$MJ41_PYTHON" -m cx.cool cxcloth.site_replay \
  --progress "$CODEX_PROGRESS_DIR" --replays "$TMPDIR" --out "$TMPDIR/cxcloth07"
```
