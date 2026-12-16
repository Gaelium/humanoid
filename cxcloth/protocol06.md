# cxcloth06 · Does the loaded finger already use its available friction?

## Decision

A near-stationary patch under a moving finger can coincide with low
traction or with nearly saturated traction at very small normal load.
The latter points to insufficient engagement or support. Increasing
friction alone would still leave a missing opposing force. Use the
recorded wrenches to discriminate without buying new pads, changing
the controller or launching a cloth simulation.

This proposal is contingent on **both** original 4 mm controls passing
the [exact reaction replay](protocol05.md). It uses only the same
archived simulation data. No new success test or task credit. Keep
failure and uncertainty separate from a finding of low utilization.

## Shape-independent bound

The original [friction return](../robot/traction.py) constrains local
tangent force magnitude to μN at every loaded material sample and cloth
substep. For local utilization q = |T|/(μN), 0 ≤ q ≤ 1, define
K = √(1 + μ²). The local force norm is N √(1 + μ² q²). Convexity puts
the square root below its chord 1 + (K − 1)q. Thus, for each rigid
exchange, including its average over 60 cloth substeps,

    |Σ F| ≤ Σ |F| ≤ Σ N + (K − 1) Σ qN.

This gives a lower bound on normal-weighted mean friction utilization.
Cancellations can make it loose. It applies to arbitrary contact
orientations and moving material. It cannot identify local velocity
or distinguish static from kinetic friction.

[The observer](shear.py) subtracts the greatest possible lower-article
resultant, K times its upper normal sum, from the measured force-norm
floor. Subtract the upper top normal sum, divide by K − 1 and clip
negative lower bounds to zero for each exchange. Sum those numerators
across exchanges, then divide by the sum of upper top normal loads.
Keep values over one visible as inconsistencies.

[The exchange](../robot/coupling.py) rounds each contribution on a
2⁻³² lattice. Bound the rounding per recorded component by 2⁻³³
times site count. The original order-two samples are all vertices and
edge midpoints. Each independent chart triangulates a disk, so the
number of such sites is at most 4 times its vertex count by the planar
edge bound. Apply the bound separately to upper and lower articles
for normal sums and √3 times the combined component error to resultant
norm. The average preserves the same bounds. Repeat after increasing
each normal upper bound by 0.1% and reducing each observed force
norm by 0.1% as an adverse precision sensitivity. This additional
margin is a diagnostic. It cannot certify all floating-point or model
errors.

## Secondary direction check

Translate the reaction moment at the packet origin to the actual
cylindrical center and project onto the packet's second basis axis.
For an instantaneous circular barrel a radial normal produces zero
moment about this axis. Normalize by μ times top normal sum times
(R + 2 mm), the nominal uncompressed distance to a material sample.
Sign it positive against closure on a level sheet. Compare with the
signed resistance directly along the closing direction. The ratio
is descriptive only. The exchange averages a moving pose. Compression,
end geometry, off-barrel contacts and rounding can bias this signal.
The force-norm bound above is independent of the moment estimate.

## Fixed windows and gates

Use both fingers of both 4 mm controls from Touch at 10.02 s through
the tick before first mapped rigid pad contact. Require original
journal signature, exact replay status, local pose hash, contiguous
ticks, and top impulse agreement with cxcloth05 to 10⁻¹² N·s. Keep
ticks with top normal sum >0.001 N and exactly zero recorded other
normal. Report excluded loads and retained fraction. Require at least
20 ms total retained observations per finger, ≥90% of its top normal
impulse, and no adverse consistency failures to interpret it. Report
insufficient data otherwise.

Classify high utilization only if the adverse lower fraction reaches
0.90. A lower bound below that level leaves actual use unresolved.
Compare an explanation involving low available normal force to a
pure loss of shear by also checking the 0.05 N bilateral criterion
and movement findings in cxcloth05. A high result does not establish
continuing slip and does not choose a new aim, pad or height.

## Local replay

Use the same read-only progress directory, isolated CPU environment
and local cache variables as [cxcloth05](protocol05.md#local-reproduction).
Keep the original pose files local and retain the short JSON summary.

```bash
taskset -c 20 nice -n 10 "$MJ41_PYTHON" -m unittest tests.test_cxcloth_shear
taskset -c 20 nice -n 10 "$MJ41_PYTHON" -m cxcloth.shear \
  --progress "$CODEX_PROGRESS_DIR" --replays "$TMPDIR" --out "$TMPDIR/cxcloth06"
```
