# cxcloth12 · Which way is the hand pushing?

## Decision

[Top pressure](results09.md) and the [shape of a raised
patch](protocol11.md) can disagree. Pressing down on two places
can produce the same two normal readings as a pinch. Use the signed
reaction on each pad to check whether the current command squeezes
across the article, loads the stack downward, or supports weight
upward. This is a secondary diagnostic proposed after inspecting
the R2 control's zero outboard normal and low rise. Read existing
Grip records only. No integration, solver change or new completion
credit. Keep all original acquisition, machine and safety criteria.

## Signed force bounds

The [coupling kernel](../robot/coupling.py) accumulates minus the
force applied to all material sites into the recorded arm reaction,
then averages over 60 substeps. For each end and each exchange let
P be its **negative** recorded reaction vector. Let T and B be the
separately recorded sums of positive normal forces on the top and
lower articles. Under the [friction law](../robot/traction.py),
a contact with scalar normal N has resultant norm at most KN, where
K = √(1 + μ²) and μ = 0.78. The triangle inequality preserves this
bound when summing sites and averaging substeps.

The arm reductions round each component and each normal sum per
site to a 2⁻³² N lattice. Use ε = 2⁻³³ N, actual site counts n
on top and m on lower articles, and a sensitivity δ. For a recorded
force P use these conservative envelopes under the stated model.

    T⁺ = (T + nε)(1 + δ)
    B⁺ = (B + mε)(1 + δ)
    C  = K T⁺
    E  = √3 (n + m) ε + δ K(T + B) + K B⁺

The first two terms in E allow component rounding and a perturbation
of the total force vector with norm up to δK(T+B). The third term
allows all lower contact to point arbitrarily. The unknown top force
must lie within distance E of P and distance C of zero. If |P| > C+E
the two balls are disjoint. Record all such inconsistencies for the
rounding-only model δ = 0 and the primary sensitivity δ = 0.001.
Withhold interpretation of the whole cell on any primary inconsistency.
The extra 0.1% is an explicit sensitivity to numerical error. It does
not cover unknown physical model errors.

For each unit direction u bound the top projection by intersecting
[−C, C] with [P·u−E, P·u+E]. These outer intervals can include
unattainable combinations of directions. Use the initial horizontal
cuff direction x from the free edge into the article and world up z.
Finger 0 is inboard and pushes toward −x on closure. Finger 1 pushes
toward +x. Use the following three independent diagnostics.

- U is the sum of both upward projections. Positive values indicate
  upward support. Negative values indicate downward loading.
- Q is the lesser of the inboard −x and outboard +x projections.
  A positive value requires both ends to push toward one another
  along the initial chart axis. It can include sliding traction.
- H is the sum of both +x projections. Its impulse measures push
  toward the body of the article. The sign reverses for an outward
  push. It omits table and interlayer reaction.

For U and H sum the interval endpoints. For Q take the minimum of
the corresponding endpoints. Keep the article orientation fixed for
all exchanges so this measurement does not require replaying a changed
path from an earlier pose trace.

## Windows and reporting

Use every authenticated Grip prefix of [cxcloth09](protocol09.md).
Rebuild and verify the original numerical identity, contiguous block
digests, reaction hash, shell clock, acquisition and observer score.
Check original reaction bytes against the historical journal for
original-site controls. Compare variants only to their same-radius
controls. Keep aborted jobs and incomplete stages separate.

1. Use all 6,400 Grip exchanges starting at tick 40,800.
2. Use the same first 4,978 exchanges as the continuity comparison.
   This ends before the original pad collision. A variant's actual
   contact can occur at a different tick.
3. Use the final 480 exchanges before Lift, the window of the
   original acquisition score. Also check the corresponding 24
   sampled normal readings against that score.

Report U and H impulse intervals, peak U and Q intervals, and ticks
where U or Q is unambiguously above +1 mN or U below −1 mN. Count
bilateral contacts at or above 50 mN on both top channels and their
intersection with each directional finding. Count ticks with any
recorded lower normal. Signs can remain unresolved. No category
requires another and a squeeze can coexist with downward force.

Use the [full top weight](engagement.md#distinguishing-pressure-from-support)
W = 0.0258 × 9.81 N as a scale. Count ticks where the sum of C can
reach W, where the upper bound on U can reach W, and where even the
lower bound on U reaches W. Reaching the scale at an instant cannot
demonstrate lifting, detachment or stability. A weaker force can
still lift an edge. Keep the original partial-lift criterion intact.
No trials or confidence intervals can be inferred from sampled times.

## Controls and execution

Test known forces in both coordinate directions, chart rotation,
a lower contact masking a top force, empty contact, a physically
inconsistent reaction, and the acquisition grid. Use a supervised
CPU lane and the same native MuJoCo 4.1.0 environment with CUDA
hidden. Run the [reader](support.py) separately for each available
cell, beginning with `nodes2`.

```bash
source scripts/gpu-env.sh
taskset -c 28 nice -n 10 "$GPU_PYTHON" -m cx.cool unittest tests.test_cxcloth_support
taskset -c 28 nice -n 10 "$GPU_PYTHON" -m cx.cool cxcloth.support nodes2
```

The output directory under `.local/cxcloth/cxcloth12` is unique to
an invocation. Preserve interrupted starts. Keep raw force arrays,
local journals and telemetry outside Git. The compact JSON records
the source and input digests. A retry rereads the same immutable
trajectory, contributing zero additional household trials.
