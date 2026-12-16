# cxcloth06 · The loaded finger is near its simulated friction limit

**The inboard pad uses at least 98.60% of its available shear in R2
and 98.72% in R8 on the retained exchanges, under the specified adverse
precision perturbation.** Its peak normal force remains below the
0.05 N acquisition threshold. The outboard pad has no measured load
in either control, so its friction utilization is undefined. Prioritize
two-sided engagement and normal support. Changing the friction
coefficient alone cannot give a detached finger tangential authority.

## Evidence

The [protocol](protocol06.md) and [observer](shear.py) were registered
at `66d6b4a85065587366c5144e42fedac64999ed26`. The analysis ran at
`7c428731d5efb79aaec49f14ec7e7cd907a4d54e`. Both original 4 mm
pilelift controls passed [reaction replay](results05.md). The
[complete summaries](results/cxcloth06.json) include hashes of their
individual replay reports. No dynamics ran during this calculation.

| Inboard pad, Touch until first rigid contact | R2 | R8 |
|---|---:|---:|
| Exchanges above 0.001 N without measured lower load | 1,808 | 2,518 |
| Total selected time, ms | 452.0 | 629.5 |
| Fraction of top normal impulse represented | 99.65% | 99.74% |
| Nominal lower bound on weighted utilization | 99.55% | 99.67% |
| Adverse lower bound | 98.60% | 98.72% |
| Inconsistent exchanges, nominal or adverse | 0 | 0 |
| Closing resistance impulse, N·s | 0.005316 | 0.008654 |
| Signed axial torque ratio | 0.99836 | 0.99933 |

Both inboard cases clear the registered 90% adverse lower bound at
adequate coverage and duration. The observations are intermittent.
The two outboard cases have zero qualifying exchanges and remain
unscored. Neither hand earns acquisition, slip recovery or lift credit.

## Interpretation

The lower bound follows from the resultant force, the normal sum
and the simulated friction coefficient of 0.78. The convexity
argument in [the protocol](protocol06.md#shape-independent-bound)
accounts for differing normal directions. It estimates normal-weighted
utilization within each included exchange, aggregated by impulse.
It does not mean that 98% of the material, time or individual contacts
are sliding. The sensitivity test addresses recorded force precision,
without certifying the friction coefficient, numerical scheme or
real textile response.

The signed reaction and separate moment check are consistent with
traction opposing closure. The monitored [47-point patch](results05.md)
hardly moved between observations. Together these findings support
the hypothesis that the inboard pad travels over the top while the
opposing pad misses. Static friction can also reach its limit. A
transient push followed by return would be invisible at the endpoints.
The [moving-site probe](pickup.md#time-resolved-instrumentation)
addresses relative velocities and travel before Lift.

## Additional geometric bound

This post-analysis calculation concerns only an undeformed level
sheet, the recorded heights and attitudes, and the original contact
law at rest. It provides a check on what a **pure horizontal shift**
could achieve if height and shape stayed fixed.

Let a be the unit cylinder axis, R its radius in mm, z its center
height, and b its lowest point. The [recorded closing poses](results05.md)
give b ≥ 8.987 mm and an end-to-end rise below 0.00044 mm over the
64 mm span, hence |a_z| < 0.000007. For a material point on the
7 mm plane to contact the barrel, its axial offset must be under
34 mm including the 2 mm skin. Its radial vector must therefore
have vertical magnitude at least z − 7 − 34|a_z|. In mm, the
largest possible radial overlap δ satisfies

    δ ≤ R + 2 − (z − 7 − 34|a_z|)
      = 9 − b + R(1 − √(1 − a_z²)) + 2|a_z|
      < 0.0131.

Across the projected axis the possible half-width is bounded by
√(2(R+2)δ), under 0.512 mm even for R8. Along that axis the length
is bounded by 68/√(1−a_z²), under 68.001 mm. Multiplying this bounding
rectangle by the maximum pressure gives

    N < 2 × 0.512 × 68.001 × 0.05 × 0.0131 N < 0.046 N.

This upper bound even grants full material coverage across the barrel.
**An inward shift by itself cannot reach 0.05 N on this static plane
at those heights.** A moving hand can change height under reaction.
A real cuff can compress, wrinkle or roll between the fingers. The
bound leaves those outcomes open. Preserve the independent aim and
height comparisons and test the contact quadrature before attributing
a moving-force change to either.

## Reproduction and resources

Use the [registered command](protocol06.md#local-replay) with
`cx.cool` after `-m` for the local package-temperature guard.
The analysis took 0.124 s inside the runner and 78,460 KiB peak RSS.
The outer supervisor sampled a 92 °C package peak and suspended the
process for 5.46 s before analysis. One CPU, no GPU, interventions
or physical measurements. The wrenches and archive data stay local.
