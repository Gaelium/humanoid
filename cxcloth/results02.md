# cxcloth02 · Static forces and pinched shape · 16 December 2026 UTC

**All twelve archived drapes satisfy the force tolerance.** The prior
physical drape discrepancy persists on equilibrated states for the stated
model. A further reduction in residual force alone is a lower priority
than testing the material measurements, discretization and possible
alternative stable folds.

[Registered protocol](protocol02.md) and source
`93da5f53096122d33fbe1e4823338cdd44025ed3`. [Numerical
records](results/cxcloth02.json) refer to [hashed archived
states](results/cxcloth01_local.json) from Fable
`9824e719022a6a34198d291a9e92998af14a4aaa`, `fxcloth02`. This independent
static implementation took 1.34 s inside the runner on one CPU core and
128,544 KiB peak RSS. No Fable code, GPU, trajectory replay, human
interventions or new robot credit. Use the [replay commands](protocol02.md#replay)
with the original arrays. The synthetic verification suite works without them.

## Drape equilibrium

The largest unbalanced force per free-node mass ranges from 0.0196 to
0.04985 m/s², below the 0.05 limit in every case. At the peak node an
independent finite difference agrees within 0.00000028 m/s². This is a
local stationarity check. It cannot establish stability, uniqueness or
the quality of the dynamic trajectory.

The energy columns below are ratios to Fable's bending energy at **the
same coordinates**. The membrane and weights are unchanged. The KES
column uses the literal values in the [published
tables](https://www.mdpi.com/1996-1944/14/21/6259). All strain values
are maximum absolute engineering strains at the final state, evaluated
as max |λ − 1| on principal stretches.

| Fabric | Pitch mm | Peak residual m/s² | Strain % | Irregular share % | Clamp share % | Corrected scalar FAST | Tensor FAST | Tensor KES |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| F1 | 5 | 0.04298 | 1.56 | 44.7 | 24.4 | 1.108 | 0.947 | 0.360 |
| F2 | 5 | 0.04217 | 2.33 | 47.3 | 25.1 | 1.079 | 0.954 | 0.339 |
| F3 | 5 | 0.01963 | 2.27 | 47.6 | 27.0 | 1.025 | 1.009 | 0.387 |
| F4 | 5 | 0.04925 | 1.48 | 40.1 | 21.4 | 1.082 | 0.939 | 0.394 |
| F5 | 5 | 0.03973 | 1.85 | 44.8 | 24.2 | 1.009 | 1.013 | 0.381 |
| F6 | 5 | 0.04896 | 2.04 | 43.4 | 22.7 | 0.997 | 1.036 | 2.152 |
| F7 | 5 | 0.04608 | 1.70 | 42.9 | 22.4 | 1.024 | 1.002 | 2.260 |
| F8 | 5 | 0.04928 | 1.74 | 44.3 | 25.1 | 1.175 | 1.012 | 0.301 |
| F9 | 5 | 0.04447 | 1.35 | 45.3 | 24.5 | 1.328 | 1.278 | 0.510 |
| F1 | 2.5 | 0.04917 | 2.43 | 26.8 | 14.7 | 1.108 | 0.939 | 0.356 |
| F5 | 2.5 | 0.04985 | 3.26 | 27.9 | 12.9 | 1.009 | 1.011 | 0.381 |
| F8 | 2.5 | 0.04889 | 1.64 | 31.6 | 14.5 | 1.186 | 1.053 | 0.317 |

At 5 mm, 17.5% of active hinges touch irregular faces yet carry 40.1–47.6%
of the bending energy. At 2.5 mm, 8.7% carry 26.8–31.6%. Clamp and
irregular shares overlap. This concentration could reflect genuine
curvature at the clamp, mesh bias or both. It triggers the predeclared
mesh geometry control on all twelve shapes.

The 5% energy sensitivity gate is triggered in 7/12 corrected scalar,
5/12 FAST tensor and 12/12 KES tensor comparisons. Principal correction
adds up to 32.8% bending energy at the supplied shapes. For seven
fabrics the KES tensor energy falls to 30–51% of the Fable value.
F6 and F7 rise above twice the original. Verify these measurements
independently before any material substitution. Retain both outliers in
all denominators. A new solve is needed to see what happens to the
projected areas.

## Pinched shape

The original pointwise score remains the decision metric. Two diagnostic
transformations independently test the effects of flipping a symmetric
solution and reorienting it around the initial top edge.

| Pinched comparison | Raw RMS mm | Reflected RMS mm | Rotated RMS mm | Rotation ° |
|---|---:|---:|---:|---:|
| 5 vs 2.5 mm at 2 ms | 15.823 | 15.817 | 15.814 | −0.126 |
| 10 vs 5 mm at 2 ms | 12.821 | 12.987 | 12.634 | +0.528 |
| 2 vs 1 ms at 2.5 mm | 2.901 | 2.808 | 2.900 | +0.012 |
| 2 vs 1 ms at 5 mm | 16.473 | 16.486 | 16.247 | −0.655 |
| Lattice rotated 90° at 2.5 mm | 1.861 | 1.705 | 1.108 | +0.358 |

Neither transformation halves RMS in any of the five pinched pairs.
The principal mesh comparison retains more than 99.9% of its raw error
after either correction. Even allowing rotation despite the finite clamp
orientation leaves every pinched pair outside the 1 mm gate. Investigate
the simulated clamp footprint and local strain during closure, together
with the evolving folds. The final sparse grids cannot resolve these.

## Engineering decision

Continue to withhold claims for jaw selection, actual pile separation
and full garment handling. Compare matched equilibrium solves with an
independent geometry control. Separate rigid-effector reach concerns
from model calibration before spending simulation time on another
coupled robot pickup. A passive sheet-and-clamp fixture could supply
a much stronger physical reference than simply repeating numerical
pinches.
