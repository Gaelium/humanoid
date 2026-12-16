# cxcloth04 · Where the cuff pickup loses contact · 16 December 2026 UTC

**The outboard finger recorded no top-layer load before pad collision
in any of the four pile traces at 20 Hz.** The available upright
estimate leaves very little height overlap for the other finger.
Correcting the pressure integration removes a substantial numerical
error in a separate static problem. Both height and contact sampling
therefore warrant investigation before changing end geometry.

The [protocol](protocol04.md), [analysis](access.py) and [contact
operator](cuff.py) were registered at
`6d0df8296a22ae4255738cb4ef43b3147a4d4783`. Original runs and the
nodal pressure rule come from
`0db3004dc9689f8f8f0aa4af2199df5ce8d044ee`. No robot was rerun and
no trajectory was credited.

## Approach on the three-layer pile

The level nominal command puts the lowest point 8.75 mm above the table.
Closing the modeled initial gaps would place a locally uncompressed
three-layer top at 9 mm. In all four traces, subtracting 29 mm from
the recorded tool-center height puts an upright nose at 8.987–8.999 mm
from 10.2 through 11.4 s. The apparent height error consumes
0.237–0.249 mm of the ideal 0.25 mm overlap. Horizontal position is
1.136–1.138 mm into the original cuff with 0.657–0.659 mm transverse
offset. Recorded positions have only micrometre-scale numerical
precision and omit tilt. These are geometry estimates.

| Checkpoint run | Radius | Pitch | First contact s¹ | Inner top peak N² | Outer top peak N² | Collision s |
|---|---:|---:|---:|---:|---:|---:|
| pilelift-0000-acd8cae3 | 2 | 4 | 10.315 | 0.0329 | 0 | 11.44 |
| pilelift-0001-2214c8c0 | 8 | 4 | 10.315 | 0.0351 | 0 | 11.44 |
| pileband-0000-45bf4267 | 2 | 2 | 10.265 | 0.0169 | 0 | 11.44 |
| pileband-0001-08864a30 | 8 | 2 | 10.265 | 0.0197 | 0 | 11.44 |

¹ First recorded force over 0.001 N at the 200 Hz observations.
² Peak of the 20 Hz logged Touch and Grip forces before first collision.
Zeros are rounded logged values. Between-sample loads are unknown.
The [original higher-rate peaks](../evidence/coupled.md) remain the
scoring reference.

A separate check of the two 4 mm **local simulation clip traces**,
authenticated against the original hashes, bounds sock elevation by the
highest midsurface point anywhere in the stack plus its 2 mm contact
radius. This global upper bound spans 8.9993–9.0026 mm. The largest
corresponding overlap bound is 0.01565 mm for R2 and 0.01200 mm for R8.
The upper bound remains positive at each matched frame. It cannot
establish contact at a particular pad. Even a small angle across a
64 mm end could overwhelm the available margin. Recover actual
orientation, end pose and surface motion before interpreting these
numbers as a vertical miss.

## Independent numerical improvement

On a stationary patch parallel to the barrel, compare the checkpoint's
order-two lumped samples to an independent closed-form pressure integral.
The new rule clips triangles to the exact pressure band, integrates
linear basis functions transversely and uses six Gauss points per
remaining interval along the patch. Nodal motion, mass and connectivity
stay unchanged. Every comparison uses the same reference shape and
penalty coefficient.

| Static checks | Original rule | Clipped rule |
|---|---:|---:|
| All scalar, vector and center gates | 220/432 | 432/432 |
| Positive-load cases passing | 10/222 | 222/222 |
| Detached cases passing | 210/210 | 210/210 |
| Missed positive loads | 1 | 0 |
| Wrong side of 0.05 N | 4 | 0 |
| Largest absolute normal sum error | 1.0323 N | 9.13 × 10⁻⁷ N |
| Largest resultant error | 0.9827 N | 1.17 × 10⁻⁵ N |
| Largest center error with both positive | 0.7030 mm | 1.91 × 10⁻⁷ mm |

The 212 gains and zero losses are deterministic numerical comparisons.
They are repeated samplings of related shapes. They provide no estimate
of success probability on household laundry.

- At the original R2 aim, zero opening and 0.25 mm nominal overlap on
  a level pile, only a 0.392 mm band of material contacts. The exact
  scalar load for this **stationary prescribed geometry** is 0.07791 N.
  The old rule gives 0.37646, 0.18823 and 0.09411 N at 4, 2 and 1 mm.
  The new rule gives 0.07791 N at all three. Halving pitch can halve
  the estimated load even when the shape has not moved.
- At the inward R2 aim, 4 mm gap, −8° slope and 0.25 mm overlap,
  the original 4 mm mesh misses a 0.25847 N band entirely. Conversely,
  at 8 mm gap and 0.125 mm overlap on that slope, it predicts more
  than 0.05 N at all three pitches when the true value is 0.04747 N.
- Applying a looser scalar-only 10% diagnostic after scoring, 33, 14
  and 5 of the 74 active cases at each respective pitch still exceed
  it under the original rule. This helps separate force sensitivity
  from the strict 0.1% verification threshold.

Adopt the new operator as a local pressure reference. It does not yet
cover curved faces, finite-barrel ends, changing slip history, moving
contact or layer interactions. Do not substitute it into the moving
solver without those checks. Static values cannot be compared directly
to the measured dynamic peaks.

## Aiming hypothesis

At a 4 mm opening the existing 1 mm aim permits positive pressure on
the outboard nose in 2/9 R2 sensitivities and 0/9 R8. An inward
aim of 5.5 mm for R2 or 11.5 mm for R8 reaches 9/9 each. The grid
assumes a flat sheet, ±2 mm longitudinal error and 0.125–0.375 mm
vertical overlap. The archived upright proxy lies **outside** this
depth range. The single-article R8 cases also show why initial geometric
access cannot certify pickup. They succeed dynamically despite the flat
static test predicting no outboard load at zero gap with the original
aim. The cloth can move into contact.

Keep both new positions as experimental options. A more inward attempt
may push the sock away, make both fingers slide over it, or lift a lower
layer. Verify these failure modes before recommending an offset. The
[passive height screen](passive.md) addresses only compression.

## Reproducibility

[Full pressure table](results/cxcloth04.csv), [public controls and
scores](results/cxcloth04.json) and [separate local simulation trace
diagnostics](results/cxcloth04_local.json) include hashes and all failed
cases. The [registered commands](protocol04.md#replay) took 0.598 s and
0.013 s in the runners with peak RSS 43,184 and 34,816 KiB. No GPU,
interventions or physical work.
