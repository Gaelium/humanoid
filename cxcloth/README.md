# Textile transfer · Codex development

## cxcloth01 · 16 December 2026 UTC

**Keep the current hands unqualified for layer separation.** A corrected
conversion from measured bending rigidity to triangle hinge stiffness
reproduces both input directions in all 27 numerical checks. Fable's
conversion passed six. The measured drape and pinched-hang tests still
fail on the frozen solver. A physical improvement from the conversion
remains untested.

The [protocol and derivation](protocol.md) were committed in
`1759738d8f5073a859bfa66a9890125ab901cbc8` before scoring. Fable reference
`9824e719022a6a34198d291a9e92998af14a4aaa`, batch `fxcloth02`. I checked
the source, recomputed published scores, remeasured archived states and
ran independent cylinder tests. No Fable code or new robot motion ran.
The optional state audit uses local outputs whose generating source was
not independently captured. The numerical agreement below ties them
to the published summary.

### Principal bending

The angles of triangular faces depend on the deflection at the endpoints
of their shared edge. Omitting that deflection biases the directional
stiffness. The original rule can *underestimate* stiffness even though
the same model predicts *too little* drape. Correcting this error alone
could therefore make the drape discrepancy larger.

| Both principal directions within 1% | Fable rule | Codex rule |
|---|---:|---:|
| 5 mm pitch | 2/9 | 9/9 |
| 2.5 mm | 2/9 | 9/9 |
| 1.25 mm | 2/9 | 9/9 |
| Largest warp error, magnitude | 9.403% | 0.00581% |
| Largest weft error, magnitude | 37.874% | <0.00001% |

The three pitches repeat the same nine FAST fabric descriptions. Seven
descriptions gain and none lose at each pitch. This is a deterministic
constitutive check. No binomial inference over mesh pitches. F5 and F6
are close enough to isotropic that both conversions pass. F9 has the
largest original weft error. Adopt the new rule for principal cylinder
checks on equilateral lattices, retain the original as a control and test
twist, mixed curvature and irregular elements separately.

### Measured Cusick drape

All nine Fable projections at 5 mm exceed the measured drape coefficient
Kd. Mean signed error and MAE are both 0.1528. Rank correlation 0.917
passes, yet only F9 is within 0.05. That is **1/9** against a required
6/9, descriptive Wilson 95% interval 2.0–43.5%. These are development
fabrics from [Petrak et al. (2021)](https://www.mdpi.com/1996-1944/14/21/6259).
This small sample does not represent household textiles.

| Fabric | Measured Kd | Fable 5 mm | Fable 2.5 mm | Refined minus coarse |
|---|---:|---:|---:|---:|
| F1 | 0.222 | 0.4465 | 0.4309 | −0.0156 |
| F2 | 0.227 | 0.3764 | — | — |
| F3 | 0.285 | 0.3917 | — | — |
| F4 | 0.319 | 0.5211 | — | — |
| F5 | 0.348 | 0.4499 | 0.5001 | +0.0502 |
| F6 | 0.403 | 0.6289 | — | — |
| F7 | 0.442 | 0.6468 | — | — |
| F8 | 0.548 | 0.6844 | 0.6148 | −0.0696 |
| F9 | 0.647 | 0.6706 | — | — |

The three refinements pass 0/3 within 0.05. Two shifts exceed 0.02
in opposite directions. Independent union integration of all twelve
archived meshes agrees within 0.000176 Kd, far below the observed error.
The discrepancy persists under a different projection algorithm.

### Corner hang

Independent measurements of all ten published 3D comparisons at 1,271
material points agree within 0.01 mm for RMS and maximum. Tightening the
two upper clamps by 100 mm changes the outcome.

| RMS change (mm) | Unpinched | Pinched | Pinched out of plane |
|---|---:|---:|---:|
| 10 vs 5 mm at 2 ms | 0.566 | 12.821 | 11.418 |
| 5 vs 2.5 mm at 2 ms | 0.031 | 15.823 | 15.310 |
| 2 vs 1 ms at 5 mm | 0.606 | 16.473 | 15.852 |
| 2 vs 1 ms at 2.5 mm | 0.00031 | 2.901 | 2.799 |
| Lattice rotated 90° at 2.5 mm, 2 ms | 0.022 | 1.861 | 1.771 |

For the pinched 5 vs 2.5 mm pair the four bands from top to hem change
by 4.11, 7.65, 13.28 and 26.54 mm RMS. The largest row RMS occurs at
the hem. The largest single displacement reaches 75.72 mm. The error
extends well beyond the clamp. The 2.5 mm timestep pair has its largest
row RMS 120 mm from the top. Both pitch and timestep miss 1 mm. Fable
reports 7–97 unconverged steps per pinched run, despite small drift over
the last second. Its sampled peak principal strain reaches 8.343% against
a 2% limit, versus 0.8434% without closure. This inherits the solver's
every-ten-steps plus final sampling. The archived grids cannot verify
that local strain or identify its peak location. The pinched case uses
isotropic cotton. The directional correction cannot explain that failure.

### Reuse and limits

Fable's comparisons table §8 overlooks two earlier checkpoint checks
against measured motion. [Cotton transfer](../evidence/cotton.md)
passed 3/15 and [VBD](../evidence/markers.md) passed 0/3 per fit, with
three motions shared. Their dynamic marker errors and Kd measure
different properties. They support the same decision. Continue to defer
a hand choice from cloth results, especially as [all six pile
attempts](../evidence/coupled.md) failed and mesh refinement changed
the narrow towel verdict. A kinematically imposed fold provides no
pickup, separation or full chore credit.

[Portable records](results/cxcloth01.json) and [local state
remeasurements](results/cxcloth01_local.json) carry source, procedure,
environment and input hashes. The single CPU processes took 0.013 s and
0.358 s inside the runners, respectively, with peak RSS 89,900 and
142,632 KiB. No GPU or human intervention. Reproduce with the
[registered commands](protocol.md#commands). Generate the local figure
from the two sanitized files and the frozen summary with
`python -m cxcloth.figure`. The image stays in `.local/cxcloth/`.

## cxcloth02 · 16 December 2026 UTC

[Static checks on the same drapes](results02.md) found that all twelve
meet the free-node force tolerance. Irregular hinges carry over a
quarter of the bending energy even at 2.5 mm. Neither a simple swing
nor reflection explains the pinched mesh discrepancy.

## cxcloth03 · 16 December 2026 UTC

[Independent direct static solves](results03.md) verify 35/36
equilibria. The corrected scalar conversion loses F9. Tensor KES
gains F3 and F5 yet fails the absolute drape gate, and F1 hits the
iteration cap. Boundary and refinement controls remain open. The
[unpowered gauge proposal](passive.md) includes printable CAD source,
optical measurement limits and an uncertainty-aware scorer.

## cxcloth04 · 16 December 2026 UTC

[Recorded pile approaches](results04.md) leave 0.001–0.013 mm of
nominal level overlap in the upright pose approximation. No outboard
finger load was logged before collision. Integrating over the actual
contact band passes 432/432 static checks versus 220/432 for the
original nodal rule. Inward aiming improves static edge access and
remains unqualified for moving layers.

## cxcloth05 · 16 December 2026 UTC

[Exact rigid replay of both pilelift controls](results05.md) recovers
no outboard top load in 5,698 exchanges per end. During closure the
inboard nose overlaps a hypothetical level sock on every sampled tick,
yet load is intermittent. The inboard finger travels over 18 mm and
the monitored patch moves under 0.00165 mm between observations. Keep
the original failures. Check the contact sampling and transient motion
before recommending a changed aim.

## cxcloth06 · 16 December 2026 UTC

[Reaction wrenches](results06.md) bound the normal-weighted use of
available shear from below at 98.60% and 98.72% under the registered
adverse sensitivity. The opposing fingers are unloaded. A separate
static bound puts both ends below the 0.05 N threshold at the
recorded heights even with full planar coverage. Test engagement,
contact coverage and height independently.

## cxcloth07 · 16 December 2026 UTC

[Fixed sites staggered across the cuff](results07.md) clear 263/264
stationary pressure checks at recorded poses versus 135/264 for the
original sites. The new rule adds 8.98% to the pile's site count,
leaves all vertices unchanged and misses none of the 127 resolved
loads. Advance stagger12 to a moving-cloth test. Keep the single
transverse center error and both original pickup failures.

## cxcloth08 · 16 December 2026 UTC

[Moving-cuff tests](results08.md) reduced force RMSE relative to mean
load from 112.35% and 92.49% to 1.63% and 0.74% against denser sites.
Stagger12 eliminated all 4,511 complete dropouts above 2 mN in that
model. The finger still slid about 18 mm relative to the surface,
and the opposite finger never loaded. Both historical pickups fail.
Advance to a [two-way test](coupled_plan.md) before changing the hand.

## cxcloth09 · 16 December 2026 UTC

[Full-stack preparations](results09.md) exposed a radius artifact
in the original contact sites. Both ends reported the same load on
a centered synthetic pinch. Stagger12 restores the expected ordering.
The first GPU profile checks two restart blocks before loading.

## cxcloth10 · 16 December 2026 UTC

[Matched hand contact](results10.md) passed 24/24 CPU–CUDA numerical
checks. A batch ran 2.42× faster through the first answer and 228.78×
faster at the warm median with CUDA graphs. This isolates hand
contact on fixed geometry. Whole-program throughput remains open.

## cxcloth11 · 16 December 2026 UTC

[Measuring material between the two ends](results11.md) found that
the cuff remained at least 3.986 mm below the center plane in all
32 open R2 control samples. The [full-stack Grip diagnostic](results09.md)
matched 9,682 archived reactions with zero passing acquisition samples.
All three resumptions hit CPU thermal stops, including a stop after
the final diagnostic was saved. The independent CPU data audit passed.

## cxcloth12 · 16 December 2026 UTC

[Stagger12 under full feedback](results09.md) cut complete inboard
dropouts from 2,894 to 12 of 4,978 exchanges. [Signed loads](results12.md)
show the added contact pressed the sock downward in all 480 final
exchanges. The opposing pad missed and acquisition still failed.
Test opposing engagement and lift separately from normal pressure.
