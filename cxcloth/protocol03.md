# cxcloth03 · Independent static drape · 16 December 2026 UTC

## Question and decision

[All twelve archived states](results02.md) pass a static force threshold
yet the measured projections are wrong on eight of nine 5 mm cases.
Changing bending measurements has a large effect on stored energy at
fixed shape. Do independent equilibrium solves reproduce the mismatch?
Can a different measured input or a new constitutive rule improve the
absolute drape without sacrificing ranking or mesh robustness?

This cheap diagnostic precedes any investment in additional gripper
simulations. It supports an engineering decision about *which model to
investigate*. It cannot qualify a hand. The nine measured fabrics are
development data. No household scene, reserved test, archived final
coordinate or hardware intervention enters a solve.

## Source and fixed comparison

- Retain the [nine measured fabrics and definitions](protocol.md),
  including F6/F7 literal KES values, from [Petrak et al., Materials
  14 (2021), 6259](https://www.mdpi.com/1996-1944/14/21/6259).
- Match the mesh, gravity, clamped region, loads, material axes, FAST
  membrane and smooth initial deflection of Fable
  `9824e719022a6a34198d291a9e92998af14a4aaa` batch `fxcloth02`,
  `bench2b.drape`, using its ordinary drape development initialization
  0. [Geometry](geometry.py) and [independent projection](measure.py)
  use NumPy and SciPy, with no Fable imports. Compare the original-rule
  static predictions to the archived dynamic-then-settled values as a
  sensitivity check. A difference >0.02 Kd signals possible solver-path
  or implementation dependence. The trajectories differ by construction.
- Keep the same state, constraints and numerical tolerances across all
  four [rules](protocol02.md#separate-mesh-and-material-effects). The
  suffix FAST or KES applies to bending. Use FAST membrane for all four.

| Name | Bending rule | Purpose |
|---|---|---|
| original | Fable scalar FAST | Independent control |
| corrected | Codex scalar FAST | Isolate principal conversion |
| tensor | Codex triangle tensor FAST | Compare curvature and coupling |
| kes | Codex triangle tensor KES | Isolate bending inputs vs tensor |

The [fixed schedule](study.py) contains 48 solves, one process serially.

| Phase | Fabric | Pitch | Compared | Count |
|---|---|---:|---|---:|
| pilot | F5 | 5 mm | All four | 4 |
| primary | F1–4, F6–9 | 5 mm | All four | 32 |
| boundary | F1, F5, F8 | 5 mm | Original and kes | 6 |
| refine | F1, F5, F8 | 2.5 mm | Original and kes | 6 |

F5 is near-isotropic and shifted +0.0502 in Fable's mesh pair. Include
the pilot results in the nine-fabric primary score exactly once, even
on failure. The boundary control preserves both circular rims. Add
one fitted row on each free side adjacent to the two rims at √3 h/2
offset, phase shifted half a local edge and with the same point count
as its own rim. Re-triangulate, keeping the regular interior outside
these transition bands. This changes local angles and vertex counts,
probing boundary sensitivity without identifying a single cause.

## Equilibrium and checks

The [CPU solver](equilibrium.cpp) computes the gradient and exact Hessian
of the [static potential](shell.py). It retains membrane prestress
and the signed angle second derivatives. For angle vector θ, Jacobian
J and constant angular stiffness Q, the bending Hessian is

    Jᵀ Q J + Σ (Q θ)i ∇²θi.

Use sparse symmetric LDLᵀ with adaptive mass shift, initially
40,000 s⁻². Backtrack along a descent step of at most 5 mm until
sufficient potential decrease. Solver steps have no physical duration.
The shift is numerical. Do not interpret it as damping, fabric or
robot hardware. The new solver has neither collision response nor
thickness. Fable's matched archived drape runs disable self-contact.

Require all of the following for a valid projection.

1. Reach maximum free-node residual ≤0.005 m/s² in at most 600 steps.
   Require positive unshifted Hessian pivots at the final point and a
   monotone energy trace within 10⁻¹⁴ J. This checks a numerical local
   minimum, without identifying a unique physical fold.
2. In independent [NumPy evaluation](shell.py), require residual
   ≤0.005001 m/s², disagreement <10⁻⁵ m/s² and total energy disagreement
   <10⁻¹⁰ J. Require held vertices unchanged.
3. Reject any final overlapping pair of triangles without a shared
   vertex. Sweep boxes then check separating axes including coplanar
   edge normals with 1 nm tolerance. Near touches can be rejected.
   Passing does not exclude swept intersections or overlap of neighbors
   that share a vertex.

Record final peak principal strain, largest hinge angle, lobes at 2 mm
prominence, projected Kd by 0.10 mm scanlines, residual, Newton counts,
factorizations, backtracking, time and process RSS. Flag strains >2%
as transfer concerns separately from projection scoring.

## Scoring and stop rule

- Count a success only for a valid shape within 0.05 Kd of measurement.
  Require at least 6/9 and Spearman correlation >0.8 over all nine
  valid results. No rank or MAE qualification with any invalid result.
  Report absolute and signed errors, Wilson 95% intervals for proportions
  and paired changes (gains, losses and reduction in MAE). Pair original
  to corrected, corrected to tensor, tensor to kes and original to kes.
  [Analysis](compare.py) uses 32,768 paired fabric resamples for
  descriptive percentile intervals. Repeated control variants provide
  no additional independent fabrics.
- Boundary and refinement controls require all three pairs valid and
  each absolute change ≤0.02. Treat any larger change or unavailable
  case as unresolved. No generalization claim. An apparent improvement
  on the nine known fabrics remains provisional even if these gates
  pass. Physical drape over local materials, dynamic response, pinched
  hangs and layer contacts remain separate obligations.
- Write a fresh directory per phase, with immutable case identifiers and
  no retries for credit. Preserve all individual failures and local
  positions and iteration traces. Stop a phase on native backend error.
  Count cap, instability, nonfinite state and failed verification as
  failures. If no pilot solve qualifies, stop before further phases
  and register a revised method separately. Resource limits may pause
  at phase boundaries. Label incomplete runs explicitly. No effect on
  any robot benchmark or hand selection.

## Reproduce

Use a full-history clone containing the frozen Fable object, the
checkpoint Python environment and an existing C++17 compiler with Eigen
3.4 headers. [The loader](equilibrium.py) accepts `CXX` and
`EIGEN3_INCLUDE_DIR` overrides. It compiles to `.local/cxcloth/` on the
first call with Eigen threading disabled. No system installation.
Run the registered source with one CPU worker. Set `REGISTERED_CLOTH`
to the commit introducing this protocol. The runner checks source bytes.

```bash
source scripts/env.sh
python -m unittest discover -s tests -p 'test_cxcloth*.py'
python -m cxcloth.study --registered "$REGISTERED_CLOTH" --phase pilot
python -m cxcloth.study --registered "$REGISTERED_CLOTH" --phase primary
python -m cxcloth.study --registered "$REGISTERED_CLOTH" --phase boundary
python -m cxcloth.study --registered "$REGISTERED_CLOTH" --phase refine
python -m cxcloth.compare --folder .local/cxcloth --out .local/cxcloth/cxcloth03_compare.json
```
