# cxcloth02 · Residual forces and hanging shape · 16 December 2026 UTC

The [first audit](README.md) found that Fable's principal-direction rule
can be far off target and that a pinched hem moves by centimetres between
resolutions. A low-cost diagnostic can distinguish several possible
causes before running another solver or changing a hand.

## Frozen inputs and stop rule

Read the same twelve archived drapes and twelve hangs from `fxcloth02`
as [cxcloth01](protocol.md) and require the stored hashes in the
[sanitized index](results/cxcloth01_local.json). Preserve all material
measurements and pitch, clock and orientation pairs. No fitting, new
states, interventions, robots or Fable execution. Stop on altered,
missing or nonfinite data. Keep every numerical failure. These are
deterministic checks on previously seen development data, with no new
population or household claim.

## Check force balance

Fable `9824e719022a6a34198d291a9e92998af14a4aaa`, `bench2b.drape`,
runs a dynamic phase then tries to settle the sheet. Small steps alone
may occur in stiff systems with residual forces. Compute the static
energy gradient independently using its stated `ipn.py` and
`ipn_kernels.py` energy, no damping, external contact or inertia.
Use the corrected disc mesh from [measure.py](measure.py). Keep
radii ≤90 mm fixed. Lump each face mass equally on its three nodes.
Gravity is 9.81 m/s² downward. With rest area A and shape gradient F,
the membrane energy for orthotropic FAST data is

    E = ½ A (C11 eu² + C22 ev² + G γ²)
    eu = (Fu·Fu − 1)/2,  ev = (Fv·Fv − 1)/2,  γ = Fu·Fv.

Use Fable's edge rule for this balance check. Each internal hinge has
energy ½ B L² θ²/(A1+A2) with signed turn θ, rest length L, adjacent
areas A1 and A2 and the originally assigned family rigidity B. Double
the stiffness at an edge with held endpoints and one held opposite
vertex. Report energy, maximum and 95th percentile norm of gradient
divided by mass at free vertices, peak principal strain and radius at
the peak residual. Verify the derivative along the peak direction by
Richardson extrapolation of centered differences at 10 and 20 nm. A
discrepancy ≥0.001 m/s² blocks any equilibrium credit. Require peak
residual ≤0.05 m/s² on each state, matching the solver's default
acceleration tolerance with inertia and drag removed. Any failure
prioritizes convergence checks on that state before interpreting the
material's fit. This cannot recover earlier trajectory errors.

## Separate mesh and material effects

Report the share of Fable bending energy on clamp lines, and on hinges
whose faces depart from ideal equilateral pitch by more than one part
per million on any side. The sets can overlap. Compare the latter
fraction to the count fraction among hinges with at least one free
vertex. If the irregular hinges account for >25% of bending energy on
any shape, include a mesh geometry control in the next drape comparison.

At identical frozen coordinates report total bending energy relative
to Fable for three variants.

1. Corrected scalar rule with FAST bending from [cxcloth01](protocol.md).
2. Triangle curvature with the same FAST bending.
3. Triangle curvature with KES bending as printed in [the same
   measurements](protocol.md#inputs-and-attribution), including F6 and
   F7. Keep FAST membrane constants. KES here changes only a bending
   coefficient. It does not represent a full independently calibrated
   product.

The last two use three signed turns to estimate the symmetric curvature
tensor K in each triangle. In material coordinates n is the unit vector
normal to each rest edge. Integrate a hinge's change in normal over
its length and divide between adjacent faces.

    K = −Σ (L θ / 2A) n nᵀ
    E = ½ A [Bu Kuu² + Bv Kvv² + 2 √(Bu Bv) Kuv²]

Put the entire angle integration on the free side at a clamp. A free
border has no measured turn. This choice of twist stiffness gives
rotation-independent cylinder energy when Bu = Bv. Twist and the
assumption of zero cross-coupling remain unmeasured. The tensor is
exact in the small-curvature limit for quadratic patches on an interior
equilateral mesh, checked on four synthetic quadratics. Accuracy at
boundaries and irregular faces is open. Related triangle-based curvature
operators are discussed by [Liang, Computer Graphics Forum 44,
e70022 (2025)](https://arxiv.org/abs/2502.10872). Here all derivatives
use the deformed dihedral directly.

Treat a ≥5% change in *bending energy* as worth testing in a new
equilibrium solve. A difference in stored energy at fixed shape is
not a prediction of drape, stability or improved transfer.

## Separate fold shape from simple swing

Repeat all ten [registered pairs](audit.py) on 31 × 41 points. First
reflect one shape across the x = 150 mm midplane with reversed material
columns. Separately rotate it rigidly about the initial x axis to
minimize unweighted pointwise 3D RMS. Rotation is a diagnostic that
relaxes the finite clamp orientation. Report each RMS and angle, with
no change to the original score. If either transformation more than
halves a pinched RMS, investigate symmetric branches or a bulk swing
mode for that pair. Otherwise prioritize local changes in fold shape,
support geometry and strain. This comparison cannot prove causation.

## Replay

Use the checkpoint Python environment and a local, read-only copy of
the original states. Run from a clean output path with one CPU worker.

```bash
source scripts/env.sh
python -m unittest tests.test_cxcloth_shell tests.test_cxcloth
python -m cxcloth.balance --states "$FX_CLOTH2_STATES" --out .local/cxcloth/cxcloth02.json
```
