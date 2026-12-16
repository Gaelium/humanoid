# Textile development protocol

## cxcloth01 · 16 December 2026 UTC

The moving arms [failed all six pile starts](../evidence/coupled.md). The R2
towel crossed the 12 mm drift threshold under refinement. Before making
new fingertip decisions, test whether the alternative solver represents the
cloth properties it was given. If computed directional stiffness is wrong,
correct the map before exploring grasp settings. If measured drape or
pinched-hang gates still fail, defer grip selection. The cheapest eventual
external check is to measure sag, lift and unwanted second-layer motion on
a passive coupon. No powered or physical work is authorized.

### Inputs and attribution

- Frozen comparison is Fable commit
  `9824e719022a6a34198d291a9e92998af14a4aaa`, batch `fxcloth02`, solver
  `fable/cloth/ipn.py` and `ipn_kernels.py`, geometry and observations in
  `drape.py`, `mesh.py`, `bench2.py` and `bench2b.py`. The committed
  `fable/evidence/fxcloth02.json` is the public reference. Preserve it
  independently. No execution of Fable modules is required here.
- [fabrics.csv](fabrics.csv) selects measured columns from tables 1–3 in
  Slavenka Petrak, Maja Mahnić Naglić, Dubravko Rogale and Jelka Geršak,
  [Analysis of Polygonal Computer Model Parameters and Influence on Fabric
  Drape Simulation](https://www.mdpi.com/1996-1944/14/21/6259), *Materials*
  14 (2021) 6259, [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/).
  I independently checked the publisher's table on 16 December 2026. Column
  names shortened and SI conversions in [material.py](material.py). No
  measurement on this robot or the owner's fabrics. Warp is u and weft v.
  Retain KES F6/F7 exactly as printed despite the unusually high weft values.
- Separate local verification, where available, may read the twelve final
  orthotropic drape arrays from the corrected mesh and twelve hang arrays
  (flat and 100 mm closure). No private array, local source revision or
  machine path enters Git. Report hashes and aggregate diagnostics. These
  are remeasurements of Fable's states. A fresh simulation requires a
  separate protocol.

### Registered comparisons

1. Recompute the drape and hanging gates from the committed summary and
   the external readings. For Kd, require absolute error ≤0.05 on at least
   six of nine fabrics and Spearman rank correlation >0.8. Retain the three
   paired refinements F1, F5, F8 at 2.5 mm as diagnostics. A 5→2.5 mm
   change larger than 0.02 means resolution is still material to the
   decision. Report signed and absolute mean error and descriptive Wilson
   intervals. These nine fabrics were already inspected, hence development
   evidence. They do not represent a random household sample.
2. Compare the original and corrected directional hinge rule on every FAST
   fabric at 5, 2.5 and 1.25 mm. Roll a complete interior cell isometrically
   onto cylinders at 10 m⁻¹ in each principal direction. Measure actual
   dihedral energy. Require <1% relative error in both effective bending
   rigidities at all three pitches. No fit to a drape outcome. A failed
   case stays in the denominator. Include an isotropic control and a 45°
   diagnostic in unit tests. This tests the *constitutive conversion*.
   A good result says nothing about convergence near the clamp, buckling,
   bias bending, contact, dynamic accuracy or a towel.
3. Where local arrays exist, independently integrate the union of vertical
   triangle projections with 0.10 mm scanlines. Verify all twelve Kd values
   against the committed observations within 0.002. Verify the RMS and
   maximum 3D displacement in every reported hang pair at the same 1,271
   material points to 0.01 mm. Compare mesh, clock and orientation effects,
   separately in-plane and out of plane. Preserve the <1 mm RMS gate for
   both pitch and timestep, and the <2% peak principal strain gate. The
   archived hang grids permit position checks only. Use the recorded
   full-mesh strain for the decision and flag it as inherited. Do not
   infer a local peak strain from the 10 mm sample spacing. Report the
   spatial profile of RMS difference, top to bottom, to distinguish a
   clamp-local artifact from a changed macroscopic fold.
4. Stop after this fixed set. Missing, inconsistent or nonfinite inputs
   block the affected check. No replacements, retries for credit, human
   interventions, averaging of incompatible configurations or robot task
   credit. Planned figure plots the directional and measured Kd errors
   separately. No new robot motion in this batch.

### Why the hinge rule matters

For an interior equilateral edge of length h with tangent t and material
normal n, altitude a = √3 h / 2, evaluate a smooth quadratic deflection on
the opposite vertices at ±a n and the endpoints at ±h t / 2. The two
linear face slopes normal to the edge differ by

    θ = a (κnn − κtt / 3) + higher-order terms.

Under purely diagonal curvature the horizontal family therefore measures
κv − κu/3 and the two ±60° families measure 2κu/3. With family rigidities
H and O and edge stiffness H h/a or O h/a, one hinge in each family
per area h a gives

    2E/A = H (κv − κu/3)² + 8 O κu²/9.
    Beff,u = (H + 8 O)/9        Beff,v = H.

Fable uses H = (9 Bv − Bu)/8 and O = Bu. Its derivation omits the
endpoint term in the face slope. Use H = Bv and O = (9 Bu − Bv)/8
for the corrected comparison. H and O must both be positive. The lattice
still imposes a coupled curvature energy and twist response that two
principal bending tests cannot identify. The historical Peirce check in
`bench2b.peirce` simulates an isotropic strip separately in each direction
and therefore cannot catch this discrepancy.

### Commands

Use the checkpoint native environment. A full-history fetch with access
to the frozen Fable object is sufficient for the portable check.

```bash
source scripts/env.sh
python -m unittest tests.test_cxcloth
python -m cxcloth.audit --out .local/cxcloth/cxcloth01.json
# Optional read-only audit when the original state arrays are available
python -m cxcloth.audit --states "$FX_CLOTH2_STATES" --out .local/cxcloth/cxcloth01_local.json
```
