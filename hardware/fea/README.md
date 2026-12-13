# F40 · inspect the bracket before committing to a hand

This is an unpowered dimensional model. The wrist pitch axis is
the datum. X points forward, Y is the slide axis and Z is up in
the part view. Use the STEP geometry to inspect the passive parts.
The binary STL files have local origins and nominal millimeter
dimensions. Verify scale and datums before using them. The fit sheet
is a reference, with no templates for drilling through the print.

![Inspection sheet](../../evidence/figures/tab_inspection.svg)

## The change

The two 0.60 mm blanks follow the 26.4 to 23.8 mm half-height step.
They have no modeled attachments, seals or lead exits. Keep the
front face at X = 121.4. Cut the outer tab starting at X = 104.4,
Z = −24.2 and ending at X = 107.4, Z = −22.8. Keep the new level
to X = 121.4. The inner addition spans X = 103.9–118.4, Y = −12.5
to 14.5 and Z = −21.2 to −20.85. At the straight part this gives
1.95 mm total thickness. This requires making the revised part.
Adding a separate adhesive layer would change the joint model.

Make the second mockup from the same shape rotated 180° about X.
The rack pattern remains handed. The existing two rack centers
stay at X = 99.65, Y = −8 and 11. Web centers use Y = −10 and 6,
Z = −18 and −3. Verify the shank, head and access path separately.
With the pad removed, inspect the two access channels through the
stem. Confirm that the rack, guide and new shoulder are distinct.
Fastener grade, retention, thread engagement, bearing distortion
and access with wiring need a separate joint design.

The local kit has a neutral assembly (`backed.step`), the selected
part (`tab.step` and `tab.stl`), lower blank (`shield.step` and
`shield.stl`), A4 `inspection.pdf`, initial fit record, empty
measurement sheet and SHA-256 list. Assemble only as a passive
mockup. The modeled keep-outs include stock envelopes, and there
is no validated hardware power sequence.

## Cheapest discriminating checks

1. First check the [small passive strip](../cad/strip.md) against
   available stock and collect the actual laundry and tool dimensions.
   Check one revised tab and dummy bearing with the section gauge.
   A nominal 8.61 cm³ tab is about 10.7 g at the assumed density
   before support waste. Use the existing material estimate, with no
   incremental actuator. Do not order bespoke hardware for this fit.
2. For a dry, captive mockup use known spacers or a calibrated gauge.
   Record the combined reading uncertainty. At half openings 0, 18 and
   54 mm check the two sides, then sweep by hand through intermediate
   positions if free. Include the 0.20 mm inward cover case on both.
   Count a pass only when the smallest gap less its uncertainty meets
   the sheet. Stop on contact or binding. If resolution cannot resolve
   the 0.05 mm reserve, record the result as indeterminate. Do not force
   the parts together or power a motor to complete the check.
3. If that passes and a retained guide is available, the next question
   is whether a small load opens the shoe joint. Use an inert surrogate
   and a separate reaction at the rack location. Compare the relative
   movement at X = 155 mm, Z = 0 against the drive and a fixed reference.
   Observe the joint line, rail and bearing independently. Reverse and
   remove the low load, repeat on both sides and check for residual set.
   Log fixture flex using a rigid blank. Enclose the sample and determine
   a low test range from the test fixture and actual stock before loading.
   Stop on opening, slip, cracking, growing set or fixture motion.
   No validated safe working force has been established. A powered test,
   full screening load, impact and wet trial are outside this plan.
4. The two linear hypotheses at that point differ by 0.0157 mm/N.
   To distinguish them the combined uncertainty in the measured
   slope must be substantially less than half that difference.
   A joint opening or permanent shift already invalidates the
   linear transfer. A single reassuring slope cannot qualify strength.
   Keep raw measurements and identifiable media under `.local/`.

## Reproduce the evidence

Use the [CPU environment](../../README.md#local-setup) at the
repository root. The small public summaries and all experiment
records can be audited without a CAD installation.

```bash
source scripts/env.sh
python -m unittest tests.test_tab_elastic tests.test_shoe_flex tests.test_assembly_response
python -m scripts.elastic_report
python -m scripts.decay_report
python -m scripts.verify --tracked
```

To regenerate local assets from the pinned solids on Linux use
the isolated CAD and sparse solver environments. Keep the source
and lock files indicated in the manifests. Setup and each solve
check the shared storage budget. A finer direct solve can take many
minutes on the laptop. Run these loops sequentially. Use a fresh
working directory for an independent regeneration.

```bash
source scripts/env.sh
bash scripts/cad-setup.sh
.local/cad/bin/python -m hardware.cad.relief
.local/cad/bin/python -m hardware.cad.stiffen
.local/cad/bin/python -m hardware.cad.backed
python -m scripts.backed_kit

bash scripts/fea-order.sh
for shape in original taper
do
  for h in 2 1.5 1.1 0.8
  do
    .local/fea/bin/python -m hardware.fea.bracket "$shape" "$h"
  done
  for h in 0.64 0.58
  do
    .local/fea/bin/python -m hardware.fea.refine "$shape" "$h"
  done
  for h in 0.8 0.64
  do
    .local/fea-order/bin/python -m hardware.fea.ordered "$shape" "$h"
  done
done
for shape in tab web both
do
  for h in 1.1 0.8 0.64 0.58
  do
    .local/fea-order/bin/python -m hardware.fea.ordered "$shape" "$h"
  done
done
.local/fea-order/bin/python -m hardware.fea.compliance
python -c 'from hardware.fea import audit,seat_source; audit.check(local=True); seat_source.inspect(local=True)'
```

The kit is written to `.local/fit/backed/tab-kit.zip`.
For a cold rebuild of all nine poses use `hardware.cad.backed --repeat`.
Rebuilds check their source and contents before reuse. The original
timings are retained. Device times, alternate floating-point
implementations or changed element order may differ. Inspect a
separate review result before accepting any numerical difference.
Local compressed fields remain outside Git.

## Method and limits

Use [Gmsh](https://gmsh.info/doc/texinfo/gmsh.html) on the STEP
solids, affine four-node tetrahedra with three degrees of freedom
per node, 2 GPa homogeneous isotropic elasticity and Poisson ratio
0.35. See the [linear elasticity reference](https://docs.fenicsproject.org/dolfinx/main/python/demos/demo_elasticity.html).
The two direct methods in this repository use the same assembly.
One permutes the free nodes by nested dissection with
[PyMetis](https://documen.tician.de/pymetis/functionality.html).
A constant strain test, rigid modes, equilibrium, energy identity,
identical fixture hashes and field comparisons precede interpretation.

Fix either the selected land nodes on X = 118.4, Z between −20.5
and −0.5 or the subset within radius 3.5 mm of the four centers.
Use the drive patch at Z = −21.2, X = 96.1–103.4 and a flat seat
at Y = 5, X = 126–134. Shape weights are corrected to match the
resultants and moments. The 36 N force is a study point. The model
does not establish a clamp preload, allowable stress or fatigue life.
The virtual 155 mm seat load requires signed forces even though the
contact might open. Check [displacement and work](../../evidence/elastic.md)
before interpreting [dynamic release](../../evidence/decay.md).

The reduced model uses [fixed tendons](https://mujoco.readthedocs.io/en/3.3.7/XMLreference.html#tendon-fixed)
in local mass-normalized coordinates, with assumed modal damping.
Its inertial terms describe a 65 g rigid end. The rest of the
bracket has static compliance with no retained distributed modes.
The guide and mounting conditions can change that transfer. Every
directional prediction remains conditional on the reaction path.
