
# Garments on an uninterrupted table

Start with a simple cut and two independently deforming
panels. Preserve the original cotton coupon, free sheets
and fixture controls. Each step answers a different question.

1. Is the sewn geometry connected where intended, with
   openings and distributed loads that survive refinement?
2. What material does a pair of grippers actually acquire?
   Follow both faces through lifting, opening and withdrawal.
3. Do the held portions transmit load along the item, with
   sleeves or legs moving toward a usable configuration?
4. Can the robot fold, stack and clear the article without
   disturbing earlier items or trapping the lower panel?
5. Repeat on perturbed starts, held-out sizes and materials,
   including crumpled and overlapping articles in different homes.

## Relevant work

[GarmentCodeData](https://arxiv.org/abs/2405.17609) provides
a precedent for keeping sewing patterns with garment geometry.
Use original, smaller orthogonal cuts here so every boundary
edge and load can be reconstructed. More detailed pattern
families remain a transfer test. [Soft cloth stitches](https://www.sidefx.com/docs/houdini/nodes/dop/clothstitchconstraint.html)
illustrate a compliant relation between cloth points.
Our declared links have a one-sided force law and remain
active in the solver. They are never connected to a table
or gripper. No external mesh, code or assumed thread rating
enters these tests.

[Cloth Funnels](https://clothfunnels.cs.columbia.edu/)
distinguishes deformation of an item from placement in
the work area. We will report both, with material landmarks
and release conditions. An increase in footprint alone
may hide misaligned hems or two superimposed sleeves.
No learned recognition result transfers to these tests.

## Limits to interpretation

The small test shapes, orthogonal seams, effective thickness
and material law are hypotheses. Compare the links against
a measured matching strip before selecting a stiffness.
Actual bending of a sewn edge, sleeve cuffs, elastic waist,
asymmetric panels, stress concentrations and seam failure
are absent. The first starts are laid out to isolate pickup.
No garment qualification follows from these tests.
