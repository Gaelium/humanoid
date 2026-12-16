# Priorities after the primary drape comparison

The [primary results](results03.md) already reject all four models as
predictors of absolute physical drape. Additional mesh work should
identify the cause of a specific discrepancy or improve the reliability
of a manipulation decision. It cannot turn an inaccurate primary
prediction into a pass.

## 1. Separate numerical contact error from access

The ordinary three-article stack fails before lift. The two rounded
ends meet with very small sampled loads. The [passive proposal](passive.md)
checks compressed height. An inexpensive independent calculation
can compare the exact supported contact band to the existing force
samples before scheduling another robot simulation. Test whether the
outboard end can touch at an opening equal to the modeled sock thickness.
A candidate that reaches the cuff may still push it away or lift the
lower article. Retain that distinction in the full robot trial.

## 2. Complete the registered geometry controls in stages

The same six primary 5 mm cases selected for geometry comparisons took
about 230 s total. First run `boundary` from [the fixed protocol](protocol03.md)
on one isolated CPU worker. The two fitted rows preserve both circular
rims while changing the neighboring triangles. If an absolute Kd shift
exceeds 0.02, treat the geometry as material. If counts of lobes also
change, record this separately. The failed F1 KES primary remains
unpaired regardless of later success.

The `refine` phase raises the free vertex count from 2,104 to 8,386 per
shape. Even linear cost per iteration would give roughly 15 minutes
for the six solves if iteration counts and CPU conditions stayed the
same. Sparse factorization, iteration changes and competing tasks can
increase this substantially. Use a separate thermal and resource window.
Preserve the same direct initialization, tolerance and 600-step cap.
Report incomplete phases and all failures explicitly. No source changes
or extra retries within the registered study.

## 3. Proposed adaptive comparison, separate from the frozen study

For a future low-cost branch investigation, first start the original
static law at the archived draped coordinates. Test the unshifted Hessian
and repeat only the equilibrium solve. Compare to direct-from-flat and
archived Kd, lobe count and potential on identical material coordinates.
Preserve direct-from-flat results as the portable control. This optional
experiment depends on the local archives. Smaller residual alone cannot
identify a physically correct fold.

For a portable localized mesh, keep the nominal 5 mm lattice in the
bulk. Halve pitch in fixed 10 mm wide bands on both sides of the clamp
and inside the outer rim, resampling both boundary rings. Include one
conforming transition row. Check total area, mass, grain directions,
the clamp polygon, triangle quality and continuity. Measure energy
changes by material region. Use the same uniform 5 and 2.5 mm controls.
A candidate should retain the projection decision and lobe count,
differ by ≤0.02 Kd from the finer mesh and cut time per converged solve
by at least 30%. A failed geometry or missing fine control is unresolved.

For pinched sheets, first conform the 10 mm square grip patches on all
meshes. Compare both clamp area and effective center. Move the two
patches through the same prescribed 100 mm closure. Determine where
and when the >2% strain appears and where the hem trajectories diverge.
Use the original 1,271 material points, **without** registration or
reflection, the 1 mm RMS pitch and timestep gates, and explicit contact
and crossing checks. Refine moving contact neighborhoods only after
a static support test. Validate remeshing against mass, momentum,
rest geometry, bending energy and slip history before counting a
manipulation. This needs a dynamic contact solver. The present static
solver does not provide a replacement.
