# Next coupled pile check · design only

No moving variant is registered or qualified. This design targets the
three-layer pickup failures in [G3](../evidence/coupled.md). Hold the
end profile fixed within each comparison. A successful single article
would leave the multiple-layer problem unresolved.

## What should move?

A contact band and a bilateral squeeze answer different questions.
A fixed 1 mm aim can leave the outboard finger above an empty edge.
The [static alternative](results04.md) only places that finger 1.5 mm
inside the original edge once the gap reaches 4 mm. By then the inboard
finger has swept about 16 mm since the 36 mm opening. Any model of
acquisition should distinguish at least four mechanisms.

- The top moves away, possibly returning after the hand passes.
- Loaded skin slides over a mostly stationary top.
- The edge wrinkles or rolls between the opposing pads and remains
  there during lift.
- Lower material travels with the top or supplies a misleading load.

End positions alone lose the first mechanism. Aggregate force without
a material observer loses the second. The original lift, release,
strain, penetration, lower-layer, collision and machine criteria remain
mandatory for the last two.

## Proposed first comparison

Use the original dry nominal pile at 4 mm and unchanged 2.3 N effort,
speed law, opening, timings, guide, meshes and masses. Per end, cross
the 1 mm aim and the unqualified 5.5 mm R2 or 11.5 mm R8 aim with
unchanged compression or 0.25 mm more commanded compression. The
second depth is a sensitivity to the lost overlap in the upright
position estimate. Retain it only if the actual pose replay supports
a comparable loss. The resulting 1.10 mm command remains within the
historical 2 mm program limit. A limit on reference travel is not a
safety qualification.

[Path deltas](moving.py) change only arm A after Extend, along the
known checkpoint cuff direction. The additional descent is confined
to the Descend, Touch and Grip endpoints. Build a fresh program with
`room.prepare`, retain the original chart from `model.pile`, and replace
only the program rows with `target_rows(...).tolist()`. Refresh
`program.poses` from the last row, run `program.finish()` and
`robot.home_transfer.faults`, and keep failed references. A zero
change must reproduce the original state, event and contact hashes
under instrumentation before interpreting a changed path. These
placements use scene truth in mechanical mode. They do not count as
autonomous targeting.

Repeat original and candidate at 2 mm under identical focus, assess
load sensitivity and retain regressions before considering any
recommendation. Stop a candidate for pad collision, materially
disturbed lower articles, unresolved acquisition, excessive contact
or strain, or any other original disqualifier. Include continuous
simulated views of positive and negative outcomes. Any such runs
need independent registration, resource checks and clearance.

## Time-resolved instrumentation

The [passive probe](moving.py) needs no new force law and records no
controller inputs. In a separate, provenance-tracked adaptation of
[the coupled run loop](../robot/hybrid_pick.py), keep the existing
`Exchange` in the list passed to `Shell.prepare`. Initialize `Probe`
with the last sheet, original top length, yaw and `Skin` using that
sheet's areal density, actual end radius, stiffness and damping. Wrap
only the call between `mj_step1` and `mj_step2` with
`Watch(hand, probe, begin, stop).step(i, shell)` on a single persistent
watch instance. Start 650 ms before Grip and stop at Lift. Keep the
original full-program scoring. A reduced force journal cannot restore
transient contact positions. Skip force-only resume or explicitly
restore and verify complete observer rows in a separately registered
implementation.

- Every 5 ms copy the **pre-exchange** top vertices and velocities,
  using the matching arm packet after the exchange returns. Preserve
  all local rows, including unmatched forces. Sampling the same IDs
  reveals edge and body excursions even if the final motion is zero.
- Track the leading edge's median displacement and the whole top's
  mass-weighted displacement independently along the cuff. Flag
  inward and outward travel of one thickness (4 mm) maintained over
  20 ms, at least five consecutive observations. Record peak rise
  within the first 16 mm and the original lower-article metrics.
  Opposite or unequal motions can indicate bunching. Check the film
  and retain the numeric signals separately.
- At the order-two integration sites reconstruct instantaneous normal
  load from the [original viscoelastic rule](../robot/traction.py),
  with the full rigid twist at each site. Include only the curved
  distal half within the 64 mm barrel and original search radius.
  Use local relative tangential velocity in the world frame. Include
  a pressure-weighted mean speed and a signed projection along the
  direction opposite the finger's closing travel. Moving with the
  hand produces zero relative velocity.
- Require both instantaneous and exchange-average normal sums above
  0.001 N and disagreement ≤max(0.0005 N, 20% of the exchange sum).
  Integrate speed by trapezoids only across consecutive valid frames.
  Require ≥90% of sampled top normal impulse covered and ≥20 ms of
  valid intervals per finger to interpret a path. Flag a ≥4 mm
  cumulative relative path with ≥3 mm along closure for inspection
  as possible sliding. This statistic can involve different loaded
  sites over time. It cannot identify one point's total slide or
  exclude between-sample events. A poor match can reflect a flat,
  cap, other geometry or time variation. In that case require direct
  substep logging before classifying local sliding.
- A candidate that passes pickup and loses the sock in Lift still
  fails. Compare the original post-lift material slip and bilateral
  duty as well as these earlier slide and push indicators. Preserve
  the whole archive and qualify no hardware from a single case.

## Why earlier engagement may matter

For a level simply supported strip of width b, bending stiffness B
per width and spacing L, take a sinusoidal perturbation of amplitude
A. Its bending energy to second order is B b π⁴ A²/(4 L³). An axial
compressive force P releases P π² A²/(4 L), giving the neutral scale
P = π² B b / L². The scale rises as the gap closes. Real free edges,
layer friction, contact migration, finite indentation, gravity and
wrinkles invalidate a direct threshold prediction. The estimate
suggests testing earlier opposing contact if both the original and
late inward aim fail to gather the edge. Any earlier aiming method
must first preserve comparable localized refinement and demonstrate
that it avoids pushing the top away or recruiting the lower layers.
