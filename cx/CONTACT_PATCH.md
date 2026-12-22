# cxspan02 · Do smaller jaws really lose the second side of the grip?

On the high bar at −45° the original [sampled centroids](CONTACT_SPAN.md)
predict a possible loss on all 136 opposed frames if the tip shrinks
to 48 mm. Many recorded contact points coincide with the ends of
a flat. Trimming a box can replace the ends of a patch while keeping
contact in its interior. Resolve this specific uncertainty before
choosing which hand to build or simulate next.

## Native counterfactual

Use all 2,921 poses of the eight integrated G8 recordings from
the previous study. All original finger contacts were on hand A.
Keep exact positions, velocities unused, fixed mount and identical
original collision properties. Reproduce all original contacts.
In separate in-memory copies shrink only hand A heel, flat tip
and rounded tip half-spans to the 64/64, 64/48 and 48/48 mm
profiles in the hand study. Never enlarge a primitive. Retain
the broader compiled bounds for conservative broad-phase culling.
Check native 3.3.7 active article contacts at the identical poses
after each change, including all shapes, on both sides separately.
Keep missing, new and positive-gap contacts. No step or solver,
no changes to masses, registered inputs or scores. This requires
the actual native collision function since the original issue is
the contact manifold it selects.

## Continuous contact extent on GPU

Independently calculate the projection of the **intersecting
volume** of every original contacting heel or flat tip box and
article wall box onto the finger span. For two convex solids the
projection of their intersection is an interval, possibly empty.
Trimming a pad to half-width h intersects that interval with
[−h,h]. This gives the exact axial extent remaining at fixed pose.
It does not measure pressure, dry force, friction, a real elastic
area or intersection with the rounded tip. Include the cylinder
contacts in the original and modified native checks separately.

Use two different calculations. On native CPU intersect triples
of supporting planes in the jaw frame. Retain only vertices that
satisfy all twelve half-space inequalities. On CUDA clip each of
the twelve edges of each box against the six slabs of the other.
Every vertex of a bounded full-dimensional intersection is on an
edge of at least one box, including contained corners. Treat a
missing or numerically unresolved intersection as a discrepancy.
Do not infer a gap from a degenerate contact.

Verify one identical GPU repeat, every endpoint and each trimmed
width to 1 nm, and the same decisions at 0, 0.2, 0.8, 2, 2.5, 8
and 12 mm. Require >1 nm axial overlap for a positive geometric
indication. Compare indicated pairs with active penetrating
box contacts after native trimming. Keep any missing or extra
pairs separately. Never upgrade a mismatched observation. Retain
all prior vetoes. Count useful pairs separately from repeat and
per-profile reductions.

## Engineering decision

Report the number of native opposed frames lost and gained, any
frames supported only through curved contact, and the smaller
of the best individual continuous extents on the two jaws. Use
the same broad-reference opposed frames for every profile.
A profile warrants further study only with no lost opposed frame
and no new uncertainty in the comparisons. Prefer a narrower tip
for a changed-mass simulation only if it also improves the known
guide projection. Keep the broad reference until complete
transfers are verified separately. No hardware or thermal changes.
