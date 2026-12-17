# cxgoal01 · Can the requested dish fit at the destination?

Before searching for more trajectories, check whether some costly
refusals have a geometric explanation. Use **only** these six
completed public development requests, selected after observing
the original outcomes. The two observations per family consist
of a joint A/B/C/D/J failure and a successful control. Run one
bounded CPU audit from the Codex checkout. Never modify the live
panel, remove a request from the denominator, reduce a margin,
or pass a scorer's measurement to autonomous planning.

| Dish | Refusal | Control |
|---|---|---|
| Mug | room | same |
| Bowl | room | item |
| Plate | both | item |

Read original observations only after the public scene digest,
physical assets and reset match. Rebuild each B in the pinned
Fable machine builder, checking the actual compiled geometry.
The donor branch has no write access. The robot dynamics, task
definitions and success tests remain unchanged. Treat nonempty
overlap between two rigid interiors as a geometric conflict.
A negative result from the sufficient test below is inconclusive.

## Sufficient check for the faceted household model

A free dish needs a body origin within a ball of radius 25 mm,
tilt ≤12° and other constraints. Give it any heading and allow
a larger, cylindrical tolerance region, a 25 mm horizontal
disk and ±25 mm in height independently. This favors fitting.
Let D be the horizontal separation of the article origin and
a fixed neighbor axis. The possible D values lie within 25 mm
of their nominal separation. Require a fixed, vertical circular
neighbor on a flat support covering the entire neighbor footprint.
The interior of that column from support bottom to neighbor
top contains solid material except their mating plane. Check
vertical bounds on all witness points. Shrink the foot witness
radius by at least 0.25 mm and leave 0.5 mm above the bottom of
the support. Reserve 1 mm of radial overlap before calling a
conflict. No penalty for failing other gates.

1. A circular disk of radius r inside the solid vessel foot at
   local height z projects to an ellipse containing a disk of
   radius r cos(12°). Its center can move at most z sin(12°)
   sideways relative to the body axis. Upper-bound D for which
   that projection must overlap the neighbor. This calculation
   alone may cover the entire interval.
2. Test the remaining D range against a segment **inside** each
   compiled wall box, 40% of the half-length above its center,
   at 99% of its tangent half-width. Verify the radial spacing
   and orientation of every facet. Any attitude within the tilt
   limit is an upright yaw followed by a tilt around a horizontal
   axis. Before tilt the nearest wall has angular offset ≤π/n.
   For its radial coordinate R, half-width w and height h, bound
   horizontal error by combining the largest radial difference
   and the uncovered part of the tangential distance. Tilting can
   add at most (1−cos(12°)) hypot(R,w) + h sin(12°) to that
   distance. Bound the vertical interval including tilt and
   placement tolerance. Only certify a conflict if the wall test
   covers **all** remaining separations. Reject mismatched models.

The conclusion is conditional on rigid, fixed neighbor and
table geometry. MuJoCo permits soft penetration. These bounds
do not prove a particular failure along the planner's path or
make a statement about movable clutter. Reaching a nearby
alternative location or moving a blocker would change this
benchmark. Report those separately in future work.

Run `bash cx/destination.sh` after normal admission. Use one
1:7 CPU companion with the complete cxtwin01 watchdog and no GPU
consumer. Check both thermal traces before extending the study.
No search or physical action. No new household credit.
