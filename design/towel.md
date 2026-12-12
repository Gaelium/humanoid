# Fold one towel

A 480 × 360 mm dry towel lies flat and centered on a removable board,
820 mm above the floor. It weighs an assumed 200 g. Two open grippers
move to the near edge with opposite rolls, pinch above and below through
the board relief, lift, rotate, carry the edge over the midpoint and let
go. Open pads sweep the hem toward the far edge before withdrawing at
least 80 mm. The [motion](../robot/cloth.py) is a position reference
with effort-limited feedback and linked jaw contact. The two 120 × 103 mm
open slots are centered at y = ±108 mm on a 573 × 610 mm board. The slots
and prepared flat start are part of this experiment. Shield the slot
edges, round the corners and use separate washable food and laundry
surfaces. No physical fixture is qualified.

## Scoring and diagnosis

Each scored point on the near half has a mirror mate on the far half.
The planar distance between them gives an alignment distribution. The
median must stay within 45 mm and the 90th percentile within 80 mm.
Far-half movement also has to stay within a 45 mm median. At least 85%
of moving points must cross the original middle. At least 95% of all
points must lie on the worktop footprint and within 60 mm of its top.
No vertex may finish more than 40 mm below it. The 95th percentile of
final point speeds must be at most 50 mm/s. This catches dragging and
some loose hems that median error alone misses. It does not measure
wrinkles or certify a stackable shape.

Each arm must establish both pad contacts and raise its local edge
130 mm. Continuous loss of pinch for 100 ms during transport fails.
A final jaw contact or insufficient withdrawal fails. The 25% strain
gate is a simulation check. Flex edges maintain length through a
compliant constraint, with self-collision enabled. Material properties
are assumed. A finite mesh can pick the wrong fold line. The 11 × 9
grid failed where the 9 × 7 passed. Return to marked fabric on a real
board to compare drift, pitch, crease position and hem flattening.

## Reproduce

```sh
source scripts/env.sh
python -m scripts.fold_report
python -m robot.run replay laydown-0002-c2de9fd2
python -m robot.run replay foldcheck-0006-6923cf31
```

The high resolution case took around 15 minutes with other jobs on this
machine. See the [entire progression](../evidence/fold.md). The first
successful sweep used a 1 ms step and 9 × 7 nodes. One half-fold does
not complete sorting, spreading or stacking.
