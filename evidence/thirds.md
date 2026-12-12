# F14 · the seam in a coarse cloth model

All trials use privileged reference commands. The starting towel
is laid flat by hand over finger reliefs. A second free leaf at the
far edge must be raised, returned and released by its side handle.
Each experimental setting is counted once. Film and replay are
outside these denominators. These are parameter screens.

![End sections and release failures](figures/thirds.svg)

| Test | Pass / total | Frequent failed checks, overlapping |
|---|---:|---|
| [First fold, original carry](runs/thirdstart.0000.jsonl) | 0 / 9 | first_align ×9, first_anchor ×3, first_board ×2 |
| [First fold, arc](runs/thirdarc.0000.jsonl) | 3 / 8 | first_align ×4, first_board ×3, first_anchor ×3 |
| [First fold, wrist inversion](runs/thirdturn.0000.jsonl) | 0 / 6 | first_align ×6, first_board ×6, collision ×5, first_anchor ×3 |
| [Free pivot](runs/leaf.0000.jsonl) | 0 / 6 | pinch ×5, angle ×5, handle_drift ×4, flat ×4 |
| [Raised pivot](runs/highleaf.0000.jsonl) | 0 / 6 | flat ×6, cross_align ×2 |
| [10 × 7 pivot](runs/fineleaf.0000.jsonl) | 0 / 4 | pinch ×3, angle ×3, cross_align ×3, flat ×2 |
| [Lower stops](runs/lowleaf.0000.jsonl) | 0 / 10 | flat ×10, angle ×9, pinch ×7, handle_drift ×7 |
| [Integration at rest](runs/flexcost.0000.jsonl) | 2 / 8 | shift ×6, solver ×4, strain ×4 |
| [Indexed first crease](runs/tuck.0000.jsonl) | 4 / 5 | first_board ×1 |
| [Sparse motion](runs/sparseleaf.0000.jsonl) | 0 / 6 | solver ×6 |
| [Two folds with offset crease](runs/foldtuck.0000.jsonl) | 2 / 8 | flat ×3, first_board ×3, handle_drift ×3, panel_reset ×3 |

## Mesh and release

Below, p95 is height above the surface at rest. A tilde marks
calculation from whole-millimeter coordinates (±0.5 mm rounding).
The simulation applied its limits at full precision. The 55 mm
threshold is necessary but insufficient. An aligned packet can
coexist with a lost grip, fallen section or unrecovered panel.

| Record | Rows × cols | First crease x mm | Hinge x / z mm | Radius mm | Pin N | p95 mm | Median second error mm | Handle drift mm | First failure |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| highleaf-0000-45eb574b | 7 × 5 | 480 | 654 / 18 | 5 | 16 | ~63.00 | 23.19 | 2.20 | flat |
| highleaf-0001-e6f15f7f | 7 × 5 | 480 | 654 / 26 | 5 | 16 | ~66.00 | 28.59 | 2.19 | flat |
| highleaf-0002-8eccee8e | 7 × 5 | 480 | 654 / 34 | 5 | 16 | ~77.00 | 47.26 | 2.16 | cross_align |
| highleaf-0003-89894142 | 7 × 5 | 480 | 674 / 18 | 5 | 16 | ~63.00 | 23.70 | 2.20 | flat |
| highleaf-0004-26b13af3 | 7 × 5 | 480 | 674 / 26 | 5 | 16 | ~67.30 | 30.05 | 2.21 | flat |
| highleaf-0005-54e658d9 | 7 × 5 | 480 | 674 / 34 | 5 | 16 | ~78.00 | 49.07 | 2.20 | cross_align |
| fineleaf-0000-50e893bc | 10 × 7 | 480 | 654 / 18 | 5 | 16 | ~59.00 | 21.95 | 2.12 | flat |
| fineleaf-0001-8eed7053 | 10 × 7 | 480 | 654 / 26 | 5 | 16 | ~72.20 | 61.16 | 17.05 | pinch |
| fineleaf-0002-cc7dcd1d | 10 × 7 | 480 | 674 / 18 | 5 | 16 | ~54.55 | 4.89 | 31.32 | pinch |
| fineleaf-0003-6eca50e3 | 10 × 7 | 480 | 674 / 26 | 5 | 16 | ~26.55 | 110.50 | 14.35 | pinch |
| foldtuck-0000-b8cce431 | 7 × 5 | 472.5 | 647 / 18 | 5 | 16 | 56.93 | 25.38 | 2.23 | flat |
| foldtuck-0001-fc48d54e | 7 × 5 | 472.5 | 647 / 18 | 5 | 26 | 55.49 | 23.92 | 2.25 | flat |
| foldtuck-0002-abc56e0b | 7 × 5 | 472.5 | 677 / 18 | 5 | 16 | 48.15 | 136.96 | 50.83 | first_board |
| foldtuck-0003-09c76db3 | 7 × 5 | 472.5 | 677 / 18 | 5 | 26 | 48.90 | 136.12 | 22.13 | first_board |
| foldtuck-0004-acc79697 | 7 × 5 | 465 | 674 / 18 | 5 | 16 | 49.57 | 26.96 | 2.14 | pass |
| foldtuck-0005-9a5563ae | 7 × 5 | 465 | 674 / 18 | 5 | 26 | 49.57 | 26.96 | 2.15 | pass |
| foldtuck-0006-29c946cd | 7 × 5 | 472.5 | 647 / 18 | 3 | 16 | 55.16 | 30.48 | 2.17 | flat |
| foldtuck-0007-658fe6bc | 7 × 5 | 465 | 674 / 18 | 3 | 16 | 49.03 | 128.94 | 42.28 | first_board |

## Decision

The short carry to 585 mm combined with a pivot at 674 mm
passed at both 16 N and 26 N of commanded side grip. The lower
setting (foldtuck-0004-acc79697) finished in 51.14 s.
Its first and second median errors were 25.0 and
27.0 mm. Peak wrist moment was 0.90 N m.
Pin drift reached 2.14 mm. Retreat reached 100.0 mm.
Only the lower setting needs to be reproduced for the positive clip.

The same path with 3 mm contact radius failed the board check.
The successful 5 mm model explicitly moved a vertex row from
480 to 465 mm. A real free towel has no such prescribed fold line.
A coarse triangle and its rounding can bridge a finger slot.
The finer test covers the earlier raised pivots. It does not repeat
the winning tuck. fineleaf-0000-50e893bc missed height alone at
about 59.0 mm. Three others lost their pinches.

At rest both Newton Jacobians predicted 0.814 mm maximum motion
at 7 × 5 versus 10.855 mm at 10 × 7. All four CG attempts were
unstable. All six sparse motion attempts terminated at 1.48 s.
Do not use that faster solver to label grasps. A change in the
solver or its initialization could change the result.

Reassess unsupported reach into the slots with independent
deformable mechanics, measured material behavior and a refined
unbiased mesh. Require explicit gripper contact and transfer
before crediting folding. Stacking, mixed piles, unprepared
articles, timing uncertainty and physical folding remain open.

[Analysis](../scripts/third_report.py) · [Protocol](../paper/experiments.md) · [Motion](../robot/thirds.py) · [Scoring](../robot/flap.py)
