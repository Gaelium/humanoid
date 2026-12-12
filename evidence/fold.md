# F6 · two-hand towel fold

The towel starts flat on an 820 mm worktop. All results are
development screens. The end shape remains free after release.
Both-grasp and error columns use completed integrations. Solver
failures count in the first column. Listed flags overlap.

| Stage | Pass | Both grips | Solver failures | Worst median / p90 mm | Frequent failure flags |
|---|---:|---:|---:|---:|---|
| [First grips](runs/towel.0000.jsonl) | 0/4 | 2/4 | 0 | 273.4 / 380.9 | collision ×4, alignment ×4, board ×4 |
| [Wrist rotation](runs/drape.0000.jsonl) | 0/8 | 4/4 | 4 | 91.5 / 116.9 | collision ×4, tip ×4, traction ×4 |
| [Elasticity](runs/weave.0000.jsonl) | 0/6 | 6/6 | 0 | 157.4 / 158.4 | collision ×6, tip ×6, alignment ×6 |
| [Insertion](runs/hem.0000.jsonl) | 0/8 | 8/8 | 0 | 156.3 / 158.2 | alignment ×8, tip ×7, collision ×6 |
| [Zero bending](runs/limp.0000.jsonl) | 0/8 | 8/8 | 0 | 96.5 / 125.2 | tip ×8, traction ×8, alignment ×8 |
| [Approach and crease bar](runs/crease.0000.jsonl) | 0/6 | 6/6 | 0 | 74.7 / 157.7 | alignment ×5, grip ×3, collision ×3 |
| [Slower wrist](runs/retimefold.0000.jsonl) | 3/4 | 4/4 | 0 | 4.2 / 69.5 | board ×1 |
| [Release sequence](runs/laydown.0000.jsonl) | 2/4 | 4/4 | 0 | 4.2 / 120.7 | alignment ×2, anchor ×2, board ×1 |
| [Mesh and pose](runs/foldcheck.0000.jsonl) | 8/9 | 9/9 | 0 | 79.1 / 90.7 | alignment ×1 |
| [Fine mesh release](runs/foldline.0000.jsonl) | 1/5 | 5/5 | 0 | 28.8 / 120.3 | alignment ×4 |
| [Revised sweep offsets](runs/foldcross.0000.jsonl) | 6/6 | 6/6 | 0 | 28.5 / 30.7 |  |

## What changed after acquisition

In the crease experiment all three 500 g rail cases lost grip.
Without the rail, case 4 met the shape gates but exceeded the
reference speed limit. The retimed path took 8% longer.
Lowering the wrist before release failed both times. The same
change after opening, followed by a sweep with separated fingers,
cleared both 9 × 7 tests. Compare the last retimed case with
the first sweep at the same resolution and step.

## Resolution and placement sensitivity

Every row below uses the first sweep. Positions are imposed offsets
of the initial cloth. Errors use the full precision vertices before
rounding. The anchor column measures movement of the far half.

| Case | Mesh | Step ms | x/y mm | Median mm | p90 mm | Anchor mm | Board | Max strain | Result |
|---|---|---:|---:|---:|---:|---:|---:|---:|---|
| 0 | 7 × 5 | 2.5 | 0/0 | 3.1 | 3.1 | 29.9 | 100.0% | 0.9% | pass |
| 1 | 7 × 5 | 2.5 | -5/5 | 3.1 | 3.1 | 35.6 | 100.0% | 0.9% | pass |
| 2 | 7 × 5 | 2.5 | 5/-5 | 3.1 | 3.2 | 24.4 | 100.0% | 0.9% | pass |
| 3 | 9 × 7 | 1 | 0/0 | 4.2 | 4.3 | 17.0 | 100.0% | 3.1% | pass |
| 4 | 9 × 7 | 1 | -5/5 | 4.2 | 4.2 | 23.0 | 100.0% | 3.1% | pass |
| 5 | 9 × 7 | 1 | 5/-5 | 4.1 | 4.9 | 11.2 | 100.0% | 0.9% | pass |
| 6 | 11 × 9 | 1 | 0/0 | 79.1 | 90.7 | 10.3 | 100.0% | 2.7% | alignment |
| 7 | 9 × 7 | 0.5 | 0/0 | 4.2 | 4.2 | 16.7 | 100.0% | 2.4% | pass |
| 8 | 7 × 5 | 1 | 0/0 | 3.0 | 3.1 | 29.9 | 100.0% | 0.9% | pass |

## Shortening the carry

The five fine cases include five separately logged interruptions
before successful resumption. Only completed runs contribute scores.
Selected carry x = 715 mm and 84 mm nominal release height using
the five 11 × 9 cases. The last six recheck the same release on
coarser representations. See [second crease](panel.md) for the full
four-layer attempt.

| Batch and case | Mesh | x and height mm | Offset mm | Median / p90 mm | Anchor mm | Result |
|---|---|---:|---:|---:|---:|---|
| foldline 0 | 11 × 9 | 745, 84 | 0, 0 | 4.0 / 92.5 | 21.3 | fail |
| foldline 1 | 11 × 9 | 715, 104 | 0, 0 | 3.0 / 91.7 | 3.9 | fail |
| foldline 2 | 11 × 9 | 715, 84 | 0, 0 | 5.4 / 5.9 | 6.9 | pass |
| foldline 3 | 11 × 9 | 685, 104 | 0, 0 | 25.3 / 117.1 | 3.7 | fail |
| foldline 4 | 11 × 9 | 685, 84 | 0, 0 | 28.8 / 120.3 | 4.0 | fail |
| foldcross 0 | 7 × 5 | 715, 84 | 0, 0 | 3.1 / 3.1 | 3.6 | pass |
| foldcross 1 | 7 × 5 | 715, 84 | -5, 5 | 3.1 / 3.1 | 2.2 | pass |
| foldcross 2 | 7 × 5 | 715, 84 | 5, -5 | 3.1 / 3.1 | 3.6 | pass |
| foldcross 3 | 9 × 7 | 715, 84 | 0, 0 | 23.0 / 24.9 | 7.6 | pass |
| foldcross 4 | 9 × 7 | 715, 84 | -5, 5 | 13.3 / 14.8 | 8.0 | pass |
| foldcross 5 | 9 × 7 | 715, 84 | 5, -5 | 28.5 / 30.7 | 8.0 | pass |

## Interpretation

The 11 × 9 fold missed both alignment gates. The final centerline
shows a displaced crease, although all vertices were within the
worktop envelope. This is sensitivity to the cloth representation.
Physical fabric stiffness and friction are unknown. The earlier
retimed wrinkle cleared the median but failed the board gate.
The score also requires anchor stability, two grips, lift, crossing,
clearance, settling, limited strain and the robot motion limits.

The raw held fractions in early grids can exceed unity by a sample
from the denominator approximation. Grip flags use consecutive lost
samples. The fraction was corrected before retiming and is unused here.
No stacking, spreading, hardware trial or autonomous grasp is implied.

[Cross sections](figures/fold.svg) · [Analysis](../scripts/fold_report.py) · [Protocol](../paper/experiments.md)
