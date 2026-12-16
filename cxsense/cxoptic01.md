# cxoptic01 · Camera version changes can alter grasp inputs

**Keep the original optical stream for historical comparisons.** On
40 public worktops, changing from MuJoCo 3.3.7 to the validated 4.1.0
CUDA camera changed no initial acceptance, target or whole-scene result.
Even so, 24 requests per estimator crossed the [geometry sensitivity
thresholds](visibility_protocol.md). The second exposure lost two
whole-scene checks. No robot motion was tested.

## Which change mattered?

Before sensor noise, 370,663 of 7,864,320 rays changed. The newer
geometry lost 140,880 in-range returns and added none. Of the remaining
rays, 229,783 shifted beyond 10 nm. Only one shared ray changed article
membership. The original sensor draws range noise in order on surviving
pixels. Changed masks reassigned noise to 3,767,266 of 6,056,506 shared
returns on the first exposure. Holding the old noise assignment fixed
changed 349,735 depth pixels. The actual switch changed 3,179,414.

Each row below uses the same 40 requests. Cells show complete scene
counts. G is first-hit geometry and E is the assignment of the same
normal draws. Subscript 0 denotes legacy, 1 newer. The off-diagonal
cells are controlled interventions. S is the checkpoint estimator and
R uses cleaning, floor correction and directed handle evidence.

| Exposure and method | G0 E0 | G1 E0 | G0 E1 | G1 E1 | Geometry / noise / interaction, pp |
|---|---:|---:|---:|---:|---:|
| Initial S | 36 | 34 | 36 | 36 | −2.5 / +2.5 / +5 |
| Initial R | 35 | 33 | 35 | 35 | −2.5 / +2.5 / +5 |
| Repeat S | 36 | 36 | 34 | 34 | 0 / −5 / 0 |
| Repeat R | 35 | 35 | 33 | 33 | 0 / −5 / 0 |

The first two contributions average the two matched contrasts for
each factor and sum to the net change. Interaction is a separate
difference of differences. On the initial frame the geometry-only
losses at E0 were both restored by E1. On repeat the two losses at E1
occurred on either geometry. Both affected the side-panel criterion
on palmbrush/room and palmbrush/both. Neither changed the measured
target or neighbour score. The repeat net change was −5 percentage
points for both methods, paired task-mix 95% interval −15 to 0.
The repeated images are linked observations of the same homes.

On every stream S accepted 40 and met the target on 38 (Wilson 95%
83.50–98.62%). It reversed the mug heading on item and both. R
accepted 37, all on target (37/40, 80.14–97.42%). It declined mug
nominal, same and room. Spoon/room and spoon/both failed the side
criterion throughout. The repeated-fit check flagged no changes
and gave three unknowns on R in each cell. That check compares side
identity and inner-plane shift. The full scorer also checks the
remaining unmodeled extent.

## Implications for motion

On the first S fit, median / maximum center change was 0.2411 / 1.7355 mm.
Neither geometry-only contrast triggered S sensitivity. Changing just
the noise assignment triggered 23 cases at each geometry. Joint changes
triggered 24 S and 24 R initially, then 29 S and 27 R on repeat.
These triggers indicate risk, with no task or force credit. On the
[plate/room pilot](cxplate01.md) fixture the S height estimate moved
from 26.763 to 26.403 mm and the lateral center from 138.182 to
137.880 mm. Prioritize a matched 3.3.7 contact replay with frozen
command settings before substituting the modern optical stream.

## Verification and cost

All 80 legacy and 80 modern inputs reproduced their archives. All
320 cleaning comparisons, 80 first-frame endpoint and estimate checks,
40 S initial estimates and 40 repeat-fit checks agreed. The
[summary](cxoptic01.json) retains the intervals, paired comparisons
and provenance. The [case table](cxoptic01.csv) includes all four
factorial cells. Same study source on revisions `9f50c0d` and
`9d4229c`, 2026-12-16 UTC. Legacy rows took 4.7181 CPU and 5.964 wall
seconds. Modern rows used Warp 1.20.1 on the RTX 4070 Laptop GPU,
18.1073 CPU and 67.54 wall seconds including scheduling and thermal
pauses. Peak host RSS was 518,996 KiB. Local ray archives used
94,392,560 bytes. The two stages do different work so these timings
cannot support a speed comparison.
