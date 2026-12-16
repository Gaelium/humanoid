# cxcloth12 · The added pressure points down

**Stagger12 maintained downward hand force on the sock throughout
the final 120 ms.** All 480 exchange means in that window exceeded
1 mN downward, even under the specified adverse perturbation.
Neither rule produced any resolved upward or opposed force over
1 mN during Grip. This distinguishes a more continuous numerical
reaction from evidence of picking up the cuff.

## Matched R2 result · 16 December 2026 UTC

Use world up as positive and the horizontal direction from the
cuff into the article as positive. Force here acts **on the
article**. The signs reverse for the reaction on the hand.
The [protocol](protocol12.md) and [reader](support.py) ran at
`9d4229c8c3c7c664e22cf8d9c35ac187960d4ce4`. Each input was the
same [Grip trajectory](results09.md) used by the [area
diagnostic](results11.md). No new dynamics ran.

| Hand action on top | [Original nodes](results/cxcloth12_nodes2.json) | [Stagger12](results/cxcloth12_stagger2.json) |
|---|---:|---:|
| Downward >1 mN, first 4,978 exchanges | 1,804 | 4,760 |
| Downward >1 mN, full 6,400 exchanges | 1,804 | 6,182 |
| Downward >1 mN, final 480 exchanges | 0 | 480 |
| Upward >1 mN, full Grip | 0 | 0 |
| Both pushing toward center >1 mN, full Grip | 0 | 0 |
| Full Grip vertical impulse, mN·s | [−6.846, −6.810] | [−14.746, −14.654] |
| Initial 4,978 horizontal impulse, mN·s | [−5.353, −5.318] | [−8.438, −8.368] |
| Final 480 horizontal impulse, mN·s | [−0.001, +0.001] | [+0.604, +0.613] |
| Full Grip horizontal impulse, mN·s | [−5.353, −5.317] | [−6.437, −6.345] |

Intervals are outward rounded to 0.001 mN·s. They bound the stated
sensitivity, with no sampling inference. No lower article registered
a normal load on either pad. Neither the rounding-only nor the
perturbed force check found inconsistent reactions. Both controls
had zero bilateral acquisition samples. Even the sum of the two
upper force magnitudes was below the 0.2531 N weight of the full
top article throughout Grip. The benchmark only requires a partial
lift. Preserve that distinction in comparisons.

The staggered rule's added normal impulse coincides with increased
downward and outward impulse. Its net horizontal push over the last
120 ms reverses toward the body of the article, with no opposing
finger load. This measures hand action alone. Lower-layer reaction
and internal tension also influence motion. The median edge moved
less than 0.001 mm in the staggered run despite that impulse. The
data do not identify whether frictional memory, hand motion after
the pad collision or another effect caused the reversal.

## Consequences and reproduction

Retain stagger12 for evaluating contact continuity. Keep the original
hand control independently selectable. Evaluate the effect of
inward aiming and deeper commands separately on opposing contact,
downward loading, edge motion and a [raised patch](protocol11.md).
Increased normal load alone cannot settle the design decision.

The [registered CPU commands](protocol12.md#controls-and-execution)
for `nodes2` and `stagger2` each took 1.73 s including 0.20 s of
supervisor rests. Both sampled 75 °C CPU package peaks. The summaries
identify the archived input by report, block chain and reduction
digests. Raw measurements remain local. The original control's failed
scheduler exits and the staggered control's interrupted first
invocation remain in [the operating record](results09.md).
