# Can a loose follower turn over?

The original shoe can rotate through a right angle in the
5.30 mm closed channel, even at nominal dimensions. The
4.88 × 1.00 mm diagonal is 0.319 mm too short to block it.
Across the 4.90 mm slot the excess is just 0.003 mm.
A ±15 µm allowance permits rotation there as well. This
geometric freedom could let an unloaded part tip during
assembly or a reversal. We have no observation of tipping.

![Maximum retained error for each shoe and neck](figures/follower.svg)

| Part allowance (±µm) | Passing single tracks / 36 | Compatible pairs / 54 |
|---:|---:|---:|
| 0 | 12 | 18 |
| 15 | 4 | 4 |
| 25 | 2 | 0 |
| 50 | 0 | 0 |
| 100 | 0 | 0 |

In each cell we assign signs to 11 independent errors. The pin
radius and orbit retain their ±5 and ±50 µm allowances even at
zero part error. These counts include duplicated corners at zero.
They measure design coverage, with no process yield implied.

## What the longer shoe changes

A common 1.50 × 4.80 × 5.18 mm block with inner offsets
1.80 and 2.15 mm retains ±15 µm on both tracks. The end
wall moves out by 0.50 mm. At the least favorable dimensions
the total sliding gaps are 0.070 mm across and 0.090 mm in
depth. In a straight section first contact from centered
rotation occurs at 2.88–6.06° and 3.85–7.53° respectively.
The simple planar checks allow skew and wedging before contact.
They omit combined rotations, shaft play, bending, surface
finish, spring end geometry and running friction.

| Selected record | Pin gap min (mm) | Inner lip min (mm) | Wall min (mm) | Solid reserve (mm) | Engagement range (mm) |
|---|---:|---:|---:|---:|---:|
| follower-0081-bced0f9b | 0.1300 | 0.5125 | 2.3195 | 3.9441 | 0.01620–0.04390 |
| follower-0171-0640c8b7 | 0.1300 | 0.1625 | 1.1353 | 0.2747 | 1.18043–1.20965 |

The primary contact timing clears its ±15 µm target by only
1.10 µm of equivalent rack travel. The seat can still be
45 µm short or long along the track before any error in coil
length. Positive space can delay force onset. A short seat can
preload the shoe. Measure those effects before committing to
a drum. No load capacity, release or endurance is established.

## Lowest-cost discriminating check

Use the [unpowered strip](../hardware/cad/strip.md) to compare
both shoe shapes in the same process. Check fit controls first.
The [CAD record](../hardware/cad/strip.json) contains eight
solid and mesh checks, four pairs of left and right slot checks,
36 sampled pin poses and deliberate depth and width interference.
Parts are local. No physical coupon has been made or measured.

[All 180 comparisons](follower.csv) include margins relative to
the [registered thresholds](../paper/experiments.md). A 90° entry
means no rotational obstruction in the plane. A zero angle
means the initial projection fills or exceeds the gap.

```sh
python -m robot.run replay follower-0081-bced0f9b
python -m robot.run replay follower-0171-0640c8b7
python -m scripts.follower_report
```

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [follower](configs/follower.json) | [1](runs/follower.0000.jsonl) · [2](runs/follower.0001.jsonl) | 180 | 18 | 0 | 0 |
