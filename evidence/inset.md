# Where can the hand pick up flat cloth?

![Aperture and placement](figures/inset.svg)

**28/56 passed** on a free, unmarked
240 × 180 mm piece on a continuous table. No sampled point
had qualifying neighbors on both sides. Delay selection for
a fold until a finer placement and contact check.

## F36e · interval check

Move both fingertips together along the 240 mm direction.
One layer tests initial pickup. Two coincident free pieces
test removing only the upper article. Each cell combines M1
and M6 with exactly the same flags. A word denotes two
failures. A miss lost contact, lift and drift. Geometry
denotes the existing face intrusion flag. Each drift-only
failure exceeded 12 mm. Retain all failures in the count.

| Inset mm | 36 mm, one | 36 mm, two | 22 mm, one | 22 mm, two |
|---:|---:|---:|---:|---:|
| 1 | miss | miss | miss | miss |
| 11 | 2/2 | miss | miss | miss |
| 21 | geometry | drift | 2/2 | 2/2 |
| 31 | 2/2 | 2/2 | geometry | geometry |
| 41 | 2/2 | geometry | 2/2 | drift |
| 61 | 2/2 | geometry | 2/2 | 2/2 |
| 120 | 2/2 | 2/2 | 2/2 | 2/2 |

| Opening mm | All four pass at mm | First with all larger passing, mm | Eligible interior mm |
|---:|---|---:|---|
| 36 | 31, 120 | 120 | None |
| 22 | 21, 61, 120 | 61 | None |

The final column needs the previous and next tested insets
to pass across both motors and layer counts, each at least
10 mm away. A suffix including only the center leaves no
neighbor beyond it. The tests do not establish behavior in
the intervals between observations. At 21 and 31 mm the
preferred aperture reverses. At 41 mm each opening fails
on the pair of layers. Avoid a policy based only on getting
farther from an edge.

## Limits of the contact model

There were 14 misses, 4 isolated
drift failures and 10 geometry flags. On the geometry
failures the largest sampled compression was 0.626
mm. With a 1.5 mm cloth radius the separate midsurface
intrusion gate is 2.0 mm of compression at a sampled point.
A continuous triangle test can still fail between samples.
The original stepped-root check omitted a thin region at
the inside corner. See [F36h](../paper/experiments.md) and
the [revised guard](../robot/inside_corner.py). These are
the original flags. Potential extra failures remain open
until the revised tests and independent triangle audit.

Maximum lower-layer rise 2.700 mm and center motion
0.093 mm. The dwell measures material above 25 mm
from its initial low point, taking the least fraction over
3.05–3.35 s. Drift tracks vertices near either pad from 2.08 s,
including unloaded material. An empty set fails. The only
values clipped in the chart are the two large edge drifts.
The full table retains them.

## Match to the earlier slide

Change the simulated slide from 109 to 116.333 g at fixed
120 g carrier. Length enters this local model through mass.
Both use a guided wrist. Of the 16 paired starts at 1 and 120 mm,
16 reproduced the earlier flags.
Maximum absolute change in retained mass
0.000 percentage points and drift
0.075 mm
where both patches exist. The new maximum slider speed is
30.902 mm/s. Neither model includes arm deflection
or significant variation in surface properties.

[All starts and pairs](inset.csv) · [previous hand](bite.md).
Regenerate with `python -m scripts.inset_report`.

## Device measurements

56 CUDA trials on NVIDIA GeForce RTX 4070 Laptop GPU, each with device-resident
states, nonzero compute-process allocation and CUDA event timing.
Across 15,572 readings the device averaged 94.2% utilization.
Maxima were 100%, 61 °C, 31.2 W and 264 MiB for the process.
The whole device used up to 1154 MiB. Host worker peak was
685.5 MiB. The driver reported
89 software and 0 hardware thermal samples.
Recorded guard waits totaled 2.9 s.
Process and board peaks are sampled. Utilization includes other clients.
Timing excludes setup and includes synchronization and pacing.
CPU evaluations ran concurrently on this laptop. Rates are
indicative of this workload. [Environment and limits](../accelerated/README.md).


## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [rackinset](configs/rackinset.json) | [1](runs/rackinset.0000.jsonl) | 56 | 28 | 10 | 1 |
| [rackpick](configs/rackpick.json) | [1](runs/rackpick.0000.jsonl) | 48 | 17 | 0 | 1 |
