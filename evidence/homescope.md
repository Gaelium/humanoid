# G2a · Endpoint opportunity in unfamiliar homes

Moving the base recovers 762 requests on the present machine. The best isolated change adds 309 net opportunities by moving the lifts outward and letting them descend. This result justifies testing real clearances and contact. It cannot establish reliable pickup.

![Geometry by task, room and design](figures/homescope.svg)

## Matched starts

Each of 18 tasks contributes 100 latent indices. Each index generates four exposures by crossing two room families with two object families. All six machines use the same frames. The endpoint data contain no dynamic stepping, collision-free route or fabric acquisition. The same index recurs in the four cells. The fraction over 7,200 exposures weights each task equally and is not an estimate of work done in a particular house.

| Design | One stop | With base choice | Gained vs current | Lost vs current | Familiar | Item | Room | Both |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Aha estimate | 4,356 | 5,654 | 375 | 1,026 | 1,797 | 1,797 | 1,043 | 1,017 |
| Twin | 5,543 | 6,305 | 0 | 0 | 1,695 | 1,695 | 1,457 | 1,458 |
| Twin with deck clearance | 5,543 | 6,305 | 0 | 0 | 1,695 | 1,695 | 1,457 | 1,458 |
| Lower wrist | 5,059 | 5,706 | 400 | 999 | 1,705 | 1,747 | 1,127 | 1,127 |
| Outboard lifts | 5,672 | 6,614 | 398 | 89 | 1,784 | 1,784 | 1,522 | 1,524 |
| Longer links | 6,209 | 6,443 | 170 | 32 | 1,680 | 1,678 | 1,524 | 1,561 |

The first four count columns each use 7,200 starts. Each family column uses 1,800. The [432 task and condition rows](homescope.csv) include paired gains, losses, limit counts and 95% Wilson intervals per 100 starts. The [input](configs/homescope.json) and [protocol](../paper/experiments.md) specify all draws. Shards [0000](runs/homescope.0000.jsonl) through [0071](runs/homescope.0071.jsonl) each hold 100 full case records including seed, digest and replay command. No missing starts or initial support violations. This is the [AhaRobot reconstruction](../design/baseline.md), with no assumption of matching enclosures or published task performance.

### Which change buys access?

- The present Twin recovers 652 requests by moving closer and 110 by standing farther back. The Twin clears 651 more requests than the reconstruction with its own lift and opening limits. Use the reported gains and losses because these are different sets of requests.
- A fixed 115 mm wrist drop gains every floor target but sacrifices 999 previous opportunities. Outboard columns gain 398 and lose 89. Longer links gain 170 and lose 32, with no floor recovery. See [cost assumptions and competing designs](../hardware/access.md).
- New objects change jaw friction, geometry and orientation. Friction does not enter the reach check. The unchanged total for isolated object novelty on the current design cannot establish grasp transfer. On the new room variants vertical lift and radial reach limit entry and extraction, especially at the basin and basket.
- The fitted Twin also has 200 paired-hand endpoints with less than 5 mm lateral case spacing by the simple span estimate and 250 shelf cases with less than 5 mm nominal overhead. These indicators flag risks outside the common reach score. Full geometry and load checks are required. A route that changes the approach may avoid them.

## Floor bound

A level chassis has a modeled minimum lift of 230 mm. The farthest nose is 184 mm forward. Allow 60 mm of slide, 16 mm pad thickness, 3 mm center travel and 52 mm of heel half-width at that same point, even though the nose is narrower. The largest distance is bounded by √(184² + 79² + 52²) = 206.88 mm. With any wrist rotation the lowest point is at least 23.12 mm above the floor. A vertical approach stops 46 mm above the floor. A 4 mm flat sock is out of reach. This geometric bound assumes nominal stops and a level, undeformed machine.

The 223 mm deck and 62 mm carriage half-height also overlap in plan at the current shoulders. Adjacent links can be omitted from automatic collision pairs. Requiring another 5 mm gives a 290 mm carriage floor. Using this constraint does not change the endpoint count in this set. An outboard carriage at ±235 mm leaves 15 mm to the side of the 360 mm deck. Tire, elbow, cross-tie and actual ground clearance remain independent questions.

Rebuild with `python -m scripts.home_scope_report`. The fallible first control remains available in the [integrated comparison](home.md).
