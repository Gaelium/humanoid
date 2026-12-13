# G7 · Transfer to unfamiliar items and rooms

**869/1,500 with delayed feedback and 872/1,500 with reference feedback.** On familiar draws the same execution controller completed 345/375 requests. With both item and room changed it completed 94/375, a shift of -66.9 points.

![Paired results and uncertainty](figures/unseen.svg)

All 1,500 scenes were held out from command tuning. These are synthetic individual requests from 15 known rigid task families with independent seeds. The mixture weights each task and each stratum equally. Each attempted robot is the G6 platform without the G8 camera. Both controllers receive exact geometry. The same mechanism, scene, planned knots, grip, duration and selected stops are checked inside each pair. All initial poses are checked, including those with no feasible motion. There are no human assists or retries. These results cannot establish autonomous operation, whole-chore success or performance on a real household distribution.

### What changed

Familiar means new draws within the development ranges. Item changes dimensions, yaw, friction and mass, with different wall slopes and facet counts on vessels or base stiffness on the brush. Room changes available space, support height, clutter and surrounding cabinetry. Both changes both sets of variables. The separate cells use independent samples. Only M and E within a request are paired. See the [frozen procedure](../paper/experiments.md) and [input order](../scripts/transfer_set.py).

| Stratum | Mode | Ran | Credited | Rate and 95% interval, % | Gap, pp | At 4 mm |
|---|---|---:|---:|---|---:|---:|
| same | M | 375 | 348/375 | 92.8 [89.7, 95.0] | +0.0 | 323 |
| same | E | 375 | 345/375 | 92.0 [88.8, 94.3] | +0.0 | 320 |
| item | M | 375 | 337/375 | 89.9 [86.4, 92.5] | -2.9 | 299 |
| item | E | 375 | 336/375 | 89.6 [86.1, 92.3] | -2.4 | 298 |
| room | M | 340 | 94/375 | 25.1 [20.9, 29.7] | -67.7 | 83 |
| room | E | 340 | 94/375 | 25.1 [20.9, 29.7] | -66.9 | 83 |
| both | M | 337 | 93/375 | 24.8 [20.7, 29.4] | -68.0 | 82 |
| both | E | 337 | 94/375 | 25.1 [20.9, 29.7] | -66.9 | 83 |
| all | M | 1427 | 872/1500 | 58.1 [55.6, 60.6] | — | 787 |
| all | E | 1427 | 869/1500 | 57.9 [55.4, 60.4] | — | 784 |

### All requests by action

Wilson intervals describe the selected draws and do not include model error. The first two columns use 100 starts per action. The four E columns each use 25. Only M and only E count changes within a request. Conditional counts below require an available command, valid support and no modeled conflict.

| Action | M % and interval | E % and interval | Familiar | Item | Room | Both | Only M | Only E |
|---|---|---|---:|---:|---:|---:|---:|---:|
| Cup | 60.0 [50.2, 69.1] | 60.0 [50.2, 69.1] | 25 | 25 | 5 | 5 | 0 | 0 |
| Mug | 66.0 [56.3, 74.5] | 66.0 [56.3, 74.5] | 25 | 24 | 9 | 8 | 0 | 0 |
| Bowl | 55.0 [45.2, 64.4] | 53.0 [43.3, 62.5] | 24 | 24 | 3 | 2 | 2 | 0 |
| Plate | 51.0 [41.3, 60.6] | 48.0 [38.5, 57.7] | 22 | 25 | 1 | 0 | 3 | 0 |
| Spoon | 64.0 [54.2, 72.7] | 64.0 [54.2, 72.7] | 25 | 25 | 7 | 7 | 0 | 0 |
| Small block | 71.0 [61.5, 79.0] | 71.0 [61.5, 79.0] | 25 | 25 | 12 | 9 | 0 | 0 |
| Sponge | 0.0 [0.0, 3.7] | 0.0 [0.0, 3.7] | 0 | 0 | 0 | 0 | 0 | 0 |
| Drawer | 94.0 [87.5, 97.2] | 94.0 [87.5, 97.2] | 25 | 25 | 22 | 22 | 0 | 0 |
| Cupboard | 90.0 [82.6, 94.5] | 90.0 [82.6, 94.5] | 25 | 25 | 19 | 21 | 0 | 0 |
| Shelf jar | 49.0 [39.4, 58.7] | 49.0 [39.4, 58.7] | 24 | 25 | 0 | 0 | 0 | 0 |
| Carton handoff | 50.0 [40.4, 59.6] | 50.0 [40.4, 59.6] | 25 | 13 | 7 | 5 | 0 | 0 |
| Two-hand bin | 57.0 [47.2, 66.3] | 57.0 [47.2, 66.3] | 25 | 25 | 3 | 4 | 0 | 0 |
| Basin extraction | 51.0 [41.3, 60.6] | 51.0 [41.3, 60.6] | 25 | 25 | 0 | 1 | 0 | 0 |
| Rack extraction | 55.0 [45.2, 64.4] | 55.0 [45.2, 64.4] | 25 | 25 | 0 | 5 | 0 | 0 |
| Palm brush | 59.0 [49.2, 68.1] | 61.0 [51.2, 70.0] | 25 | 25 | 6 | 5 | 0 | 2 |

### Where credit was lost

Disjoint accounting in column order. Invalid includes a negative structural margin or more than 0.01 mm initial article overlap. Robot overlap uses any initial reported penetration except at floor support. A path failure means that the bounded search found no command. The negative predicted gap column includes some intentionally executed conflicts. Action records other dynamic failures. Load excludes remaining passes over the additional 10 N limit on plate, bowl or spoon. Keep these unsafe paths in simulation. A 4 mm sample cannot guarantee continuous clearance.

| Mode | Invalid | Robot | Path | Negative gap | Action | Load | Complete |
|---|---:|---:|---:|---:|---:|---:|---:|
| M | 0 | 0 | 73 | 462 | 93 | 0 | 872 |
| E | 0 | 0 | 73 | 462 | 91 | 5 | 869 |

| Mode | Dynamic passes | After load screen | Valid paths passing | With nonnegative gap | With 4 mm gap |
|---|---:|---:|---:|---:|---:|
| M | 873/1427 | 873/1427 | 873/1427 | 872/965 | 787/878 |
| E | 876/1427 | 871/1427 | 871/1427 | 869/965 | 784/878 |

462 requests had negative predicted gaps, 549 had less than 4 mm. The number of requests lost under delayed control is 5. The opposite change occurred on 2. This paired difference includes sensitivity to the specific contact trajectory. It does not prove a hardware or planning cause.

### Why room access comes first

Exploratory breakdown after scoring, E only. Each row has 375 requests. The first two exclusions are disjoint. The remaining columns describe events during motion and overlap those exclusions. An overhead case has an upper cabinet as the first observed interference and a collision event somewhere in the motion. The two observations can occur at different times.

| Stratum | No path | Negative gap | Collision event | Event with nonnegative gap | Overhead first |
|---|---:|---:|---:|---:|---:|
| same | 0 | 0 | 1 | 1 | 0 |
| item | 0 | 0 | 13 | 13 | 0 |
| room | 35 | 235 | 234 | 0 | 138 |
| both | 38 | 227 | 234 | 8 | 123 |

Pooling the two original room strata gives 681/750. With changed rooms it is 188/750. Of the 562 misses there, 535 were already excluded by command search or predicted interference. Of 468 motions with a collision event in those rooms, 261 first touched an overhead cabinet. The room shift changes several variables at once. Isolate parking, approach height and packaging on matched starts before blaming the arm length or changing the hand.

The [route screen](../robot/home_routes.py) checks selected pairs at phase boundaries and at most 75 ms apart. It caps clearance at 4 mm and omits robot-to-robot pairs. Of 22 collision events on motions with nonnegative gaps, 22 occurred even at the cap and 19 were handoffs. A larger threshold alone cannot protect both arms. Check both sweeps including the return and the carried object.

The [monitor](../robot/monitor.py) records the first disallowed pair immediately but requires 20 ms to raise the collision event. 2 credited E motions recorded a brief contact (`homesone-0515-8b107f85`, `homesfour-0515-85ed171f`). Excluding every observed touch gives 867/1,500. This is a sensitivity check. The original score and all collision flags remain unchanged. No result authorizes execution on hardware.

### Loads and control

Worst measurements over all motions and separately over credited motions. Hand load is at the wrist. Duty is the modeled demand divided by the modeled allowance. The support column covers the audited actions only. Loads are sampled. Deliberately conflicting trajectories can produce extreme reactions and wheel slip. These are failed simulated states and cannot be used as design loads.

| Mode | Scope | Reach, mm | Support margin, mm | Wheel slip, mm | Wrist, N | Wrist, N m | Duty | Dock, mm | Excess support, N |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| M | all | 0.249 | 0.000 | 13228.990 | 2351.599 | 150.362 | 2.031 | 252.248 | 149.354 |
| M | pass | 0.695 | 44.846 | 0.366 | 52.047 | 2.896 | 0.569 | 0.278 | 9.914 |
| E | all | 0.249 | 0.000 | 776.613 | 2357.823 | 75.246 | 2.018 | 327.473 | 141.780 |
| E | pass | 0.695 | 57.008 | 0.253 | 42.445 | 2.611 | 0.570 | 1.268 | 9.649 |

In E, 197,026 of 6,526,916 command frames were lost. The greatest fixed delay was 25.0 ms and the longest additional interarrival gap was 30.0 ms. Tracking compares encoder readings with requested coordinates. The peak and largest per-run RMS over either arm appear below. Tracking error includes commanded motion and cannot measure encoder resolution.

| Axis | Units | Peak | Worst RMS |
|---|---|---:|---:|
| lift | mm | 359.257 | 270.820 |
| shoulder | ° | 64.544 | 30.338 |
| elbow | ° | 50.988 | 24.063 |
| yaw | ° | 95.632 | 58.590 |
| pitch | ° | 55.377 | 20.220 |
| roll | ° | 25.400 | 12.974 |

### Recorded failure evidence

First observed action flags and first disallowed contact pairs among failed E requests. A first flag identifies an observed event. Attribution requires a matched control. The attempt records retain all flags, sampled locations, timestamps and replays.

| Flag or pair | Occurrences | Example |
|---|---:|---|
| collision | 458 | `homesone-0302-004ce36b` |
| work | 66 | `homesone-0324-89cf9dba` |
| axis_lift | 41 | `homesone-0346-2374eacb` |
| reach | 27 | `homesone-0311-cad53aa7` |
| tip | 15 | `homesone-0470-a1d5f288` |
| guide_limit | 7 | `homesone-0431-d6052436` |
| axis_yaw | 5 | `homestwo-0435-ac886a51` |
| wrist_clamp | 3 | `homesone-0402-1c53115a` |
| pair | 1 | `homesthree-0342-198ed64d` |
| slip | 1 | `homesfive-0582-76838592` |
| abeltcase upper_unit | 131 | `homesone-0302-004ce36b` |
| ayawcase side_return | 37 | `homesone-0319-d945a487` |
| ayoke upper_unit | 30 | `homesone-0310-fa34b2ca` |
| bbeltcase upper_unit | 25 | `homesone-0406-1980bfa7` |
| abeltcase upper_shelf | 23 | `homesone-0338-c11a38cd` |
| aupper opposite_return | 22 | `homesone-0335-8c70c99d` |
| bbeltcase agearr | 17 | `homesone-0461-7ecfc803` |
| arpad upper_unit | 16 | `homesone-0355-cbf5a4e0` |
| bguide upper_unit | 16 | `homesone-0431-d6052436` |
| byawcase side_return | 15 | `homesone-0394-ad44c085` |
| alpad upper_unit | 15 | `homesone-0587-b85a358c` |
| brpad upper_unit | 11 | `homesone-0434-bfc19554` |
| aupper side_return | 10 | `homesone-0382-aac83fd3` |
| alpad neighbor0 | 9 | `homesone-0315-887771cf` |
| arpad neighbor1 | 8 | `homesone-0499-49bb48ef` |
| ayawcase opposite_return | 8 | `homestwo-0506-e8c85d51` |
| bupper side_return | 8 | `homestwo-0519-66117aa8` |
| bupper opposite_return | 7 | `homesone-0323-533a48ff` |
| alpad neighbor1 | 6 | `homesone-0307-1ac2d9ff` |
| byoke upper_unit | 6 | `homesone-0367-49f9e5ef` |
| blpad upper_unit | 6 | `homesone-0535-d3b83099` |
| brpad shelf_side-1 | 6 | `homesone-0579-e0ef9c49` |
| afore side_return | 6 | `homestwo-0334-1ae449f0` |
| byawcase opposite_return | 4 | `homesone-0455-c385a7d9` |
| bbeltcase upper_shelf | 4 | `homesone-0519-7d090c63` |
| bbeltcase apalm | 3 | `homesone-0401-3d4a1175` |
| brpad neighbor1 | 3 | `homesone-0439-b278246c` |
| alpad tine1_1 | 3 | `homesone-0475-1ae40955` |
| apalm upper_unit | 3 | `homesthree-0351-4255f36a` |
| acarrier neighbor1 | 2 | `homesone-0306-0b1e7d1c` |
| arpad alpad | 2 | `homesone-0427-f74417d0` |
| alpad knob1 | 2 | `homesone-0458-7224c05e` |
| blpad neighbor1 | 2 | `homestwo-0546-d80bceed` |
| bbeltcase agearl | 1 | `homesone-0343-fb1fec47` |
| bguide wall7 | 1 | `homesone-0354-4d1e77c8` |
| acarrier wall7 | 1 | `homesone-0414-01cc49e0` |
| blpad tine1_1 | 1 | `homesone-0415-852f17aa` |
| arpad bgearl | 1 | `homesone-0456-bbf106cb` |
| acarrier wall1 | 1 | `homesone-0483-a4cb3c3f` |
| blpad shelf_side-1 | 1 | `homesone-0578-ba89b1d3` |
| acarrier upper_unit | 1 | `homesone-0586-2d7dafc8` |
| alpad tine1_0 | 1 | `homesone-0594-849fd132` |
| bfore side_return | 1 | `homestwo-0498-d329efd8` |
| acarrier wall8 | 1 | `homesthree-0354-9f58413b` |
| bguide box_body | 1 | `homesthree-0523-cf3f28ed` |
| abeltcase partition1 | 1 | `homesfour-0375-727721b6` |
| afore opposite_return | 1 | `homesfour-0438-b4e3422e` |
| acarrier wall4 | 1 | `homesfive-0303-d6418aa4` |
| arpad panel1 | 1 | `homesfive-0339-1843c8b5` |
| bpalm upper_unit | 1 | `homesfive-0406-e9dbb73d` |

[Summary with all task-by-stratum intervals, margins, overlap and sensing](unseen.csv). Per-attempt files by block include explicit gap exclusions, initial geometry, command and state hashes, sensor maxima and cause codes. [1](homesone.csv) · [2](homestwo.csv) · [3](homesthree.csv) · [4](homesfour.csv) · [5](homesfive.csv).

The [original recordings](unseenfilm.json) contain 9 selected attempts, 3,863 frames. Choose the first eligible E cases in frozen block order, including misses, paired differences when present and the first completed bin move. Replay `python -m robot.run replay homesone-0301-af1d10a3`.

### Uncut playback at 20 Hz

Each take begins at zero and includes its full motion. Use the credit column for G7. A clean raw action may still fail a clearance or support-load gate. The recording is an independent reproduction and contributes no extra request.

| Original | Source E | Action | Stratum | Seconds | Raw | G7 | First exclusion |
|---|---|---|---|---:|---|---|---|
| `unseenfilm-0000-1d411206` | `homesone-0301-af1d10a3` | Cup | item | 20.55 | pass | pass | — |
| `unseenfilm-0001-63373a40` | `homesone-0325-ed0e5a1a` | Sponge | item | 24.55 | fail | fail | action |
| `unseenfilm-0002-30239973` | `homesone-0318-a547bf9a` | Spoon | room | 19.75 | pass | pass | — |
| `unseenfilm-0003-98ac092e` | `homesone-0302-004ce36b` | Cup | room | 19.50 | fail | fail | predicted |
| `unseenfilm-0004-55dec273` | `homesone-0303-8d673998` | Cup | both | 20.05 | pass | pass | — |
| `unseenfilm-0005-c14f430f` | `homesone-0307-1ac2d9ff` | Mug | both | 19.50 | fail | fail | predicted |
| `unseenfilm-0006-6021579c` | `homesone-0308-51e5c2c9` | Bowl | same | 25.50 | pass | fail | load |
| `unseenfilm-0007-4289b8c8` | `homesone-0416-9cd2079d` | Palm brush | same | 24.25 | pass | pass | — |
| `unseenfilm-0008-914dca1d` | `homesone-0344-be48cd87` | Two-hand bin | same | 19.50 | pass | pass | — |

Regenerate with `python -m scripts.held_report`. Source counts use the raw logger outcomes before the stricter filters above.

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [homesone](configs/homesone.json) | [1](runs/homesone.0000.jsonl) · [2](runs/homesone.0001.jsonl) · [3](runs/homesone.0002.jsonl) · [4](runs/homesone.0003.jsonl) · [5](runs/homesone.0004.jsonl) · [6](runs/homesone.0005.jsonl) | 600 | 344 | 0 | 0 |
| [homestwo](configs/homestwo.json) | [1](runs/homestwo.0000.jsonl) · [2](runs/homestwo.0001.jsonl) · [3](runs/homestwo.0002.jsonl) · [4](runs/homestwo.0003.jsonl) · [5](runs/homestwo.0004.jsonl) · [6](runs/homestwo.0005.jsonl) · [7](runs/homestwo.0006.jsonl) | 600 | 353 | 0 | 18 |
| [homesthree](configs/homesthree.json) | [1](runs/homesthree.0000.jsonl) · [2](runs/homesthree.0001.jsonl) · [3](runs/homesthree.0002.jsonl) · [4](runs/homesthree.0003.jsonl) · [5](runs/homesthree.0004.jsonl) · [6](runs/homesthree.0005.jsonl) · [7](runs/homesthree.0006.jsonl) | 600 | 360 | 0 | 18 |
| [homesfour](configs/homesfour.json) | [1](runs/homesfour.0000.jsonl) · [2](runs/homesfour.0001.jsonl) · [3](runs/homesfour.0002.jsonl) · [4](runs/homesfour.0003.jsonl) · [5](runs/homesfour.0004.jsonl) · [6](runs/homesfour.0005.jsonl) | 600 | 350 | 0 | 0 |
| [homesfive](configs/homesfive.json) | [1](runs/homesfive.0000.jsonl) · [2](runs/homesfive.0001.jsonl) · [3](runs/homesfive.0002.jsonl) · [4](runs/homesfive.0003.jsonl) · [5](runs/homesfive.0004.jsonl) · [6](runs/homesfive.0005.jsonl) | 600 | 342 | 0 | 0 |
| [unseenfilm](configs/unseenfilm.json) | [1](runs/unseenfilm.0000.jsonl) | 9 | 6 | 0 | 2 |
