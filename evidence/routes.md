# G4a and G5a–b · Route and hand comparison

A change of approach recovered eight tasks on the same outboard frame. A smaller fingertip radius added two spoon pickups. Both gains with the new ends involved the same shifted utensil in two layouts. Keep a second approach to the straight handle and a physical comparison ahead of further hand investment.

![Changes in the same 60 requests](figures/routes.svg)

## Same 60 development requests

Single seed 610420. Each task appears in a familiar setting, with an item change, a room change and both together. The M controller has accurate state. All starts count, including infeasible paths. Nominal E adds control and sensing errors. These figures show regressions on previously seen cases. They are not a held-out reliability estimate.

| Change in order | Executed | Passed | Gained | Lost | Familiar | Item | Room | Both |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Original | 48 | 24 | 0 | 0 | 9 | 8 | 3 | 4 |
| Outboard | 48 | 23 | 0 | 1 | 8 | 8 | 3 | 4 |
| Return | 48 | 24 | 1 | 0 | 9 | 8 | 3 | 4 |
| Routes | 55 | 32 | 8 | 0 | 10 | 9 | 6 | 7 |
| Thin ends | 55 | 34 | 2 | 0 | 10 | 10 | 6 | 8 |

Each row adds the indicated change. The first two versions use the [G2 comparison](deployment.md). The third uses the lower return. It also recovers the lost drawer in this one room. The last two rows use the same arms, parking stops, adaptation flags and program times on all 60 requests. Both preserve 11/15 nominal passes in M and E. [All scores and first contacts](routes.csv).

## What actually helped

The planner tried 235 paths, taking the first feasible clear candidate or the least intrusive feasible option for simulation. Of the 55 attempts reaching dynamics, 13 changed parking stop and five assigned the task to arm B. All four cupboard requests, two blocks, one cup and one palm brush gained. For one block, moving the grip along the object and using 17 mm of a 25 mm placement tolerance kept the finger away from a neighboring canister. The goal itself stayed fixed.

The static sweep excludes the motion of a free article and samples up to 75 ms apart. Four of 41 nominally clear reference paths still encountered a collision. A detected obstruction may still be attempted in simulation, with failure retained. No clearance result authorizes physical motion.

## One smaller radius

In the [passive comparison](../hardware/surface.md), each R2 end retains the inner plane and the 64 mm strip. Its 4 mm thick terminal replaces the R8 semicircle. With the same density the modeled tip drops from 65.00 to 59.32 g. Both installed versions cleared four sampled dry CAD poses. The guide bores in the manual pair have 0.25 mm radial clearance by construction. [CAD metrics](../hardware/cad/surface.json) and [dimensioned guide](figures/surface_pair.svg). The covers and thin cores have no physical validation.

R2 gained the shifted spoon in both rooms. On the nominal spoon M trial it raised the article 70.85 mm and finished 0.84 mm from goal but slipped 10.69 mm against an 8 mm gate. Neither end solves every material or shape. No change in binary outcome was observed for any other task in these development rooms. Stiffness, soil, wet traction and peel remain unknown.

## Six continuous attempts

The [recording manifest](routefilm.json) points to local 20 Hz originals. All 2,626 frame times, assets, source events, end states and metrics matched. Each row here denotes one uninterrupted simulation. The task's reference state is known.

| Clip | Task | Route choice | Seconds | Outcome | First contact outside the task | Tip margin, mm |
|---|---|---|---:|---|---|---:|
| routefilm-0000-17a834b4 | Small block | Off | 20.17 | fail | arpad to neighbor1 | 61.96 |
| routefilm-0001-e11487bb | Small block | On | 20.17 | pass | — | 81.44 |
| routefilm-0002-e7574f83 | Cupboard | Off | 22.67 | fail | ayawcase to side_return | 25.23 |
| routefilm-0003-7fcdacb1 | Cupboard | On | 23.26 | pass | — | 87.20 |
| routefilm-0004-9e76ab3a | Shelf jar | Off | 22.36 | fail | ayawcase to upper_shelf | 49.41 |
| routefilm-0005-fb277eab | Shelf jar | On | 22.50 | fail | bbeltcase to upper_shelf | 12.46 |

The cupboard opened 31.94° using the second arm. Both shelf trials failed on overhead interference. The alternate shelf approach made the wheel load margin worse, reaching 12.46 mm even with a small final jar error. Stop treating the shelf as reachable based on height alone.

Replay `python -m robot.run replay roomroute-0094-a8beaaba`. Regenerate tables using `python -m scripts.route_report`. The recording repeats do not contribute independent scores. The numerical column uses the shared solver flags. Inspect the event list for deep penetration and wheel unload.

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [roompilot](configs/roompilot.json) | [1](runs/roompilot.0000.jsonl) · [2](runs/roompilot.0001.jsonl) | 120 | 47 | 0 | 7 |
| [roomroute](configs/roomroute.json) | [1](runs/roomroute.0000.jsonl) · [2](runs/roomroute.0001.jsonl) | 120 | 56 | 0 | 0 |
| [stowroute](configs/stowroute.json) | [1](runs/stowroute.0000.jsonl) | 30 | 22 | 0 | 0 |
| [shortrooms](configs/shortrooms.json) | [1](runs/shortrooms.0000.jsonl) | 60 | 34 | 0 | 0 |
| [shortstow](configs/shortstow.json) | [1](runs/shortstow.0000.jsonl) | 30 | 22 | 0 | 0 |
| [routefilm](configs/routefilm.json) | [1](runs/routefilm.0000.jsonl) | 6 | 2 | 0 | 0 |
