# G2b–f · Deployment and floor access

Retain the outboard robot with a lowered counterweight return as a development candidate. It can get a hand down to the floor. Changing columns alone did little for varied rooms. The next investment is clearance-aware approach planning and actual contact from the same stow.

![Original and revised column results and floor clearance](figures/deployment.svg)

## Deploying from one empty-handed pose

All tests include wheel travel. M uses known state. E adds encoder, timing and communication errors to the same scene and commands. In the nominal room the first stowed approach passed 7/15 in each mode. Rotating the horizontal wrist outside its post recovered the drawer, cupboard, shelf and carton handoff on each robot. Both then passed 11/15 per mode. Bowl and plate rim grasps, spoon pickup and the loaded sponge stroke still failed. See the [first integrated demonstration](home.md).

## What changes with the room?

One development seed per task and stratum, all M. A pair shares the exact generated scene, including parked obstacles and clutter. The columns differ in shoulder spacing, carriage limit and modeled frame mass. Both versions still have the original counterweight here. A 0 is a failed request, including infeasible reference paths. These 60 pairs expose failure mechanisms and provide no independent reliability estimate.

| Task | Familiar | Item | Room | Both |
|---|---:|---:|---:|---:|
| Cup | 1 / 1 | 1 / 1 | 0 / 0 | 1 / 1 |
| Mug | 1 / 1 | 1 / 1 | 1 / 1 | 1 / 1 |
| Bowl | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 |
| Plate | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 |
| Spoon | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 |
| Small block | 1 / 1 | 1 / 1 | 0 / 0 | 0 / 0 |
| Sponge | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 |
| Drawer | 1 / 0 | 1 / 1 | 1 / 1 | 1 / 1 |
| Cupboard | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 |
| Shelf jar | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 |
| Carton handoff | 1 / 1 | 0 / 0 | 0 / 0 | 0 / 0 |
| Two-hand bin | 1 / 1 | 1 / 1 | 0 / 0 | 0 / 0 |
| Basin extraction | 1 / 1 | 1 / 1 | 1 / 1 | 1 / 1 |
| Rack extraction | 1 / 1 | 1 / 1 | 0 / 0 | 0 / 0 |
| Palm brush | 1 / 1 | 1 / 1 | 0 / 0 | 0 / 0 |
| **Completed of 15** | 9 / 8 | 8 / 8 | 3 / 3 | 4 / 4 |

Each cell gives original / outboard. The totals were 24/60 and 23/60. Only one pair changed outcome. The outboard upper arm hit the drawer front during withdrawal. Both machines had 12 infeasible starts each. The other 96 attempts passed 47 times. The original arm or wrist hit a side return on four cases, a shelf overhead on three and a neighboring canister on three. The first unexpected contact can precede the 20 ms collision gate. The [attempt table](deployment.csv) keeps both.

## Why reaching the floor needed a second change

Use the same empty robot, one nominal and six varied floor requests per mode. The near edge is a known coordinate. The active fingers approach the top of a sock-sized volume, pause and raise 68 mm. **No cloth is present in this access test.** The original lift misses the nominal carriage height by 42 mm. All 14 original paths are infeasible.

The extended columns admit all 14 paths but the return slide hits its stop. The worst hover error was 32.59 mm. A 1,630 mm sum with a 1,410 mm ceiling limits the lift to 220 mm, even with 170 mm in the joint specification. Move the cable attachment 190 mm and lower the return range to 130–1,280 mm. The old and new limits use identical motor laws.

**Distance correction.** G2d reported spurious zero carriage gaps for two parallel boxes. The exact aligned box distance gives 15 mm to the deck and 13 mm to the tie at the low stop. G2e reproduces all 14 original outboard end state hashes. Keep those earlier flags for provenance. The counterweight stop and missed height are real model constraints independent of that query.

| Outboard floor comparison | M of 7 | E of 7 | Worst hover error | Smallest width bound |
|---|---:|---:|---:|---:|
| Original return | 0 | 0 | 32.59 mm | — |
| Lower return | 6 | 5 | 2.37 mm | — |
| Add tire width check | 5 | 5 | 2.37 mm | -3.65 mm |
| Select arm and stop | 7 | 5 | 2.95 mm | 7.76 mm |

Arm and stop selection recovered 3 attempts and lost 1. It used B 2 times and changed the stop 12 times. The 2 mm approach gate includes execution errors. The 5 mm guard includes an assumed 54 mm tire width and the modeled hub. A negative value rejects a path on the clearance bound. It does not measure rubber deformation. The rolling contact remains spherical. See [dimensions, costs and limits](../hardware/access.md) and [individual traces and flags](floordescent.csv).

## Replay

`python -m robot.run replay floorwheel-0007-fc8d380d` repeats the first selected approach. `python -m robot.run replay floorwheel-0015-c7da79d5` repeats the E tire conflict. Run `python -m scripts.deploy_report` after the six archived batches. The source table's numerical column counts shared solver-integrity flags. Inspect deep-contact events separately.

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [neutralpose](configs/neutralpose.json) | [1](runs/neutralpose.0000.jsonl) · [2](runs/neutralpose.0001.jsonl) | 30 | 14 | 0 | 0 |
| [openswing](configs/openswing.json) | [1](runs/openswing.0000.jsonl) | 60 | 44 | 0 | 6 |
| [roompilot](configs/roompilot.json) | [1](runs/roompilot.0000.jsonl) · [2](runs/roompilot.0001.jsonl) | 120 | 47 | 0 | 7 |
| [flooraccess](configs/flooraccess.json) | [1](runs/flooraccess.0000.jsonl) | 28 | 0 | 0 | 0 |
| [floorreturn](configs/floorreturn.json) | [1](runs/floorreturn.0000.jsonl) | 28 | 11 | 0 | 0 |
| [floorwheel](configs/floorwheel.json) | [1](runs/floorwheel.0000.jsonl) | 28 | 22 | 0 | 0 |
