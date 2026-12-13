# G1 · one machine in a kitchen

**11 of 15** nominal rigid actions pass with encoder control. 11 pass both exact-state step sizes. The same four tasks fail in both modes. All starts are development scenes. These figures count distinct tasks. They cannot predict reliability in a new home.

![Stages and endpoint error](figures/home.svg)

The common Twin carries two 365 mm links per side, independent lifts, geared wrists, 155 mm hand reach and a 64 mm distal strip with a 104 mm heel. The base rolls in under its own drive. The second arm, cases, transmissions and slide compliance remain in the model even during one-arm work. No fixtures, welds to objects, externally positioned hands, interventions or scene resets. The initial poses and dimensions are known and the obstacles are static. The cabinet has a handle, and the tools start upright or flat as shown. No autonomous search or wet operation is implied.

M uses privileged state. E follows the same target frames using quantized encoders, odometry scale error, packet loss, delay and modeled gravity compensation. The matched 4 kHz models have identical hashes. Repeating the same reference at 8 kHz checks numerical sensitivity. The three runs for a task are correlated. Their counts must stay separate.

## Rigid actions

| Task | M 4 kHz | M 8 kHz | E 4 kHz | E drift mm | E terminal mm | E minimum support mm | E first contact issue |
|---|---|---|---|---:|---:|---:|---|
| Cup | pass | pass | pass | 0.07 | 1.54 | 77.54 | — |
| Mug | pass | pass | pass | 0.08 | 1.52 | 82.97 | — |
| Bowl | fail | fail | fail | 240.29 | 203.46 | 81.21 | bguide / acarrier |
| Plate | fail | fail | fail | 121.98 | 63.33 | 84.18 | arpad / alpad |
| Spoon | fail | fail | fail | 172.39 | 151.78 | 86.68 | arpad / alpad |
| Small block | pass | pass | pass | 0.09 | 1.22 | 83.39 | — |
| Sponge | fail | fail | fail | 1.77 | 0.76 | 73.20 | load |
| Drawer | pass | pass | pass | 0.15 | 2.62 | 85.59 | — |
| Cupboard | pass | pass | pass | 0.27 | 1.27 | 85.08 | — |
| Shelf jar | pass | pass | pass | 0.17 | 0.86 | 85.49 | — |
| Carton handoff | pass | pass | pass | 0.19 | 1.28 | 89.07 | — |
| Two-hand bin | pass | pass | pass | 0.07 | 1.27 | 81.30 | — |
| Basin extraction | pass | pass | pass | 0.33 | 1.46 | 80.00 | — |
| Rack extraction | pass | pass | pass | 0.33 | 1.52 | 84.46 | — |
| Palm brush | pass | pass | pass | 0.13 | 1.39 | 85.87 | — |

Drift is movement of the hand center in the object frame throughout the commanded carry. After drop it measures separation. Terminal error is the 3D distance from each target. Furniture is scored on retained travel. A pass also requires load and release criteria in the [frozen protocol](../paper/experiments.md). A flagged contact may occur after grip is lost. Gate times are detection times, not necessarily the initial cause.

### What changed

- First nominal reference series passed 8/14. Parking the idle arm closer to the mast and lowering the shelf grasp cleared the cabinet and upper shelf. The shelf passed on the same jar. The cupboard withdrawal uses 72 mm of chassis retreat to stay within geared yaw travel.
- A lower wrist housing struck the donor during carton exchange. A larger vertical separation alone still gave a collision on withdrawal. Keeping the empty hand high and moving it aside before receiver transfer passed both rates and E. The two-hand bin retained opposing contact during transfer.
- The retail-envelope palm brush traveled 214.0 mm under 2–18 N in E and returned within 1.4 mm. The rectangular sponge proxy covered 19.8 mm in range. The brush adds normal compliance and a taller handle. The comparison does not isolate one feature. See [implement dimensions and assumptions](../paper/experiments.md). These are force and movement tests. No dirt removal was measured.
- The two-hand bowl starts out clear in the revised trial but its guide and opposing carrier meet during closing. The spoon never lifts on either the stem or scoop. On the plate, holding the rim spacing through rotation removes the commanded squeeze but does not prevent loss and wheel unloading. Do not redesign just for the last numeric result. Test thin pickup and a complementary under-edge support on a passive jig before selecting a hand.
- All 15 rate pairs keep the same flags. The plate misses the drift-change tolerance (1.89 mm). The 11 passes differ by at most 0.017 mm at placement and 0.006 mm in drift. Yaw comparison uses magnitudes of heading errors. These are timestep checks on one solver and contact law.

## One continuous drawer, block and cup sequence

Arm A opens the drawer and retreats. Arm B reaches inside and brings the block to the worktop. A reorients the cup. The position of the loose block follows the actual pull. The controller anticipates 156 mm travel and receives no correction from the scorer. Initial scene hashes match across grasp heights. Joint positions, velocities, activation and time match exactly across each action boundary. The controller queues and contact state live in one process.

| Grasp height mm | Mode | kHz | Drawer mm | Block drift mm | Block end mm | Cup end mm | Wheel slip mm | Min support mm | Overall |
|---:|---|---:|---:|---:|---:|---:|---:|---:|---|
| 35 | M | 4 | 178.63 | 18.77 | 0.82 | 2.72 | 642.10 | 0.00 | fail |
| 35 | M | 8 | 178.63 | 18.76 | 0.78 | 2.72 | 642.08 | 0.00 | fail |
| 35 | E | 4 | 172.93 | 19.01 | 31.51 | 124.53 | 83.36 | 0.00 | fail |
| 35 | E | 8 | 172.94 | 19.00 | 31.64 | 121.78 | 83.13 | 0.00 | fail |
| 48 | M | 4 | 154.29 | 7.23 | 2.08 | 1.73 | 10.77 | 0.00 | fail |
| 48 | M | 8 | 154.29 | 7.22 | 2.11 | 1.72 | 10.74 | 0.00 | fail |
| 48 | E | 4 | 154.31 | 7.47 | 1.96 | 2.58 | 2.75 | 0.00 | fail |
| 48 | E | 8 | 154.29 | 7.46 | 1.97 | 2.60 | 2.65 | 0.00 | fail |
| 63 | M | 4 | 153.61 | 0.14 | 2.58 | 1.86 | 0.12 | 85.51 | pass |
| 63 | M | 8 | 153.61 | 0.14 | 2.58 | 1.86 | 0.08 | 88.88 | pass |
| 63 | E | 4 | 153.56 | 0.14 | 2.62 | 3.11 | 0.17 | 85.12 | pass |
| 63 | E | 8 | 153.56 | 0.14 | 2.60 | 3.12 | 0.10 | 82.85 | pass |

**4/4** at 63 mm in one room. At 35 and 48 mm the assembled guide strikes the 90 mm rail. The second change uses the actual underside at 33.6 mm above the grip center. It leaves 6.6 mm clearance at the commanded pose and 18 mm overlap on the block. The rail height and block position are unchanged. Check new rail heights, block poses and sizes before generalizing. The prescribed motion continues after contact to expose failure propagation. It is unsuitable for powered use.

## Reproduction

Use [initial conditions and event records](home.csv), [paired clocks](homeclock.csv) and [continuous stages](homechain.csv). Source IDs and exact replay commands are in the run shards. From the repository root with the pinned CPU environment active, run the following.

```sh
python -m robot.run replay traytip-0002-ebe9bd5d
python -m scripts.home_report
python -m unittest discover -s tests -p test_home.py
```

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [homepilot](configs/homepilot.json) | [1](runs/homepilot.0000.jsonl) | 14 | 8 | 0 | 0 |
| [homerevisit](configs/homerevisit.json) | [1](runs/homerevisit.0000.jsonl) | 8 | 1 | 0 | 0 |
| [homeclock](configs/homeclock.json) | [1](runs/homeclock.0000.jsonl) · [2](runs/homeclock.0001.jsonl) | 30 | 20 | 0 | 0 |
| [homeexec](configs/homeexec.json) | [1](runs/homeexec.0000.jsonl) | 17 | 13 | 0 | 0 |
| [kitchen](configs/kitchen.json) | [1](runs/kitchen.0000.jsonl) | 4 | 0 | 0 | 0 |
| [trayclear](configs/trayclear.json) | [1](runs/trayclear.0000.jsonl) | 4 | 0 | 0 | 0 |
| [traytip](configs/traytip.json) | [1](runs/traytip.0000.jsonl) | 4 | 4 | 0 | 0 |

The numerical flag column uses the generic cloth-report filter. Use the paired clocks table for the complete rigid convergence check.
