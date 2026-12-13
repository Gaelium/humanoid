# G8d · Reaching around the room the camera sees

**60/75 complete actions with side planes, 54/75 without.** All five wrist strikes became passes. Another two gains came from the bowl and rack. One previously successful mug motion was refused. These are the same development scenes used to construct the side detector. Both trials use the same robot, camera, target estimates and feedback. No retries or intervention.

![Visible and missing sides](figures/sides.svg)

The controller uses a single range frame taken at rest. It identifies near vertical surfaces, inflates them and selects an existing arm, base stop and deployment path. It can decline a request before moving. The lower plots above use known geometry for scoring only. The rear partitions beyond the dashed near panel can be taller.

| Starts | N | Ran before | Pass before | Ran after | Pass after | Known E | First strike before | After | Grip alerts before | After |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| Nominal | 15 | 15 | 14 | 15 | 14 | 14 | 0 | 0 | 0 | 0 |
| Same | 15 | 15 | 14 | 15 | 14 | 14 | 0 | 0 | 0 | 0 |
| Item | 15 | 15 | 14 | 15 | 14 | 14 | 0 | 0 | 0 | 0 |
| Room | 15 | 13 | 6 | 10 | 9 | 10 | 3 | 0 | 4 | 1 |
| Both | 15 | 11 | 6 | 9 | 9 | 11 | 2 | 0 | 2 | 0 |
| Total | 75 | 69 | 54 | 64 | 60 | 63 | 5 | 0 | 6 | 1 |

Keep every refusal in the denominator. Each pass includes the original contact, retention, motion, release, withdrawal, stability and task gates including the 10 N excess load screen where applicable. A strike counts first recorded interference with a side panel. The 20 ms delay applies to motor commands. Grip and carry alerts use local values and remain passive. See [all 75 pairs](sides.csv).

## When to believe the plane

Found 28 of 30 near returns and 0 spurious faces. All 45 open scenes kept their original motion. Both misses concern the spoon, where clipping leaves only a small patch. Both motions passed despite the missing surface.

| Fitted surfaces | N | Raw front error, mm | Raw inner distance error, mm | Raw top error, mm | Largest uncovered inward extent, mm |
|---|---:|---:|---:|---:|---:|
| Top bounded | 18 | +1.15 to +113.12 | -1.17 to +1.17 | +0.16 to +0.73 | 0.00 |
| Top unknown | 10 | +1.50 to +90.02 | -0.89 to +1.16 | -277.65 to +0.18 | 0.00 |
| All detections | 28 | +1.15 to +113.12 | -1.17 to +1.17 | -277.65 to +0.73 | 0.00 |

Positive front error means detection starts too far from the robot. Positive inner error means a larger aisle. Positive top error means taller. The final column checks front, inner, rear and top bounds after inflation, from the inside of the workspace only. It excludes missed faces. Unknown tops are extended to 1.65 m. The full room, hidden surfaces, thickness, arbitrary oblique walls and objects outside the field of view are still unverified.

## Every changed command or decision

| Action | Scene | Before | After | Effect | Overlap veto or first contact | Source |
|---|---|---|---|---|---|---|
| Mug | room | Pass, A at +56 mm | Refused | Loss | aupper observed_side0 -10.01 mm | `sidescan-0021-6b72eaa2` |
| Mug | both | Miss, A at +56 mm | Refused | Unchanged | aupper observed_side0 -9.99 mm | `sidescan-0022-7dfe5fa3` |
| Bowl | room | Miss, A at +56 mm | Pass, A at +56 mm | Gain | — | `sidescan-0025-4ae08947` |
| Plate | room | Miss, A at +56 mm | Pass, A at +56 mm | Gain | ayawcase side_return | `sidescan-0029-c1b59e13` |
| Sponge | room | Miss, A at +0 mm | Refused | Unchanged | byawcase observed_side0 -0.54 mm | `sidescan-0041-9898672c` |
| Sponge | both | Miss, A at +0 mm | Refused | Unchanged | byawcase observed_side0 -0.54 mm | `sidescan-0042-318efbac` |
| Drawer | room | Pass, A at +0 mm | Pass, A at -167 mm | Unchanged | — | `sidescan-0045-efa4b69c` |
| Drawer | both | Pass, A at +0 mm | Pass, A at -167 mm | Unchanged | — | `sidescan-0046-104cd4cb` |
| Cupboard | room | Miss, A at +0 mm | Pass, B at +0 mm | Gain | ayawcase side_return | `sidescan-0049-d496cd94` |
| Cupboard | both | Miss, A at +0 mm | Pass, B at +0 mm | Gain | ayawcase side_return | `sidescan-0050-2fb6dd03` |
| Two-hand bin | room | Miss, A at +56 mm | Pass, A at +56 mm | Gain | byawcase side_return | `sidescan-0061-5715bc56` |
| Two-hand bin | both | Miss, A at +56 mm | Pass, A at +56 mm | Gain | byawcase side_return | `sidescan-0062-0c3be5ff` |
| Rack extraction | both | Refused | Pass, A at +0 mm | Gain | — | `sidescan-0070-055c40e8` |
| Palm brush | room | Miss, A at +0 mm | Refused | Unchanged | byawcase observed_side0 -0.54 mm | `sidescan-0073-a1dacbb2` |
| Palm brush | both | Miss, A at +0 mm | Refused | Unchanged | byawcase observed_side0 -0.54 mm | `sidescan-0074-38a4be05` |

Eight executing pairs changed paths. Cupboards switched hands, both drawers changed stop by 167 mm and the bowl's excess load changed from 13.57 to 8.59 N. A rack motion became available. Six motions became refusals, one on a previously successful start. A two-hand action lists the primary hand. In the known-geometry reference the two mug scenes and one brush request also pass.

Replay the mug refusal with `python -m robot.run replay sidescan-0021-6b72eaa2`. A second viewpoint can test whether the upper arm would really hit the side. The earlier loaded mug still slipped on one of the starts. Recovering a command does not guarantee grasp quality. Test these separately under changed layouts.

## Footage

[7 uncut originals](sidefilm.json) cover the first changed loss, the first side strike, a cupboard and the first changed bin. The mug veto has no physical motion to show. Inspect each pair before and after in `sidefilm` order using the recorded source IDs. Rebuild the figure and report with `python -m scripts.side_report`. The motion columns below include all modes in each source and precede any extra load exclusions.

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [sightmove](configs/sightmove.json) | [1](runs/sightmove.0000.jsonl) · [2](runs/sightmove.0001.jsonl) · [3](runs/sightmove.0002.jsonl) | 225 | 181 | 0 | 7 |
| [sidescan](configs/sidescan.json) | [1](runs/sidescan.0000.jsonl) | 75 | 60 | 0 | 4 |
| [sidefilm](configs/sidefilm.json) | [1](runs/sidefilm.0000.jsonl) | 7 | 4 | 0 | 0 |
