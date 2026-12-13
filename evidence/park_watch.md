# Reobserve from the stopped base

The first cup's wheel reactions fell below the G9 support-margin limit
before finger closure. G9b tests the same rigid robot with one more
view from the right post and a fixed 1 s hold after parking.
All nine approaches to the stop match the earlier retry policy,
including first image, initial plan, free object disturbance,
post-disturbance physics state and destination. A commanded offset
places the new range map in the nominal frame. The planner cannot
select another stop. No measured simulator pose enters the planner.
The updated path starts from the same at-rest arm and base command.
Command and hand readout delays are each 20 ms.

![Estimate, support margin and compute time](figures/park_watch.svg)

## Compare physical execution and available processing time

Known-scene E completed 9/9. A with the timed
1.75 s image completed 6/9. A with one grip-triggered
retry completed 7/9. A with the parked view completed
9/9 without a retry. Only 7/9 also fit the nominal post-drive
processing allowance on this loaded host. No delayed results were dropped.
During computation the simulator pauses. The measured processing times
are observations of this execution, not real-time guarantees. The two
disturbed spoon trials need more than one second. No hardware savings
or reliability outside the three objects can be inferred.

| Task | Pulse | Image, s | Initial → new XY, mm | Processing, s | Tip reserve, mm | Excess, N | Exit error, mm | Duration, s |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| block | early | 6.48 | 91.70 → 2.36 | 0.334 | 82.6 | 0.64 | 0.83 | 24.10 |
| block | late | 6.48 | 91.70 → 2.36 | 0.286 | 82.6 | 0.64 | 0.83 | 24.10 |
| block | still | 6.48 | 2.54 → 2.20 | 0.225 | 82.6 | 0.70 | 0.61 | 24.10 |
| spoon | early | 6.72 | 88.37 → 2.63 | 1.336 | 80.0 | 2.61 | 0.56 | 24.41 |
| spoon | late | 6.72 | 88.37 → 2.63 | 1.060 | 80.0 | 2.61 | 0.56 | 24.41 |
| spoon | still | 6.72 | 4.21 → 2.06 | 0.388 | 80.0 | 2.40 | 0.78 | 24.41 |
| cup | early | 6.48 | 86.72 → 2.61 | 0.359 | 82.2 | 1.36 | 1.27 | 24.00 |
| cup | late | 6.48 | 86.72 → 2.61 | 0.352 | 82.2 | 1.36 | 1.27 | 24.00 |
| cup | still | 6.48 | 2.98 → 2.67 | 0.213 | 82.2 | 1.28 | 1.12 | 24.00 |

The early cup support reserve changes from 0 to 82.2 mm,
with excess table load falling from 161.8 to 1.36 N. Keep the
parked observation as a development candidate. The aperture
warning remains useful for empty grasps. It cannot prevent a
descent onto a displaced rim. Neither test includes a disturbance
after parking. Object category, counter access and the observation
interval were supplied. Additional scenes and real sensing would
be necessary before relying on this procedure.

[All matches, plans and times](park_watch.csv) · [Earlier starts](recovery.md) ·
[Uncut 20 Hz simulations](parkview.json)

- `parkview-0000-c349bd42` matches `parkcup-0000-4acb6df0` for the cup in 480 frames.
- `parkview-0001-c829b92e` matches `parkrest-0003-5d939935` for the spoon in 489 frames.

```sh
source scripts/env.sh
python -m scripts.park_watch_report
python -m robot.run replay parkcup-0000-4acb6df0
```

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [bumpblock](configs/bumpblock.json) | [1](runs/bumpblock.0000.jsonl) | 5 | 4 | 0 | 0 |
| [bumpseek](configs/bumpseek.json) | [1](runs/bumpseek.0000.jsonl) | 40 | 30 | 0 | 0 |
| [parkcup](configs/parkcup.json) | [1](runs/parkcup.0000.jsonl) | 1 | 1 | 0 | 1 |
| [parkrest](configs/parkrest.json) | [1](runs/parkrest.0000.jsonl) | 8 | 8 | 0 | 0 |
| [parkview](configs/parkview.json) | [1](runs/parkview.0000.jsonl) | 2 | 2 | 0 | 0 |
