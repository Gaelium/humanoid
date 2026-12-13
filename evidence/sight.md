# G8 · One onboard observation to complete manipulation

**54/75 requests complete from a depth frame, 63/75 with known geometry and the same delayed feedback.** The known-scene mechanical reference gives 63/75. All are synthetic development starts. M, E and A share the same physical states, masses, cabinet geometry, initial state hashes and camera. A can refuse a command based on the fitted world. No scene reset within an action, human intervention, regrasp or online correction of the estimated object pose.

![Pose and contact stages](figures/sight.svg)

## One calibrated range frame

Reproduced all 75 image digests of the [right mount](onboard.md). Each estimate uses one noisy depth map, the requested category, the nominal calibration, a work region and shape priors. No pixel masks, physics pose or room seed enter the fit or choose its motion. Unknown depth, clutter geometry and friction must be approximated. A known category, one salient target and synthetic opaque surfaces simplify the problem. A correct image fit alone earns no motion credit.

| Absolute error | Cases | Median | Worst | Criterion |
|---|---:|---:|---:|---:|
| Horizontal, mm | 75 | 2.16 | 4.21 | 10 |
| Support or opening center, mm | 75 | 0.24 | 4.81 | 5 |
| Width or bar diameter, mm | 75 | 0.60 | 4.48 | 5 |
| Height of free item, mm | 65 | 0.37 | 45.51 | 6 |
| Rectangular axis, ° | 25 | 0.34 | 3.67 | 6 |
| Mug yaw modulo 180°, ° | 5 | 3.87 | 8.02 | Reported |

**73/75 pose estimates pass.** Circular fits can leave handles ambiguous. Visible protrusions can set the mug axis. Otherwise the estimate is zero. Detecting which side a handle is on remains open. The shelf cases underestimate jar height despite accurate estimates of the support plane. See the [individual fits](poses.csv).

- Shelf jar · room · -45.51 mm jar height. Replay `python -m robot.run replay eyefit-0053-7ad0da27`.
- Shelf jar · both · -19.72 mm jar height. Replay `python -m robot.run replay eyefit-0054-80317a66`.

## Matched actions

Acceptance requires every ordinary motion gate, including retreat, plus the 10 N sampled excess support screen on bowl, plate and spoon. Reject negative predicted gaps before motion. Small positive gaps can disappear under load. The price of this design and the unverified host interface are in the [camera note](../hardware/view.md). See [all 225 attempts](sight.csv).

| Action | Fits | M | E | A ran | A passed | E only | A only | A warned |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Cup | 5 | 5 | 5 | 5 | 5 | 0 | 0 | 0 |
| Mug | 5 | 5 | 5 | 5 | 4 | 1 | 0 | 0 |
| Bowl | 5 | 4 | 4 | 4 | 3 | 1 | 0 | 0 |
| Plate | 5 | 4 | 4 | 4 | 3 | 1 | 0 | 1 |
| Spoon | 5 | 5 | 5 | 5 | 5 | 0 | 0 | 0 |
| Small block | 5 | 5 | 5 | 5 | 5 | 0 | 0 | 0 |
| Sponge | 5 | 0 | 0 | 5 | 0 | 0 | 0 | 0 |
| Drawer | 5 | 5 | 5 | 5 | 5 | 0 | 0 | 0 |
| Cupboard | 5 | 5 | 5 | 5 | 3 | 2 | 0 | 2 |
| Shelf jar | 3 | 3 | 3 | 3 | 3 | 0 | 0 | 0 |
| Carton handoff | 5 | 4 | 4 | 5 | 4 | 0 | 0 | 1 |
| Two-hand bin | 5 | 5 | 5 | 5 | 3 | 2 | 0 | 2 |
| Basin extraction | 5 | 5 | 5 | 5 | 5 | 0 | 0 | 0 |
| Rack extraction | 5 | 4 | 4 | 3 | 3 | 1 | 0 | 0 |
| Palm brush | 5 | 4 | 4 | 5 | 3 | 1 | 0 | 0 |
| Total | 73 | 63 | 63 | 69 | 54 | 9 | 0 | 6 |

| Starts | Scheduled | M | E | A | M only vs E | E only vs M | E only vs A | A only vs E |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Nominal | 15 | 14 | 14 | 14 | 0 | 0 | 0 | 0 |
| Varied | 60 | 49 | 49 | 40 | 0 | 0 | 9 | 0 |

On 73 fits within tolerance the robot completes 54 actions. On the remaining 2 it completes 0. An observed failure can combine pose error, a change of approach, low-level contact and limitations of the mechanism. E estimates the change when accurate geometry is supplied to the same control law. The exact E and M paths are identical on every paired start. A does not receive the exact E path.

## Every failed depth-guided request

| Action | Scene | Known E | Predicted clearance, mm | Reported flags | Record |
|---|---|---|---:|---|---|
| Sponge | nominal | miss | 4.00 | work | `sightmove-0156-570b1c6f` |
| Mug | both | pass | 4.00 | slip | `sightmove-0172-e66f4d28` |
| Bowl | room | pass | 4.00 | excess 13.6 N | `sightmove-0175-3eeee2aa` |
| Bowl | both | miss | -19.07 | predicted_overlap | `sightmove-0176-d2cd7cc2` |
| Plate | room | pass | 4.00 | collision tip traction park acquire pair slip lift reorient place wrist_voltage wrist_clamp wrist_equal wrist_split slider_speed spring_stop spring_force duty excess 41.8 N | `sightmove-0179-e4c73564` |
| Plate | both | miss | -20.25 | predicted_overlap | `sightmove-0180-f608b67f` |
| Sponge | same | miss | 4.00 | work | `sightmove-0189-9f713bf9` |
| Sponge | item | miss | 4.00 | work | `sightmove-0190-74e2a868` |
| Sponge | room | miss | 4.00 | work | `sightmove-0191-0ed4ed12` |
| Sponge | both | miss | 4.00 | work | `sightmove-0192-3a8eae6c` |
| Cupboard | room | pass | 4.00 | collision park acquire pair slip open release duty | `sightmove-0199-f4c2f693` |
| Cupboard | both | pass | 4.00 | collision park acquire pair slip open release duty | `sightmove-0200-75c985b1` |
| Shelf jar | room | miss | — | axis_lift reach speed | `sightmove-0203-108cdaf2` |
| Shelf jar | both | miss | — | axis_lift reach speed | `sightmove-0204-5b06b6f8` |
| Carton handoff | room | miss | 4.00 | pair slip place stable slider_speed | `sightmove-0207-dcc8820d` |
| Two-hand bin | room | pass | 4.00 | collision tip traction park acquire pair slip lift place release wrist_voltage wrist_current wrist_clamp wrist_equal wrist_split duty | `sightmove-0211-04f44ab5` |
| Two-hand bin | both | pass | 4.00 | collision tip traction park acquire pair slip lift place wrist_voltage wrist_clamp wrist_split duty | `sightmove-0212-562956f6` |
| Rack extraction | room | miss | — | axis_lift reach speed | `sightmove-0219-d22b66e0` |
| Rack extraction | both | pass | — | axis_lift reach speed | `sightmove-0220-4e77c9a9` |
| Palm brush | room | miss | 4.00 | place stable | `sightmove-0223-068ee9c8` |
| Palm brush | both | pass | 4.00 | collision work | `sightmove-0224-61c7d250` |

## Which changes could recover the nine lost actions?

Five wrist housings hit a side return despite good target estimates. Both cupboard requests used arm A, where E had switched to B. The bin and plate lost the high approach. All five plans assumed an open work area. Test whether the same depth frame can supply the missing wall geometry before changing the wrist.

The mug drifted 12.31 mm against an 8 mm limit with a 96.4 mm grip. The bowl completed placement but reached 13.57 N excess load. A finger presence signal cannot distinguish either problem. The other losses were a rack refusal and a palm brush carrier strike on the handle. The rigid sponge also misses every known-geometry wipe. Test [real pad compliance](../hardware/dry-pad.md) before judging that motion.

| Control | Frames lost / sent | Longest gap, ms | Passes at 4 mm screened gap |
|---|---:|---:|---:|
| E | 8,354 / 317,710 | 15.0 | 58/75 |
| A | 8,203 / 312,298 | 15.0 | 49/75 |

The command gap excludes the fixed delay. All five side strikes had 4 mm predicted clearance, the screen maximum. A larger threshold cannot protect against a missing obstacle.

## Did the fingers notice?

The command channel has delay and loss. The local observer samples the binary strips and opening directly, without transport delay. This deviates from the intended delayed observation. Use those local signals for a shadow warning at grip or carry. Score against actual target contact by the commanded pair on each required hand for at least 90% of the final 120 ms of grip and at least 90% of carry. A release warning means any sensed contact in the final 300 ms. These signals did not change the motion.

| Mode | Ran | Contact misses | Warned | Caught | False alarms | Missed | Release warning | False clear |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| E | 70 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| A | 69 | 6 | 6 | 6 | 0 | 0 | 0 | 0 |

A pair can retain an item that slides, hits clutter, carries too much load or misses its destination. Binary strips also lack object identity. The comparison above concerns target contact only. Inspect each warning, missed contact and false assurance separately.

During three of the six target contact failures, the plate and both bin cases, the strips indicated a continuous purchase. The zero opening flags all three. The five side impacts already happened before the contact check. Earlier monitoring and a controlled stop are still needed.

- `sightmove-0179-e4c73564` Plate · room · A. Grip 1.000 sensed and 0.000 actual. Carry 1.000 and 0.000. Opening 0.0 mm. Warning True. Released True sensed and True actual.
- `sightmove-0199-f4c2f693` Cupboard · room · A. Grip 0.000 sensed and 0.000 actual. Carry 0.988 and 0.000. Opening 3.1 mm. Warning True. Released True sensed and True actual.
- `sightmove-0200-75c985b1` Cupboard · both · A. Grip 0.000 sensed and 0.000 actual. Carry 0.946 and 0.000. Opening 7.9 mm. Warning True. Released True sensed and True actual.
- `sightmove-0207-dcc8820d` Carton handoff · room · A. Grip 1.000 sensed and 1.000 actual. Carry 0.869 and 0.869. Opening 51.2 mm. Warning True. Released True sensed and True actual.
- `sightmove-0211-04f44ab5` Two-hand bin · room · A. Grip 1.000 sensed and 0.000 actual. Carry 1.000 and 0.000. Opening 0.0 mm. Warning True. Released True sensed and True actual.
- `sightmove-0212-562956f6` Two-hand bin · both · A. Grip 1.000 sensed and 0.000 actual. Carry 1.000 and 0.000. Opening 0.0 mm. Warning True. Released True sensed and True actual.

## Evidence

The [continuous recordings](sightfilm.json) contain 10 complete attempts, 4,744 frames in total. Record the first eligible A examples and executable E counterparts in source order within each category. Select failures with measured target contact. A refusal has no footage. All program inputs, events and metrics are checked against the sources. The [paired edit](sight_cut.json) shows all ten time series and the starting depth frames. Peak drift in the cut is sampled at video rate. Use the 200 Hz records for decisions. Replay `python -m robot.run replay sightmove-0150-828693c9`. Rebuild these tables and figure using `python -m scripts.sight_report`. The source pass column below precedes any additional excess-load exclusions.

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [onboard](configs/onboard.json) | [1](runs/onboard.0000.jsonl) · [2](runs/onboard.0001.jsonl) · [3](runs/onboard.0002.jsonl) | 225 | 219 | 0 | 0 |
| [eyefit](configs/eyefit.json) | [1](runs/eyefit.0000.jsonl) | 75 | 73 | 0 | 0 |
| [sightmove](configs/sightmove.json) | [1](runs/sightmove.0000.jsonl) · [2](runs/sightmove.0001.jsonl) · [3](runs/sightmove.0002.jsonl) | 225 | 181 | 0 | 7 |
| [sightfilm](configs/sightfilm.json) | [1](runs/sightfilm.0000.jsonl) | 10 | 8 | 0 | 1 |
