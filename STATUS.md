# Status · integration

One page, rewritten after each merge. Plan: the owner's brief of 22 December 2026. Older versions: `git log STATUS.md`.
**Everything here is simulated. No result comes from a real arm.** All five owner decisions are checked.

## Score: the baseline (official since 23 December 2026)

`base03`: the 1,200 runs of `base02` (`a042613`), judged by the stricter rule of 23 December. 150 development requests: 15 tasks, 75 in
familiar and 75 in unfamiliar rooms. Body `outboard155`, all options off. `known` plans with the exact room, `camera` with one depth frame. **Delivered with touch**, familiar + unfamiliar:

| Controller | No errors | Tuned | Mid | First build | Strict, first build |
|---|---|---|---|---|---|
| known | 135/150 (75 + 60) | 124/150 (69 + 55) | 100/150 (58 + 42) | 70/150 (43 + 27) | 59/150 |
| camera | 93/150 (69 + 24) | 87/150 (64 + 23) | 75/150 (55 + 20) | 57/150 (40 + 17) | 41/150 |

- **No gain is claimed yet.** Two separate agents reproduced the baseline: 240 of 240 rerun runs were equal, and a judge with its own code agreed
  on 100 of 100 runs called delivered and 95 of 100 called failed.
- **Hard hits count, however short.** Any forbidden contact above 10 N fails the headline, also under 20 ms. That took 2 runs (621 N and
  261 N, arm on furniture): known, first build, was 72. Strict is unchanged. A separate agent reran 160 runs: all equal.
- **Read it with care.** The set is open, so gains tuned on it look better than they are. The errors here always put the hand too low; hands that
  are too high are queued. Known, first build, 95% interval: 39 to 55% by request, 26 to 67% when whole tasks are drawn again.
- **Ceiling.** 6 of the 15 refused requests can't be done with this goal or hand. 7 more can: the planner searches too little.

## Packages

| Package | State | Checked by a separate agent |
|---|---|---|
| 1 Fast simulation | Merged, three rounds. 4 workers, about 20 familiar-room runs a minute | Compiled stepper 48 of 48, planner 163 of 163 pairs equal |
| 2 Score | Merged, five rounds | "Ready to merge"; 160 of 160 rerun rows equal |
| 3 Last centimetres | Merged, two rounds, all off by default. **Claim run finished, not verified yet, so no gain.** All 150 requests, first build, against the baseline: known 124 (was 70), camera 105 (was 57). On the 81 requests nobody had tuned on: known 73 (was 41), camera 61 (was 34). Not in it: the wrist camera's look, because its simulated camera sees through the hand, and second attempts | No leak found in the code. Two agents now test the claim: a rerun, and a search for flattering runs |
| 4 Real arm | Merged, two rounds, **mock arm only**. All 54 injected faults stop the arm. Forecast on new places and new mock arms: block 392, spoon 400, plate 384 of 400 tries. Calibrating a hidden arm first, then 20 tries: 9 of 9 forecasts within 15 points; on 5 harder arms of the checker 3 of 5. **The arm must not be plugged in yet:** a third round closes the last points | "Ready to merge", with five points to fix before power. Counts recounted from the raw results |
| 5 Hand | Merged: CAD of both sizes, 8 print plates with pictures, printing order, grip bench, toe model. **The coupon plates may be printed when the owner is back; no whole hand yet**: that waits for the coupons and two queued tests. A pair costs about $221 with tax and duty, plus a $5 servo board. By calculation the wrist screw joint breaks in a 50 mm fall | Two agents followed the printing page as the owner would: coupons may be printed |
| 6 Body | Merged. With 10% reserve: `outboard155` $5,988, AhaRobot $5,595 (no commercial use), XLeRobot $3,558. Plans of 150: 135, 134, 3. Scored comparison queued, no recommendation yet | Sums, licences, models, tipping |

- After the last merge 475 tests ran without a failure (2 skipped), and 60 of 60 regression runs kept their final state.
- Heat: 4 workers peak at 85 °C, 8 failed at 92 °C. A full GPU load halves the CPU rate.
- Cross-machine check: 158 of 159 rows equal so far, 284 queued, bar 435 of 443.
- Clips in `work/films/sim/`: the baseline as a first build, familiar (10 of 15 delivered) and unfamiliar rooms (5 of 15), and an arm hitting the
  overhead cabinet it hadn't seen.

## Until about 1 January 2027 (owner away from the robot)

1. Score package 3's steps one at a time against the baseline, each checked by a separate agent.
2. Close package 4's last safety points, and finish the body comparison of package 6.
3. More progress clips as steps are verified.

## Blocked until the owner is back

Everything physical in packages 4 and 5: mounting, calibration, real trials, printed coupons.

## For the owner

- **Now:** keep the laptop plugged in with the lid open. It suspends otherwise.
- **Two choices, not urgent:** the 10 N limit for touches and hits, and when a claim may open the final set of 1,500 requests.
- **Please don't plug the arm into the laptop** until this page says that package 4's third round is merged.
- **On return:** fix the arm's base to the table, flat with nothing under it. Clamp only the rear part of each side wing, 24 to 47 mm behind
  the pan axis: the turning link passes 2.1 mm above the base plate. Leave 650 mm clear in front and to both sides. Then follow package 4's
  first-day list and film every real trial in one take, failures too.
- **To print, on any evening after that:** the test pieces only, by `work/print/hand/PRINTING_ORDER.txt`. The arm doesn't need them.
- **Stock jaw, computed from CAD:** 30 and 40 mm blocks fit with at least 10 mm to spare per side at a 10 mm error. A spoon must be felt
  for: the hand may be only 1.0 mm too low or 1.6 mm too high. One hand probably can't hold a 0.38 kg plate level.

Uncommitted owner files, left alone: 27 that exist only in `robotics/humanoid` (names: `git show 89bff45:STATUS.md`).
