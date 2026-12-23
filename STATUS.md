# Status · integration

One page, rewritten after each merge. Plan: the owner's brief of 22 December 2026. Older versions: `git log STATUS.md`.
**Everything here is simulated. No result comes from a real arm.** All five owner decisions are checked.

## Score: the baseline (official since 23 December 2026)

Batch `base02` at `a042613`, 150 development requests: 15 tasks, 75 in familiar and 75 in unfamiliar rooms. Body `outboard155`, all
options off. `known` plans with the exact room, `camera` with one depth frame. **Delivered with touch**, familiar + unfamiliar:

| Controller | No errors | Tuned | Mid | First build | Strict, first build |
|---|---|---|---|---|---|
| known | 135/150 (75 + 60) | 124/150 (69 + 55) | 100/150 (58 + 42) | 72/150 (43 + 29) | 59/150 |
| camera | 93/150 (69 + 24) | 87/150 (64 + 23) | 75/150 (55 + 20) | 57/150 (40 + 17) | 41/150 |

- **No gain is claimed yet.** Two separate agents reproduced the baseline: 240 of 240 rerun runs were equal, and a judge with its own code agreed
  on 100 of 100 runs called delivered and 95 of 100 called failed.
- **One rule gets stricter.** Hits under 20 ms were not counted. 2 of the 743 delivered runs have one (621 N and 261 N, arm on
  furniture). They will fail the headline: known, first build, goes from 72 to 70. Strict stays as it is.
- **Read it with care.** The set is open, so gains tuned on it look better than they are. The errors always put the hand too low. Known,
  first build, 95% interval: 40 to 56% by request, 27 to 69% when whole tasks are drawn again.
- **Ceiling.** 6 of the 15 refused requests can't be done with this goal or hand. 7 more can: the planner searches too little.

## Packages

| Package | State | Checked by a separate agent |
|---|---|---|
| 1 Fast simulation | Merged, three rounds. 4 workers, about 20 familiar-room runs a minute | Compiled stepper 48 of 48, planner 163 of 163 pairs equal |
| 2 Score | Merged, four rounds. A small fifth adds the rule on short hits | "Ready to merge"; 180 of 180 baseline rows equal |
| 3 Last centimetres | Built: feel, look, retry, sprung tips, clear the way, cabinet, wider planning. Feel and look are queued against the baseline | Not yet |
| 4 Real arm | First round running: stock hinge jaw, mock arm, first-day list | Not yet |
| 5 Hand | CAD, coupons, print plates, grip bench. **Print nothing yet**: the first check found parts that don't fit; being fixed | Not ready |
| 6 Body | Merged. With 10% reserve: `outboard155` $5,988, AhaRobot $5,595 (no commercial use), XLeRobot $3,558. Plans of 150: 135, 134, 3. Scored comparison queued, no recommendation yet | Sums, licences, models, tipping |

- After the last merge 279 tests ran without a failure (2 skipped), and 60 of 60 regression runs kept their final state.
- Heat: 4 workers peak at 85 °C, 8 failed at 92 °C. A full GPU load halves the CPU rate.
- Cross-machine check: 158 of 159 rows equal so far, 284 queued, bar 435 of 443.
- Clips in `work/films/sim/`: the baseline as a first build, familiar (10 of 15 delivered) and unfamiliar rooms (5 of 15).

## Until about 1 January 2027 (owner away from the robot)

1. Score package 3's steps one at a time against the baseline, each checked by a separate agent.
2. Finish and merge packages 4 to 6: arm predictions as ranges, print files, body comparison.
3. More progress clips as steps are verified.

## Blocked until the owner is back

Everything physical in packages 4 and 5: mounting, calibration, real trials, printed coupons.

## For the owner

- **Now:** keep the laptop plugged in with the lid open. It suspends otherwise.
- **Two choices, not urgent:** the 10 N limit for touches and hits, and when a claim may open the final set of 1,500 requests.
- **On return:** fix the arm's base to the table, flat with nothing under it. Clamp only the rear part of each side wing, 24 to 47 mm behind
  the pan axis: the turning link passes 2.1 mm above the base plate. Leave 650 mm clear in front and to both sides. Then follow package 4's
  first-day list and film every real trial in one take, failures too.
- **Stock jaw, computed from CAD:** 30 and 40 mm blocks fit with at least 10 mm to spare per side at a 10 mm error. A spoon must be felt
  for: the hand may be only 1.0 mm too low or 1.6 mm too high. One hand probably can't hold a 0.38 kg plate level.

Uncommitted owner files, left alone: 27 that exist only in `robotics/humanoid` (names: `git show 89bff45:STATUS.md`).
