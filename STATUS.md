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

- **Two separate agents reproduced it.** One reran 60 random jobs of 300: 240 of 240 runs equal, and 68 of 68 on plain Python. The other
  recounted every number and judged raw motion with its own code: it agreed on 100 of 100 runs called delivered and on 95 of
  100 called failed. Of the other 5, it gave 3 to the scorer and called 2 wrongly failed.
- **Read it with care.** The set is open, so gains tuned on it look better than they are. The errors always put the hand too low, never
  too high. With 15 tasks the real spread is wider than 150 requests suggest: known, first build, 29 to 66%.
- **Ceiling.** 6 of the 15 refused requests can't be done with this goal or hand. 7 more can: the planner searches too little.
- **No gain is claimed yet.**

## Packages

| Package | State | Checked by a separate agent |
|---|---|---|
| 1 Fast simulation | Merged, three rounds. 4 workers, about 20 familiar-room runs a minute | Compiled stepper 48 of 48 and planner 163 of 163 pairs equal |
| 2 Score | Merged, three rounds. A small fourth looks at very short contacts and at hands that are too high | "Ready to compare package 3" |
| 3 Last centimetres | Feel, look, retry, sprung tips and clear the way are built. Feel, look and both are queued against the baseline. One study found that the camera sees the overhead cabinet in 44 of 60 rooms but the estimate drops it; a software fix comes next. A second study, of the first-build failures, is running | Not yet |
| 4 Real arm | First round running: stock hinge jaw, mock arm, first-day list | Not yet |
| 5 Hand | CAD, coupons, print plates, model, grip bench. Bench at x0.7 friction, no arm or room: mug, spoon, cuff stand-in and two-handed plate 30 of 30 each, plate rim with one hand 0 of 30. **Print nothing yet** | Not ready: the gear can't be screwed on, rods can slide out, coupons miss the riskiest fits. Being fixed |
| 6 Body | Merged. With 10% reserve: `outboard155` $5,988, AhaRobot $5,595 (no commercial use), XLeRobot $3,558. Plans found with the exact room, of 150: 135, 134 and 3 (6 without arm brakes). The scored comparison is queued, no recommendation yet | Sums, licences, models and tipping checked |

- After the last merge 249 tests ran without a failure (2 skipped), and 60 of 60 regression runs kept their final state.
- Heat: 4 workers peak at 85 °C, 8 failed at 92 °C. GPU jobs run only when worth it: a full GPU load halves the CPU rate.
- Cross-machine check: 158 of 159 rows equal so far, 284 rows queued, bar 435 of 443.

## Until about 1 January 2027 (owner away from the robot)

1. Score package 3's steps one at a time against the baseline, each checked by a separate agent.
2. Finish and merge packages 4 to 6: arm predictions as ranges, print files, body comparison.
3. Progress clips, picked by fixed rules (film plan in `CLAUDE.md`). The film tool is merged and was checked three times. Clip 1 is
   made: `work/films/sim/1-grid-familiar.mp4` (10 of 15 delivered) and `1-grid-unfamiliar.mp4` (5 of 15), `known` as a first build.

## Blocked

Everything physical in packages 4 and 5, until the owner is back: mounting, calibration, real trials, printed coupons.

## For the owner

- **Now:** keep the laptop plugged in with the lid open. It suspends otherwise.
- **Two choices, not urgent:** the 10 N limit for a deliberate fingertip touch (package 2's pick; tables can be recomputed),
  and when a claim may open the final set of 1,500 requests.
- **On return:** fix the arm's base to the table, flat with nothing under it, then follow package 4's first-day list. Clamp
  only the rear part of each side wing, 24 to 47 mm behind the pan axis: the turning link passes 2.1 mm above the
  base plate. Leave 650 mm clear in front and to both sides. Nothing needs to be printed for that.
- **Film every real trial** in one take, failures too. Steps are in `CLAUDE.md` and will be in the first-day list.
- **Stock jaw, computed from CAD:** 30 and 40 mm blocks fit with at least 10 mm to spare per side at a 10 mm error. A spoon must be
  felt for: the hand may be only 1.0 mm too low or 1.6 mm too high. One hand probably can't hold a 0.38 kg plate level.

Uncommitted owner files, left alone: 27 that exist only in `robotics/humanoid` (names: `git show 89bff45:STATUS.md`).
