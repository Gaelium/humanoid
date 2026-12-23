# Status · integration

One page, rewritten after each merge. Plan: the owner's brief of 22 December 2026. Older versions: `git log STATUS.md`.
**Everything here is simulated. No result comes from a real arm.** All five owner decisions are checked.

## Score

The official baseline, batch `base02` at `a042613`, has finished: 150 development requests, controllers with the exact
room (`known`) and with one camera frame (`camera`), four error conditions, 1,200 runs, no job failed. Separate agents
are reproducing it now. The rerun half matched in 240 of 240 runs; a separate judge of
the raw motion is still at work. **Until both are done, its numbers are not official and no gain is claimed.** A first try (`base01`) was stopped at a quarter, because the
arm's first joint reading gave away the hidden zero error.

## Packages

| Package | State | Checked by a separate agent |
|---|---|---|
| 1 Fast simulation | Three rounds merged. Queue of 4 workers, about 20 familiar-room runs a minute | Compiled stepper: 48 of 48 pairs bit-identical, 1.48 times the pairs per minute. Compiled planner: 163 of 163 same programs or refusals, about 5 times less planning time in total, none for bowl, plate and bin |
| 2 Score | Three rounds merged. Planner and controller run in a closed process | Three separate checks; "ready to compare package 3". 180 of 180 baseline runs equal on the new scorer. Small gaps left that can't show our controllers the hidden errors |
| 3 Last centimetres | Feel, sprung tips, look, retry and clear the way are built. Feel, look and both are queued against the baseline. Two studies run: the overhead cabinet the camera misses, and the first-build failures | Not yet |
| 4 Real arm | First round running: stock hinge jaw, mock arm, first-day list | Not yet |
| 5 Hand | First round done: CAD, coupons, print plates, model, grip bench. Bench at x0.7 friction, no arm or room: mug, spoon, cuff stand-in and two-handed plate 30 of 30 each, plate rim with one hand 0 of 30. Palm bracket missing | Print files and model being checked |
| 6 Body | First round done: four bodies, costs, licence terms. Second round measures AhaRobot's real dimensions and judges tipping on each body's own footprint | After round two |

- After the last merge 136 of 136 tests passed, and 60 of 60 regression runs kept their final state.
- Heat: 4 workers peak at 85 °C, 8 failed at 92 °C. A full GPU load halves the CPU rate, so GPU jobs run only when worth it.
- Scores stay on CPU MuJoCo 3.3.7. The GPU path matched 20 of 20 chosen verdicts and 19 of 20 end states, too few to
  show the 98% bar, and is about 15 times slower than one core for single runs.
- Cross-machine check: 158 of 159 rows equal so far, 284 rows queued, bar 435 of 443.

## Until about 1 January 2027 (owner away from the robot)

1. Finish the baseline and have it reproduced.
2. Score package 3's steps one at a time against it, each checked by a separate agent.
3. Finish and merge packages 4 to 6: arm predictions as ranges, print files, body comparison.
4. Progress clips of simulated runs, picked by fixed rules and labelled as simulated (film plan in `CLAUDE.md`). None made yet.

## Blocked

Everything physical in packages 4 and 5, until the owner is back: mounting, calibration, real trials, printed coupons.

## For the owner

- **Now:** keep the laptop plugged in with the lid open. It suspends otherwise, and no work is done meanwhile.
- **Two choices, not urgent:** the 10 N limit for a deliberate fingertip touch (package 2's pick; tables can be recomputed),
  and when a claim may open the final set of 1,500 requests.
- **On return:** fix the arm's base to the table, flat with nothing under it, then follow package 4's first-day list. Clamp
  only the rear part of each side wing, 24 to 47 mm behind the pan axis: the turning link passes 2.1 mm above the
  base plate. Leave 650 mm clear in front and to both sides. Nothing needs to be printed for that.
- **Film every real trial** in one take, failures too: phone on a fixed stand, whole arm in view, the trial's id on a card. Steps are
  in `CLAUDE.md` and will be in the first-day list.

## Stock jaw, computed from CAD, not measured

30 and 40 mm blocks fit with at least 10 mm to spare per side at a 10 mm error. A spoon handle fits sideways, but the hand may
be only 1.0 mm too low or 1.6 mm too high, so it must feel for the table. A plate rim fits, but one hand probably can't
hold the 0.38 kg scene plate level (about 2.2 N m needed, 1.77 available, estimates).

Uncommitted owner files, left alone: 27 that exist only in `robotics/humanoid` (names: `git show 89bff45:STATUS.md`).
