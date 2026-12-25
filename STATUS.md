# Status · integration

One page, rewritten after each merge. Plan: the owner's brief of 22 December 2026. Older versions: `git log STATUS.md`.
**Everything here is simulated. No result comes from a real arm.** All five owner decisions are checked.

## Score

150 development requests: 15 tasks, 75 in familiar and 75 in unfamiliar rooms. Body `outboard155`. `known` plans with the exact room, `camera` with one
depth frame. **Delivered with touch** of 150 (familiar + unfamiliar):

| Controller | No errors | Tuned | Mid | First build | Strict, first build |
|---|---|---|---|---|---|
| known, baseline | 135 (75 + 60) | 124 (69 + 55) | 100 (58 + 42) | 70 (43 + 27) | 59 |
| known, package 3 | 141 (75 + 66) | 141 (75 + 66) | 135 (73 + 62) | **124 (71 + 53)** | 77 |
| camera, baseline | 93 (69 + 24) | 87 (64 + 23) | 75 (55 + 20) | 57 (40 + 17) | 41 |
| camera, package 3 | 124 (72 + 52) | 121 (70 + 51) | 117 (68 + 49) | **105 (65 + 40)** | 66 |

- **First verified gain, in simulation only** (`p3d-steps`, `304a000`, against `base03`). As a first build, known gains 36 points (95% interval 28 to 44;
  16 to 57 when whole tasks are drawn again) and camera 32 (24 to 40; 18 to 46). A separate agent reran 900 runs: all equal. The gain came back with
  newly drawn errors on 45 requests (known 24 to 38, camera 19 to 30) and on 30 other public requests (15 to 25, 13 to 22).
- **What it needs.** A load cell in each hand, which is in the parts list. Read from motor loads instead, 8 of 8 runs that felt for the table failed.
- **What the score leaves out.** Some dishes are pressed on the table with up to 48 N. If a press above 10 N counted as a failure on both sides, known
  would be 112 against 70 and camera 96 against 54. Without errors, known gains only 6 of 150.
- **Correction.** An earlier version of this page called 81 requests untouched. They weren't: a prototype had run on all 150. The next claim gets a fresh set.
- **Brief's targets, on this set only:** known meets both (mid 90%, first build 83%). Camera misses both (78%, 70%). The final set is unopened.
- **Hard hits count, however short:** any forbidden contact above 10 N fails the headline. Strict is unchanged.

## Packages

| Package | State | Checked by a separate agent |
|---|---|---|
| 1 Fast simulation | Merged, three rounds. 4 workers, about 20 familiar-room runs a minute | Compiled stepper 48 of 48, planner 163 of 163 pairs equal |
| 2 Score | Merged, eight rounds. New: an object pushed or dragged to its goal after the hand let go, or a brush pressed above 30 N at any time, no longer counts as delivered with touch. Delivered and strict are as before. The baseline and the gain above are being rerun with these rules (`base04`, `steps04`); what can still win without a clean delivery is listed in `score/verdict.py` | "Ready to merge": all 2,700 stored runs keep their verdict, no honest run of 452 lost the headline |
| 3 Last centimetres | Merged, three rounds, off by default. Verified gain above. New for the camera, a development result and no claim: the right height of the side counters, shelf boards and a second way to grip mugs. Of the 28 requests it changes, 8 to 18 are delivered as a first build; on 15 hardly used ones 6 to 9, too few to tell. It takes a counter as level where the picture doesn't show it: in 6 of 6 made-up runs with a hidden step or object the arm hit it and kept pressing. In work: a guard that stops the arm then, gentler set-down, sideways errors | Verified gain: holds, with the limits above. New part: "ready to merge", no hidden information found |
| 4 Real arm | Three rounds merged, **mock arm only**: 62 of 62 faults injected at real speed stop the arm; first-day setup passes 119 of 120 arms with horns far off (was 5 of 40); 14 of 14 bad runs were forecast. Still open: at the fastest loop speed most healthy tries (48 of 60) are stopped for nothing, and each stop drops the arm. The cause is found, round 4 fixes it. **The arm must not be plugged in or powered yet** | "Ready to merge", not ready for power |
| 5 Hand | Merged: CAD of both sizes, 8 print plates with pictures, printing order, grip bench, toe model. **The coupon plates may be printed when the owner is back; no whole hand yet**: that waits for the coupons and two queued tests. A pair costs about $221 with tax and duty, plus a $5 servo board. By calculation the wrist screw joint breaks in a 50 mm fall | Two agents followed the printing page as the owner would: coupons may be printed |
| 6 Body | Merged. With 10% reserve: `outboard155` $5,988, AhaRobot $5,595 (no commercial use), XLeRobot $3,558. Plans of 150: 135, 134, 3. Scored comparison queued, no recommendation yet | Sums, licences, models, tipping |

- After the merge of package 3's part, 459 tests of the parts it touches ran, all OK (2 skipped); the 185 for the arm and the queue last ran after the scorer merge, all OK. Both times 60 of 60 regression runs kept their final state.
- Heat: 4 workers peak at 85 °C, 8 failed at 92 °C. A full GPU load halves the CPU rate.
- Cross-machine check: 158 of 159 rows equal so far, 284 queued, bar 435 of 443.
- Clips in `work/films/sim/`: the mock arm with block, spoon and a stop on overheating; the baseline as a first build, familiar (10 of 15 delivered) and unfamiliar rooms (5 of 15), and an arm hitting the
  overhead cabinet it hadn't seen. `python -m film check` lists which finished clips are still true.

## Until about 1 January 2027 (owner away from the robot)

1. Score package 3's steps one at a time against the baseline, each checked by a separate agent.
2. Finish round 4 of package 4 (running: no needless stops, hold the pose instead of dropping it when only a reading is in doubt), and the body comparison of package 6.
3. More progress clips as steps are verified.

## Blocked until the owner is back

Everything physical in packages 4 and 5: mounting, calibration, real trials, printed coupons.

## For the owner

- **Now:** keep the laptop plugged in with the lid open. It suspends otherwise.
- **Two choices, not urgent:** the 10 N limit for touches and hits, and when a claim may open the final set of 1,500 requests.
- **Please keep the arm unplugged and unpowered** until this page says that package 4's **fourth** round is checked and merged. The third round is merged, but that is no leave.
- **On return:** fix the arm's base to the table, flat with nothing under it. Clamp only the rear part of each side wing, 24 to 47 mm behind
  the pan axis: the turning link passes 2.1 mm above the base plate. Leave 650 mm clear in front and to both sides. Then follow package 4's
  first-day list and film every real trial in one take, failures too.
- **To print, on any evening after that:** the test pieces only, by `work/print/hand/PRINTING_ORDER.txt`. The arm doesn't need them.
- **Stock jaw, computed from CAD:** 30 and 40 mm blocks fit with at least 10 mm to spare per side at a 10 mm error. A spoon must be felt
  for: the hand may be only 1.0 mm too low or 1.6 mm too high. One hand probably can't hold a 0.38 kg plate level.

Uncommitted owner files, left alone: 27 that exist only in `robotics/humanoid` (names: `git show 89bff45:STATUS.md`).
