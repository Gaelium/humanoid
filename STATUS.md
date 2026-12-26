# Status · integration

One page, rewritten after each merge. Plan: the owner's brief of 22 December 2026. Older versions: `git log STATUS.md`.
**Everything here is simulated or a mock arm. No result comes from a real arm.** All five owner decisions are checked.

## Score

150 development requests: 15 tasks, 75 in familiar and 75 in unfamiliar rooms. Body `outboard155`. `known` plans with the exact room, `camera` with one
depth frame. **Delivered with touch** of 150 (familiar + unfamiliar):

| Controller | No errors | Tuned | Mid | First build | Strict, first build |
|---|---|---|---|---|---|
| known, baseline | 135 (75 + 60) | 124 (69 + 55) | 100 (58 + 42) | 70 (43 + 27) | 59 |
| known, package 3 | 141 (75 + 66) | 141 (75 + 66) | 135 (73 + 62) | **124 (71 + 53)** | 77 |
| camera, baseline | 93 (69 + 24) | 87 (64 + 23) | 75 (55 + 20) | 57 (40 + 17) | 41 |
| camera, package 3 | 124 (72 + 52) | 121 (70 + 51) | 117 (68 + 49) | **105 (65 + 40)** | 66 |

- **First verified gain, in simulation only** (`p3d-steps`, `304a000`, against `base03`). As a first build, known gains 36 points (95% interval 28 to 44; 16 to 57 when
  whole tasks are drawn again) and camera 32 (24 to 40; 18 to 46). A separate agent reran 900 runs: all equal. Newly drawn errors gave the gain again.
- **What it needs.** A load cell in each hand. Read from motor loads instead, 8 of 8 runs that felt for the table failed.
- **What the score leaves out.** Some dishes are pressed on the table with up to 48 N. If a press above 10 N counted as a failure on both sides, known would be 97
  against 64 and camera 82 against 46 (corrected; earlier versions said 112 to 70 and 96 to 54).
- **Run again under the stricter rules** (`base04`, `steps04`): the same headline in every cell, 0 runs lost to the new rules, 1,500 of 1,500 package 3 runs with the same end.
- **Not verified yet:** package 3's next candidate (`p3h-r4`). Same 150 requests, partly used for tuning: known 137, camera 125 as a first build. On 40 requests nobody had used, a separate agent found 37, 34 and 20 (known) and 33, 29 and 16 (camera) for the candidate, the step above and the baseline. **The claim is running** (`once01-r4`, 900 jobs, 150 unseen requests); what is compared and in which order was committed before the set was opened (`2133793`).
- **Brief's targets, on this set only:** known meets both (mid 90%, first build 83%), camera misses both (78%, 70%). The final set is unopened.

## Packages

| Package | State | Checked by a separate agent |
|---|---|---|
| 1 Fast simulation | Merged, four rounds. 4 workers, a memory limit for every job | "Ready to merge": 40 of 40 verdicts equal, no row lost in 82 rehearsed jobs |
| 2 Score | Merged, eight rounds. Known limits are listed in `score/verdict.py` | 2,700 stored runs keep their verdict |
| 3 Last centimetres | Merged, four rounds, all off by default. One claim is running on 150 unseen requests (`once01`), against the baseline and against the step above | Verified gain above. Round 4: "ready to merge" |
| 4 Real arm | **Five rounds merged, mock arm only.** When a reading is in doubt the arm holds still and the screen says who may come near. New: Enter counts only once every joint has followed a small trembling. Forecast before calibration, 20 made-up arms: block 398 of 400, spoon 390 of 400. Running: do real servos follow so small a trembling, and better advice after a stop | "Ready to merge", plugging in and torque allowed by the printed page: 0 of 1,005 faults newly ask for a hand, 288 of 288 frozen encoders stopped |
| 5 Hand | Merged, with a new wrist joint. **All three coupon plates may be printed, by the page.** After that one slim hand for the bench, if every coupon is good and `coupon_wrist` held its 7 kg. No hand on a robot. The joint holds 15.8 N m by calculation, 1.8 times the 8.6 in the 106 metered runs that stayed on their wheels; a robot that tips over (up to 32.8) is not covered. The new hand still drops hand-overs because it closes slower than the program expects. A pair costs about $312 with tax and duty | "Ready to merge", coupons and bench hand allowed on these conditions |
| 6 Body | Decision table ready on its branch, merged once the claim is read. **Don't buy a body yet.** Known, older controller, first build, of 150, with prices including 10% reserve and the new hand: ours 72 ($5,638), ours with flat forearm 73 ($5,648), AhaRobot 71 ($5,244, no commercial use), XLeRobot 1 ($3,208, out: its arms are too short). AhaRobot falls under $5,000 only if a servo costs less than about $15; the one confirmed shop price is $20.63. Open: AhaRobot and the flat forearm with package 3's newer controller (300 jobs queued) | "Ready to merge": scores, prices and licences worked out again; the rerun through the queue is still waiting |

- After each of the last four merges (arm, films, hand, controller) the tests that belong to them pass and 60 of 60 regression runs kept their final state.
- Cross-machine check: 158 of the first 159 rows equal, 221 of 443 still queued, bar 435.
- Fifteen clips in `work/films/sim/`, checked by a separate agent; `python -m film check` lists which are still true.

## Next, until about 1 January 2027 (owner away from the robot)

1. Package 3: read the claim, then a separate agent checks it. Until then nothing that moves the robot or scores it is merged.
2. Package 4: the round on the trembling. Package 5: hand-overs with the new hand. Package 6: AhaRobot with the newer controller, then the final recommendation.
3. The last clip, a reel of 60 to 90 seconds.

## Blocked until the owner is back

Everything physical in packages 4 and 5: mounting, calibration, real trials, printed coupons.

## For the owner

- **Now:** keep the laptop plugged in with the lid open. It suspends otherwise.
- **The arm may be plugged in and powered, but only by the printed page,** from step 1 on and in its order. Print it on the day you start
  (`python -m arm.checklist` in this folder, then `.local/arm/owner/checklist.html`); older prints are out of date. Do step 4 every time before the USB cable goes in: pause the
  queue, close every agent, restart the laptop, and wait until `python -m arm.run alone` says that the cable may go in.
- **Step 8, the first motion,** is allowed once steps 1 to 7 are done and `arm.fit` has said that the touches are done. Hold the arm by the forearm from the moment you take
  it, fingers out of the joints and the jaw. Nobody else is within 650 mm, and nobody is ever behind the base. Go to the arm only when the screen asks for your hand;
  otherwise stay at YOUR PLACE, one hand at the power switch. If the last line says "Do not run it again", switch the power off, pull the USB cable and show an agent the
  sentence above that line, even if the arm looks fine. Step 10 needs the forecast from step 9.
- **If the arm lets go after 5 seconds** and says that a joint "did not follow the trembling" although nobody held it, don't start it again: show an agent the log.
  A YES from `python -m arm.run why` is not leave for another start either. After a stop, first feel with the power off that the named joint resists turning like its
  neighbours and that its horn screw is tight, then do the joint check of step 5 again.
- **Mounting:** the base flat on the table, nothing under it, its turning axis 80 mm from the table's rear edge. Clamp only the rear part of each side wing, 24 to 47 mm
  behind the axis. Keep 650 mm round the axis free on all sides, behind the base too, and 750 mm upwards.
- **Film every real trial** in one take, failures too. **To print, any evening after that:** the coupon plates only, by `work/print/hand/PRINTING_ORDER.txt`. Wear glasses for the wrist test.
- **After your restart in step 4 the queue is off.** The next agent session starts it again; you needn't do anything.
- **When you like:** a written price for about 30 servos (STS3215, 12 V) with shipping and duty. It decides whether AhaRobot can fall under your $5,000. Order nothing yet.
- **Two choices, not urgent:** the 10 N limit for touches and hits, and when a claim may open the final set of 1,500 requests.

Uncommitted owner files, left alone: 27 that exist only in `robotics/humanoid` (names: `git show 89bff45:STATUS.md`).
