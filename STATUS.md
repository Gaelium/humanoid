# Status · integration

One page, rewritten after each merge. Plan: the owner's brief of 22 December 2026. Older versions: `git log STATUS.md`.
**Everything here is simulated or a mock arm. No result comes from a real arm.** All five owner decisions are checked.

## Score

**150 requests that nobody had run before** (`once01`, opened once, on 26 December): 15 tasks, 75 in familiar and 75 in unfamiliar rooms. Body `outboard155`. `known` is told the exact
room, `camera` gets one depth frame. **Delivered with touch** of 150 (familiar + unfamiliar); the last three columns are as a first build too:

| Controller | No errors | Mid | **First build** | Hands too high | No press above 10 N | Any touch fails | Strict |
|---|---|---|---|---|---|---|---|
| known, original | 138 | 106 | 75 (44 + 31) | 97 | 66 | 78 | 62 |
| known, first steps (`p3d-steps`) | 140 | 132 | 123 (74 + 49) | 125 | 93 | 93 | 81 |
| known, newest (`p3h-r4`) | 140 | 135 | **128 (75 + 53)** | 128 | 111 | 82 | 72 |
| camera, original | 86 | 74 | 52 (40 + 12) | 64 | 45 | 52 | 45 |
| camera, first steps | 124 | 112 | 103 (66 + 37) | 107 | 82 | 77 | 69 |
| camera, newest | 130 | 118 | **110 (67 + 43)** | 112 | 104 | 74 | 66 |

- **Verified gain, in simulation only:** as a first build the newest controller beats the original one, camera by 39 points (95% interval 31 to 47; 23 to 55 when whole tasks are drawn again), known
  by 35 (27 to 44; 17 to 54). What is compared, and in which order, was committed before the set was opened. One separate agent recounted all 3,600 runs, another reran 209 of the 900 jobs: 836 of
  836 runs equal. Data: `score/results/once01-r4.*`.
- **No gain is claimed over the first steps:** 110 against 103 (p = .065) and 128 against 123. The newest presses less hard, but that was not part of the claim.
- **Limits.** It needs a load cell in each hand and may touch the table with a fingertip, up to 10 N. If any touch counts as a collision, known gains nothing (82 against 78) and is worse than the first
  steps (93). Without errors known gains nothing either. It is slower: about 24 s against 19 s, once 218 s. Its margins fit errors of the size used here, and all rooms come from one generator.
- **The camera assumes** that the top of a side counter is level where the picture doesn't show it, that side walls reach the back, and where the worktop ends and the draining board stands. At most 17 of its 110
  deliveries lean on that. A real kitchen that differs would be hit.
- **Brief's targets, on this set:** known meets both (mid 90%, first build 85%), camera misses both (79%, 73%). On the development set the newest had 137 and 125. The final set is unopened.

## Packages

| Package | State | Checked by a separate agent |
|---|---|---|
| 1 Fast simulation | Merged. 4 workers, a memory limit for every job | "Ready to merge": 40 of 40 verdicts equal |
| 2 Score | Merged. Known limits are listed in `score/verdict.py` | 2,700 stored runs keep their verdict |
| 3 Last centimetres | Merged, all off by default. Claim checked and verified. **Printed hand:** the program now waits as long as it needs to close, and four hand-overs it used to drop are delivered in 31 of 32 runs. On 30 unused requests, both controllers, without errors and as a first build, 113 of 120 runs with the common hand and 108 with the printed one: neither a difference nor equality is shown. Its closing speed is calculated, never measured. New option `cells` stops a hand whose load cell breaks: 0 of 148 runs then pressed above 10 N, without it 11. It doesn't catch a cell that drifts. **Second candidate** (`p3j-r6`, camera): five steps against the camera's failures. On the two development sets together, of 300: mid 252 to 275, first build 235 to 258, none lost. They were found on these sets, so this is no claim and no forecast. On 30 unused requests picked where the steps act, first build 15 to 20, none lost. It presses harder: delivered runs above 10 N went from 60 to 110 of 1,200, and no article can break in the simulation. For `known` the steps bring nothing. Next: a claim on 300 requests nobody has seen; what is compared, in which order, and what counts against us is committed | Claim: two separate agents, it holds, with the limits above. Printed hand: "ready to merge". Second candidate: "ready to merge", counted again, 15 requests rerun equal, no leak found |
| 4 Real arm | **Seven rounds merged, mock arm only.** The program refuses to start before all servo labels are read, and stops creeping or jumping encoders sooner. **Forecast before calibration, 400 tries each: block 355, plate 295, spoon 117.** The plate didn't get better: a round plate that turned about its own axis now counts as standing (183 by the old rule). A wooden spoon with a 15 mm handle, played without feeling for the table: 358. Known gaps: an encoder that shows only part of the way, a creeping wrist roll (up to half a turn), stiff arms are mostly stopped | "Ready to merge", plugging in and torque allowed by the page of this commit, on the conditions below. On 12 new arms block 234, plate 224, spoon 44 of 240 |
| 5 Hand | Merged. **The coupon plates may be printed**, by their page. The force sensor sits in the wrist behind the palm, so palm, fingers and coupons stayed as they were. That wrist is a calculated concept: nobody prints, buys or builds it. The whole wrist is now drawn and merged, not released. In the part that tilts it weighs 332 g where the simulated robot has 92 g. Sensor unit, yoke and roll drive could be tried on a bench once the shop has answered, pitch drive, yaw joint and cables are still concepts, because the yaw belt and its printed pulleys are over their limits in a crash. In simulation, counted by two agents, known, first build: with the drawn weight and size 53 of 60 delivered with touch, without them 55; both losses are its case against furniture, which the planner doesn't know yet. Running: a yaw drive that holds, and the robot as designed (printed hands, this wrist, a sensor with errors). No hand on a robot. A robot that tips over is not covered. A pair costs $304 in goods, with sensors | "Ready to merge" on these conditions; all 58 print files identical to those in `work/print/hand` |
| 6 Body | Merged: `python -m bodies.decision`. **Don't buy a body yet.** First build, known, older controller, of 150, prices with 10% reserve and the new hand: ours 72 ($5,638), flat forearm 73 ($5,648), AhaRobot 71 ($5,244, no commercial use), XLeRobot 1 ($3,208, arms too short). With the newer controller AhaRobot stays under $5,000 only below $14.83 a servo; the one confirmed price is $20.63. 300 jobs with that controller are queued | "Ready to merge": scores, prices and licences worked out again; the rerun is still queued |

- **Licence** (owner, 26 December): Apache 2.0 for the code, CERN-OHL-P-2.0 for the robot and hand designs, copyright Gaelium. `NOTICE` lists the parts of others. A separate agent: "ready to merge".
- After the last merge that changed code of the controller (second candidate, 28 December) the 19 test modules it touches pass and 60 of 60 regression runs kept their final state. The merge after it (film captions, queue, no home paths in public files) changes no controller: 10 of 10 modules pass, the same 60 of 60, and a separate agent got the arm page and the printing page byte for byte as before. The merge of the printed hand was on GitHub an hour before its tests ended, because an agent pushed it by accident.
- Cross-machine check: 158 of the first 159 rows equal, 221 of 443 still queued, bar 435.
- **Films:** 27 in `work/films/sim/`. A separate reader has cleared 26 for showing to others, with a caveat each; `try-beside` is only a test of the tool. Since the wrist was merged `python -m film check` calls 14 of them out of date for one number, the drawn weight of the wrist (433 g on the card, 332 g now). They are drawn again once, after the claim has been read and the new wrist is merged; from then on the card says "several times as heavy" and stays true from 276 to 919 g. Until then say it aloud. Best for outsiders:
  `7-reel` (89 s). The verified controller beside the original one: `9-before-after`. New hands: 3 of 4 runs delivered with touch, 2 of 4 before the hand's repair, which is no score. Mock arm: block, plate and spoon with
  the present program, on one hidden arm 20, 19 and 1 of 20 tries. The spoon program believes in a table it hasn't touched; that is known and has a way round it (thick handle, without feeling).

## Next, until about 1 January 2027 (owner away from the robot)

The second camera candidate on 300 unseen requests (plan committed and checked by a separate agent before they were drawn; both sets opened on 28 December, about 8.5 hours of runs in the queue, nobody reads a part of them); the wrist as a design that can be built (running); AhaRobot with the newer controller.

## Blocked until the owner is back

Everything physical in packages 4 and 5: mounting, calibration, real trials, printed coupons.

## For the owner

- **Now:** keep the laptop plugged in with the lid open. It suspends otherwise.
- **The arm may be plugged in and powered, but only by the printed page,** in its order. Print it on the day you start (`python -m arm.checklist` in this folder, then
  `.local/arm/owner/checklist.html`); older prints are out of date. Conditions beside the page:
  1. **Before the supply goes on for the first time, read the labels of all seven servos and of the supply.** Servos 1 to 3: 3095 and 12 V or C002. Servos 4 to 7: 3215 and 12 V, C018 or C047.
     Supply: 12 V DC, 4 A or more. If one says something else or can't be read, leave the supply off and show an agent a photo.
  2. Do step 4 every time before the USB cable goes in: pause the queue, close every agent, restart the laptop, wait until `python -m arm.run alone` says yes. The next agent
     session starts the queue again.
  3. Step 8, the first motion, only after steps 1 to 7 and the joint check. Everybody else stays 650 mm away, nobody is ever behind the base. Take the forearm from the right,
     fingers out of the joints and the jaw, let go as soon as the torque is on and step back at once. Press the second Enter only from YOUR PLACE, one hand at the power switch.
  4. If the hand goes on turning in place in step 8, press any key: the program may miss that fault. An arm with twice the usual friction will probably be stopped there and may drop backwards. That is no
     reason to try again.
  5. After "Do not run it again" switch the power off, pull the USB cable and show an agent the sentence above that line. If a start ends before the second Enter counts although
     nobody held the arm, don't start again: show an agent the log. A YES from `python -m arm.run why` is not leave for another start.
  6. After any stop by a rule, feel with the power off that the named joint resists turning like its neighbours and that its horn screw is tight, then do step 5 again. The same holds when you pressed
     the key because something looked wrong.
  7. Order: block, then the plate if the block landed within 15 points of its forecast, then the spoon.
- **Mounting:** base flat on the table, nothing under it, its turning axis 80 mm from the table's rear edge. Clamp only the rear part of each side wing, 24 to 47 mm behind the
  axis. Keep 650 mm round the axis free on all sides, and 750 mm upwards. For the tries with a plate 900 mm all round and up, your own place too.
- **Film every real trial** in one take, failures too. **To print:** the coupon plates only, by `work/print/hand/PRINTING_ORDER.txt`. No whole hand and nothing of the wrist. Wear glasses for the wrist test.
- **When you like:** a written price for about 30 servos (STS3215, 12 V) with shipping and duty. Order nothing yet.
- **Choices, not urgent:** the 10 N limit for touches and hits; when a claim may open the final set of 1,500 requests; whether `evidence/figures/pendulum.svg` stays public (it draws two
  seconds of somebody else's servo measurement, for which no licence was found); and whether you are the only author of `bimanual-fold` (its parts stay MIT until you say so).

Uncommitted owner files, left alone: 27 that exist only in `robotics/humanoid` (names: `git show 89bff45:STATUS.md`).
