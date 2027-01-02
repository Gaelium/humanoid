# Status · integration

Rewritten after each merge. Plan: the owner's brief of 22 December 2026. Older versions: `git log STATUS.md`.
**Everything here is simulated or a mock arm. No result comes from a real arm.** All five owner decisions are checked.

## Score

**300 requests that nobody had run before** (`once02` and `once03`, opened once, on 28 December, and read together): 15 tasks, 150 in familiar and 150 in unfamiliar rooms, body `outboard155`, one depth frame
from the camera. **Delivered with touch** of 300 (familiar + unfamiliar); the last three columns are as a first build too:

| Controller | No errors | Mid | **First build** | Hands too high | No press above 10 N | Any touch fails | Strict |
|---|---|---|---|---|---|---|---|
| original (`base`) | 188 | 152 | 117 (85 + 32) | 154 | 100 | 119 | 95 |
| round 4 (`p3h-r4`) | 254 | 237 | 223 (141 + 82) | 232 | 207 | 144 | 125 |
| **round 6, the best so far** (`p3j-r6`) | 267 | 255 | **235 (145 + 90)** | 250 | 210 | 150 | 132 |
| round 4, told the exact room | not run | 265 | 251 (144 + 107) | not run | 224 | 156 | 130 |

- **Verified gain, in simulation only:** as a first build round 6 beats the original controller by 39 points (95% interval 33 to 45; 27 to 52 when whole tasks are drawn again) and round 4 by 4 points (2.3 to 6.9; 1.0 to
  7.8). At mid it beats round 4 by 6 points (3.8 to 9.3; 1.8 to 10.5). It lost no request that round 4 delivered in these two conditions. What is compared, and in which order, was committed before the sets were drawn. One separate agent recounted all
  4,200 runs with code of its own, another reran 274 of the 1,200 jobs: 976 of 976 runs equal. Data: `score/results/claim-r6.*`.
- **Targets of the brief:** first build 235 of 300, target 225 (75%): **reached**. Mid 255 of 300, target 270 (90%): **missed**.
- **It does not press less.** Deliveries without a press above 10 N went only from 207 to 210 against round 4 (p = .66), and delivered runs above 10 N from 64 to 93 of 1,200. About half of the gain over round 4 comes from
  squeezing harder, 22 N on round articles. No article can break in the simulation, so that is untested for a thin cup.
- **Limits.** It needs a load cell in each hand and may touch the table with a fingertip, up to 10 N. If any touch counts as a collision, the first build still gains (119 to 150), but without errors it is behind the original (188 to 173). The gain over
  round 4 doesn't show in one set alone (`once03`) or in familiar rooms alone. Delivered runs take 38 s on average, the original's 21 s. All rooms come from one generator. The robot in these tables has a simpler hand and a lighter wrist than the drawn ones; see package 5 for what the drawn ones cost.
- **The camera assumes** that the top of a side counter is level where the picture doesn't show it, and where the worktop ends and the draining board stands. A real kitchen that differs would be hit.
- **What still fails as a first build, 65 of 300:** 29 have no plan or miss the article in the picture (22 of them have no plan even with the exact room known, 10 are shelves), about 20 touch furniture, a neighbour or the article on the way in, 5 lose the grip. 60 of the 65 are in unfamiliar rooms.

**The earlier claim** was read on 150 other requests that nobody had run before (`once01`, opened on 26 December) and verified too. As a first build, original against round 4: camera 52 and 110 of 150, known (told the exact
room) 75 and 128. Known met both targets there, with 135 at mid. Its table: `git show 74363a2:STATUS.md`. All four sets are development sets now; the final set of 1,500 is unopened.

## Packages

| Package | State | Checked by a separate agent |
|---|---|---|
| 1 Fast simulation | Merged. 4 workers, a memory limit for every job. Cross-machine check **passed** on 30 December: 442 of 443 rows of `score/error_test_runs.csv` keep their verdict on this laptop, bar 435 | "Ready to merge": 40 of 40 verdicts equal |
| 2 Score | Merged. Known limits are listed in `score/verdict.py` | 2,700 stored runs keep their verdict |
| 3 Last centimetres | Merged, all off by default, both claims above verified. With the printed hand instead of the common one, on 30 unused requests, 108 against 113 of 120 runs: neither a difference nor equality is shown. Its closing speed is calculated, never measured. **Round 7 is merged, no gain is claimed:** of eight steps, each tried once on fresh requests, three stay (palm brush held higher, a firmer and yielding hand-over, more grips on a sponge), two acted too rarely to tell, one cost deliveries, and both attempts at pressing less missed their bar by one run (16 of 80 where 15 were allowed, 11 where 10 were). Five steps that needed them were not tried. It missed bars on the 600 development requests. **Round 8 is merged, no gain is claimed:** two of five steps stay, a look at its own hands before the grip (first build 50 to 54 of 56 fresh requests, 53 with a turned camera) and a gentler bin (presses above 10 N 16 to 5 of 80 runs). **On the 600 development requests it meets five of seven bars and misses two,** round 6 against round 8: first build 493 to 527, with a turned camera 493 to 507 (513 asked for, missed), mid 530 to 535 (538, missed), without errors 548 to 549; delivered runs above 10 N 203 to 90 of 2,400. On the robot as drawn, 60 development requests: first build 45 to 50, without errors 51 to 48. **Rounds 9 and 10**, better readings of that look: out. Round 10 in one trial on 54 fresh requests, round 8 against round 10: in tight furniture 225 to 234 of 270 runs delivered, elsewhere 215 to 215 of 216, but delivered runs above 10 N 8 to 14 of 486 where 4 more were allowed. Round 11 found nothing that holds | Both claims hold, with the limits above. Rounds 7 to 10 were read by separate agents: program, counts and lists right, and no hidden error was found to reach the controller; wording repaired |
| 4 Real arm | **Seven rounds merged, mock arm only.** The program refuses to start before all servo labels are read. **Forecast before calibration, 400 tries each: block 355, plate 295, spoon 117.** The plate counts a round plate that turned about its own axis as standing (183 by the old rule). A wooden spoon with a 15 mm handle, played without feeling for the table: 358. Known gaps: an encoder that shows only part of the way, a creeping wrist roll, stiff arms are mostly stopped | "Ready to merge", plugging in and torque allowed by the page of this commit, on the conditions below |
| 5 Hand | Merged, with the last drawing of the wrist. **The coupon plates may be printed**, by their page. The force sensor sits in the wrist behind the palm. That wrist is drawn and calculated, not released: nobody prints, buys or builds it. In the part that tilts it weighs 332 g where the simulated robot has 92 g. One of its strength rows is over the limit, the pressure on the clutch linings (1.64 of .83 MPa); a bench trial of about $45 has to settle that. **The robot as drawn** (printed hand, this wrist, a sensor with errors) delivers less than the simpler robot of the tables above, with the round 4 controller: 200 against 214 of 240 runs on 60 development requests, 41 against 47 of 60 on 30 requests nobody had used. No hand on a robot. A robot that tips over is not covered, see round 12 below. A pair costs $304 in goods, with sensors | "Ready to merge", nothing to fix: masses, strength rows and simulated shape worked out again; all 121 files in `work/print/hand` unchanged |
| 6 Body | Decided on paper: `python -m bodies.decision`, the rest with `--all`. **Our own body with two arms, `outboard155`. Buy nothing yet:** its wrist is not released. As a first build, exact room, controller of round 4, delivered of 150 development requests, prices with 10% reserve, for the robot as drawn: ours 137 ($6,953), flat forearm 133 ($6,963), AhaRobot 128 ($6,559, no commercial use). XLeRobot, older controller only: 1 ($3,680, arms too short). With the older controller the first three had 72, 73 and 71. AhaRobot is out by its price: to replace ours, a cheaper body has to be under $5,000 and within 5 points, and no price of the servo gets it there with two arms. Ours is over $5,000 too, but the limit is asked only of a replacement. By its count AhaRobot is out only just: it needed 130, a line fixed before the result, and in trial runs a firmer hold on dishes would have made it 131 against 137, a hint found afterwards on the same requests. Two thirds of our sum are guesses, it lies between $5,102 and $11,033. The counts flatter: a simpler robot, told the exact room, on requests on which it was tuned with our body | Scores, licences and prices worked out again. With the controller of round 4 and the exact room all 1,800 runs counted again, every verdict equal, and 50 of the 300 new jobs run again, 200 of 200 runs equal. A separate reader found counts, prices and recommendation right; the five passages it objected to were repaired after that |

- **Licence** (owner, 26 December): Apache 2.0 for the code, CERN-OHL-P-2.0 for the robot and hand designs, copyright Gaelium. `NOTICE` lists the parts of others.
- **Last merges that changed code:** the wrist (28 December), 14 of 14 test modules pass; on 29 December the prices, 8 of 8, small repairs in queue, score sets and score table, 15 of 15 and the long hand test, and the body decision, 8 of 8; on 30 December round 7 of package 3, 22 of 22, and the films, 17 of 17; on 31 December round 8 of package 3, 30 of 30; on 1 January round 9, 35 of 35, and round 10, 37 of 37; on 2 January the plan and reader of the check below, 39 of 39. After each, 60 of 60 regression runs keep their final state. On 2 January 168 older test modules that no merge had run were run: 14 had failed unnoticed through two clashes of names, in studies beside the results, and pass again; 3 fail because they compare `robot/package.py` with frozen evidence, and stay so.
- **Films:** 27 in `work/films/sim/`, all 27 true today by `python -m film check`. On 30 December 22 of them were drawn again: they quote the checked result of round 6 by rooms, and `8-new-*` show the robot as drawn at
  work, on which that controller was never checked by a claim (45 of 60 development requests as a first build, 28 of 30 in familiar and 17 of 30 in unfamiliar rooms). A separate reader found nothing to repair in them. By mistake the
  first versions of these 22 were overwritten; copies drawn again from the same runs lie in `older/`, and the tool now keeps the older film. Best for outsiders: `7-reel` (90 s), `9-before-after` and `8-new-mug`.

## Next

**Running since 2 January, 12:05 UTC: the final check of round 8 against round 6,** 600 requests that nobody has run (`once04` to `once07`), camera, the simple robot of the tables, 1,200 jobs. Round 8 missed two of the seven bars that the lead had set before such a check; on 2 January the owner agreed to run it all the same. Four comparisons in a fixed order, the first that fails ends the list: first build; first build without a press above 10 N; first build with a turned camera; mid. By the 600 development requests they come out in about 97, 99, 45 and 19 of 100 checks, each alone. The pressing one was moved up after those results were known, before the new requests were drawn. Nobody reads a part of it before all has run. Until then no change goes into `score/`, `plant/`, `control/`, `robot/`, `rig/`, `fable/`, `bodies/` or `native/`.

Running too: round 12, for the robot as drawn alone. **Its fault, found on 1 January:** its own right hand hides the side counter from its camera, the program takes that place as free, and the arm strikes it with up to 727 N, without injected errors too (16 of 59 development requests where the counter is hidden). It pushes on for up to 8 s, and one stored run fell over. Three studies: the camera or the arm stands so that it sees past the hand; the robot stops when its arm meets something; what keeps it from falling over. Two of them are on trial on 210 fresh requests: a camera behind the middle of the posts, and the stop. **Small corner wheels against falling over: the owner agreed on 2 January** to have them in the design, about $51; nothing is bought. On paper and in simulated pulls the weakest sideways or diagonal push at 1.05 m that tips it rises from 42 to about 97 N. They prevent no strike and win no delivery. The front tube still has to be made stronger and kept off the counter, and thresholds and carpet are not tried: a design pass is under way.
**Round 11 found no step and used no fresh request.** A second look with the arm lowered ended every strike on the counter and won 25 runs, lost none, but missed a rule on presses written before. After a separate agent read the whole log, two lines rest: better hands by sight, and pressing less.
Rounds 7 to 11 are no verified gain so far.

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
- **When you like:** a written price for 14 servos (STS3215, 12 V: 12 joints and 2 jaws) and a few spares, with shipping and duty. Order nothing yet.
- **Choices, not urgent:** the 10 N limit for touches and hits; when a claim may open the final set of 1,500 requests; whether `evidence/figures/pendulum.svg` stays public (it draws two
  seconds of somebody else's servo measurement, for which no licence was found); and whether you are the only author of `bimanual-fold` (its parts stay MIT until you say so).

Uncommitted owner files, left alone: 27 that exist only in `robotics/humanoid` (names: `git show 89bff45:STATUS.md`).
