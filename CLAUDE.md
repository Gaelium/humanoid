# CLAUDE.md · integration

Branch `integration` of `Gaelium/humanoid`, made on 22 December 2026 from
`origin/codex-development` `156f614` and `origin/fable-development` `9824e71`.
The plan is the owner's ultracode brief of 22 December 2026. Older instructions in
`NEXT_AGENT_HANDOFF.md`, `STATUS.md` history, `FABLE_*.md` and `cx/` are history
wherever they disagree with this file.

**Goal.** One controller moves a real object on a real arm, at about the success
rate the simulator predicted. Work that doesn't move toward that waits.

## Owner decisions (all five boxes checked, 22 December 2026)

- **Branch.** All work goes on `integration`. Only the lead pushes, and only that branch,
  to the branch of the same name on origin. Never push to `main`,
  `codex-development` or `fable-development`, move `codex-checkpoint-01`, or
  rewrite history. Track branches `int-pkgN` stay local. (The command is left out on purpose:
  on 27 December an agent spliced this file unquoted into a shell line, and the shell pushed.)
- **Compute.** The ramp test in package 1 replaces "one worker, 1:7 run to rest".
  The M5 Pro part of this box is withdrawn, see answer 1 below.
- **Effort split.** The 20% cap on fidelity and physical work is lifted.
- **Paused.** Cloth solver, cuff series, thermal studies, and GPU forecasts that don't
  serve packages 1 to 6 (answer 3). Keep their records unchanged.
- **Existing arm.** The built AM-ARM200 may be used for this project. Only the
  owner powers it or starts a motion.

## Owner answers (22 December 2026; they override the brief and the text below)

1. **Machine.** This Linux laptop is the main simulation machine, permanently. All M5 Pro
   work is dropped, including the Mac setup script. The cross-machine check is replaced by
   reproducing `score/error_test_runs.csv` with the same bar: at least 98% equal verdicts
   (435 of 443 rows).
2. **Efficiency cores.** One second ramp is allowed on logical CPUs 16 to 31: 10 minutes per
   step, stop at 90 °C package or any new throttle count, take the highest step that passes.
   Only while the agents are idle. The lead runs it.
3. **GPU.** Use it where it helps packages 1 to 6: batched simulation, planning and reach
   screens, parameter sweeps, rendered wrist-camera images. CPU MuJoCo 3.3.7 stays the
   reference for published scores until a GPU path matches its verdicts on at least 98% of a
   fixed set. One GPU job at a time, stop at 85 °C GPU, keep about 1.3 GB of VRAM free, no
   driver changes. CPU and GPU share cooling: test them together before running both for long.
4. **Table contact.** A deliberate fingertip touch on the supporting surface is not a
   collision. Lead with **delivered with touch**, state the force limit and record the peak
   force. Accidental contact, and contact by any other part, still count. The strict score is
   unchanged.
5. **Real arm.** The AM-ARM200 has the stock hinge jaw, not the 48 mm parallel jaw. There is no
   left or right version: the maker publishes one, and `am-arm200-right` in `bimanual-fold` is a
   renamed copy of `am-arm200-left` (its decision 002). Side is only a name in files. The arm is
   not mounted yet; the owner can attach it to a table. It is built from the original repo's
   files, and none of this project's parts have been printed.
6. **Printer.** Bambu Lab X1, 256 x 256 x 256 mm build volume, stock 0.4 mm hardened steel nozzle
   (confirmed).
7. **Use.** A capstone project with no plan to sell. AhaRobot may be compared as a
   non-commercial option. Keep its files, and anything converted from them, out of this repo,
   and put its licence terms in the decision table.

8. **Owner away.** The owner is away from the robot for ten days, until about 1 January 2027. No
   physical step can happen before then: no mounting, calibration, measuring or trials. Make as
   much progress as possible without the arm. Never leave a track waiting for it: do all the
   simulated and mock work, and collect the physical steps in one ordered list for the first day
   back, shortest path to a first calibrated pick first.

9. **Films.** Make progress clips of the simulated runs and film every real trial (23 December 2026). Plan below.

10. **Licence.** Apache 2.0 for the code, CERN-OHL-P-2.0 for the robot and hand designs, copyright line "Copyright 2026 Gaelium" (26 December 2026). Public files carry
    no other name and no e-mail address of the owner. Whoever brings in code, a model, a table or a drawing of somebody else adds it to `NOTICE` in the same commit, with holder,
    licence, source commit and changes; `tests/test_licences.py` checks that the paths there exist.

## Film plan (owner answer 9)

Films are for the owner's resume and for finding faults. They stay on this laptop, outside every worktree, in `work/films/sim/` and
`work/films/real/`, and are never pushed or uploaded; publishing is the owner's decision. Agents never delete a real film.
The tool is the package `film/`, built in the worktree `work/film` on `int-film`.

**Simulated clips.** A clip is a replay of one scored run, from its commit and parameters. Its final state must equal the one in the
record, or there is no clip. Every frame says "simulated", the task, familiar or unfamiliar room, controller and options,
error condition, and speed if not real time. The end card gives the verdict, the cause of a failure, and the count that
run belongs to, for example "15 of 30". Runs are picked by a rule fixed in `film/shots.json` before anybody looks at
the pictures, never by looks.

| Clip | What | Picked by | When |
|---|---|---|---|
| 1 Grid | 15 tasks at once, one familiar and one unfamiliar version, baseline as a first build | First 30 requests of dev150, all shown, failures too | Baseline reproduced |
| 2 Same grid | The best verified controller | The same 30 requests | Package 3's steps verified |
| 3 Feeling | Spoon, before and after side by side | First spoon in dev150 that the baseline fails and the step passes | "Feel" verified |
| 4 Unseen cabinet | The arm hits the cabinet the camera missed, then the fixed version | First such request in dev150 | View step verified; the failure alone before that |
| 5 Still failing | The most common failure left | First request with the leading cause | With clip 2 |
| 6 Mock arm | AM-ARM200 picks the block and the spoon, and stops on an injected fault | First try of each committed prediction | Package 4 merged |
| 7 Reel | 60 to 90 s from clips 1 to 6, then real next to simulated | The clips above | Last |

**Real trials.** Every real trial is filmed, failures and stopped runs too, in one uncut take. The film's name is the trial's id.
Step for the first-day list, before the first motion:
1. Phone on a tripod or fixed stand, landscape, 1080p, 30 frames a second. Whole arm, object, goal and table edge in view, with a
   ruler or tape on the table. Keep people, screens and private things out of the picture.
2. Write the trial's id, which the run command prints, on a card and hold it in view at the start.
3. Start the film, step back, keep a hand at the stop key, then start the run. Never hold the phone while the arm can move.
4. Stop the film only after the arm has stopped and the result is entered.
5. Copy the films to `work/films/real/` at the end of the day. `python -m film match` ties each to its log by id and lists trials
   without one. A missing film doesn't void a trial, but the table says how many are missing.

Safety comes first: a trial is never repeated or hurried for the film.

## Track orders, 22 December 2026 (from the lead, for the writers now at work)

These apply the owner answers above and override your first prompt where they differ. Commit what
you have, then apply them at your next safe point. Don't discard finished work. Say in your final
answer how each point was handled. Everyone: the laptop is the only machine. Don't start GPU jobs
in this phase unless you are package 1; if one would help, describe it under requests.

- **Package 1.** Drop everything for the Mac: setup script, macOS lock file, clang build, pack and
  unpack. The cross-machine check is now `python -m score.reproduce compare ramp-csv01`, bar 435 of
  443. Once the compiled stepper is checked, use the freed time for a GPU lane in `simq`
  (`submit --gpu`): one GPU job at a time; refuse to start beside another compute process; end the
  job at 85 °C GPU, below 1,332 MiB free VRAM, or when the monitor misses a second; log peak
  temperature and least free VRAM. Reuse the rules in `cx/GPU.md` and `cx/device.py`. The
  interpreter in `robotics/humanoid/.local/gpu` may be run read-only with `-B`, with every cache
  under `work/`; look at that checkout's locks but never take or change them. Then an entry that
  runs a fixed set on a GPU path and on CPU MuJoCo 3.3.7 and reports verdict agreement against
  98%. `cx/GPU.md` says earlier GPU solvers failed a cross-version check, so report a miss plainly.
  Also write one test that loads CPU workers and a GPU job together for 10 minutes with the same
  stops. Your own GPU trials stay under 2 minutes each; the lead runs the long ones and the ramp.
- **Package 2.** "Delivered with touch" is the headline and the first column; plain delivered and
  strict follow, strict unchanged. A touch is deliberate only if a pad, strip or nose geom meets the
  supporting surface, the contact starts while the command's phase begins with `+feel`, it ends
  within 0.3 s of that phase ending, and its peak is at most `TOUCH_N` per hand. Every other contact
  counts as a collision, including a fingertip that brushes the table in any other phase. Record
  each touch's start, end, peak force and phase, and print the limit and the highest peak in the
  table. So a controller that never feels scores the same on both columns.
- **Package 3.** Use a phase that begins with `+feel` only for the slow descent that looks for the
  surface, never for a grasp or a carry; back off before closing. Keep peak force as low as you can
  and report it against the limit. The real arm has a hinge jaw whose tip moves on an arc, so take
  tip height from the kinematics at the current opening, not from a constant. No wrist cell there.
- **Package 4.** The arm has the **stock hinge jaw**. Make `stock` the fitted jaw; keep the finished
  48 mm files but use them in no grasp, prediction or checklist step, and change every default that
  still says `parallel48`. The present `stock.xml` is the right model: there is no right-hand version
  to build and no side to ask the owner about. The checklist keeps one measured jaw opening against
  the table, and a check that each joint turns the way the model says. The arm is not mounted yet:
  tell the owner how to fix the base (flat on the table the objects lie on, nothing under it,
  clamped without lifting it, how much clear table in front), and the real driver refuses to run
  until the owner has said it is done. The owner is away until about 1 January, so nothing can be
  measured before then: predictions stay a range over the arm errors we can't know yet, and are
  frozen only after calibration. Use the time to run the stock arm and stock jaw in simulation over
  a wide range of joint zero, play, delay, load noise and friction, and say which of these the
  success rate depends on most, so the first day back measures those first. Redo the opening table (angle to gap in mm, and tip height against opening), the grasps and the
  predictions. State for the block, the spoon and the plate rim: gap needed, gap available, margin
  under each error condition, and whether it still fits. If one doesn't, say so and suggest an
  object that does; don't swap it yourself.
- **Package 5.** Printer is a Bambu Lab X1: 256 x 256 x 256 mm, 0.4 mm hardened steel nozzle, both
  confirmed. Suit walls, slots, clearances and coupon steps to that nozzle; test that every part
  and coupon plate fits with a margin; check the maker's documents for excluded bed areas. The hand
  is for the simulated home robot, not for the AM-ARM200. State the sprung tip's force at full travel.
- **Package 6.** AhaRobot may be compared as a non-commercial option. You may now download its files,
  but only into `work/external/`, and nothing converted from them (mesh, URDF, MJCF) may be
  committed. Measured numbers with a source are fine. Put its licence terms, exact and linked, in
  the decision table, beside a column that says which bodies allow commercial use. Reach screens on
  the GPU are allowed later: list what you would run.

**Added 23 December, 02:30 UTC, after package 2 was merged (`b816266`).** Merge `integration` into your track.
- **One score.** Every simulated result is scored by `score.run:one` (`python -m score.run --help`), read with
  `python -m score.table BATCH`. Drop private scorers. dev150 is the development set; `work/final` stays shut.
- **Package 3.** The feeling phase's name must BEGIN with `+feel`, lower case, for example `+feel Enter`. At `a115bea` it is
  `+Feel` and the touches peaked at 15.8 and 17.3 N, so both count as collisions; the limit is 10 N per
  hand. Drop the separate scorer in `control/run.py` (limit 25 N).
- **Package 3, from the separate audit.** (1) Keep only controller parts under `control/`. Whatever simulates the world
  (`sim.py`, `Robot` in `clear.py`, `Camera` in `look.py`, `run.py`) goes to a package `plant/` that
  `control.make` never imports; package 2 reviews it because it moves scoring windows. (2) `retry` switches itself
  off without a word when `prog.width` is missing: record per run whether each option was active. (3) A second grasp
  search must cost simulated time. (4) Touch only before the grip, moving down slowly, and be off the
  table before the jaws start to close. A feeling hand must be open.
- **All touches.** Any fingertip touch above 10 N fails the headline, however short it is.
- **Baseline.** Batch `base01` was stopped at a quarter: its controllers were clean, but the arm's first joint reading gave
  away the hidden zero error, and that fix changes every run's start. The baseline is `base02`, once the fix is merged.

**Added 23 December, 04:45 UTC, after round 3 of package 1 was merged (`b898706`).** Merge `integration`, then run
`bash native/build.sh --strict` once more: older builds count as stale.
- **Everyone.** A job that dies now says how, and goes back to the queue when the queue is stopped. `NOT BUILT` in
  `simq status` means slow Python code ran. Long jobs keep finished runs with `simq.parts.keep`.
- **Start pose (lead's decision).** The first joint reading may still show the manufacturing offset of up to about 1 mrad that every
  simulated robot has in every condition. It says nothing about the injected errors, so it stays.
- **Package 3.** `score.run:one` becomes the only entry: height-only conditions may be added to `score/conditions.py`, the hand
  `sprung` to `bodies/__init__.py` (lead's permission for both). The event "schedule" is raised when the article is lifted
  more than 20 mm in a phase that begins with "+". New sixth step: see the overhead cabinet before planning. With one
  frame and no errors, seeing causes 8 of 11 failures in unfamiliar rooms (unofficial, from `base01`).
- **Package 4.** Your own option `feel` reported a false table height on a block in 6 of 8 moderate-error runs of package 3's
  test. Switch it off where the tips are planned more than about 15 mm above the table.
- **Package 4, films.** Put the five steps of the film plan above into the first-day list before the first motion, print the trial's
  id before each run and wait until the owner confirms that the film is running (or skips it with a reason), and store
  `film` (file name, or the reason) in the trial's record. The mock arm skips the question.
- **Package 5.** The sprung tip in the scores is 1,400 N/m per finger with 3 mm travel (`plant/sprung.py`, 4.2 N at
  full travel). Say so if the printed part will differ.
- **Package 6.** `bodies/tests/test_bodies.py` reads `kernel.REFERENCE`, which is gone: check that `robot.stepper.name`
  is `c` instead. Bodies other than `outboard155` were compared with the compiled planner in only 5 pairs.

**Added 23 December, 06:50 UTC, with the baseline finished (`base02`, 300 of 300 jobs, not yet reproduced).**
- **Everyone.** `score/results/base02.json` is the baseline's table. Quote no number from it as official until `STATUS.md` says that
  a separate agent has reproduced it.
- **Package 3.** Read the lists in the queue (next block) before you choose what to improve. A feeling hand beside a dish keeps only
  8.5 mm clear and brushed a bowl that a first build had 10 mm off: ask for about 15 mm to the dish alone, as a new setting of `feel`,
  so that the queued list stays comparable.
- **Package 2.** Add `extra` to the kept fields of `score/run.py` (seconds by option, as the simulated robot returns them), let
  `score.table compare` cut the longer batch to the requests both have and say so, and refuse `canister45` in `score.table` with a
  plain sentence. Known request 55, `firstbuild`: the right upper arm touches the side panel at 25.8 s for about 50 ms, but the
  accident is dated 30.51 s. Say why the earlier contact doesn't count.
- **Package 4, films.** The trial's id stands on a line of its own, exactly as in the log's file name. `run/1` stores `trial`, `film` (file
  name, or `skipped: reason`), `started_at` and `ended_at` (UTC, ISO 8601); the `robot-run/1` header stores `trial` and
  `started_at`, so a trial that breaks off can still be matched. A repeat of a broken-off trial gets its own id. The calibration
  motions are filmed too.
- **Package 5.** The sprung tip of the scores is now in `control/sprung.py`, with the same numbers.
- **Package 6.** Package 3 also changed `HANDS` and `settings` in `bodies/__init__.py`: keep its lines that install `sprung`.

**Added 23 December, 08:15 UTC.**
- **Baseline.** The rerun half of the check is done: 240 of 240 runs of a random fifth of `base02` equal, 68 of 68 on plain Python, 6 of 6
  with one condition alone. The second half, a separate judge of the raw motion, is still running, so nothing is official yet.
- **Package 2.** `controller` as a cause in `rig/record.py` is approved. Still wanted, as a condition that no headline uses: `firstbuild` with
  the height error turned round, because every named condition now puts the hands too low and none too high.
- **Package 3.** (1) All `p3a` lists were cancelled before they started. The lead merged the new scorer into `int-pkg3` and queued `p3b-feel`,
  `p3b-both` (feel and look) and `p3b-look`, all with the rigid hand, first 60 requests of dev150. (2) No list with `sprung` runs for now: the printed toe moves only its last 14 mm, and by calculation
  friction locks it once the fingers squeeze, while `control/sprung.py` moves the whole pad. Package 5 sends the right model. (3) Name your
  planners in `score.controllers.WHERE` instead of patching `controllers.known`. (4) A step must help with the table 6 mm too high and 6 mm
  too low. (5) `mid` and `firstbuild` differ only in the scene's offset (5 or 10 mm sideways, 3 or 6 mm in height), and with the exact room
  that costs 28 of 150 requests: the sideways part needs an answer too, not only the height.
- **Packages 5 and 6.** Second rounds are running. The hand is not for the AM-ARM200, and the nozzle is confirmed: don't ask again.

**Added 23 December, 08:45 UTC: the baseline is official.** Two separate agents reproduced `base02`; the numbers are in `STATUS.md` and may be quoted.
- **Package 3, a seventh step: plan wider.** Of the 15 requests the exact-room planner refuses, a separate search found programs inside the
  planner's own safety gaps for 7: sink 57, 87, 117; rack 58, 88, 148; block 140. They delivered 7 of 7 without errors and 6 of 7 under
  `mid`. The planner's list of grasps, stops and routes is too narrow. The search is in `work/check2/check_judge/`. Six can't be
  done: mug 16 (blocked goal) and shelf 24, 54, 84, 114, 144 (12 to 60 mm free above the article). Plan more only after the
  usual list has failed, so that no request that plans today changes, and charge the planning time.
- **Package 3, hand-off and release.** Three camera bowl runs pressed the bowl on its support with 52 to 80 N while setting it down.
- **Package 2.** In 2 of 206 delivered runs whose raw motion was judged, the robot hit furniture for less than 20 ms: known 149 `firstbuild`,
  upper arm on the side panel, 621 N for 2.5 ms; known 74 `firstbuild`, belt case on the cabinet, 131 N for 1.5 ms. Count such runs
  over all of `base02` and propose a rule. Don't change it: the lead decides. The accident's time is late for a chattering contact,
  because the 20 ms count starts again at each break; date it from the first contact.
- **Film.** The label may now read "baseline", and clip 1 may be drawn once the tool has passed its check.

**Added 23 December, 09:45 UTC, after the study of the overhead cabinet (branch `int-check3` at `00cd80d`, folder `study_view/`).**
- **Package 3, order of the seeing work.** (1) `cabinet`: fit the cabinet from the frame the robot already takes, with the cautious
  default where none is found. Software only. Trial by its own author, 30 unfamiliar requests without errors: 20 of 30 delivered against
  9 of 30, no request lost. Not verified. (2) `rears`: continue each side return at full height beside the back wall. Software only.
  (3) `second`: a second fixed depth camera on the left post, for obstacles only. This is new hardware for the home robot (about 264 dollars
  when last seen, sold out), so it stays an option of its own, is never the default, and is scored apart. Each is a switch, off
  by default, and each gets its own job list. Don't build the other views the study rejected.
- **Package 3, care.** The imagined cabinet can hang low in familiar rooms: 0 of the 30 familiar regression requests may be lost. Test under
  `firstbuild` too, because some plans pass 5 to 11 mm from the cabinet. The generator draws one flat, full-width cabinet; say so wherever
  the number is quoted.
- **Package 2.** The lead allows package 3 to add the planner switches in `score/controllers.py` and, for `second` alone, a list of frames in
  `picture`, each copied and hashed. Checks as for one frame.
- **Package 4, films.** The film tool is merged. The first-day list says: check the phone's clock, copy the original files (not through a
  messenger), leave a pause of about twice the film's length between trials, and run `python -m film match` without `--tries`. Until
  the log stores `trial` and `started_at`, a wrongly named film can pass as certain, so store both before the first real trial.
- **Everyone, reserved scenes.** On 23 December a text search over a whole worktree printed six scenes of `fable/scenes/fxpilot01.json`. That file
  is a crash check and belongs to no evaluation, so nothing is spoiled, but the next one could be. Never search a whole worktree:
  name the folders, and leave out `fable/scenes`, `scenes`, `evidence` and `work/final`.
- **Everyone.** At 09:06 UTC the CPU had been at 92 to 94 °C from jobs outside the queue. Run one heavy process at a time, and wait while the
  package is above 88 °C.

**Added 23 December, 13:00 UTC, after round 4 of package 2 was merged (`bc153be`).** Merge `integration`, then `bash native/build.sh --strict`.
- **Hard hits count, however short (lead's decision, from owner answer 4: accidental contact still counts).** The headline "delivered with
  touch" fails when any contact that the collision monitor calls forbidden peaks above 10 N at any 0.25 ms step. A fingertip on the
  supporting surface keeps its own 10 N rule. **Delivered and strict stay exactly as they are**, because the owner left strict unchanged.
  In `base02` this takes 2 of 743 delivered runs: known, `firstbuild`, unfamiliar, requests 74 and 149, so 72 of 150 becomes 70 of 150.
  Decided before any result of package 3 was in. Package 2 builds it in round 5. Until that is merged, both sides of a comparison use the old rule.
- **Accidents are dated from the first contact** of a chattering contact, not from its last unbroken 20 ms.
- **Quote the interval by task** beside the one by request. It is too narrow near 100% and when a step helps only one or two tasks.
- **Package 3.** `firstbuild-high` and `mid-high` turn the height error round. Score every height step under them too: a step that helps only
  hands that are too low is not a gain. They stand beside the four named conditions, never in the headline.

**Added 23 December, 14:00 UTC, after the second round of package 5 (`708c770`, not merged yet).**
- **Package 5.** The last check found nine points; a third round fixes them. The lead allows it to change `unhouse()` in `bodies/model.py` and
  `using()` in `bodies/__init__.py` for its hands. `chk5-shelf01`, `pkg5-reach01` and `pkg5-grip05` were cancelled because they test older hands.
- **Package 3, sprung tips.** Package 5 puts the model of the printed toe into `hardware/hand/sprung.py`: only the toe moves, by 3 mm, and it locks when
  squeezed. After the merge `control/sprung.py` only imports it from there. Quote nothing from the old version for placing or carrying,
  and run no list with `sprung` before then.

**Added 23 December, 15:40 UTC.**
- **Package 3, the lists.** `p3b-feel` is done, first 60 of dev150, commit `5604305`, not verified yet, delivered with touch against `base02`:
  known `mid` 39 to 47, `firstbuild` 29 to 34 of 60; camera 29 to 32 and 23 to 28; nothing lost in any condition. `p3b-look` was cancelled: `p3b-both`
  against `p3b-feel` shows what looking adds. `pkg3-scr11` now runs first.
- **Package 3, the scorer you merged (`8a9e29b`) has one small fault.** It splits the force of two fingers that press on each other over two rows, so a
  hit above 10 N can be missed. The fix comes to `int-pkg2` within about an hour. Merge it and rebuild before you submit any list
  that is meant for a claim. Screens may run without it.
- **Package 3, the lists for the claim.** When your steps are chosen, freeze one commit and write job lists for all 150 requests, both controllers, the four
  named conditions and `firstbuild-high`: each step alone and all together. Don't submit them: the lead does, and a separate agent
  verifies them. The 15 requests you screened on count as tuned; list them, so that the other 135 can be read apart.
- **Hits are judged per pair of parts** (lead's decision). A force shared by two pairs, each under 10 N, passes. In `base02` that changes no verdict.

**Added 23 December, 16:35 UTC: `base03` is the baseline** (round 5 of package 2, merged at `f9afb21`). Merge `integration`, then `bash native/build.sh --strict`.
- Compare new lists with `base03`. Lists from before the rule (`p3b-*`, `p6-cmp-*`, `p6-screen-f`) are read by the old rule on both sides; the tools say so.
- `base03-high` (`mid-high` and `firstbuild-high`, both controllers, 150 requests) is queued: the baseline for hands that sit too high.
- **Film.** `film/proof.py` can't yet draw a run that fails by a hard hit alone, and rows of `base03` can't be replayed, only rows of `base02` or of a batch
  that the new scorer ran. Clip 2 uses the native lists of package 3.

**Added 23 December, 17:40 UTC, after round 2 of package 3 was merged (`304a000`, everything off by default).** Merge `integration`, rebuild.
- **The claim, fixed before its results.** `p3d-steps` against `base03`, 150 requests, delivered with touch, condition `firstbuild`, each controller
  by itself. It holds feel (15 mm to the dish), centre, roomy and wide; for `camera` also cabinet and rears. No look and no retry. Beside it stand
  `p3d-rears`, `p3d-roomy` and `p3d-feel15`, one step each, and `firstbuild-high` against `base03-high`. Read the 81 untouched requests of
  `plant/tuned.json` apart. No result is a gain before a separate agent has rerun it.
- **Look doesn't count yet.** The check found no leak, but the simulated wrist camera sees through hand and table and has no field of view. `p3b-both`
  (known, `firstbuild`, 46 of 60 against 34 with feel alone) is therefore only a hint. Package 3 builds a camera with a field of view and occlusion.
- **Retry doesn't count yet.** Its extra time can hide a push, a press or a lost grip. Package 3 closes that in `plant/attempts.py`.
- **Package 3 may change** `score/closed.py`, `score/inside.py` and `score/run.py` for the search of `Reading.look`, and `fable/skills_handoff.py` and
  `fable/skills_wipe.py` for clearances that are off by default.
- **Heat.** The CPU package was seen at 95 to 99 °C, and it throttles, when tests or CAD exports run on the fast cores beside the queue. Run every test, build and
  CAD export with `taskset -c 18,22,26,30 nice -n 15` (slow cores).
- **Films.** Clips 2 and 5 show `p3d-steps` with `known`, whatever the single lists deliver. The fixed half of clip 4 shows cabinet and rears together,
  without injected errors.

**Added 23 December, 19:30 UTC, after package 5 was merged (`03d7b61`).** Merge `integration`, rebuild.
- **Hands.** `control/sprung.py` now only imports the printed toe from `hardware/hand/sprung.py`. The hook into the simulator is `hardware/hand/onrobot.py`;
  nothing that a controller loads may import it. Run `tests.test_score_leaks` before you hand anything over: it caught this one.
- **Sprung lists still wait.** At full travel the printed spring is about 60% stiffer than the model (6.5 N per finger, not 4.2). Package 5 changes the
  part, not the model: 1,400 N/m stays the agreed value.
- **Nobody prints yet.** The page changes once more.

**Added 23 December, 23:20 UTC, after round 4 of package 5 was merged (`a58ea7f`).** Merge `integration`, rebuild.
- **Package 3's claim.** `p3d-steps` is finished: known, `firstbuild`, 124 of 150 against 70; camera 105 against 57. Two separate agents test it now
  (`chk5-*`, `chk6-*`). It is no gain before they have reported, so quote it only as not verified.
- **Sprung lists may run.** The new spring gives 4.1 to 4.2 N at 3 mm by three calculations, one of them by the separate checker, so it matches the model's
  1,400 N/m. Package 3 writes the list, for 60 requests at first, against the same options with the rigid hand.
- **Hand, decided by the lead.** Servo numbers 11 to 13 and 21 to 23. The wrist joint that fails at nylon screws stays a proposal until `pkg5-wrist03` is read.

**Added 24 December, 03:00 UTC, after the printing page was merged (`d107f7d`).** Merge `integration`.
- **Printing.** The coupon plates may be printed once the owner is back, no whole hand before `pkg5-wrist03` and `pkg5-dev75` are read. The owner types
  numbers into `hardware/hand/params.py` of this checkout: commit them the same day, and never overwrite them with a merge.
- **`python -m hardware.hand.export`** refuses to begin when a number outside the block YOUR NUMBERS was changed. Agents who change the design use `--design`.

**Added 24 December, 04:00 UTC, after round 2 of package 4 was merged (`1039d7b`).** Merge `integration`.
- **The arm must not be plugged in or powered yet.** The merge is not leave to do so. Round 3 of package 4 closes the points of the last check first.
- **The servo kit** (`feetech-servo-sdk`, `pyserial`) was taken out of the shared `work/venv`, because any script or queue job could have moved a plugged-in arm
  with it. Nobody installs it there again. It gets a folder of its own that only the guarded driver opens, after `setup.guard` has passed.
- **`control/arm.py` is gone** (lead's decision, after the comparison 151 against 110 of 160 on the mock arm). Feeling on the arm lives in `arm/player.py`.
- **Forecast.** A change to a file covered by `trial.plays_hash()` makes the arm's forecast out of date: run `pkg4-cast` again.
- **Package 3's claim is verified, with limits** (24 December, 05:40 UTC; two separate agents, `chk5-*` and `chk6-*`). `p3d-steps` against `base03`, `firstbuild`: known 124
  against 70 of 150, camera 105 against 57. Quote beside it: simulated, dev150, a load cell in each hand, and 97 against 64 and 82 against 46 (corrected on 26 December from `steps04` and `base04`) if pressing
  an object on its support above 10 N counted as a failure on both sides.
- **`plant/tuned.json` is wrong.** All 81 requests it lists as untouched had been run at `firstbuild` with the prototype (`chk4-room01`, `chk4-best01`), and the 1.5 mm in
  `ABOVE` came from two of them (78, 93). Package 3 corrects the file. Nobody quotes the 81 as unseen.
- **A fresh set for every new claim (lead's decision).** Package 2 builds `once` sets: 150 new requests from a random salt, outside the repo, opened once for one frozen
  commit, then demoted to development. `work/final` stays shut until the owner says when it may be opened.
- **Pressing gets a column of its own** (package 2): the force between a held object and its support, peak and time above 10 N. The headline doesn't change.
- **Package 3, next, in this order.** (1) Set down gently: 12 of the 16 known bowl and plate gains press with 10 to 48 N. (2) The feeling descent gets a force stop of its
  own and an upper bound on its threshold, which once rose to 29.7 N; when the load reading is dead or poor it must stop, not press (103 to 195 N in 8 of 8 runs with motor
  loads). (3) The sideways error: about 10 of the 17 known failures that errors cause. (4) `wide` plans an end place up to 20 mm off the goal, limit 25: spend that only when nothing
  nearer plans. Every margin that was set from the assumed error sizes is tried at larger and smaller errors too.

**Added 24 December, 13:30 UTC, after round 6 of package 2 and clip 6 of the film were merged (`588b725`).** Merge `integration`, then `bash native/build.sh --strict`.
- **Press.** `score.table` prints `gentle` beside the headline, `python -m score.press BATCH` lists the presses, `score.table compare ... --by gentle` compares by it. It counts every loose
  object, so expect fewer than 112 and 96. `press-base` and `press-steps` are queued. A bump that the hands didn't push counts too, and is named apart.
- **Package 3.** Setting down gently also concerns handoff, bin and sink (sink 102: 54 N; camera mug 1: 122 N from a fingertip on the mug), some of them without injected errors. `python -m score.why
  BATCH` says what went wrong first. New conditions, never in a headline: `rough`, `rough-high`, `slippery`, `side`, `low`, `high`.
- **`once01` is drawn and shut.** It is for the next claim of package 3: freeze one commit that has it in its index, write the job list, and the lead claims it. Nobody unpacks it.
- **Two arm tests fail** until round 3 of package 4 is merged, because the servo kit is gone from the shared environment. That is expected.

**Added 24 December, 15:00 UTC, after round 3 of package 4 was merged.** Merge `integration`.
- **The arm still must not be plugged in or powered.** This merge is no leave. Round 4 of package 4 comes first, then a separate check, then the lead says so in STATUS.md.
- **Why healthy arms stop.** `arm/robot.py` averages the last 20 load readings, not a fixed time. At 27 ms per cycle it stopped 48 of 60 good tries, between 32 and 56 ms none. Any rule
  that watches a reading over time counts seconds, not readings, and is tried at several cycle times.
- **The servo kit** lies in `work/servokit`. Only `arm.kit` opens it, after `setup.guard`. No agent puts that folder on a path, writes to a serial port or types the owner's flag.
  Nothing in the repo can stop a script that ignores this, so the owner pauses the queue and closes every agent session before the cable goes in.
- **Forecast.** Hash `20cde527` is the one of `pkg4-cast40`. Round 4 changes it and runs the lists again.

**Added 24 December, 16:30 UTC, after the film fixes were merged (`a3d159e`).** Merge `integration`.
- **Films.** `python -m film check` says which finished clips are still true. Run it after the first real trial. Before the first real film, `film beside` must refuse a film from
  `work/films/real` whose log isn't exactly `real`: today it would label a real film as a test film. The next film round closes this, and hashes the events beside a fault log.
- **Queue.** Agents add jobs faster than four workers finish them. Before a list, say what decision it serves. Use the fewest requests and conditions that can decide it, and cancel your
  own lists that no longer matter. Order now: pressing and wrist lists 31, body comparison 32 and 33, single steps of package 3 34 to 36.
- **Package 3.** The honest wrist camera and the second grip changed almost nothing (writer's numbers: `firstbuild`, known 50 to 51 of 58, camera 43 to 43 of 60). Their 300-job lists are not submitted.

**Track orders, 24 December 2026, 19:15 UTC (lead).**

- **The scorer's round 7 is not merged.** A separate agent found that both named holes are closed, but a short pinch
  after a push resets the clock (scrubber, drawer), and that one step of a faulty contact (7,011 N for 0.5 ms with a
  bristle 63 mm deep in the table) took the headline from an honest brush run. Round 8 repairs both.
- **Lead decision, following owner answer 4 ("Leave the strict score unchanged"):** the rules added since then (push
  after the hold, 30 N over the whole run for brush and scrubber, off the goal as the hand opens, dragging) count in
  **delivered with touch** only. `delivered` and `strict` stay exactly as they were for base03 and p3d-steps.
- **Round 8 is the last round of looking for made-up cheats.** What still wins after it is listed in `score/tricks.py`
  and in `score/verdict.py` as a known limit, and the claim is read with that list. A new hole reopens the scorer only
  if a controller of ours, playing its normal program, gets a verdict by it.
- **Package 3, cleanup at 97a71da:** retry, look and eye are studies and never in a headline. It is not merged and not
  checked yet; it is checked with the rest of round 4. `mug=either` goes into the candidate for the camera (none 6 to 9,
  first build 2 to 5 of 10 mugs, development numbers).
- **Next for the camera:** the height of the side return beside the robot. A wrong height explains 7 of 21 refusals and
  4 collisions, at most 11 of 45 failures as a first build. A return may be believed lower only where the picture shows
  free space above it, never because nothing was seen there.
- `base04` and `steps04` are submitted by the lead after the check of round 8, both from one commit.

**Track orders, 24 December 2026, 23:45 UTC (lead).**

- **The scorer's rounds 7 and 8 are merged** (separate check: ready to merge, 0 of 452 honest headline runs taken).
  A push without a hold, dragging, a brush pressed above 30 N at any time and letting go more than 25 mm off the goal
  fail **delivered with touch**. `delivered` and `strict` are as before. Records without the new measurements are judged by the
  older rules, and a comparison uses the newest rules that both sides know. What still wins without a clean delivery is listed
  in `score/verdict.py`. Read the line THESE RULES TOOK in `score.table` with every new list.
- **New lists `base04` and `steps04`** (all five conditions, contact ticks kept) replace `press-base`, `press-steps` and
  `base03-high`, which is cancelled. New claims are compared with `base04`.
- **Lead decision on side returns:** `tops` may assume that the top of a return beside the robot is level over the 40 to 440 mm
  that the picture doesn't show. That is an assumption about kitchens and it is named beside every number won with it.
  A real return that steps up there would be hit. On the real robot it needs a look from farther back first.
- **Package 3, order of work:** the cleanup, `tops`, `board` and `mug=either` are merged with integration, checked and merged
  first, all off by default. The gentle set-down and the sideways correction follow when their two studies report. Cup 15
  (the hand pushes it 23 mm before it closes) belongs to the sideways study.

**Track orders, 25 December 2026, 02:30 UTC (lead).**

- **Package 3, round 4, first part is merged** (separate check: ready to merge, nothing to fix), all switches off by default:
  `tops`, `board`, `mug=either`, and retry, look, eye as studies that no headline can contain.
- **What may be said about it:** development numbers for the camera controller. 28 changed requests of dev150 as a first build: 8 to 18,
  with two newly drawn error sets 14 to 21 and 9 to 18. On 15 hardly used requests (homesfive, tops and board only): 6 to 9 as a
  first build, 10 to 10 without errors, so no gain is shown there. Never call it verified, never give 115 of 150 as a run result.
- **Beside every number won with `tops`:** the top of a side counter is taken as level where the picture doesn't show it, and thin
  objects standing on it are mostly not seen. In 6 of 6 made-up runs with a hidden step or object the arm hit it with 80 to 688 N at first and
  pressed on for up to 22 s, because nothing in the program stops the arm.
- **Next in package 3, before the two studies are taken over:** the face of a side counter that is believed 23 to 30 mm too far out
  (robot/side_view.py, under `tops` only), and a guard, off by default, that stops the motion when the readings show a load that the
  program doesn't expect.

**Track orders, 25 December 2026, 08:30 UTC (lead).**

- **Two studies for package 3 have reported.** Neither is checked or merged; both are development numbers of the writers, simulated.
  - `gentle`, `feel.net`, `land` (7ebcbb6, work/check2), 60 requests: delivered with touch unchanged (known 49, camera 45 to 46 as a first
    build), and with no press above 10 N known 38 to 46, camera 34 to 41. About 1 s more per run.
  - `ample`, `edge` (16f1112, work/check5): known as a first build 124 to 137 of 150, put together from five commits and partly tuned on
    them. On 28 unseen one-arm requests known 20 to 22, camera 15 to 14. So nothing is shown for the camera on unseen requests.
- **Lead decision: a fingertip that feels a side panel, a wall or any face that doesn't carry the object stays a collision.** Owner
  answer 4 allows the supporting surface only.
- **Package 3, round 4, second half:** one candidate from both studies, the face repair and the first half, run in full from one commit.
  Each new switch stays in the candidate only if it earns its place: `ample` and `edge` for the camera only if they gain there on
  requests nobody used. The guard joins only if, watching without acting, it would have stopped none of the delivered runs of that list.
- **Then one claim on `once01`**, from one frozen commit, run by a separate agent. Until then no number of this round is a gain.

**Track orders, 25 December 2026, 20:00 UTC (lead), after round 4 of package 4 and the memory limit of package 1 were merged.** Merge `integration`, then `bash native/build.sh --strict`.

- **The arm.** A separate agent allows plugging in and torque by the printed page, for the owner alone. Nothing changes for agents: no serial port, no owner flag, no
  `work/servokit` on a path. Whoever edits `arm/run.py`, `arm/calibrate.py` or the page needs a reader who did not write the edit, before the owner's next torque.
- **Forecast.** Hash `1892f55d`. Lists of `arm/predict.py` are submitted with `--timeout 7200`.
- **Queue, memory.** On 25 December four hung jobs grew to about 8 GB each and the kernel closed a VS Code window and browser processes of the owner. Every job now has a limit of
  3,072 MiB (`submit --mem`), a new job starts only if 6,144 MiB would stay free with all jobs at their limits, and queue processes are the first that the kernel would take.
  Rows carry `peak_mib`. Jobs you run outside the queue have no limit: every loop ends by itself, and look at their memory in the first minutes.
- **Starting the queue** is the lead's step, always with the cap: `systemd-run --user --scope --collect --unit=simq-TIME -p MemoryMax=14G -p MemorySwapMax=0 python -m simq run` from the exported
  source folder (`simq.store.export`). After the owner's restart in step 4 of the page it has to be started again. Never put `mem_floor_mib` into `machine.json` for it.
- **`base04` is the baseline of new claims.** Same headline as `base03` in every cell; the new rules took 0 runs.

**Track orders, 25 December 2026, 22:50 UTC (lead), after the fifth round of package 4 was merged (`7498af4`).** Merge `integration`.

- **The arm.** The separate reader still allows plugging in and torque, by the page of this commit only. Conditions beside the page: a YES from `python -m arm.run why` is not leave for
  another start; after a stop by follow, lying, limits, frozen, stuck or load an agent passes it on only when the owner has felt, with the power off, that the named joint resists turning like
  its neighbours and that its horn screw is tight, and when the joint check of step 5 has passed again. If the first start ends with "did not follow the trembling" although nobody held the
  arm, the lead reads the log before any further start.
- **Next round of package 4** (running): whether real servos follow the trembling of 0.7 to 1.3 degrees, by published measurements; the advice of `arm.run why`; rehearsals that run out of names.
  It may change `arm/robot.py` and with it the hash and the forecast.

**Track orders, 26 December 2026, 08:25 UTC (lead), before `once01` is opened.** Merge `integration`, then `bash native/build.sh --strict`.

- **The claim** is the sentence SAY in `plant/candidate.py`: four comparisons at `firstbuild`, delivered with touch, in a fixed order, the first that is not significant ends the list. It is read with
  `python -m plant.claimed`. The frozen commit is the one that brings this paragraph.
- **Two rules written before the opening.** (1) A job that has no result after one retry counts against the candidate: not delivered if it is the candidate's, delivered if it belongs to the step
  `p3d-steps` or to the baseline. (2) A significant result the wrong way round ends the list as well.
- **Nobody merges** a change to `score/`, `plant/`, `control/`, `robot/`, `rig/`, `fable/`, `bodies/` or `native/` into integration before the claim list has finished and has been read.
- **After it, package 3 with package 5:** the new hand closes slower than the program reckons, so it drops hand-overs (10, 40, 100, 145). The program waits for the closing time that the hand's data name, at
  the first grip and at the second. The two load cell gaps are closed in the same round.
- **Printing.** Page and coupons of `6afd3a9` are allowed. Any later change to the page needs a new reader. A robot that tips over is not covered by the wrist joint.

**Track orders, 26 December 2026, 12:05 UTC (lead), written before `p6-r4-aharobot`, `p6-r4-flat` and `once01-r4` have a single result.**

- **A run that fails through one jump of the simulated contact force** (thousands of newtons for a moment while the hand moves slowly, for example flat forearm, rack 28, 11,902 N) stays a miss,
  as the scorer says, for every body and controller. It is listed by name beside the count, and no headline is corrected for it.
- **Package 6.** AhaRobot needs at least 130 of 150 as a first build with the controller of round 4, against 137 of ours, or at most 7 fewer than the flat forearm if that is the best body.
  A count from 130 to 137 is "within 5 points" by the rule, but its interval is quoted beside it. The branch `int-pkg6` (`79b91ca`) is ready and waits for the claim to be read.
- **Prices with the new controller** include a load cell in each hand. The servo price at which AhaRobot falls under 5,000 dollars is then 14.83, not 15.34.

**Track orders, 26 December 2026, 15:35 UTC (lead), after the sixth round of package 4 was merged (`a28ed60`).** Merge `integration`.

- **The arm.** The separate reader still allows plugging in and torque, by the page of this commit and the conditions in `STATUS.md`. New: the labels of all seven servos are read before the
  supply goes on for the first time, because the only data sheet found for the three large ones says 6 to 9 V.
- **Forecast.** Hash `8a61d0b5`. The made-up servos now follow published measurements: block 356, plate 183, spoon 120 of 400. Nobody quotes 398, 364 and 390 any more, and the clips
  `6-mock-block` and `6-mock-spoon` are drawn again after the next round.
- **Known gaps:** a wrist roll whose frozen encoder flickers by 3 or 4 ticks, short bad contacts, and freezes in the first two seconds with torque. The next round (running) works on them.

**Track orders, 26 December 2026, 18:20 UTC (lead), after the licence and the films of the newest design were merged.** Merge `integration`.

- **Others' work.** New code, tables or drawings from outside go into `NOTICE` in the same commit. After the claim is read, `robot/pendulum.py`, `robot/elastic.py` and `robot/shaft_stop.py` get one line
  each that names BAM and says what was changed.
- **Package 3, printed hand.** In the filmed mug run (dev150 request 1, known, `firstbuild`) the slim hand stayed 2.30 to 2.45 mm less open than planned (104 mm) during all three edge touches, where
  `score/observe.py` allows 2 mm, so touches of 0.7 to 0.9 N failed it. The limit stays. Find out how often this happens in `p3i-score` before anything is changed.

**Track orders, 27 December 2026, 00:05 UTC (lead), after the claim list was read and package 6 was merged (`843ad5a`).** Merge `integration`.

- **The freeze is over.** `score/ plant/ control/ robot/ rig/ fable/ bodies/ native/` may be changed and merged again. The two checkers of the claim work from `2133793`, so nothing here disturbs them.
- **The claim** has run: 900 of 900 jobs, none broke off. Nobody quotes its numbers as verified before `STATUS.md` does. By the fixed order, two of the four comparisons stand; a gain over `p3d-steps` in
  delivered with touch is not claimed.
- **Printing waits.** Nobody prints coupons before the round on the force sensor seat (`int-pkg5`) has been read and `STATUS.md` says that the plates are still right.

**Track orders, 27 December 2026, 01:30 UTC (lead), after the force sensor concept was merged (`f8f282d`).** Merge `integration`.

- **Printing.** The coupon plates may be printed by the page in `work/print/hand`: a separate reader exported them again, 58 of 58 STL files identical. This ends "Printing waits" above. No whole hand and no part
  of the wrist.
- **Force sensor.** It sits in the wrist behind the palm, not in the palm. `hardware/hand/wristcad.py` and `cell.py` are a calculated concept. A wrist as drawn weighs 433 g in the part that pitches, the simulated
  robot has 92 g there, and its force reading is an ideal one. Say so beside every result that depends on the feeling, gentle, edge or guard steps.
- **The claim on `once01` is verified** (two separate agents, 27 December). Quote it from `STATUS.md`, with its limits. `once01` is a development set from now on (`score/scenes/once01.json`): the next claim needs
  a new once set. `score/results/once01-r4.csv` has one row per run.
- **Package 5, running:** a lighter and simpler unit, the rest of the wrist, and the cost of weight and of an honest sensor in simulation (branch `int-wristsim` in `work/check2`). It may add options, off by default, to
  `robot/package.py`, `robot/machine.py`, `rig/g7.py` and `score/run.py`. Package 3 leaves those four files alone until then, or tells the lead.

**Track orders, 27 December 2026, 17:45 UTC (lead), after the seventh round of package 4 was merged (`0dee9e4`).** Merge `integration`.

- **The arm.** The separate reader still allows plugging in and torque, for the owner alone, by the page of `e4b6561` and the conditions in `STATUS.md`. Forecast hash `0968c80f`.
  For a plate in the jaw 900 mm stay free all round and up (`setup.FREE_PLATE_MM`): stretched out, the model reaches 762 mm and 852 mm up.
- **Whoever edits `arm/`** runs all of `tests.test_arm_safety` and `tests.test_arm` before a reader sees it. On 27 December the lead ran only the tests of the page, and a variable named like the function `near()`
  would have made every stop end in a TypeError instead of its reason. The separate reader found it.
- **Three decisions of the lead.** (1) A round plate that stands but has turned about its own axis counts as standing on the real arm too (`trial.ROLLS`), because that is what the screen asks the owner. Quote 295 of
  400 only together with 183 by the old rule. (2) The plate waits only for the block to land within 15 points of its forecast. (3) The wooden spoon with a 15 mm handle, gripped high and played without feeling for the
  table, may be used after block and plate, with a forecast of its own (`python -m arm.predict jobs --feel no`). If an encoder freezes just above the table, it can press with up to 51 N instead of 20.
- **For the next round of package 4, not urgent:** `_alike` in `arm/robot.py` says "has changed its reading" of an encoder that stood still; the note in `arm/results/shake.json` is out of date.
- **Queue.** `simq submit` refuses another `--priority` for a batch that exists (since 28 December; before, it ignored it). Only the lead moves a list. Short lists go before long ones: put lists of at most 60 jobs under two minutes at 25, long arm lists at 26.
- **The wrist's size and the planner.** `settings()` in `fable/world.py` has to hand `wrist_case` on. The lead adds it after packages 3 and 5 are merged, because package 3 changes the same line.

**Track orders, 27 December 2026, 19:30 UTC (lead), after the study of the camera's failures.** Nothing of it is merged or checked in full.

- **Package 3, next round, after the printed hand is merged.** The brief is `rank.brief_for_package_3` in `work/briefs/camera-failures-27dec.json`, the code lies on the local branch `int-study8` (`7e5c57c`). Five switches, off by
  default, in this order: `force` (22 N round, 11 N dishes, 16 N bins, camera only), `unfold` asked first, `stroke`, `walls` only with the repair of `edges()`, `stem`. Each is tried on fresh requests that a committed rule
  draws. Put together from several batches it gives once01 137 of 150 at `mid` and 127 as a first build. That is no run result: nobody quotes it outside this file.
- **Lead decisions.** No second depth frame in that round (`sight`); it is looked at again only if `mid` misses on the new set. No `narrow`. Beside every number won with `force`: no article can break in the simulation, so 22 N on a
  thin cup is untested.
- **Targets of the next claim**, named before the set is drawn: camera at least 135 of 150 at `mid` and 113 of 150 at `firstbuild`, delivered with touch, on `once02`.
- **Reserved scenes.** On 27 December a text search with the pattern `fable/*.py` ran over `fable/holdout.py` too and printed nine lines of code about side panels, no scene, no seed and no result. Name the files, or leave that one out.

**Track orders, 27 December 2026, 20:20 UTC (lead), after round 5 of package 3 was merged (`2d914fb`).** Merge `integration`, then `bash native/build.sh --strict`.

- **Text from files never goes unquoted into a shell line.** Pass a file by its name, or quote the value. On 27 December this whole file ran as shell text: one command in it was real, a push of `integration`, which moved
  origin from `e66e96d` to `2d914fb`, the lead's own merge, before its tests had ended. A replay without any program showed that nothing else ran. Nothing was taken back, because that would rewrite history.
- **Printed hand.** Its bodies.settings name `closing`, and every program waits that long. Lists with a printed hand from before `2d914fb` don't describe it any more; `p3j-score2` is the count of the merged hand.
- **Planner switches on other bodies** (`bodies/trial.py`): all of them on a flat body with both controllers, those of SWITCHES on aharobot with the exact room only.
- **Real load cell.** The rule for a stuck cell in `control/cells.py` needs steps of at most .01 N and a new value every 12.5 ms. With steps of .1 N or ten values a second it would stop every run. Whoever chooses the converter reads that first.

**Track orders, 28 December 2026, 01:50 UTC (lead), after the films (`3628d0f`) and the wrist (`014f21a`) were merged.** Merge `integration`, then `bash native/build.sh --strict`.

- **Wrist.** Drawn, calculated, unreleased. The older figure "433 g against 92 g" belongs to the first concept; quote masses from `hardware/hand/manifest.json`. Its options in the simulation are off by default. A branch `int-wristplan` (work/check2)
  now hands `wrist_case` to the planner: nobody else touches the list of keys in `settings()` of `fable/world.py`.
- **Outdated hands in films.** `python -m film check` compares the hand of a record with today's. What changed between `050c900` and `2d914fb` is how far the printed hand opens; its closing time was the same.
- **For package 3, not urgent.** In the filmed hand-over (dev150 request 25, printed hand) the box is set down with 16.6 N, above 10 N for 232 ms, against 11.6 N before the hand's repair. One run each. Look at it in `p3j-score2`.
- **Spoon on the real arm.** The film round found again what `attempts.jsonl` has since `89fb315`: feeling calls a table in free air. The option `patient` helps and presses harder; the way for the first day is the thick handle without feeling. No new round for it.

**Track orders, 28 December 2026, 08:30 UTC (lead), after round 6 of package 3 was merged (`d3637ed`).** Merge `integration`, then `bash native/build.sh --strict`.

- **Second candidate.** `plant/candidate6.py`, name `p3j-r6`, camera only. Its counts (mid 275, first build 258 of 300) come from the two development sets on which its steps were found: nobody quotes them as a gain or a forecast. Only
  `unfold` is shown on fresh requests. `known` keeps the planner of round 4.
- **Say beside it:** delivered runs that press above 10 N went from 60 to 110 of 1,200; the guard would have stopped 20 of the 1,200 runs, 2 of them delivered, so it stays watching only; `unfold` doesn't hold under errors larger than a first build
  (`rough` 3 of 9 requests).
- **The next claim** is read on two new sets together, `once02` and `once03`, 300 requests, because one set of 150 would often be too small for the expected gain. The plan of evaluation is being written in work/pkg3 before the sets are drawn. This
  replaces the targets of 27 December: 270 of 300 at `mid` and 225 of 300 at `firstbuild`, the brief's 90% and 75%, reported as reached or missed. Only the lead draws and opens a set.
- **Plans of two hands** (int-study9, `8c52895`, work/claim1). A separate agent recounted it. `far` of `feel` (the hand goes over the dish and touches farther out) wins bowls that no hand can feel for, but at most 2 of the 300 development requests
  as a first build, and it needs 10 s more in `plant/attempts.py`. It stays out of this claim. If it is built later: two switches, the first acting only where no place is found today. The choice by rating (`spare`) is not built.

**Track orders, 28 December 2026, 10:00 UTC (lead), before `once02` and `once03` are drawn.** Merge `integration`, then `bash native/build.sh --strict`.

- **The claim** is the sentence SAY in `plant/claimed6.py`: three comparisons in a fixed order, camera, delivered with touch, 300 requests, read from the batches `once02-r6` and `once03-r6` together with
  `python -m plant.claimed6 read once02-r6 once03-r6`. A separate agent read plan, lists and reader twice and says "ready to freeze". The frozen commit is the one that brings the drawn sets into `score/scenes/index.json`.
- **Nobody reads one of the two batches alone,** with `score.table` or anything else, and nobody reads either before both have finished.
- **A job without a result after one retry counts against the candidate:** not delivered if it is the candidate's of round 6, delivered if it belongs to base or round 4, known included. The first two tries decide.
- **A program that breaks inside a finished job is a failure of its side,** as in every table. It is named, and the comparisons are printed a second time as if those of base and round 4 had delivered. Runs with the cause `controller`
  (cut short, not broken) are looked up in `score.table` afterwards and named too.
- **Nobody merges** a change to `score/`, `plant/`, `control/`, `robot/`, `rig/`, `fable/`, `bodies/` or `native/` into integration before the claim has been read. Drawings in `hardware/` may be merged. `int-wristplan` waits.
- **Queue.** The `pkg5-*` lists of the robot as designed run first, then the claim, then the body comparison. Nobody adds a list above priority 26 until the claim has finished.

**Track orders, 28 December 2026, 22:00 UTC (lead), after the claim on `once02` and `once03` was read and checked.** Merge `integration`, then `bash native/build.sh --strict`.

- **The claim is verified** (two separate agents, 28 December): all three comparisons stand. Quote it from `STATUS.md`, with its limits. `score/results/claim-r6.csv` has one row per run. `once02` and `once03` are development sets from now on:
  the next claim needs new once sets, which only the lead draws and opens.
- **The freeze is over.** `score/ plant/ control/ robot/ rig/ fable/ bodies/ native/` may be changed and merged again, one track at a time, by the lead. `int-wristset` comes first.
- **Runs that the controller stopped itself** (cause `controller`), named as the plan asks: round 6, once02 1 and once03 16, both mugs, 5 runs; round 4 with the camera the same two and the plates once02 3 and once03 3, 13 runs; known once03 16, 76 and 79, 4 runs.
  None of them is a win of (2) or (3).
- **Next round of package 3, two aims.** (1) What still fails with the camera in unfamiliar rooms and can be won: 22 of the 29 refusals have no plan even with the exact room, so they are looked at last. (2) Pressing: a new candidate may not press
  above 10 N in more delivered runs than round 6 does (93 of 1,200 on these two sets), and a step that lowers that number without losing a delivery is a gain too. Steps are found on the four open sets (dev150, once01, once02, once03) and tried on fresh requests that a committed rule draws.
- **Beside every number of round 6:** 22 N on round articles, and nothing can break in the simulation.

**Track orders, 29 December 2026, 06:30 UTC (lead), after the wrist (`ca783dd`) was merged and the four studies for round 7 of package 3 have reported.** Merge `integration`, then `bash native/build.sh --strict`.

- **Robot as drawn.** Printed hand, drawn wrist, honest sensor, controller of round 4: 200 of 240 development runs against 214 with the simpler robot, 41 of 60 against 47 on fresh requests. Quote it beside every number of the simpler
  robot that is meant to say something about the design. One request won or lost by half a millimetre of a box says nothing: judge a part of the wrist by many requests.
- **Round 7 is built** by the brief `rank.brief_for_package_3` in `work/briefs/round7-studies-29dec.json`, in work/pkg3. Nobody quotes the sums of the studies (firstbuild 529, mid 547 of 600) outside this file: they were never run together and were
  found on the same requests.
- **Lead decisions.** (1) A new public development block with seeds from 70,000,000 to 79,999,999 may be drawn, by a rule committed first; package 3 may add it to `score/sets.py`. (2) `reread` with `upward` may take the
  underside of a shelf board as level behind its front edge with nothing hanging lower, and the sizes of canisters and jars from the simulated kitchens. That is an assumption about kitchens like `tops`: it is named beside every number, and the
  counts are also given without the requests on which it acted. (3) Steps that act on different tasks may be tried at the same time. Each step gets one trial on fresh requests with the bar written down before, and no second form on them.
  (4) The candidate is also run on the robot as drawn before it is frozen, against round 6 on the same robot.
- **Bars of the full list** on the four open sets, 600 requests, camera, delivered with touch: firstbuild at least 513 (round 6: 493), mid at least 538 (530), none at least 548 (548), firstbuild-high at least 511 (511), and delivered runs above 10 N
  at most 93 of 1,200 on once02 and once03 and at most 110 of 1,200 on dev150 and once01. It is a gate and no claim.
- **Price.** The robot as drawn costs 6,953 dollars with 10% reserve, not 5,638: the older sums left out the force sensors and most of the wrist. No servo price brings AhaRobot with two arms under 5,000 any more, so 14.83 and 15.34 above
  are out of date. The rule of the brief is meant for two arms (lead): hand-overs, bins, bowls and plates need both.
- **What the hand can't do.** 10 of the 20 unfamiliar shelves have an opening below 177 mm, which this hand can't enter in any pose, because the belt case stands 154 mm above the pitch axis. That is for a later drawing of the hand, not for the controller.

**Track orders, 29 December 2026, 09:40 UTC (lead), after the body decision (`fb13ccd`) was merged.** Merge `integration`.

- **The body is decided on paper:** our own, `outboard155`, two arms, nothing is bought. `python -m bodies.decision` prints it. AhaRobot is out by its price; by its count only just (128 of 150, line 130), so nobody writes that it is the worse robot.
  No further list on other bodies: `p6-xle2-known` was cancelled because no result of it could move the decision.
- **If the price ever lets AhaRobot back in,** the same squeeze on dishes for every body, on requests nobody has used. The trial runs behind the 131 lie in `work/briefs/chk6e-29dec`.

**Track orders, 29 December 2026, 09:50 UTC (lead), after the first three trials of round 7 (press out, dry and carton stay).** For the writer of the second trials and everyone after. They override your prompt where they differ.

- **press stays out.** Delivered runs above 10 N fell from 23 to 16 of 80, and the bar allowed 15. The bar was written before, so nobody moves it, and no repetition with other errors brings the step back.
- **A second attempt, `press2`, comes first,** before far, near, over, both and shelf (owner's rule: three honest attempts with different ideas). It has to differ in the idea, not in a number: start from why the bin fresh7 142 presses only with the step (held loosely it
  hangs lower and askew) and why nothing fell at firstbuild-high (7 to 7). Find it on the 20 requests of press and on the four open sets. Then write question, settings and expectation into `plant/plan7.json` and commit them before a fresh request is planned. One trial on 20 requests
  that no step has run, on top of what stayed, with the bar of press word for word. If it misses too, a third attempt only with another new idea and unused requests; else the line rests for this round.
- **What needs press may stand on `press2` instead.** If neither stays, far, near, over, both and shelf are out of round 7, as the brief says. Their own bars don't change.
- **Say beside it** that two forms were tried. The gate on 600 requests and a claim on unseen sets decide, not this trial.

**Track orders, 30 December 2026, 00:10 UTC (lead), after round 7 of package 3 was merged (`1314933`).** Merge `integration`, then `bash native/build.sh --strict`.

- **Candidate 7** (`plant/candidate7.py`, `p3l-r7`) is round 6 with dry, carton, loft, deeper and spoon. It is not verified and nobody calls it the best controller: that is round 6. Its gate list of 600 requests is running and is expected to miss the bars of 29 December, which were set for a
  longer list of steps. A gate missed is a gate missed: no bar moves.
- **Pressing:** two forms failed on fresh requests, press (23 to 16 of 80, 15 allowed) and press2 (16 to 11, 10 allowed). Owner's rule: three honest attempts with different ideas before a line stops. Five studies and a judge prepare round 8 (`int-study13` to `int-study17`, `int-judge8`).
- **The count of presses stays as it is,** although a contact of a dish's foot that points downwards counts twice in it. A second figure may be recorded beside it. No verdict, bar or published number changes by it.
- **The cross-machine check has passed:** 442 of 443 rows equal, bar 435 (`python -m score.reproduce compare ramp-csv01`). Package 1 has nothing open.
- **Films** follow the claim of round 6 since `986601f` (30 December, 03:50 UTC), and the table on `once01` is out of STATUS.md. For the next film round: the cards call the simulated force sensor "perfect", but it has noise, steps and a delay, only no drift; "about 51 kg" in `8-new-design` is the robot with the simple wrists, 52.5 kg with the drawn ones; the switch names in the small print mean nothing to a stranger. `takes/` and `picks/` of the mock arm hold home paths, so never hand out the whole folder.
- **Package 2, not urgent.** A box that falls 16 mm between two hands and is caught with a finger still touching counts as no drop (dev150 request 25, round 6 on the robot as drawn). `once02` and `once03` have a few delivered runs of the kind, 9 to 25 mm. No verdict changes; name it under known limits in `score/verdict.py` at the next change there.

**Track orders, 30 December 2026, 16:00 UTC (lead), after the five studies and their judge for round 8 of package 3 have reported.** Round 8 is built, in work/pkg3, by the brief `rank.brief_for_package_3` in `work/briefs/round8-studies-30dec.json` (`int-judge8`, `e4a69c9b`). These orders override the brief where they differ.

- **Leaves.** L1 to L5 of the brief are given, with these conditions.
  - **L1, `sight`** (one more frame of the robot's own depth camera during the run; the robot sees where its own hand is). The condition of 27 December is met: mid missed, 255 of 300 where 270 were wanted. Before a fresh request is planned, package 2's check of the second frame
    has to pass with planted leaks, and a separate agent traces every input that `control/sight.py` and `control/nearer.py` read. Until both have passed they stay in `STUDY`.
  - **The error is a shifted camera in the simulator, and sight cancels a shift exactly.** On a real mount a turn of half a degree does as much. So every count of sight stands beside the count with the turned camera (`firstbuild-turned`, `mid-turned`), in the same sentence, and the gate asks for 513 of 600 with both.
  - **What sight takes for granted is tried too,** on requests already used, before the freeze: a hand of which the camera loses most points (black or glossy), and a hand whose shape is 2 mm off the model. Counts beside the others, no bar.
  - **L2, `nearer`:** the floor up to 0.30 m farther in is taken as free. That is named beside every number, and counts are also given without the requests on which it acted.
  - **L3, the bar for refused requests:** the old sentence is read and printed as well. This bar was written with the development counts known (4 of 27); say so beside it.
  - **L4, `bins`:** the third trial against pressing, for bins only, with the bar of press word for word. It is no new idea. If it misses, the line rests after a separate agent has read the log and looked for an untried one.
  - **L5, `both`** without press2: yes, with sight in the base arm.
- **Shelves keep `edge` and get no second look.** Out for good, by the studies: shelf, far, over, upward, level, under, turns, overlap, slant.
- **`int-study13` must not be merged as it is:** its setting `gentle.deep` took the place of an older one of the same name and changed every hand-over with all switches off. `int-judge8` holds the repair. Every comparison "with everything off" holds at least four hand-overs from now on.
- **The count of presses stays.** The study of the measure found that the simulator (MuJoCo 3.3.7) sometimes turns a contact under a flat foot the wrong way, which the count adds up: 47 of 65 counted presses of dishes in the grip were no net push. The scales of study 14 may be stored beside it, never in its place.
- **No bar moves.** The bars of 29 December for the 600 open requests stand. `p3l-r7` (candidate 7) runs on at 26 and is read once, when it is finished; short lists of round 8 go at 25.
- **The robot as drawn** has a part of its own (`lower`, `feel.give` with `wipe`, a longer `Share`), only when the queue has room, never mixed into candidate 8.

**Track orders, 31 December 2026, 12:30 UTC (lead), after round 8 of package 3 was merged (`56e42c88`).** Merge `integration`, then `bash native/build.sh --strict`.

- **Candidate 7's gate is missed,** read once: firstbuild 510 of 600 (513 asked for), mid 533 (538), delivered runs above 10 N on dev150 and once01 111 of 1,200 (110). No bar moves. Round 6 stays the best checked controller.
- **Round 8.** Two steps stay, each by its bar on fresh requests: `sight` (firstbuild 50 to 54 of 56, turned camera 50 to 53; the wins are 5 requests against 1, so no gain is proven by it) and `bins` (delivered runs above 10 N 16 to 5 of 80, turned 9 to 5 of 40).
  `near` and `nearer` missed their bars and are out, `both` found no plan and is not shown. **Candidate 8** (`plant/candidate8.py`) is candidate 7 with the two. Its gate lists `p3r-r8` and `p3r-r8-turned` run at 26; only the lead reads them, together, when both are finished. It is not verified.
- **The line on pressing goes on:** its third trial met its bar, for bins.
- **On the robot as drawn candidate 8 is worse without injected errors,** 48 of 60 against 51 for rounds 6 and 7, and better as a first build, 50 against 45 and 46 (turned camera 48). The cause is a wrong first look that the rule of 8 mm keeps: over round 8 the refused second look was nearer to the truth in 58 of 61 cases.
- **Leave for one second form of `sight`** (round 9, running): found on used requests, judged, built off by default, traced again by a separate agent, then one trial on requests nobody has run, on both robots, with bars written before. Candidate 8 keeps its results bit for bit.
- **The goal of a hand-over stays as the scorer has it,** although it moves against a sideways shift of the scene (`destination()` in `robot/home_motion.py`): a run can miss it by about twice the shift through no fault of the hand. Changing it now would move every published count. It makes hand-overs look worse, never better.
- **What the check of the frames can't see** stands in the header of `score/looks.py`. Whoever changes `plant/frames.py`, `plant/attempts.py`, `score/run.py` or `score/controllers.py` has the trace repeated by an agent who did not write the change.

**Track orders, 1 January 2027, 02:15 UTC (lead), after the gate of candidate 8 was read once** (`p3r-r8`, `p3r-r8-turned`, commit `3c7a9a607`, kept in `plant/jobs/r8/candidate8.json`).

- **Candidate 8 misses two of its seven bars,** round 6 against candidate 8 of 600: firstbuild 493 to 527 (513 asked for, met), firstbuild-turned 493 to 507 (513, MISSED), mid 530 to 535 (538, MISSED), none 548 to 549 (548, met),
  firstbuild-high 511 to 522 (511, met); delivered runs above 10 N on once02 and once03 93 to 51 of 1,200 (93 allowed, met), on dev150 and once01 110 to 39 (110, met). No bar moves and candidate 8 is not claimed. Round 6 stays the best checked
  controller. The two lists are read, so their runs may be used for studies now.
- **The second form of `sight` (round 9) is out:** on 40 fresh requests it halves the hands that stand more than 4 mm off (170 to 78 of 459, turned camera 86 to 50 of 153; not on plates, 14 to 17 of 36), but misses the bar on deliveries by one run and
  the bar on presses by four. It stays in the code, off. Hands that stand nearer did not deliver more. Known cause of its wrong hands beside dishes: it reckons the play of the joints from the program and not from the commands that were sent.
- **Leave for round 10:** one step for each of these losses of candidate 8, each found on used requests, each with a trial of its own on fresh ones: the way in (the hand touches a tine, a sink lip or a wall), dishes that slip while they are
  carried, the third and last form of `sight` (play from the commands sent), and requests without a plan or with an article that isn't seen (44 of 600 fail for that in all conditions, 19 of them shelves). Then candidate 10 and the same gate with the same bars.
- **The goal of a hand-over still stays as the scorer has it.** Five of the 23 first builds that candidate 8 loses but delivers without errors are hand-overs, four let go 25 to 34 mm from that goal. No step may aim at the scorer's goal to get round this.

**Track orders, 1 January 2027, 20:15 UTC (lead), after round 10 of package 3 was merged (`0f746d8f`).** Merge `integration`, then `bash native/build.sh --strict`.

- **`look` is out.** One trial, 54 fresh requests, candidate 8 to `look`: in tight furniture 225 to 234 of 270 runs delivered (met), elsewhere 215 to 215 of 216 (met), delivered runs above 10 N 8 to 14 of 486 where 4 more were allowed (missed). There is no
  candidate 10 and no fourth form of sight: `second` and `sent` stay in the code, off, and no later step contains them. Candidate 8 keeps its two missed bars, no bar moves, and round 6 stays the best checked controller.
- **Round 11** looks at four things, each with a worktree of its own: (1) a small move back and forth that takes up the play of the joints before the last look, so that the entry doesn't push the hand aside; (2) where on the rim a dish is held, because 12 of 13
  dishes lost on the way were held on the near half; (3) the robot as drawn, which strikes a side return with up to 404 N on 3 of 54 fresh requests without any injected error, and fell over once in 972 runs; (4) a separate agent reads the whole log
  and the failed runs for ideas that nobody has tried, as the owner asks before a line stops, and tries the best one.
- **Leave for a second public block, `fresh8`,** kind "public", up to 500 requests, seeds from 75,000,000 to 79,999,999, drawn once by a rule that is committed before the first room is made, like `fresh7`. It is for trials of development and never for a claim.
  The tight requests of the older blocks are used up, and trials that are too small stop good steps by chance.
- **Size of a trial.** Before it is drawn, a step as good as on the used requests has to pass all its bars together in at least 7 of 10 cases, and a step that changes nothing has to fail the bar of its gain in at least 9 of 10. If the groups are too small for that, they are made larger,
  up to 480 jobs. This holds for new steps only. It doesn't reopen one that is out.
- **The robot as drawn** may get repairs of its own in the planner or the robot model. If one is a plain fault (the planner doesn't know a part that the robot has), it is repaired and named as such. The simple robot's stored results stay bit for bit.

**Track orders, 2 January 2027, 04:40 UTC (lead), after round 11 of package 3 was stopped by its judge** (answers in `work/briefs/round11-2jan.json`, log lines 366 to 382). Merge `integration`.

- **No step of round 11 stays and no fresh request was used.** Taking up the play of the joints (`takeup`) put the hands nearer, 4.4 to 2.9 mm, and lost 14 runs against 6 won on its half check; moving the whole robot for the correction (`whole`) won 5 and lost 6; no rule for the place on the rim held.
  Their code stays on the local branches. `fresh8` is not drawn yet.
- **Two lines of package 3 rest now,** after a separate agent read all 365 lines of the log and the failed runs, as the owner asks. **Better hands by sight:** five forms and `takeup` and `whole` after them; hands that stand nearer don't deliver more. The one new idea left (reckon the corrected way ahead and take another
  only where it would touch) is worth 2 to 4 of 600 as a first build and nothing at mid, so it can't close the two missed bars. **Pressing:** nothing new found. Round 6 stays the best checked controller, and candidate 8 the newest, with two of seven bars missed.
- **A fault of the robot as drawn.** Its camera sits on the right post, and its own right hand and wrist hide the face of the side return there. The planner then takes that place as free: of 64 used requests where the return is hidden, candidate 8 has a plan for 59 and strikes the return on 16, with up to 726 N, without injected errors too.
  `uncover` (a second frame with the arm lowered) ended every strike and won 25 runs and lost none on 45 requests, but missed the rule on presses that the judge had written before (4 to 9 of 135, 3 more allowed): out. The rule stands. The fault stays open, and it has had one attempt.
- **Round 12, for the robot as drawn alone:** (1) the camera or the arm stands so that the first frame sees past the own hand, another idea than a second frame; (2) the robot stops when its arm meets something, and goes slower where nothing was ever seen; (3) what keeps it from falling over, as drawing, price and simulation. The simple robot keeps
  its stored results bit for bit. `uncover` may run beside (1) as a comparison, charged with the true 8 s for the way of the arm and not 4.
- **How presses are counted in the trial of a repair** (written before any run of round 12): delivered runs above 10 N are compared among the runs that both sides deliver, with room for chance, and of the newly delivered runs at most one in five may be above 10 N. The plain difference is printed beside it. Otherwise a repair is punished for each run that it saves.

**Track orders, 2 January 2027, 05:45 UTC (lead), wording put right at 11:30 UTC: candidate 8 is claimed after all.** Written before any set is drawn. Who decided what: the plan of 31 December allowed the claim only if all seven bars of the gate were met, and on 1 January, after the gate was read, the lead wrote here that candidate 8 is not claimed.
On 2 January the lead proposed it all the same and asked the owner twice, the second time with the words "Do you want me to run that final check of round 8 against round 6 on new unseen requests?", with both missed bars named in the same message. The owner answered: "Let's check round 8, it seems better despite not hitting targets no?" So the lead spends the sets, with the owner's agreement.

- **The gate stays missed.** Candidate 8 met five of its seven bars and missed two (firstbuild-turned 507 of 513, mid 535 of 538). The bars were the lead's own filter for spending unseen requests, and the lead has dropped that filter after the gate was read, with the owner's agreement. Both are said beside every result of the claim. The sentence `only_if` in
  `plant/claim8.json` is replaced by this decision.
- **The claim.** Candidate 8 against round 6, camera, the simple robot of the tables, four new once sets read together, `once04` to `once07`, 600 requests, all six conditions, sign test by request, two-sided, 5 percent, in this fixed order; the first that doesn't come out ends the list: (1) firstbuild, delivered with touch;
  (2) firstbuild, delivered with touch and no press above 10 N; (3) firstbuild-turned, delivered with touch; (4) mid, delivered with touch.
- **The order was changed on 2 January,** after the gate was read and before a set exists: firstbuild-turned stood second in the plan of 31 December. By the gate (46 won and 12 lost, 85 and 19, 34 and 20, 16 and 11 of 600, in the new order) the four come out alone in about 97, 99, 45 and 19 of 100 claims. So (3) and (4) are more likely not claimed
  than claimed, and the turned camera's count stands beside (1) in the same sentence, whatever it is.
- **Targets, reported as reached or missed and no test:** those of the brief, mid at least 540 and firstbuild at least 450 of 600, and our own of 31 December, firstbuild at least 510.
- **The robot as drawn is not part of this claim,** because round 12 changes it. On 60 development requests candidate 8 delivers fewer there without errors than round 6, 48 against 51. That is said beside the result too.
- **Freeze.** From the draw until the claim has been read nobody merges a change to `score/`, `plant/`, `control/`, `robot/`, `rig/`, `fable/`, `bodies/` or `native/` into integration. Round 12 works on in its own worktrees. Only the lead draws, claims and opens the sets, and nobody reads one of the four batches before all four have finished.
  Lists of the claim run at priority 26, those of round 12 at 25.

**Track orders, 2 January 2027, 17:00 UTC (lead): the small corner wheels become part of the robot as drawn.** The owner, on the lead's offer "small corner wheels, the push that tips it rises from 42 to 97 N, about 51 dollars": "That sounds worth it for the small corner wheels". That is a decision about the design. Nothing is bought, printed or built.

- **What the offer left out,** found in study 30 and told to the owner now: in the 22 hard runs only the rear pair ever carried; the front tube struck the counter in 5 of 21 of them, with up to 2.6 kN where the hardest hit had been .8; a 3/4 inch front tube bends under the hardest landing (965 N), and that is more than the caster is rated for standing; thresholds,
  carpet, cables and a real floor were not tried.
- **The design pass** (branch `int-feet` from 16316b52, `work/check4`): four wheels stay the aim. It settles tube and bracket, where the front pair sits so that it strikes nothing that the robot did not strike before, the gap to the floor, and the robot with the camera of round 12 behind the middle. If the front pair can't be made to work, the rear pair alone goes
  back to the owner with its smaller gain (55 N at 1.05 m, 21 dollars), because that is another bargain than the one agreed to. So does a price above 75 dollars.
- **`DESIGNS["drawn"]` keeps its meaning,** because stored results stand on it. The wheels stay a design of their own until the next candidate for the robot as drawn is put together. The bill of the decision ($6,953) changes once, together with the camera of round 12 if that passes, and not before the claim of candidate 8 has been read (freeze of 05:45 UTC).

## Standing limits

No purchases, no paid compute, no upload of private data, no hardware motion
started by an agent, no driver or system changes, 80 GB normal storage budget, and
no use of either branch's reserved evaluation scenes. Never describe a simulated
result as a real one. Give counts with denominators, and say which rooms and which
controller.

## Workspace (copy into every agent prompt)

Start the session in the parent folder on the Linux laptop (owner answer 1).
**Copy this section into every agent's prompt.**

| Folder | Use | Agents may write? |
|---|---|---|
| `humanoid/` | The owner's checkout. Source of both development branches | No, leave its files and current branch alone |
| `bimanual-fold/` | Arm models, calibration, camera, safety loop, gripper | No, read-only |
| `robot-sim/` | Arm bridge and its mock driver, branch `feat/bimanual-fold` at `7ef1a21` or later | No, read-only |
| `work/` | All new work, one git worktree per track | Yes |

**First step, once.** Both development branches merge without conflicts:

```bash
git -C humanoid fetch origin
git -C humanoid worktree add ../work/integration -b integration origin/codex-development
git -C work/integration merge --no-edit origin/fable-development
```

- **Check for unpushed work first.** If a local development branch is ahead of
  `origin`, build from the local one. List any uncommitted files in `humanoid/`
  or `bimanual-fold/` in `STATUS.md` and don't touch them.
- **Replace the merged `CLAUDE.md` straight away.** It comes from Fable's branch
  and says to work only on `fable-development`. Write a short one with this
  section, the checked owner decisions and the standing limits.
- **Give each track its own worktree** after that commit, for example
  `git -C humanoid worktree add ../work/pkg3 -b int-pkg3 integration`. Don't use
  Claude Code's built-in worktree isolation: it starts from `main`, which has
  neither branch's work. Track branches stay local.
- **Reuse from `bimanual-fold` by copying** the needed files into
  `integration`, with the source commit and licence notices kept. Don't commit
  to that repo or change its models, held-out seeds or records.
- **Keep the environments separate.** `humanoid` uses Python 3.10 and MuJoCo
  3.3.7. `bimanual-fold` uses Python 3.12 and MuJoCo 3.7.0. Copied arm models
  must be rechecked in 3.3.7. Don't upgrade `humanoid` to match.
- **Existing work counts.** Before writing something new, search both branches
  and `bimanual-fold` for it, and say in the commit what was reused.

**Before starting:** if `robot-sim/` is missing, build
package 4 up to the bridge, note it in `STATUS.md` and carry on.

## Shared pieces (fixed before the tracks split; change only through the lead)

- `rig/api.py`: one robot interface. `reading = robot.step(command)` is the same loop on the
  simulated robot (`rig/g7.py`), the mock arm and the AM-ARM200. Controllers get a
  `RobotSpec`, kinematics and readings, and nothing else.
- `control.make(prog, spec, kin, **options)` builds every controller. Options are off by default.
- `rig/record.py`: `run/1` for one finished trial (what a simq job returns) and
  `robot-run/1` for the time stream of a trial.
- `python -m simq --help`: submit, status, wait, results, cancel, retry, smoke. Jobs run from a
  commit, so commit on your track branch first and submit from there. The lead runs the queue.
- **The queue runs four workers since 23 December 02:10 UTC** (CPUs 16, 20, 24, 28; about 20 familiar-room runs
  a minute). Smoke runs use CPU 22. Don't pin anything heavy to CPUs 16 to 31. A full GPU load halves that rate.
- **Faster runs, same results.** `G7Robot(..., stepper=rig.g7.STEPPERS["c"])` runs the compiled stepper. A
  separate agent found it bit-identical on 48 of 48 pairs in familiar and unfamiliar rooms, so use it for
  every batch. Check that each row's `stepper` is exactly `c`: anything else ran on slow Python. Merge
  `integration` into your track first, then run `bash native/build.sh --strict` once (the built files moved).
  `rig.planner.accelerate(skill)` finds the same program or refusal (a separate agent: 163 of 163, body `outboard155`)
  in about a fifth of the time; bowl, plate and bin gain nothing. `score.run` uses it by default.
- MuJoCo 4.1.0 is not used for scores or development runs, on the CPU or the GPU. 3.3.7 on the CPU is the reference.
- `rig/legacy.py` and `score/reproduce.py` reproduce results older than this interface.
- Scoring leads with **delivered with touch**: right end state, no collision, drop or tip, where
  a deliberate fingertip touch on the supporting surface under the stated force limit is not a
  collision. **Delivered** (any touch counts) and **strict** (every existing gate) stand beside it.
- This laptop throttles when agents run wide parallel searches. Limit searches to the folders you
  need, never search `.local/` or `evidence/` recursively, and use `nice` for anything heavy.

## Working rules

- One writing agent per track at a time, in its own worktree. Package 1 owns the
  per-step code in `robot/`, 2 the scoring, 3 the controller and skills, 4 the
  robot interface and arm code, 5 the hand, 6 the body models. Ask the owning track
  for a change elsewhere.
- Simulations go through `simq` once it exists. Until then, one smoke test at a
  time across the whole session.
- One agent merges, one track at a time, and reruns the tests and a 30-request
  regression after each merge.
- No gain is claimed until package 2's baseline exists and a different agent, given
  only the commit and the claim, has reproduced it through `simq`.
- Stop a line of work only after **three** honest attempts without a gain, and only when nothing new
  is left to try (owner, 22 December 2026; this replaces the brief's two). Each attempt must try a
  different idea. Retuning the same idea, a run spoiled by a bug, or too few runs to tell doesn't
  count. Log every attempt in `attempts.jsonl`: track, idea, what was different, commit, batch,
  counts with denominators, and why it failed. Before a line stops, a separate agent reads that log
  and the failed runs and looks for an untried idea. If it finds a promising one, the line goes on.
- One `STATUS.md` of at most a page. Results are data files. No new markdown file
  per experiment.
- Frozen evidence under `evidence/`, `scenes/`, `fable/evidence/` and
  `cx/results/` is never edited or regenerated.
