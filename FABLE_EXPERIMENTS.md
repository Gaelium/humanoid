# FABLE_EXPERIMENTS · protocols, batches, results, failures

All batches of this line carry the prefix `fx`. Raw rows stay local under
`.local/fable/runs/<batch>/` (`runs.jsonl`, `config.json`, and the frozen
copy of the `fable/` sources that produced them). Evaluation labels:
**M** mechanical capability with accurate scene state and privileged
feedforward; **E** the same plan through the inherited degraded link (encoder
quantisation and offsets, 10–25 ms delay, 1–5 % loss, wheel odometry);
**A** autonomy from deployable observations (none run yet in this line);
**P** physical (none exists).

## 0. Standing protocol

- **Matched regression.** The 1,500 frozen G7 requests
  (`scenes/homesone.json` … `homesfive.json`: 15 tasks × 4 cells × 25) with
  the unchanged dynamics, monitors and scorer (`robot/home.py` `Task`,
  `robot/monitor.py` `Monitor`). Request identity is (task, cell, mode, seed)
  and the room digest must equal the frozen row's.
- **Credit rule** (same as the registered G7 analysis): executed, predicted
  clearance ≥ 0, scorer pass with no monitor event, and for plate, bowl and
  spoon a support-load peak ≤ 10 N. A refusal counts as a miss.
- **G7 is development data here.** Failures are inspected one by one and
  code is changed in response. No G7 number in this file is a generalisation
  claim. A fresh frozen set (new seeds, new room families, ≥ 100 requests per
  task) is required for that and will be generated after development.
- **Frozen sources.** `python -m fable.g7 --batch NAME …` copies `fable/`
  beside the batch and executes the copy; every row carries the first 12 hex
  digits of the copy's SHA-256. A batch name is never reused after a code
  change.
- **Planner refusal.** The planner refuses a request when no complete action
  keeps the required clearances. It never executes a predicted clash (the
  baseline executes its least bad candidate).
- **Known scorer properties to keep in mind** (from review of the inherited
  code): gate windows are keyed to phase names the program declares; contact
  between a carried article and the room is not a monitor event; clutter is
  static. The Fable planner checks carried-article clearance itself so that
  it does not benefit from the second point.

**Declared analysis for every matched comparison** (2026-12-13, before the
first 15-task batch): attempts are paired by request (task, cell, mode, seed)
with the control. Reported: credited counts, gains and losses separately, a
Wilson 95 % interval for each rate, an exact sign test on discordant pairs,
and a stratified bootstrap 95 % interval of the paired difference in credited
rate (10,000 draws, fixed seed 20261213, requests resampled inside each
task-by-cell stratum, one draw serving both modes). Implemented in
`fable/report.py`; tables in `FABLE_COMPARISON.md` are its output.

## 1. Baseline reproduction (2026-12-13, unmodified checkpoint)

| Check | Result |
|---|---|
| `git fsck --connectivity-only`, HEAD = `codex-checkpoint-01` = `0db3004` | clean |
| `bash scripts/setup.sh`, `bash scripts/gpu-setup.sh` | both exit 0 |
| `python -m scripts.check_cpu --workers 6` | 570 tests OK in 7.9 s |
| `python -m scripts.history_audit` | 631 configs, 319 revisions, lock digests match |
| `python -m scripts.pause_state --idle`, `python -m scripts.paused` | pass |
| `python -m scripts.verify --tracked` | pass (43 s) |
| `python -m scripts.compare_homes evidence` | 160 rows, gains = losses = 0 |
| 11 sampled exact replays (G7 pass and fail, twin, sight, readback, bump, watchdog batches) | all "Replay matches assets, outcome, events and metrics" |
| `python -m robot.storage` | policy normal; paused Codex tree 18.8 GB counted through `.local/external.json` |

Not yet reproduced: `accelerated.checks` and a GPU replay (scheduled with the
cloth work, one device worker at a time).

Re-derived from `evidence/homes*.csv`, E credited per task (same / item /
room / both, each of 25): cup 25/25/5/5, mug 25/24/9/8, bowl 24/24/3/2,
plate 22/25/1/0, spoon 25/25/7/7, block 25/25/12/9, scrubber 0/0/0/0,
drawer 25/25/22/22, cupboard 25/25/19/21, shelf 24/25/0/0,
handoff 25/13/7/5, bin 25/25/3/4, sink 25/25/0/1, rack 25/25/0/5,
palmbrush 25/25/6/5. Totals 345/336/94/94 = 869/1,500; familiar 681/750,
changed 188/750.

## 2. Stage 1 hypothesis and stopping rule (declared 2026-12-13)

**Hypothesis.** Most changed-room misses of the checkpoint are caused by the
scripted motion generator, not by the machine. A collision-aware planner with
grasp families on the unchanged `outboard155` model will raise changed-room
completion substantially without losing familiar-room completion.

**Decisive experiment.** All 1,500 G7 requests, M and E, unchanged hardware,
forward-only base, Fable planner (`fable/`). Paired against the frozen rows.

**Reading.** Changed rooms ≥ 375/750 (twice the baseline) with familiar
rooms ≥ 681/750: hypothesis supported, hardware study is then guided by the
remaining refusals. Changed rooms < 300/750: hardware dominates; move the
hardware study first. Between: report both.

**Stopping rule for stage 1 development.** Stop iterating on a task family
when its remaining misses are either (a) refusals whose witness is a
geometric limit of the hardware, or (b) fewer than 3 unexplained executed
failures per 100 requests.

## 3. Development log (chronological; every attempt recorded)

| Batch | What | Result | Note |
|---|---|---|---|
| fxdev00 (single requests) | First end-to-end plan on the refused cup request `homesone` case 2 (changed room, baseline predicted clash −41 mm) | Side grasp planned in 6.6 s. M: all task gates met but failed on `wrist_voltage`, `wrist_split` at 3.93 s | Wrist pitch asked for 80 % of modelled speed; PWM audit clipped |
| fxdev00 | Same request after limiting wrist axes to 52–60 % of modelled speed | **pass in M and E** | First controller-only gain on unchanged hardware |
| fxdev01 | cup, mug, shelf, sink, rack, M, 500 requests | **aborted at 194 rows, invalid** | Source edited while workers respawned; rows after the first 40 mix code versions. First 40 rows: familiar 19/20, changed 6/24 |
| fxdev02 | 7 single-arm tasks, M | **aborted at 44 rows, invalid** | Same contamination. Led to the frozen-source runner |
| fxsmoke | 4 requests | runner check only | Source digest recorded per row |
| fxdev03 | 7 single-arm tasks (cup, mug, shelf, sink, rack, block, spoon), M, 700 requests, frozen source `c51a42ce…` | familiar 316/350 (baseline 348), changed 190/350 (baseline 68) | First valid batch. 30 of 33 familiar losses were high-shelf transit refusals |
| fxdev04 | same 7 tasks, M and E, 1,400 attempts, structured transit detours | M: familiar 336/350, changed 199/350. E: familiar 334/350, changed 198/350 | Shelf still 17–19/25 in familiar rooms (transit), 0/50 in changed rooms (forearm height). One E-only failure (`slider_speed`, shelf item 12420637) |
| fxscreen-flatslim-01 | plan-only screen, flat forearm + slim hands, 700 requests (code of fxdev03) | planned 350/350 familiar, 219/350 changed (reference code 322, 204) | Screen predates pad-dependent grasp heights; to be repeated |
| fxscreen-flatfore-01 | plan-only screen, flat forearm | **stopped at 560 of 700 by me** (machine oversubscribed, load 47 of 32) | Not used. To be repeated with the final planner |
| single requests | Stand-off pose 0.10–0.34 m toward the robot with a straight slide to the approach pose | no effect on the five remaining familiar shelf refusals | Kept as a cheap option (order 2 of 4) |
| single requests | **Drive-in transit**: stop 0.12–0.42 m short, pose the arm in the open, advance the base with the joints held | all five familiar shelf refusals plan in 4–16 s (were refused after 80–150 s); 12420536 and 12420736 pass in M and E | Uses the base as a prismatic axis; the scorer samples parking at grip start, so the stop is still scored |
| fxdev05 | 7 single-arm tasks, M and E, with stand-off and drive-in transits, deeper pull-back carries, basin slide carry (source `fable/evidence/fxdev05.json`) | M: familiar 347/350, changed 202/350. E: familiar 349/350, changed 202/350 (baseline 348 and 68) | Shelf recovered in familiar rooms (drive-in used in 39 shelf plans). 6 executed failures, each inspected (next table) |
| fxctl-smoke01 | matched-control runner (`fable.control`, unchanged Codex controller) on 10 frozen requests | all 10 reproduce the frozen stage, clearance screen and room digest | Unit-tested on one request (`fable/tests/test_control.py`) |
| single requests | Spoon transit refusals (6 in changed rooms): approach pose grazes the worktop, so the free-space transit could not end there | all 6 plan in 0–6 s after adding a 8–30 mm rise before the approach pose; 3 executed, 3 pass | |
| single requests | Jar grasp kept below the lid | 2 of 3 shelf failures pass; the third is a collision-detection artifact (below) | |
| fxscreen-*-02 | plan-only screens of four hardware variants and the reference | **stopped by me after two variants; direction only** | The runner freezes `fable/` at launch and the tree was being edited (by me and by four parallel engineers), so the three launched screens froze three different sources (`cf589bc0…`, `f43c01a0…`, `2edfd706…`), the third in the middle of the clearance correction. flatslim planned 350/350 familiar, 264/350 changed; flatfore 350/350, 238/350 (shelf changed 42/50 and 18/50). To be repeated from one source |
| single requests | clearance query corrected (two defects, table below) | sink room 12422250 passes in E; planner, kinematics, frozen-source and control tests pass (18) | |
| fxscreen-reference-03 | plan-only screen, reference hardware, corrected clearance query, 700 requests (1,463 s, 10 workers) | planned: familiar 350/350, changed 209/350 (fxdev05 executed 350 and 203) | the correction costs nothing in coverage: 12 plans gained, 6 lost (mug room 12420406 and 12422206, rack room 12420754, rack both 12422055, block both 12421923 had passed in fxdev05 on a path that was closer than the planner believed; spoon both 12421019 had failed). Per task, changed rooms, now/before: cup 38/38, spoon 34/29, block 43/44, mug 35/36, sink 26/23, shelf 0/0, rack 33/33. Planning time: planned requests median 0.9 s, 90th percentile 42 s, worst 340 s; refusals median 9.5 s, worst 391 s |
| fxdev06 | **matched batch after the clearance correction**: seven single-arm tasks, drawer and cupboard, M and E, 1,800 attempts, one frozen source (`dbe1f8ad…`), 12 workers, 6,952 s wall on a loaded machine (source `fable/evidence/fxdev06.json`) | M and E identical: familiar 450/450, changed 309/450 (checkpoint 448 and 152); 159 gains, **0 losses**; **759 of 759 executed attempts credited**, 141 refusals per mode | first batch with no executed failure and no loss against the checkpoint. The E collision of sink 12422250 is gone. Refusals: shelf 50, sink 24, rack 17, spoon 16, mug 15, cup 12, block 7 (taxonomy in `FABLE_COMPARISON.md` 2.1). Planning 4.7 CPU-hours (planned median 0.8 s, worst 277 s; refused median 15.8 s, worst 507 s), simulation 17.9 CPU-hours |
| fxbimanual03 | bowl, plate, bin (two-arm carries), M and E, 600 attempts, written and run by a parallel engineer from its own frozen source (`fable/evidence/fxbimanual03.json`) | M: familiar 150/150, changed 139/150. E: 150/150 and 140/150 (checkpoint 150 or 145, and 13); 126 and 132 gains, 0 losses | not credited: 9 refusals per mode; bowl both 12421411 (M and E) and 12420811 (M) executed and failed the slip or slider-speed gate |
| fxhandoff03 | hand-to-hand transfer, M and E, 200 attempts, parallel engineer, own frozen source (`fable/evidence/fxhandoff03.json`) | 100/100 in M and in E (checkpoint 50/100 per mode); 50 gains, 0 losses | earlier: fxhandoff01 stopped at 89 of 100 (first version); fxhandoff02 200/200 before the exact-distance fix. Probes on 300 new-seed rooms of the same generator: one E collision before the fix (upper arm against a side return, planner believed 10 mm), one unresolved jaw slider-speed event in E (probe02 room 56422542), one refusal under a 340 mm wall cabinet |
| fxwipe03 | scrubber and palm brush, M and E, 400 attempts, parallel engineer, own frozen source (`fable/evidence/fxwipe03.json`) | scrubber 100/100 per mode (checkpoint 0); palm brush M 98/100, E 99/100 (checkpoint 49–50 familiar, 10–11 changed); **3 losses** | losses: palm brush item 12420957 and 12421057 (M), 12421157 (E), deep-contact and slider-speed audits, traced by the engineer to a one-step cylinder–box collision artifact (reported penetration 65.46 mm = worktop thickness plus bristle height; gone under a 1 nm perturbation; not reproduced in 1.7 million random static poses; each request passes in the other mode). Scrubber pass rests on slow regulated strokes inside the contact law of the rigid block (see `FABLE_COMPARISON.md` 2.4) |
| all fifteen tasks | fxdev06 + fxbimanual03 + fxhandoff03 + fxwipe03 (four sources) | **M 1,346/1,500, E 1,348/1,500 against 872 and 869**; changed rooms 598 and 599 of 750 against 187 and 188; 476 and 480 gains, 2 and 1 losses | development data; single-source repeat pending |
| fxpilotctl01, fxpilotfab01 | crash checks of both controllers on the 75 pilot requests of the held-out generator, mode M | 75 rows and 0 errors each | completion deliberately not read (section 4a) |
| fxhw-flatslim-01 | hardware screen under section 4d from the frozen source of fxdev06 | **stopped by me at 219 of 350; direction only** | variant defect: the slim hand kept its 164 mm carrier (section 4d). Corrected and repeated as fxhw-*-02 |
| fxhw-{flatslim,flatfore,slimhand,flatmixed}-02 | hardware screens, corrected variants, source fxhwsrc02 (fxdev06 plus the corrected `hardware.py`), plan only, 350 changed-room requests each | planned 259, 237, 213, 263 against 209 on the reference; 0 errors (`fable/evidence/fxhw02.json`) | section 4d; `flatmixed` selected |
| fxtied01 | nine tasks, mode E, both lifts commanded identically, 900 attempts | 755/900 against 759 (fxdev06 E); 0 gains, 4 losses (3 refusals, 1 executed failure traced to the cylinder–box artifact) | section 4e; declared rule passed on clause one, not on clause two |
| fxhwctl-flatmixed-01 | unchanged Codex controller on `flatmixed`, 15 tasks, M and E, 3,000 attempts | running | hardware-only cell of section 4d |
| fxhwprobe-flatmixed-01 | plumbing check before the declared pass: the eight families outside the screen (bowl, plate, bin, handoff, scrubber, palm brush, drawer, cupboard) on `flatmixed`, plan only, first block (160 requests) | 0 errors; 156 planned where the reference machine executed 160; the four refusals are two-arm carries (bowl 1, plate 1, bin 2) that end at the withdraw stage | not a result of the study; no variant dimension or skill was changed after it |
| fxdish01 … 05 | dishwasher cycle without the door bracket (parallel engineer, own frozen sources, `fable/evidence/fxdish0N.json`) | 01: 80/80 complete cycles (20 seeds × load, unload × M, E); 02 control with bracket on the study body 40/40 (M); 03 wider variation 12/12 per cell (48/48); 04 no V insert, load 10/10 and unload 10/10 (M); 05 door-only extremes 6/12 | `FABLE_COMPARISON.md` 5a; 20 seeds per cell, not the checkpoint's 100; simple cycle-scene pads and wrists, not the G7 option set |
| fxrecover01, 02 | plan-only admission screens for the recovery sets | 12 of 16 tuning and 33 of 36 evaluation requests admitted | refused requests are not in the recovery sets |
| fxrecover03, 04, 05 | recovery tuning (72, 84, 24 sessions, seeds 930100…) | thresholds changed once after 03 and frozen; 04 exposed a defect of the stop reaction (stepped reference tripped the inherited speed event), fixed; 05 confirms | tuning data |
| fxrecover06 | the nine G9 disturbance scenes, 63 sessions, class as labelled | Fable program under the five inherited policies equals the frozen Codex counts (9, 9, 3, 6, 7 of 9; 0 gains, 0 losses); monitored executor 9/9 with and without wrist force | development scenes, n = 9 |
| fxrecover07 | recovery evaluation, declared first, each session run once, seeds 930500… never run with dynamics before (planned once by the admission screen; same room generator as development), 320 sessions of which 100 wrist-force rows are copies, class A | disturbed sessions with the right answer: open loop 22/112, monitored 92/112, with wrist force 94/112; silent failures 90, 0, 0; strict credit 21, 37, 37 under the inherited rule with one adaptation for external pushes (at most 11, 23, 23 without it); false alarms 0/23 | `FABLE_COMPARISON.md` 4.2; single-arm pick-and-place only, four disturbance kinds |

Failure modes found and the change made for each (all on development data):

| Symptom | Cause | Change |
|---|---|---|
| `wrist_voltage` during transit | time parameterisation used speed limits only | per-axis speed fractions (wrist 0.52–0.60) |
| Article at rest counted as a room clash | article-against-support contact was scored whenever a hand was "holding" | article-against-room counted only while attached |
| Refusals with canister on the destination | 58 mm canister about 47 mm from the requested goal | placement moved up to 21 mm inside the 25 mm tolerance; pad-offset pinches |
| Refusals under low wall cabinets | vertical approach and 58 mm lift do not fit | slide-in approach along the pad width, pull-back carry that shows the lift in the open |
| Spoon refused everywhere | finger tips 0.4 mm above the worktop violated the 2.5 mm rule | holding fingers may graze the support (0.2 mm) for thin articles |
| Wide mug refused (`fit`) | 99 mm body in a 104 mm opening leaves 2.5 mm per side | open pads may pass 0.8 mm from the surface they will pinch |
| `release` with 44 mm retreat | 45 mm withdrawal accepted | withdrawals shorter than 66 mm dropped |
| `slip` of a slick tapered cup (µ 0.26, 5° taper, 0.27 kg) and a dropped slick mug | 9 N squeeze holds 3.0 N against 2.65 N weight | squeeze from friction, taper and mass with a 2.2 margin (≤ 22 N); facet-aligned headings |
| High-shelf transit refused | RRT budget too small for "re-orient high, lower, extend" | structured transit detours through intermediate carriage heights |
| High-shelf transit still refused (16 familiar losses in fxdev04) | the planar arm has to unfold inside the bay between the side panels, at the height of the shelf | drive-in transit: unfold short of the stop where nothing is in the way, then advance the base |
| Refusal summaries named "self" without the pair | self-clearance witness not recorded | `World.own_pair` reports the two robot geoms |
| Slim-hand variant kept the 60 mm side-grasp height of the broad pad | grasp height hard-coded | lowest level grasp height follows the pad half-width of the compiled model |

Executed failures of fxdev05, inspected one by one:

| Request | Mode | Event | Finding | Action |
|---|---|---|---|---|
| shelf item 12420637 | M (and E in fxdev04) | `slider_speed` 112 mm/s at pad contact | The jar lid is 1 % wider than the body. Pads straddling the step bear on the lid, then snap onto the body | Level grasp height chosen so the whole pad face is on the body; passes |
| shelf item 12421537 | M, E | `slider_speed` (M also `deep_contact`) | same cause | passes with the same change |
| shelf same 12421836 | M | `deep_contact` 180 mm jar–board for one step at 21.2795 s, jar thrown upward at 1.1 m/s, then all task gates met | **Numerical artifact**: the cylinder–box collision routine returns a spurious 180 mm penetration while the first pad pushes the standing jar. The inherited monitor labels it cause "simulation" | none; counted as a failure and reported as an artifact |
| spoon both 12421019 | M (E passes) | `place` 25.1 mm | Destination moved 21 mm to clear a canister, plus 4.1 mm execution error | placement shift cap 21 → 20 mm (worst execution error seen without a shift: 4.7 mm) |
| sink room 12422250 | E (M passes) | `collision` wrist yoke against the wall unit at 13.66 s | **Planner clearance error, not an artifact.** The planned carry passed the yoke 0.57 mm from the wall-unit face while the planner reported 12 mm. Two defects in the clearance query (next table); in E a 3 mm tracking error was enough to touch | clearance query corrected; the request plans a different carry and passes in E |

Defects found in the planner's clearance query while tracing that failure (planning copy only; the scored dynamic model is untouched):

| Defect | Evidence | Correction | Check |
|---|---|---|---|
| Near pairs never tested. The planning copy widens `geom_margin` after compilation, but MuJoCo prunes body pairs with `body_margin`, which the compiler had stored as zero. Any pair whose bounding boxes did not overlap was invisible, however small the gap | yoke–wall unit: true gap 0.57 mm, no contact returned at 12 mm or 50 mm margin. Over one program 2 % of in-band contacts were missing (56,400 → 57,570) | `body_margin` set from the geoms of each body (`fable/world.py`) | `fable/tests/test_world.py`: every body carries its margin; the 12422250 pose reports 0.57 mm with the right witness |
| MuJoCo 3.3.7 box–box distances are wrong for separated boxes inside the margin | audit of 429 near box pairs at random arm poses against an independent reference: reported/true ratio from −15.9 to 1.88 (half, double, negative), 3 pairs missing, worst error 122 mm. Box–capsule, box–cylinder, capsule and sphere pairs agree within 0.08 mm (496 pairs) | closed-form box–box distance (`fable/exact.py`), bounding-box prefilter, used for every box pair of the planning copy; MuJoCo still measures all other pairs | closed form against brute-force optimisation (309 separated random pairs, worst difference 5×10⁻⁸ m), against alternating projections, and overlap against a direct edge-through-box test (7,123 robot–room pairs, 0 disagreements). After the change the same audit shows 426 box pairs with zero error and none missing |

Cost: 60–900 µs per clearance check on top of 100–400 µs for the collider, 10–30 % of total planning time on five sampled requests. Consequence for earlier batches: fxdev03–05 were planned with the defective query. Their executed results stand (the scorer is independent of the planner), but their plans could pass closer to the room than reported, which is how this collision arose. All coverage figures are re-measured after the correction (fxscreen-reference-03 and later).

Audit of the checkpoint's own clearance screen (`robot/home_routes.py`
`Screen`, which widens `geom_margin` on a compiled copy in the same way). The
inherited planner was run on all 1,500 G7 requests with `Screen.inspect`
wrapped at run time (nothing inherited edited; script
`.local/fable/scratch/screen_audit/audit.py`): each candidate was scored by the
original screen and again with body margins set and closed-form box distances.

| Check | Result |
|---|---|
| frozen `screen_mm` reproduced by the wrapped planner | 1,427 of 1,427 screened requests (73 have no screened candidate) |
| reported clash but exact clear (credit lost wrongly) | **0** |
| reported clear but exact clash (credit given wrongly) | **0** |
| another candidate clear by exact distances when the chosen one clashed | 0 |
| both clash, depth differs by more than 1 mm | 321 of 462 (reported depth is 0.5–1.0× the exact value, median 0.86; 14 % are exactly half) |
| reported "nothing within 4 mm" while the exact gap was 0.3–3.9 mm | 7 |

So the defects change magnitudes in the frozen evidence but **no credited
outcome of the checkpoint**: the matched comparison does not need a
correction. The seven hidden near contacts (belt case under a wall unit,
upper arm beside a return) are the same kind as the one that caused the Fable
collision.

Ceiling analysis of the canister requests (geometry only, no robot; cup, mug,
block and spoon in changed rooms, 200 requests, canisters are fixed room
geometry in the scorer):

| | cup | mug | block | spoon |
|---|---|---|---|---|
| canister at least 50 mm from the article at the destination | 37 (36 planned) | 35 (35) | 38 (38) | 38 (34) |
| article can stand 0–30 mm from a canister after the largest shift the planner allows (20 mm) | 11 (2) | 5 (0) | 12 (5) | 2 (0) |
| article overlaps a canister even after a 20 mm shift | 2 (0) | 10 (0) | 0 | 10 (0) |
| of those: overlaps everywhere inside the scored 25 mm tolerance (at the requested heading), **impossible for any machine** | 1 | 9 | 0 | 7 |

So the changed-room requests are bimodal: 148 open destinations, of which the
planner solves 143 on the reference machine, and 52 crowded ones, of which it
solves 7 and at least 17 cannot be solved by any robot under this scorer. Of
the other 35 crowded requests, 5 need a shift beyond 20 mm (inside the 5 mm
the planner reserves for execution error), 21 need the article set down within
10 mm of a fixed canister (the planner asks 6 mm for a carried article and
8 mm for the hand; it solves 2), and 9 leave 10–30 mm (it solves 5). This is a
property of the frozen
development scenes, not of the fresh held-out generator, which admits a scene
only if the article has at least 25 mm to added geometry at rest and at the
destination (section 4a).

## 4. Results

Paired tables are in `FABLE_COMPARISON.md`; this section keeps the state of
each claim and what it rests on.

| Claim | Evidence class | Batch | State |
|---|---|---|---|
| The Fable planner on the unchanged machine completes more changed-room requests than the checkpoint and loses none (nine tasks) | M, E; development data | fxdev06 | 309/450 against 152/450 per mode, 0 losses |
| Two-arm carries of bowl, plate and bin | M, E; development data | fxbimanual03 | changed rooms 139–140/150 against 13/150, 0 losses |
| Hand-to-hand transfer | M, E; development data | fxhandoff03 | 100/100 per mode against 50/100, 0 losses |
| Scrubber and palm brush | M, E; development data | fxwipe03 | 198/200 (M), 199/200 (E) against 59 and 61; 3 losses (palm brush, familiar rooms) |
| All fifteen G7 tasks on the unchanged machine | M, E; development data; four sources | the four batches above | E 1,348/1,500 against 869; changed rooms 599/750 against 188 |
| Every executed plan is clear of the room | M, E | fxdev06 | 759/759 executed attempts without a collision event in either mode; earlier batches had one E collision caused by the clearance defects above |
| Generalisation to unseen homes | — | — | **no result**; protocol 4a, machinery crash-checked only |
| Autonomy from one depth frame | A | fxsightNN | running; no result reported |
| Failure detection and recovery after a disturbance | A; fresh seeds of the development room generator, run once | fxrecover07 | silent failures 0/112 against 90/112 for an open-loop control planning from a stale frame; right answer 92/112 against 22/112; strict credit 37/112 against 21/112 with one scorer adaptation (at most 23 against 11 without); false alarms 0/23; fairer controls in fxrecover08 |
| Dishwasher door, rack and plate without the bracket fixture | M, E; development data | fxdish01, 03 | 80/80 and 48/48 complete cycles; limits located by fxdish05 |
| One lift drive can carry both arms (nine tasks) | E; development data; kinematic only | fxtied01 | 755/900 against 759; one executed failure is a traced simulator artifact |
| Hardware variants | M plan-only, then M, E | fxhw-*-02 | screen done: flat forearm with one slim and one broad hand plans 263 of 350 changed-room requests against 209; full dynamics running |
| Contact safety | M | fxsafety01 | measured; measures simulated, not in the design (4b) |
| Cloth | GPU solver gate | fxcloth01, 02 | gate not passed for free motion or a towel-scale fold (4c) |
| Cost | desk study | — | no configuration near USD 2,500 (`FABLE_COST.md`) |
| Physical validation | P | — | none exists |

## 4a. Fresh held-out protocol (declared 2026-12-13, before any such scene exists)

Purpose: the only evaluation in this line that may support a generalisation
claim. Rules:

1. **Freeze point.** The generator, its seeds and the scene files are written
   and committed only after planner and hardware development on G7 has
   stopped for the milestone being evaluated. The commit that freezes them
   contains no planner change.
2. **Blindness.** The generator is written without looking at planner
   results on its scenes. No scene of the set is inspected, replayed or
   filmed before the first full evaluation is recorded. After that
   evaluation the set becomes development data and a new one is needed for
   the next claim.
3. **Content.** At least 100 requests per task for the 15 G7 task
   definitions, unchanged scorer. New seeds. Room families that G7 does not
   contain, expressed in the inherited scene language so that the Codex
   controller runs on exactly the same scenes: (a) ordinary kitchen run:
   wall unit 0.42–0.60 m above a 0.85–0.95 m worktop, 0–3 canisters at
   random admissible positions; (b) island or table: no wall unit, far wall,
   0.70–0.78 m, clutter on any side; (c) alcove: aisle under 1.0 m with
   full-height panels on both sides; (d) low and high surfaces: 0.45–0.60 m
   and 1.00–1.20 m; (e) tall side panel of arbitrary length and height next
   to the article (refrigerator side). Article shapes and frictions drawn
   from the inherited "variant" family with new seeds.
4. **Validity.** A scene is admitted only if the article and its goal are
   physically free (no obstacle overlaps the goal beyond the scored
   tolerance) and the article is within the lift range. Admission never
   consults a planner.
5. **Matched control.** The Codex controller (unchanged code) and the Fable
   controller run on identical scenes in M and E. Results are paired by
   request. The scrubber task is reported separately because its 0 % is a
   known model artifact.
6. **Reporting.** Completion with Wilson intervals per task and family,
   paired gains and losses, refusal and failure taxonomy, compute. No
   re-runs with changed code are reported under the same name.

Machinery and pilot (2026-12-13). `fable/holdout.py` was written by a
separate engineer who read neither the planner nor any Fable result and ran
no controller on its scenes; `fable/cohort.py` stores the frozen rooms in
full and serves them to the inherited resolver at run time. The pilot
`fable/scenes/fxpilot01.json` (75 requests, 15 tasks × 5 families, seeds from
53,100,000) is **only a crash check** and belongs to no evaluation:

| Check on the pilot | Result |
|---|---|
| unchanged Codex controller, mode M (`fxpilotctl01`) | 75 rows, 0 errors, inherited preflight valid 75/75, initial robot overlap 0/75 |
| Fable controller, mode M (`fxpilotfab01`) | 75 rows, 0 errors, every task dispatched to a skill; slowest plan 258 s |

Completion counts of both pilot runs were deliberately not read. The final
set will use a seed origin at least 150,000 away from the pilot's, be
generated once, and be committed before any controller runs on it.

**Evaluation plan (declared 2026-12-14, before any evaluation scene is
generated).**

- *Two cohorts, generated in one step and committed before any controller
  runs on either.* `fxhold01` (seed origin 53,400,000) carries the M and E
  claim below. `fxhold02` (seed origin 53,650,000) is not run, replayed or
  inspected until the autonomy and recovery work stops; it carries that claim
  later. Both: 100 requests per task (20 per room family), 1,500 requests.
- *Cells on `fxhold01`*, all from one frozen Fable source:
  (a) unchanged Codex controller, reference machine, M and E;
  (b) Fable planner, reference machine, M and E;
  (c) Fable planner on each hardware variant the hardware study carries into
  full dynamics, E; (d) unchanged Codex controller on the same variants, E;
  (e) Fable planner with tied lifts, E, if the shared-carriage study passes
  its reading rule.
- *Primary endpoint:* paired difference in credited requests, (b) minus (a),
  mode E, all fifteen tasks, with the registered credit rule; a refusal is a
  failure. The scrubber is also reported separately. *Secondary:* per room
  family, per task, mode M, and cells (c) to (e) against (a) and (b).
- *Validity:* requests that the inherited preflight of cell (a) marks invalid
  or that start in overlap are excluded from both sides and counted.
- *Analysis:* as in section 0 (Wilson intervals, exact sign test, paired
  bootstrap stratified by task and family).
- *No second look:* nothing is rerun under changed code and reported as this
  evaluation. After it is recorded, `fxhold01` is development data.

Known properties of the generator that the reader should weigh (from its
notes, none tuned): the lift-range admission uses the article mid-height
(0.17–1.30 m), so tall or flat articles on the highest tops may be out of
reach of a hand-down grasp for any controller on this machine; "narrow" is a
recess that starts at most 0.156 m in front of the furniture, because the
stowed arms are 1.26 m wide; a side panel may pass through the plain worktop
slab; drawer and cupboard scenes cannot carry canisters (inherited builder).

## 4d. Hardware study protocol (declared 2026-12-13, before any single-source variant run)

**Hypothesis.** The changed-room refusals that remain on the reference machine
come from three dimensions: the forearm cases 154–158 mm above the hand axis,
the 309 mm hand-down stack, and the 160–164 mm palm and carrier with 104 mm
pads. A flat forearm and a slimmer hand remove most of them without losing
familiar rooms or the two-arm tasks.

**Variants** (`fable/hardware.py`; geometry edits of the generated model only,
every joint, mass, actuator and the scorer unchanged; no structural or cost
analysis yet): `flatfore`, `slimhand`, `flatslim`, `flatmixed` (arm A slim,
arm B broad).

**Design.** Controllers {unchanged Codex, Fable} × hardware {reference,
variant}. The Codex controller reaches a variant through
`fable.control.install_variant`, which serves the edited machine to the
inherited builders at run time (its programs and kinematics are unchanged, so
this cell isolates the hardware).

1. Screen: Fable, plan only, mode M, the seven single-arm tasks for the
   reference and the four variants from **one** frozen source.
   *Amended 2026-12-13 23:55, before any single-source variant run:* the
   source is the frozen copy of fxdev06 (digest `dbe1f8ad…`, reused with
   `--source fxdev06`), and the reference needs no screen because fxdev06
   executed every plan it found (planned = executed = credited, 350/350
   familiar and 209/350 changed on these seven tasks). Variants are screened
   on the changed-room cells only (350 requests each, batches
   `fxhw-<variant>-01`); familiar rooms are checked in step 3, where a loss
   there counts against the variant.
2. Selection rule: carry the variant with the most planned changed-room
   requests into full dynamics; also carry `flatmixed` if it is within 10
   requests of the best, because the screen has no two-arm task and broad pads
   may matter there.
3. Full dynamics, M and E, all 15 tasks, for Fable × variant and Codex ×
   variant. Reference cells are the frozen Codex rows and the Fable matched
   batch on the reference machine.
4. Report the four cells by task with gains and losses. One pass: no variant
   dimension is changed after step 3 is seen.

*Defect found 2026-12-14 while the first screen ran (stopped by me at 219 of
350 requests, direction only):* the slim-hand variants never narrowed the jaw
carrier. The inherited builder rewrites the carrier from a CAD guard volume
(34 × 164 × 52 mm) after the XML is generated, so the edit was overwritten
and every "slim" result so far (fxscreen-*, the hardware-only smoke test,
fxhw-flatslim-01) had slim pads and palm under a full-width carrier. The
variant builder now edits the XML that is really compiled, and
`fable/tests/test_hardware.py` asserts the compiled sizes of every variant.
The slim carrier is defined as 136 mm (104 mm stroke plus two 16 mm pads;
the earlier text said 132 mm, which cannot hold the stroke). The study source
is therefore the frozen copy of fxdev06 with only `hardware.py` replaced
(stored as `fxhwsrc02`; the reference machine does not execute that file's
variant path, so fxdev06 remains the reference). Batches `fxhw-<variant>-02`.
Partial direction-only reading of fxhw-flatslim-01 (flat forearm effective,
hand only partly slim): planned 164 of 219 against 129 on the reference,
35 gains (24 of them shelf), 0 losses.

**Step 1 result (2026-12-14, batches `fxhw-<variant>-02`, one source
`4f8a744e1f22…`, plan only, 350 changed-room requests each, 0 errors;
summary in `fable/evidence/fxhw02.json`, tool `python -m fable.screen`).**
A request counts when the planner finds a motion with positive clearance; the
reference column is what fxdev06 planned, executed and was credited for.

| task | requests | reference | `slimhand` | `flatfore` | `flatslim` | `flatmixed` |
|---|---:|---:|---:|---:|---:|---:|
| cup | 50 | 38 | 38 (+0, −0) | 38 (+0, −0) | 38 (+0, −0) | 38 (+0, −0) |
| spoon | 50 | 34 | 35 (+1, −0) | 38 (+4, −0) | 39 (+5, −0) | 39 (+5, −0) |
| rack | 50 | 33 | 34 (+1, −0) | 35 (+3, −1) | 31 (+2, −4) | 33 (+3, −3) |
| block | 50 | 43 | 44 (+1, −0) | 46 (+3, −0) | 47 (+4, −0) | 47 (+4, −0) |
| sink | 50 | 26 | 27 (+1, −0) | 28 (+2, −0) | 28 (+3, −1) | 29 (+3, −0) |
| mug | 50 | 35 | 35 (+0, −0) | 35 (+0, −0) | 35 (+0, −0) | 35 (+0, −0) |
| shelf | 50 | 0 | 0 (+0, −0) | 17 (+17, −0) | 41 (+41, −0) | 42 (+42, −0) |
| **all** | 350 | 209 | 213 (+4, −0) | 237 (+29, −1) | 259 (+55, −5) | 263 (+57, −3) |

Reading (screen only, not completion):

- The two changes interact. The slim hand alone is worth 4 requests, the
  flat forearm alone 29, both together 55–57. The shelf under an upper shelf
  needs both: 0, 0, 17, 41–42.
- The hypothesis is only partly right. Cup and mug do not move at all (12 and
  15 refusals each in every variant): they are blocked at the canister beside
  the goal (`neighbor1`–`acarrier`), which the canister diagnosis above showed
  to be scene-limited. 87–91 of 350 requests stay refused on the best machine.
- The slim second hand costs rack requests: the losses are carries into the
  basket where the narrower palm or carrier of the slim hand now grazes the
  basket rim (`basket_x-1`–`apalm`/`acarrier`; rack both 12420155, 12421255,
  12421355, rack room 12421954, sink both 12422151). Keeping one broad hand
  (`flatmixed`) recovers two of the five.
- **Selection by the declared rule:** `flatmixed` has the most planned
  requests (263), so it alone goes to full dynamics. `flatslim` is 4 behind,
  inside any reasonable noise; the two-arm tasks are the open reason to
  prefer one broad hand.

**Step 3, first cell launched 2026-12-14 03:37: `fxhwctl-flatmixed-01`**, the
unchanged Codex controller on `flatmixed`, all 15 tasks, M and E (3,000
attempts). This cell executes only `fable/g7.py`, `control.py`, `hardware.py`
and the inherited code; `hardware.py` is byte-identical with the screens'
(sha256 `c3a67170…`). The two Fable cells follow from the integrated
single source and must carry the same `hardware.py`.

The earlier screens (fxscreen-*-01, -02) used mixed or superseded sources and
are not evidence for this study. G7 remains development data; the hardware
choice is tested again on the fresh held-out homes (section 4a).

## 4e. Shared lift carriage (declared 2026-12-13, before reading any result)

**Why.** The independent cost review (`FABLE_COST.md`) finds no two-arm
machine of this design near USD 2,500 and shows that the two free-standing
posts bend by more than the planner's clearances. One portal carriage that
carries both shoulders on both posts would remove a lift drive, a belt and a
counterweight and tie the posts into a frame.

**Hypothesis.** The household tasks do not need the two arms at different
heights: with the lifts tied, planning coverage is retained.

**Experiments and stopping rule.**
1. Kinematic audit of existing plans (lower bound, no replanning): replay
   every planned single-arm and furniture program with the idle arm's lift
   tied to the working arm's and the idle arm in one of four fixed tuck poses
   (stow, travel, back, side); a request counts as retained if some tuck keeps
   at least 4 mm to everything else for the whole program. For two-arm
   programs record the largest lift difference. If fewer than 80 % of plans
   are retained the idea is dropped.
2. Otherwise add a tied-lift constraint to the planner and run a plan-only
   screen of all 15 tasks, then full dynamics in M and E with both lift
   drives commanded identically.

Article contacts are ignored in step 1 (the article pose is not replayed), so
step 1 can only overstate retention by cases where the idle arm would meet
the carried article; step 2 checks everything.

**Step 1 result (2026-12-14, 758 of the 759 plans of fxdev06 re-planned from
the working tree and replayed; kinematic, class M, no dynamics).**

| Idle-arm pose, lift tied to the working arm | Plans that stay 4 mm clear | Familiar | Changed |
|---|---:|---:|---:|
| inherited stow pose | 687 of 758 | 450 of 450 | 237 of 308 |
| stow with the hand level instead of down | 631 | 426 | 205 |
| narrow travel pose | 518 | 336 | 182 |
| arm folded behind the shoulder | 0 (meets its own post) | 0 | 0 |
| **any of the four** | **719 (94.9 %)** | **450** | **269 (87 %)** |

Today's plans use a lift difference of 264 mm at the median and 598 mm at
most, because the idle arm simply stays at the stow height. The 39 plans not
retained are changed-room requests where the idle arm, lowered with the
working arm, meets a side return or the worktop in every fixed pose tried;
the planner was not allowed to choose the idle pose or another stop. The
80 % rule is met, so step 2 (planning with tied lifts) is justified. Open
before any recommendation: two-arm carries, hand-to-hand transfer and
two-handed tools at different hand heights were not in this audit.

**Step 2, declared 2026-12-14 before launch (batch `fxtied01`).** Planner
option `tied` (`fable/world.py`, `fable/program.py`): an arm parked at its rest
pose rides at the lift of the working arm, in every clearance query and in the
executed program (both lift drives receive the same goal; the dynamic model,
masses and scorer are unchanged, so the structural effect of a portal carriage
is *not* modelled). The pick-and-place skill may park the idle hand level
instead of down after a first search finds nothing with full clearance.
Amendment to the declared step: the nine tasks that share one source (seven
single-arm tasks, drawer, cupboard) are run directly in full dynamics, mode E
only (900 attempts), instead of a 15-task plan-only screen first; M adds
nothing here (M and E agreed on 900 of 900 requests in fxdev06) and the
two-arm families are checked separately by the lift difference their plans
use. Comparison: fxdev06 E, paired by request. Reading rule: the hypothesis
"coverage is retained" stands if the tied machine loses at most 5 % of the
requests fxdev06 completes in E and has no executed failure that fxdev06 does
not have; otherwise the losses are listed by cause.

**Step 2 result (`fxtied01`, 900 attempts, mode E, source `99af3e26a5ec…`,
11,653 s wall on 6 workers, 0 errors).** Development data.

| | independent lifts (`fxdev06` E) | tied lifts (`fxtied01`) | gains | losses |
|---|---:|---:|---:|---:|
| familiar rooms (450) | 450 | 449 | 0 | 1 |
| changed rooms (450) | 309 | 306 | 0 | 3 |
| all (900) | 759 | 755 | 0 | 4 |

Every executed tied plan has lift difference 0.0 mm throughout. The parked
hand was level instead of down in 19 of 756 executed plans (all 19 pass).
84 of the 756 executed plans use another grasp, elbow branch or arm than the
independent-lift plan of the same request. Planning median 1.4 s, maximum
835 s.

Losses, each inspected:

| Request | Kind | Cause |
|---|---|---|
| rack both 12420355 | refusal | the parked arm, carried up with the working arm, has its upper arm against the draining board in every entry (`bupper`–`draining_board`) |
| spoon room 12420918 | refusal | search ends at the entry stage (commonest blocking pair `alnose`–`surface`); not traced further |
| block room 12422022 | refusal | search ends at the carry stage (commonest blocking pair `neighbor1`–`acarrier`, the canister); not traced further |
| shelf same 12421636 | executed failure | **collision-routine artifact, not the tie**: at 16.735 s, while the first pad pushes the standing jar, the jar–shelf contact is reported for one step with 182.75 mm penetration and 50–325 kN; the jar leaves at 1.2 m/s, tips 38° in the hand and touches the jaw carrier. Same signature as shelf 12421836 in `fxdev05` M (section 3). The tied plan uses another elbow branch and grasp height here, so the pad arrives at another instant |

*Reading against the declared rule.* Clause one is met: 4 of 759 requests
lost (0.5 %, bound 5 %). Clause two is **not met as written**: there is one
executed failure that `fxdev06` E does not have. Its traced cause is the
simulator's cylinder–box routine, which cost the independent-lift machine a
request in an earlier batch (`fxdev05` M), so I read the kinematic hypothesis as supported, and
record that the rule as declared did not pass. What this shows: on these nine
task families one lift drive can carry both arms at a cost of about 3 of 900
requests. What it does not show: the structural, mass and cost effect of a
shared carriage (not modelled), the two-arm families, or held-out rooms.

*Two-arm families.* Their plans were not rerun tied. In the bimanual
engineer's partial batch `fxbimanual05` (109 planned carries so far) 75 use
zero lift difference throughout and the others up to 503 mm, so a tied
bimanual planner is a real change, not a formality. Wiping, drawer and
cupboard use one arm (drawer and cupboard: 100/100 each tied).

*Consequence.* The held-out plan carries the tied machine as a secondary
cell regardless (amendment made here, before any evaluation scene exists:
the plan said "if the study passes its reading rule"; the one failing clause
is a traced artifact). The single-lift machine becomes a costed alternative
in `FABLE_COST.md` only after the two-arm families plan tied.

## 4f. What the changed-room scenes allow, and a free final heading (2026-12-14)

**Audit (no robot, exact geometry; scratch `.local/fable/scratch/ceiling/`).**
For the 350 changed-room requests of the seven single-arm tasks the article
alone was set at every position inside the scorer's 25 mm tolerance and at
every heading the scorer accepts (±10° for cup and mug, free for the others),
and its distance to the canisters measured.

| Largest article–canister gap at any accepted pose | Requests | Reference credited (`fxdev06` E) | `flatmixed` planned |
|---|---:|---:|---:|
| none (overlap everywhere) | 12 | 0 | 0 |
| 3–6 mm | 4 | 0 | 0 |
| 6–12 mm | 9 | 1 | 1 |
| 12–25 mm | 9 | 2 | 4 |
| 25 mm or more | 316 | 206 | 258 |

- **12 requests (cup 2, mug 10) cannot be completed by any robot that leaves
  the canister where it is**: the canister overlaps the article at every pose
  the scorer accepts. They are in the denominator of every changed-room
  figure for both controllers. Four more leave 3–6 mm, less than the worst
  execution error seen (4.7 mm).
- At the *requested* heading and inside the planner's 20 mm shift, 21
  requests overlap and 17 more leave under 6 mm; the difference from the row
  above is spoons and blocks, whose heading the scorer does not gate.

**Hypothesis.** Setting such an article down at another heading (spoon,
block) and letting the hand enter the pick-up and the destination at
different headings (jar on the shelf, sink, rack) recovers refused requests.
Option `turns` of the pick-and-place skill: the requested heading is searched
first, unchanged; six other headings are searched only when it admits no plan
at all, so no request that planned before can change.

**Probe and decision rule (declared before the run):** batch
`fxturn-probe-01`, plan only, mode M, reference machine, tasks spoon, block,
shelf, sink, rack, changed-room cells (250 requests, 114 of them refused in
`fxdev06`). Keep the option if at least 5 of the 114 plan and those plans
then execute in M and E; otherwise switch it off by default and record it
under rejected approaches. Three single trials before the probe (spoon both
12420219, spoon room 12420818, block room 12420022) all stayed refused: the
jaw rail (164 mm wide, its underside below the 124 mm canister top when the
pads are on a flat article) meets the canister at every heading tried.

## 4h. Independent audit of three agent-written modules, and follow-up controls (2026-12-14)

Three reviewers who had not written the code read `fable/recover.py`,
`fable/skills_dish.py` and the force-feedback hooks with the instruction to
refute the reported claims (read-only, no batches; workflow
`audit-engineer-claims`). Every headline count reproduced from the tracked
evidence (17 of 18, 12 of 16 and 17 of 18 recomputed quantities matched; the
mismatches were wording or ranges). The substantive findings, all now in
`FABLE_COMPARISON.md`:

| Module | Finding | Consequence |
|---|---|---|
| recovery | The "strict" credit of the evaluation set uses one scorer adaptation the engineer had declared in local notes only: after an external push that ends before the jaws close, the reference pose is read again and that attempt's scorer rebuilt. It acts in every push-during-reach session of every policy | strict 21/37/37 would be at most 11/23/23 with the inherited rule applied literally; stated with the result |
| recovery | The open-loop control plans from the frame at tick 0 and moves 2 s later; every push-while-waiting and 14 removals happen in between | 32 of its 90 silent failures come from the age of its frame, not from missing contact monitoring. Follow-up batch below |
| recovery | 100 of the 112 disturbed "with wrist force" rows are copies of the monitored session (the code treats them as identical when no effort alarm was logged); the sensor is 3-axis, the costed machine has a 1-axis cell | the monitored column is the result for the machine as costed |
| recovery | The evaluation requests were planned (not simulated) by the admission screen before tuning; side-plane inference was off in this set and on in G9; disturbances are timed around the supervisor's two fixed looks | qualifiers added |
| dishwasher | Gate code and thresholds are unchanged, but the grip and drift windows come from the stage object: the pinch is scored from shut to 86° and back from 85.8°; for the last 4° each way the door rides on the open hand, where only collision, door-rate, tip, housing and effort gates apply | stated; the checkpoint's bracketed stages held the grip over the full 90° |
| dishwasher | The lower peak wrist force is a property of the body, not of removing the bracket (with bracket on the study body 25–29 N, without 36–38 N, checkpoint body 47–51 N) | corrected |
| dishwasher | The new planner is built from the full request (seeded link lengths, true plate size and offset); the checkpoint's controller in the paired rows had the nominal drawing | pairing is not like for like in information or hardware; stated |
| dishwasher | Runs use box pads, direct jaws, ideal wrist servos and 1 ms steps on the G7 columns, a combination no checkpoint scene has | the door method is untested on the G7 hand; stated |
| force feedback | The noise, quantisation and filter are applied inside the hook (constants copied from the checkpoint's regulators) to the simulator's noiseless sensor held by the scoring monitor; the read delay in E is this line's addition; the hook was handed the whole monitor | wording corrected; `fable/execute.py` now hands the hook a view with the two wrist forces and the link delay only (`Wrist`), checked bit for bit on one scrubber and two bowl requests (final state hashes equal `fxwipe03` and `fxbimanual05`) |
| force feedback | The palm brush has no force feedback; bins have no landing feedback; the scrubber speed range was misprinted | corrected |
| two-arm | `fxbimanual03` describes an earlier version of the module (213 lines changed since) | version note added; superseded by the single-source repeat |

**Follow-up declared before launch: `fxrecover08`.** The checkpoint's two
intermediate controls on the recovery evaluation set: `look` (one frame taken
at the end of the wait, then open loop) and `retry` (the inherited retry
rule), same 28 requests, same five conditions, same frozen source as
`fxrecover07` (copied; digest `f736740764e0…`), each session once. No
supervisor code or threshold changes. Reported next to `fxrecover07`: right
answers, silent failures, strict credit.

## 4b. Safety evidence fxsafety01 (class M only: rigid-body simulation, known state)

Protocol: `fable/safety.py` (611 simulations, 0 errors, CPU only, 1,212 s wall
on 3 workers), compact results in `fable/evidence/fxsafety01.json`, notes in
`.local/fable/notes/safety.md`. A probe (effective mass and stiffness of a
body region, free or clamped) is struck by the reference machine; limits are
ISO/TS 15066 Annex A style adult values **quoted from memory** (two regions
spot-checked) and used as design targets, not as certification. No limit set
exists for children or animals; the half-scale targets are judgement. Robot
links are rigid, so first impacts are probably overstated.

| Hazard | Result at the speeds the Fable controller uses | Largest passing bare speed |
|---|---|---|
| Chassis front against a lower leg (0.31 m/s) | 645 N clamped, 465 N free (target 260 N): **fail** | 0.12 m/s clamped, 0.18 m/s free |
| Hand side sweep (1.19 m/s) | chest 236 N (pass), clamped hand 405 N (**fail**); two-joint whip at 1.8 m/s fails every region | about 0.35 m/s for torso and limbs; no practical speed for the face |
| Shoulder scissor against the mast | 307 N: **fail** | needs a 2.1 rad software limit |
| Lift descending (0.144 m/s) | fingertip on a clamped hand 160 N (pass); upper arm clamps a limb at 146 N (**fail** against the skull target) | 0.07 m/s with a 20 N down-force limit |
| Lift power loss | free fall from 0.05 m gives 750 N: **fail**; a 40–80 N brake holds | brake required |
| Jaws | 22 N command passes; 48 N regulator fault fails pressure on an 8 mm finger at the 2 mm noses | fault cap or larger nose radius |
| Small body (pet, child) | 83 mm ground clearance, no skirt: an 80 mm body goes under the chassis; wheels drive over 12–60 mm limbs at 380–806 N; against a wall 300 N at 0.31 m/s | none; needs a skirt, fenders and a bumper |
| Tipping | forward hand force to tip 343 / 86 / 53 N at carriage 0.2 / 0.8 / 1.3 m | drive with the carriage low |
| Emergency stop from 0.595 m/s | drive-controlled: 0.10 m, 0.42 s, no tilt; locked wheels lift the caster 15 mm | |

28 of 47 contact groups fail at Fable speeds, 37 of 47 at the modelled
maximum. Every contact is visible in a deployable signal within 4–479 ms, but
a protective stop removes clamping, not the first impact. Simulated measures:
a 5 N/mm bumper with a 3 mm switch and stop passes an adult leg at 0.3 m/s
(122 N) and the half-scale small body (96 N); 10 N/mm arm covers pass an adult
chest at every tested speed; estimated 2.6 kg and USD 250 (judgement). Time
step halved in 15 pairs: peaks change at most 0.94 %, no verdict changes; one
sustained value changes 10.6 % (fingertip thrust, also not monotonic in
speed, recorded as a weakness). None of the measures exists in the model or
the controller yet; the checkpoint had no safety analysis.

## 4c. Cloth solver qualification (GPU, no robot)

Protocol and numbers in `.local/fable/notes/cloth.md`, code in `fable/cloth/`,
tests `fable/tests/test_cloth.py` (18 pass, 1 skipped). Gates: cantilever and
hanging-strip statics against elastica, friction thresholds, strip fold,
four-layer pinch, mesh and time-step convergence.

| Candidate | Verdict |
|---|---|
| Newton VBD as shipped | **fails every static gate** |
| VBD with gravity as a potential ("vbd-pot", local workaround) | passes statics, hang, friction thresholds, strip fold and four-layer pinch up to 10 kPa on equilateral meshes. **Fails** free motion (2.4× too slow) and towel-scale folding (strain 1.6–15.7 %, layer crossings). 38.9 min per 20 s at 2.5 mm |
| Right-triangle grid meshes | wrong bending at any resolution: rejected |
| Style3D solver | fails dynamics and cloth-on-cloth |
| XPBD | rejected (stiffness depends on iteration count) |

GPU peak 72 °C, at most 659 MiB. No physical reference data exists in the
repository, so nothing is validated against a measured cloth. Laundry remains
unresolved in this line as in the checkpoint; no fold, spread or stack claim
is made.

**Round 2 (2026-12-14; engineer's notes `.local/fable/notes/cloth2.md`, code
`fable/cloth/ipn*.py` and others, evidence `fable/evidence/fxcloth02.json`,
tests `fable/tests/test_cloth2.py`; class M, no robot, no fabric measured by
this project).** A new solver `ipn`: implicit Euler by Newton iterations on
the incremental potential with a global preconditioned conjugate-gradient
solve in float64 Warp kernels, barrier contact with a collision-limited line
search and lagged friction. Accelerated VBD and Style3D were rejected after
reading their sources.

| Gate (unchanged from round 1 unless marked) | Result |
|---|---|
| Cantilever, 27 strips, three directions, three pitches | pass: worst error 1.45 % at 2.5 mm; 3.4 % change from 2.5 to 1.25 mm |
| Release lag | pass: 75.2 ms against 75.1 ms at 2 ms steps (round 1: +140 %) |
| Hang | pass: 0.031 mm RMS between 5 and 2.5 mm |
| Pinched hang | **fail**, as in round 1: 15.8 mm RMS between 5 and 2.5 mm, strain up to 8.3 % |
| Friction thresholds and sliding acceleration | pass: effective coefficient within 0.0001 (round 1: 0.18 of Coulomb while sliding) |
| Strip fold; four-layer stack at 1–30 kPa | pass: 0 exact crossings, layer order kept (round 1: 35 crossings at 30 kPa) |
| New: towel-size half fold, 0.5 × 0.3 m, ideal full-width kinematic grasp | pass 7/7 with a vertical-hang path found in development: 0 crossings, strain at most 0.41 %, edge offset 3.5–5.8 mm. The round-1 rigid rotation and a catenary path **fail** under the same solver. Not mesh-converged at 0.4 m/s (1.95 mm change) |
| New: physical reference, simulated Cusick drape of nine published woven fabrics (Petrak et al. 2021, values typed from the publisher's page) | **fail**: 1 of 9 within 0.05, mean error +0.153 (all too stiff), rank correlation 0.92; not mesh-converged at 2.5 mm |
| Pads and table edge (groundwork) | slip threshold within 2.5–7.5 % of Coulomb; a held strip still creeps at 0.4–1.0 mm/s; edge tip within 0.3 mm of a planar reference at 2.5 mm |
| Cost | 23–50 wall seconds per simulated second at 5 mm, 4–6 wall minutes at 2.5 mm (2.4–2.5 times slower than round 1) |

Defects the engineer found and corrected after seeing results: false
crossings of the round-1 audit on exactly coplanar bands (exact-arithmetic
recheck added, both counts reported); a disc mesh that stopped short of the
rim (all drape rows repeated); a pad threshold formula; two friction runs at
the wrong pitch. GPU: 285 minutes over 162 rows, peak 73 °C, 2.7 GB.

**Verdict.** `ipn` is qualified for class-M numerical studies of slow,
assisted handling (ideal grasp) of one or two layers of the test fabric on a
table: crossings, layer order, strain and edge alignment to a few
millimetres. It is **not** qualified for statements about real fabric (the
only physical-reference gate fails and is not converged; the test fabric is
half the weight of towelling and no towelling data were found), for deep
multi-fold states, for grasp retention, or for anything in classes E, A or
P. It does not show that the robot can fold laundry.

## 4g. Continuous footage kept locally (`.local/fable/clips/`, not tracked)

Recorded with the inherited recorder and overlay by `python -m fable.clip`
(options `--variant`, `--tied`, `--controller codex`); each film has its
trace CSV and a JSON sidecar with outcome and events. All mode E.

| Request | Film | Outcome |
|---|---|---|
| cup room 12422002 | checkpoint controller | **fail**: collision, cup knocked over, tip margin 0 |
| | Fable planner | pass |
| sink both 12422051 | checkpoint controller | **fail**: collision, tip, traction, placement |
| | Fable planner | pass |
| mug both 12420207 | checkpoint controller | **fail**: collision, grasp lost |
| | Fable planner | pass |
| shelf room 12420038 | checkpoint controller, reference machine | **fail**: collision, tip |
| | checkpoint controller, `flatmixed` machine | pass (hardware-only effect) |
| | Fable planner, `flatmixed` machine | pass (the reference machine is refused) |
| shelf same 12421636, tied lifts | Fable planner | **fail**: the single-step collision artifact throws the jar (section 4e) |
| thirteen earlier films | Fable planner, reference machine: cup, drawer, cupboard, sink, rack, shelf, spoon, mug, block, bowl (two), plate, bin | pass |

Frames of the tied failure (17.5 s) and of the checkpoint's cup failure
(12 s) were inspected: overlay, request and scene are the intended ones.
No film exists yet of a recovery session, a floor-tool cycle or the
dishwasher door.

## 5. Rejected or abandoned approaches

| Approach | Why rejected |
|---|---|
| Executing the best candidate when the planner predicts a clash | Hides planner failure inside dynamics noise and can be credited by luck; the baseline does this |
| Single clearance number for all geometry | Could not distinguish "fingers beside the article" from "forearm through a cabinet"; replaced by categories |
| Larger RRT budget as the answer to transit refusals | 95,000 checks per refused request; structured detours solve the same cases in milliseconds |
| A mesh twin of the planning model so that box pairs use MuJoCo's general convex routine | 3.1× slower per collision pass (724 against 234 µs) and still subject to the stale body margin; the closed form is exact and cheaper |
| `mj_geomDistance` as the box–box reference | alternates between 0.57 and 0.00 mm for one fixed pair as the rest of the scene moves; returns zero when it fails to converge |
| Running three hardware screens beside a 16-worker batch and five engineers | load 47 on 32 threads; every job slowed and two diagnostic runs hit their time limits. Screens stopped and deferred |

## 6. Compute

All work so far ran on the laptop CPU (32 threads) except the cloth gate
(GPU, one device worker, section 4c). No paid compute.

| Item | Cost |
|---|---|
| Clearance check | 100–400 µs collider plus 60–900 µs exact box distances |
| Planning, fxdev06 (900 requests) | 4.7 CPU-hours: planned requests median 0.8 s, 90th percentile 36 s, worst 277 s; refusals median 15.8 s, 90th percentile 175 s, worst 507 s |
| Simulation, fxdev06 (1,518 executed attempts) | 17.9 CPU-hours on a machine loaded to 32–35 of 32 threads (15–25 s per attempt on an idle core) |
| fxdev06 wall time | 6,952 s on 12 workers beside seven other batches |
| Inherited checks | 696 tests in 82 s; audit of 51,606 records and 202 documents |

Refusals are the expensive case: the planner exhausts every grasp family,
stop and detour before it gives up. A time budget per request and an early
geometric exit (for example "the shelf opening is lower than the forearm")
are open work; they matter for autonomy, where a refusal should take seconds.
