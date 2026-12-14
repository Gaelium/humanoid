# FABLE_STATUS · chronological progress of the independent Fable line

Read `CLAUDE.md` first. This file records what has been done, the current
best design, what is running, and what comes next. Newest entries first.
Numbers here are summaries; the protocols and full tables are in
`FABLE_EXPERIMENTS.md` and `FABLE_COMPARISON.md`.

## Current state (2026-12-13, midnight)

- **Branch** `fable-development`, started from `codex-checkpoint-01`
  (`0db3004`). No inherited file has been modified.
- **Best design so far:** the unchanged checkpoint machine (`outboard155`)
  driven by the Fable collision-aware planner (`fable/`). Hardware variants
  (flat forearm, slim hand) are model edits under study; none is adopted.
- **Matched G7 regression, all fifteen tasks, E:** 1,348/1,500 against the
  checkpoint's 869; familiar rooms 749/750 (681), changed rooms 599/750
  (188); 480 gains, 1 loss. M: 1,346 against 872. Each task family from its
  own frozen source; a single-source repeat is pending. Tables in
  `FABLE_COMPARISON.md`.
- **Evidence level:** simulation only, known scene geometry (M and E). The
  first autonomy (A) batches are running; no physical (P) result exists.
- **All G7 numbers are development results.** The fresh held-out generator
  and matched control exist and are crash-checked; no held-out result exists.
- **Cost:** no complete machine of this design is near USD 2,500
  (`FABLE_COST.md`; expected USD 4,860 for two arms, 3,476 for a one-arm first
  stage; desk estimates, no quotation).
- **Laundry:** unresolved. **Safety:** measured in simulation, measures not
  yet in the design.

## Log

### 2026-12-14 (early) · All fifteen G7 tasks; variant defect; shared carriage

- **Hand-to-hand transfer** (fxhandoff03): 100/100 in M and E against 50/100.
  **Scrubber and palm brush** (fxwipe03): scrubber 100/100 per mode against 0
  (slow regulated strokes; a statement about the simulator's contact law),
  palm brush 98–99/100 with the line's first three losses against the
  checkpoint (familiar rooms, jaw audits).
- **All fifteen tasks, unchanged machine and scorer:** E 1,348/1,500 against
  869, changed rooms 599/750 against 188. Development data, four sources.
- **Hardware variant defect found and fixed:** the slim hand never narrowed
  its jaw carrier, because the inherited builder rewrites that part after the
  XML is generated. Every earlier "slim" figure had a full-width carrier. The
  builder now edits the compiled XML, `fable/tests/test_hardware.py` asserts
  the compiled sizes, and the screens were restarted from one corrected
  source.
- **Shared lift carriage:** kinematic audit keeps 719 of 758 existing plans
  (94.9 %) with the idle arm riding along in one of four fixed poses. The
  planner now has a `tied` option; batch fxtied01 (nine tasks, E) is running.
- **Footage:** thirteen continuous E recordings of changed-room and familiar
  requests across seven task families under `.local/fable/clips/`.
- First milestone pushed to `fable-development` (`253ba90`).

### 2026-12-13 (midnight) · First batch with no executed failure; two-arm carries; cost review

- **fxdev06** (seven single-arm tasks, drawer, cupboard; M and E; 1,800
  attempts from one frozen source, after the clearance correction): familiar
  450/450, changed 309/450 per mode against 448 and 152; 159 gains, 0 losses.
  All 759 executed attempts per mode were credited; every miss is a refusal
  (shelf 50, sink 24, rack 17, spoon 16, mug 15, cup 12, block 7).
- **Two-arm carries** (parallel engineer, `fable/skills_bimanual.py`,
  fxbimanual03): bowl, plate, bin in changed rooms 139/150 (M) and 140/150
  (E) against 13/150; familiar 150/150; no loss.
- **Inherited checks repeated** before the first commit: 696 tests pass,
  frozen-evidence audit verifies 51,606 records and 202 documents.
- **Held-out machinery crash-checked** on the 75-request pilot with both
  controllers (0 errors each; completion not read).
- **Independent cost and buildability review** (`FABLE_COST.md`,
  `fable/design/bom.json`): the checkpoint's USD 2,777.56 reproduces exactly
  but omits mandatory lines and prices 47 of 58 lines below expectation.
  Expected: one-arm stage USD 3,476, two-arm machine USD 4,860, with CAN
  joints, lithium battery and second camera USD 5,908. Also: the posts bend
  more than the planner's clearances; step drivers give no torque signal, so
  the effort-based contact detection assumed in the safety work needs other
  drives or sensors; my earlier "cost-neutral" judgement on closed-loop
  drivers was wrong and is corrected in `FABLE_ARCHITECTURE.md`.
- **Shared lift carriage** declared as a cost-down and stiffness hypothesis
  (`FABLE_EXPERIMENTS.md` 4e); kinematic audit running.
- **Hardware study** started under the declared protocol: four variants
  screened on changed-room requests from the frozen source of fxdev06.

### 2026-12-13 (night) · Base as an axis, clearance audit, held-out machinery, safety, cloth gate

- **Drive-in transit.** The planner may stop 0.12–0.42 m short, pose the arm
  in the open and advance the base with the joints held. This removed every
  high-shelf refusal in familiar rooms. fxdev05 (seven single-arm tasks, M and
  E, 1,400 attempts): E familiar 349/350, changed 202/350 against 348 and 68
  for the checkpoint on the same requests (134 gains, 0 losses in changed
  rooms).
- **Planner distances were wrong in two ways, found by tracing one E-only
  collision** (sink 12422250: planned 12 mm, true 0.57 mm). MuJoCo prunes body
  pairs with a per-body margin that stays zero when geom margins are widened
  after compilation, and its box–box routine returns wrong distances for
  separated boxes. The planning copy now sets the body margins and measures
  box pairs in closed form (`fable/exact.py`, `fable/tests/test_world.py`).
  The inherited clearance screen (`robot/home_routes.py`) has the same two
  properties; an audit of its 1,500 frozen plans is recorded in
  `FABLE_EXPERIMENTS.md`.
- **Ceiling of the development scenes.** Of 200 changed-room cup, mug, block
  and spoon requests, 148 have an open destination (143 planned) and 52 have a
  fixed canister crowding it; at least 17 of those cannot be completed by any
  machine under the scorer.
- **Drawer and cupboard** (parallel engineer, `fable/skills_furniture.py`):
  400/400 in M and E on G7 (checkpoint 184/200 per mode), plus 200/200 in E on
  200 new seeds of the same generator.
- **Matched control and held-out machinery.** `fable/control.py` runs the
  unchanged Codex controller on any request and reproduces frozen rows
  exactly; it can also serve a hardware variant to the inherited code
  (hardware-only cell). `fable/cohort.py` freezes whole rooms;
  `fable/holdout.py` is a blind generator of five new room families (pilot of
  75 requests on disk, structural checks only). Protocol declared in
  `FABLE_EXPERIMENTS.md` section 4a. No held-out result exists yet.
- **Safety evidence** (class M, `fable/safety.py`, 611 simulations): the bare
  machine fails most contact targets at working speeds (chassis 645 N on a
  clamped leg at 0.31 m/s, lift free fall, wheels over a small limb). A sprung
  bumper with a switch, arm covers, a lift brake, a skirt and speed zones are
  simulated or listed as needed; none exists in the design yet.
- **Cloth solver gate** (GPU): stock Newton VBD fails all static gates; a
  local variant passes statics and small folds but not free motion or a
  towel-scale fold. Laundry stays unresolved. Round 2 is running.
- **Travel pose.** The inherited stow is 1.252 m wide; a clash-free pose
  0.600 m wide exists (kinematic result only).
- Aborted or unusable: three hardware screens froze different sources while
  the tree was being edited (direction only); they will be repeated from one
  source under the protocol in section 4d.

### 2026-12-13 · Stage 1 planner, first valid batch

- Independent review completed by ten read-only reviewers plus my own code
  reading; conclusions in `FABLE_ARCHITECTURE.md`.
- Wrote the planner stack: exact-model kinematic world with clearance
  categories (`fable/world.py`), both-branch inverse kinematics
  (`fable/kin.py`), dense line checks and RRT-Connect transit with structured
  detours (`fable/plan.py`), timed programs (`fable/program.py`), a joint-goal
  servo that reuses the inherited drive laws (`fable/servo.py`), execution in
  the unchanged dynamics and scorer (`fable/execute.py`), pick-and-place
  skill with grasp families (`fable/skills.py`), frozen-source batch runner
  (`fable/g7.py`) and paired comparison (`fable/compare.py`).
- **fxdev03** (seven single-arm tasks, M, 700 requests): changed rooms
  190/350 credited against 68/350 for the checkpoint on the same requests
  (124 gains, 2 losses). Familiar rooms 316/350 against 348/350; 30 of the 33
  losses were one transit-planning defect on high shelves that has since been
  fixed, the rest were a short withdrawal and a weak squeeze on slick
  articles, also fixed. fxdev04 (M and E, all fixes) is running.
- Remaining changed-room refusals in fxdev03 group into three hardware
  limits: hand too wide beside canisters (45), forearm too high for shelf
  openings (47), wrist stack too tall for lifting over a sink or rack lip
  under a wall cabinet (33).
- Two aborted batches (fxdev01, fxdev02) were invalidated by editing sources
  while workers respawned. The runner now executes a frozen copy.

### 2026-12-13 · Start

- Read the handoff documents, set up both environments, reproduced the
  baseline: 570 unit tests, all four audits, 11 exact replays, G7 paired
  self-comparison (details in `FABLE_EXPERIMENTS.md` section 1).
- Registered the paused Codex checkout for disk accounting in
  `.local/external.json`. Storage policy "normal".

## Running now

| Job | Purpose |
|---|---|
| fxhw-{flatslim,flatmixed,flatfore,slimhand}-02 | hardware screens, changed-room cells, corrected variants (the slim hand had kept its full-width carrier), one source |
| fxtied01 | nine tasks in E with both lifts tied (shared-carriage hypothesis) |
| parallel engineers | hand-to-hand transfer; scrubber and palm brush; planning from one depth frame (A); cloth solver round 2 (GPU); retrieve, operate and return a stick vacuum and a flat mop; monitored execution with recovery; dishwasher service without the door bracket |

## Next steps (in order)

1. Integrate the skill modules on the shared clearance query and run one
   single-source 15-task batch in M and E.
2. Hardware study to its declared end: best variant in full dynamics for both
   controllers (controller-only, hardware-only, combined).
3. Shared lift carriage: if the audit keeps at least 80 % of plans, plan with
   tied lifts and re-run; then re-cost.
4. Autonomy: results of the depth-frame batches; then monitored execution
   with retreat, re-observation and re-planning on the checkpoint's
   disturbance set and a larger one.
5. Stop development, freeze the fresh held-out homes (new seed origin, five
   room families, at least 100 requests per task), run both controllers once.
6. Owner's chores on the integrated machine: vacuum and mop cycle, counter
   scrubbing, dishwasher service, without fixtures where possible.
7. Cloth: pass the solver gate with physical reference data before any
   robot-coupled fold is reported.
8. Bring the safety measures and the structural findings into the costed
   design; planner time budget and fast refusal.

## Known gaps and risks

- The planner uses exact scene geometry. Nothing reported yet shows it works
  from sensed geometry.
- E perturbations are mild (M and E agree on 900 of 900 requests in fxdev06).
  Robustness to placement and model error is not yet measured for planned
  motions, some of which run with 2.5–4 mm clearances; the real posts would
  deflect by more than that.
- The base model is idealised (frictionless caster, point tyres).
- Hardware variants are geometry edits with unchanged masses; motors and
  pulleys at shoulder and elbow are missing from the collision model.
- The squeeze rule uses the known friction and mass of the article.
- Refusals can take minutes of planning.
- Each skill family has so far been run from its own frozen source; the
  two-arm module still carries its own copy of the exact-distance query.
- No configuration meets the cost target; no price is a quotation.
- Laundry, autonomy, recovery and the owner's floor tools have no reportable
  result yet.

## Storage

`python -m robot.storage` at 23:45 on 2026-12-13: policy "normal", 21.2 GB
used of the 80 GB normal budget (paused Codex tree 18.8 GB counted as
external, `.local` 1.3 GB, environments 0.5 GB). Fable batches, notes and
clips together are under 0.1 GB.
