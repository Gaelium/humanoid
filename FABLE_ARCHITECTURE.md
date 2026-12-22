# FABLE_ARCHITECTURE · independent architectural review and design decisions

This is the independent review of the Codex checkpoint (`codex-checkpoint-01`)
and the design record of the Fable line. Statements are labelled by how they
were obtained: **[measured]** means computed or simulated in this line,
**[reviewed]** means read from the inherited code, ledger or documents by one
of the ten read-only reviewers of 13 Dec 2026 (notes kept locally under
`.local/fable/understand/`), **[judgement]** means an engineering estimate
that still needs an experiment. Results belong in `FABLE_EXPERIMENTS.md` and
`FABLE_COMPARISON.md`; this file holds reasoning and decisions.

## 1. What the checkpoint is

A 51 kg simulated machine ("Twin outboard155"): differential base with a rear
caster, two masts 0.47 m apart, on each a lift (0.17–1.30 m) carrying a
horizontal two-link arm (365 + 365 mm), a three-axis geared wrist and a
160 mm wide parallel jaw with 104 mm wide pads. 16 actuated axes, 22 motors,
about USD 2,778 by its own most favourable costing. Nothing physical exists.

Its one integrated held-out result (G7: 15 tasks, 100 requests each, truth
geometry, two execution modes) is 869/1,500 with delayed control: 681/750 in
familiar rooms and 188/750 in changed rooms.

## 2. Independent assessment

### 2.1 The changed-room collapse is mainly a motion-generation limit

- Every G7 motion is a hand-written list of Cartesian waypoints for one grasp
  per task (top-down for all free articles except the shelf item), one elbow
  branch, a base that only moves fore-aft, and a search over at most four base
  stops. The clearance screen samples every 75 ms, ignores the carried article
  and ignores robot-robot pairs, and the route chooser executes the least bad
  candidate even when it predicts penetration. **[reviewed, confirmed by
  reading `robot/home_motion.py`, `robot/home_routes.py`, `robot/machine.py`]**
- Of the 562 changed-room misses in E, 535 are "no path" or "predicted clash".
  The first clashing pair is most often the raised forearm beam against the
  wall cabinet (`afore upper_unit`), then upper arm against a side return.
  **[measured from `evidence/homes*.csv`]**
- With the hand pointing down the wrist stack is 0.31 m above the TCP and the
  programmed cup grasp needs 0.49–0.50 m under a wall cabinet. G7 draws
  0.32–0.55 m. A horizontal hand needs about 0.22 m. **[reviewed; the 0.33 m
  fingertip-to-forearm-top figure was measured here]**
- The first request examined (cup, changed room, `homesone` case 2) is refused
  by the baseline with a −41 mm predicted clash. A collision-aware planner
  with a side grasp completes it on the unchanged machine in both M and E.
  **[measured, see FABLE_EXPERIMENTS.md fxdev00]**

Conclusion: the 188/750 figure cannot separate hardware limits from planner
limits. The first decisive experiment is therefore controller-only.

### 2.2 Real hardware limits that the planner exposes

These remain after planning and are the inputs to the hardware study.

- **Wide hand.** The 104 mm pad and the 164 × 52 mm carrier 34 mm behind the
  TCP cannot enter gaps beside neighbouring objects. In G7 half of the
  changed-room cup, mug, block and spoon requests place a 58 mm canister
  about 47 mm from the requested destination, on the robot's side. The
  article can only be set down by a hand that is no wider than the article on
  that side. **[measured]**
- **Tall wrist stack and raised forearm.** Top-down work under wall cabinets
  is excluded below about 0.40 m. Flat articles (plate, bowl rim, spoon)
  have no side grasp, so they depend on it. **[measured / reviewed]**
- **Reach.** Top-down reach into a counter is about 0.49 m from the front
  edge; deeper articles need an extended hand. **[reviewed]**
- **Base.** One commanded degree of freedom. No heading or lateral placement.
  The stowed robot is 1.25 m wide with elbows out against the project's own
  760 mm doorway assumption. **[reviewed]**
- **Wrist drive.** The paired-servo wrist pitch axis is voltage limited:
  transit at the modelled speed limit clips the PWM audit. **[measured]**

### 2.3 What the checkpoint over-invested in

About 18.5 % of 51,606 ledger rows are jaw bench stops (spring cartridges,
±25 µm seats, optical readout) and most of the first 23 hours went to
fixture-assisted single-chore stations. None of the owner's four chores has a
record on the final machine. **[reviewed]** The G7 failures are access and
planning failures, not grip-regulation failures.

### 2.4 Evaluation weaknesses

- M and E differ little, so running both doubles cost for little information;
  the E perturbations are mild (10–25 ms delay, 1–5 % loss).
- The scrubber task scores 0/100 in every cell because a rigid sponge cannot
  hold 2–18 N; that is a model artifact, not a robot result.
- Cloth: no model converged across meshes, pile separation 0/6 was an
  open-loop approach-height fault (pads closed on air 0.04 mm above the
  pile), and the moving robot never folded anything. **[reviewed]**
- Cost: 55 % of the merchandise is unquoted allowances; an independent
  estimate is about USD 3,600 delivered. **[reviewed, judgement]**

## 3. Independent design position

| Question | Codex choice | Fable position | Status |
|---|---|---|---|
| Motion generation | scripted waypoints, 1 grasp per task | collision-aware planning on the exact model, grasp families, both elbow branches, carried-object checks | implemented (`fable/`), under test |
| Base | differential, fore-aft only | first use heading and lateral placement by software; then test a holonomic base in a crossed comparison | planned (stage 1b, 2) |
| Forearm / wrist | forearm raised 120 mm, belt case on top | low-profile forearm and wrist so the down-pointing stack is ≤ 0.25 m | hardware study (stage 2) |
| Hand | 160 mm palm, 104 mm pads, precision spring cartridge | narrow distal fingers on a slimmer palm, simple force-limited jaw; possibly complementary hands (one broad for tools, one narrow for clutter) | hardware study (stage 2) |
| Arm topology | two SCARA arms on two lifts | keep for now; it reaches every G7 article and the gain is in planning. Reopen only if planned results still show elbow strikes | deferred on evidence |
| Actuators | open-loop steppers, paired hobby servos at the wrist | **revised by the cost review** (`FABLE_COST.md`): closed-loop step kits cost about USD 45 more per axis and one servo matching a wrist pair costs 97–125 against 41–56, so my first judgement "cost-neutral" was wrong. Step drivers of either kind report no torque, so effort-based contact detection and software force limits need geared CAN joints (+USD 509 for shoulders and elbows) or separate sensing | open: decide with the owner |
| Cloth simulation | native flex + explicit Warp shell | implicit GPU solver with non-penetration, gated by cantilever, drape, friction and convergence tests; contact-terminated descent | planned workstream |
| Perception | truth geometry for G7; 75 camera-guided scenes | planner consumes a scene description; later built from depth observations with uncertainty margins | planned |
| Safety | none | speed and force limits near people, contact detection from motor current, safe stow, doorway-compatible stow | planned |

## 4. Highest-value opportunities and their decisive experiments

1. **Planner on unchanged hardware (controller-only).** Run all 1,500 G7
   requests with the Fable planner on the unchanged `outboard155` model,
   unchanged dynamics and scorer, forward-only base. Decisive outcome: changed
   rooms well above 188/750 with familiar rooms not below 681/750. If changed
   rooms stay below about 300/750 the hardware is the limit and stage 2 moves
   first.
2. **Base heading and lateral placement (software).** Same requests with an
   SE(2) stop chosen by the planner. Decisive outcome: recovered side-return
   and reach refusals.
3. **Hardware variants, crossed with controllers.** Low-profile forearm and
   wrist; narrow fingers; both. Screen each by planning coverage on the 750
   changed-room requests (seconds per request, no dynamics), then run full
   dynamics on the best one. Report controller-only, hardware-only and
   combined against the original controller on the original hardware.
4. **Fresh held-out homes.** New room families (islands, corner units, open
   shelving, fridge-height shelves, deeper clutter) and new seeds frozen after
   development; at least 100 requests per task; never tuned on.
5. **Chores on the integrated machine.** Fixture-free floor-tool cycle with a
   turning base; dishwasher at real geometry; two-arm wash.
6. **Cloth.** Solver gate first (convergence, cantilever, friction), then the
   first moving-robot fold and a dropped-pile separation with
   contact-terminated descent.
7. **Perception and recovery.** Scene from depth with margins; execution
   monitors that trigger replanning (grasp lost, article displaced, blocked).
8. **Cost and buildability.** Remove the precision jaw, replace paired wrist
   servos, closed-loop steppers; re-cost with quoted or conservatively
   bracketed lines.

## 5. The Fable planner (stage 1)

Design rules:

- **One model.** Planning uses the exact compiled benchmark model as a
  kinematic copy with collision margins; execution uses the unchanged dynamic
  model, servo laws and scorer. No separate hand-made collision model.
- **Clearance categories.** Robot against room, carried article against room,
  robot against itself, hand against the article to be grasped. Each has its
  own requirement (8 mm transit, 6 mm carried, 4 mm self, 2.5 mm where fingers
  must work beside the article or the support).
- **Grasp families, not one grasp.** Top, inclined and side pinches at several
  depths, headings and pad offsets; the planner picks by clearance.
- **Whole action validated before motion.** Reach, entry line, grip, lift,
  carried transfer, placement, release, withdrawal and the transit from stow
  are all checked densely (6 mm Cartesian steps, 15 mrad joint steps). A
  request is refused rather than executed with a predicted clash.
- **Transit by search.** Straight joint move, then structured detours, then
  RRT-Connect with shortcutting, for either elbow branch.
- **Placement inside tolerance.** When a neighbour occupies the requested
  destination the placement moves inside the scored 25 mm tolerance.
- **Time parameterisation from drive limits.** Wrist axes use at most 52–60 %
  of the modelled speed so the voltage audit holds.

- **The base is an axis of the arm.** A planar arm that must unfold inside a
  shelf bay or under a wall unit has no room to do it at the scored stop. The
  planner may stop 0.12–0.42 m short, pose the arm where nothing is in the
  way, then advance the base with the joints held (the swept base move is
  checked like any other line) and park. The checkpoint always parked first.
  The scorer samples parking at grip start, so the stop is still scored.
- **Stand-off targets.** When the approach pose itself is inside a clearance
  band (finger tips 0.4 mm above a worktop for a thin article), the transit
  ends 8–30 mm above it or 0.10–0.34 m back and slides in on a checked line.
- **Grasp height from the hand and the article.** Side-grasp heights follow
  the pad half-width of the compiled hand, and avoid steps in the article
  (a jar lid 1 % wider than the body made the pads snap).
- **Distances are verified, not trusted.** Tracing one collision showed that
  MuJoCo's contact list is not a distance oracle: body pairs are pruned with a
  per-body margin that stays zero when geom margins are widened after
  compilation, and the box–box routine returns wrong distances for separated
  boxes (−15.9× to 1.88× the true value in an audit of 429 near pairs). The
  planning copy now sets the body margins and measures every box pair in
  closed form (`fable/exact.py`), checked against two independent methods.
  All other primitive pairs agree with an independent reference within
  0.08 mm. Details in `FABLE_EXPERIMENTS.md` section 3.

Known gaps are listed in `FABLE_STATUS.md`.

### 5.1 What the checkpoint overlooked, found so far

| Finding | Evidence | Consequence |
|---|---|---|
| The changed-room collapse is mostly motion generation, not hardware | same machine, same scorer, all fifteen tasks: changed rooms 599/750 against 188/750 in E, no changed-room request lost (development data, `FABLE_COMPARISON.md` section 2) | hardware changes are judged only after planning |
| Parking before posing wastes the one long axis the machine has | all high-shelf refusals in familiar rooms removed by drive-in transit | base motion belongs inside manipulation plans |
| One grasp per article | side, inclined and offset pinches solve canister and wall-unit cases | grasp families |
| No alternative when the scripted path is predicted to clash | 924 of the 3,000 frozen baseline attempts end at the stage "predicted" (not credited) | search over grasps, branches, transits and carries; refuse only when all fail, and count refusals as failures |
| The stowed machine is 1.25 m wide | inherited stow pose spans y ±0.626 m; a clash-free pose 0.60 m wide exists at three carriage heights | doorway travel pose (section 5.2) |
| Contact lists used as clearance | defects above | exact distances on the planning copy |
| Two-arm articles carried with one fixed hold | bowl, plate and bin in changed rooms: 13/150 for the checkpoint, 139–140/150 with hold pairs chosen per room (fxbimanual03) | a dish may be held level along the rim or by two holds on its near half, which keeps the wrists out from under a wall unit |
| The stated cost leaves out lines the machine cannot work without | `FABLE_COST.md`: USD 2,777.56 reproduces, a complete two-arm machine is expected near USD 4,860 | cost-down changes must come from the architecture, not from the price list |
| The modelled posts are rigid | desk statics: a 2040 post droops the hand 6–29 mm under arm and payload, more than the planner's clearances | structure must be part of the design before any plan is trusted on hardware |

### 5.2 Travel pose

The inherited stow pose is 1.252 m wide (top at 1.369 m), wider than an
interior doorway (about 0.76–0.81 m clear). 603 clash-free arm poses narrower
than 0.80 m exist on the unchanged machine; the narrowest is 0.600 m wide and
0.653 m long (shoulder −0.48, elbow −2.70, pitch 1.57 rad, mirrored for arm
B) at carriage heights 0.5, 0.9 and 1.3 m. It is a kinematic result only: no
doorway traversal has been simulated yet.

### 5.3 Skill families beyond single-arm pick and place

All use the same planning copy, clearance categories and refusal rule; all
are executed in the unchanged dynamics and scored by the unchanged gates.

| Family | Method | Status (development data) |
|---|---|---|
| Drawer and cupboard (`fable/skills_furniture.py`) | the handle bar is pinched from several approach directions and hand headings; the pull follows the joint of the furniture model (line or arc) with the base as an extra axis; candidates ranked by a cost that keeps the wrist inside its torque and the machine inside its tip margin | 100/100 changed-room requests per mode (checkpoint 84/100) |
| Two-arm carries: bowl, plate, bin (`fable/skills_bimanual.py`) | both hands pinch a wall of the article and carry it as one rigid body; hold pairs are enumerated (opposed walls, or two holds 125–150° apart on the near half of the rim; hand down the wall or level along the rim); both arms are solved from the article pose every 6 mm of the carry; bowls and plates are set down on the two wrist force readings (bins are released open loop) | 139–140/150 changed-room requests (checkpoint 13/150) |
| Hand-to-hand transfer (`fable/skills_handoff.py`) | level side pinches on two faces of the carton, 116 mm apart in height and a quarter or half turn apart in heading; meeting point, headings and base stop chosen by clearance; the second hand's approach is validated while the first holds; in narrow aisles the base stands back so both arms work stretched | 50/50 changed-room requests per mode (checkpoint 12/50) |
| Scrubber and palm brush (`fable/skills_wipe.py`) | pinch chosen so that it closes along the stroke (carries the bristle drag by pad pressure); scrubber press regulated on the wrist force reading and scrubber strokes slow enough to stay in continuous contact; the palm brush is pressed open loop by a fixed 3.0 mm descent and stroked at 60 mm/s; low pull-back before the rise under wall units | 100/100 changed-room requests per mode (checkpoint 10–11/100); the scrubber result is about the simulator's contact law |

## 6. Decision log

| Date | Decision | Reason |
|---|---|---|
| 2026-12-13 | Start with controller-only planning on the unchanged machine. | 535 of 562 changed-room misses are path or predicted-clash; a side grasp solved the first refused request on unchanged hardware. |
| 2026-12-13 | Keep the two-arm two-lift topology until planned results say otherwise. | It reaches all G7 articles; replacing it before the planner result would confound the comparison. |
| 2026-12-13 | New evidence lives outside the frozen `evidence/` and `scenes/` trees. | The inherited audits compare those directories with the checkpoint; a separate root keeps them all passing. |
| 2026-12-13 | G7 is development data for this line. | It has been inspected request by request. Generalisation claims need a fresh frozen set. |
| 2026-12-13 | Base motion is part of a manipulation plan (drive-in transit). | Removed every familiar-room shelf refusal; no hardware change. |
| 2026-12-13 | Planner distances are measured exactly for box pairs and audited against an independent reference for the rest. | A plan reported 12 mm clearance where the true gap was 0.57 mm and the arm touched a wall unit in the delayed-control run. |
| 2026-12-13 | The matched control for fresh homes is the unchanged Codex controller run through `fable/control.py`. | It reproduces frozen rows exactly, so both controllers can be run on scenes that did not exist at the checkpoint. |
| 2026-12-13 | The USD 2,500 target is not met by any complete machine of this design. | Independent desk costing (`FABLE_COST.md`): the checkpoint's USD 2,777.56 reproduces but omits mandatory lines; expected one-arm stage USD 3,476, complete two-arm machine USD 4,860 (low 3,140, high 8,609). No price is a quotation. Cost-down candidates are tested in simulation before they are recommended (shared lift carriage, section 4e of `FABLE_EXPERIMENTS.md`). |
| 2026-12-13 | Stock Newton VBD is not accepted for cloth; a gravity-as-potential variant passes the static gates but not towel-scale folding. | Solver qualification (`.local/fable/notes/cloth.md`): free motion 2.4× too slow, fold strain 1.6–15.7 %, no physical reference data. Laundry stays unresolved. |
