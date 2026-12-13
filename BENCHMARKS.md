# Benchmarks and fair comparisons

Use `codex-checkpoint-01` as a fixed, full-history reference. Results
are from simulation, analytical comparisons or public reference data.
No hardware result was measured on the proposed robot. Reproducing a
published result and improving the robot are separate deliverables.

[Setup and replay](#reproduce-before-changing-the-model) ·
[G7 results](#published-scores-at-the-checkpoint) ·
[Comparing designs](#compare-a-proposed-architecture) ·
[Perception and recovery](#perception-delayed-feedback-and-recovery) ·
[Material and compute](#material-and-compute-controls) ·
[Cloth motion](#moving-arm-cloth-protocol)

## Reproduce before changing the model

Install the [locked runtimes](LOCAL_ARTIFACTS.md) and run the native
checks there. From the project root, the minimum offline evidence path is

```bash
source scripts/env.sh
python -m scripts.history_audit
python -m scripts.paused
python -m scripts.verify --tracked
python -m robot.run replay twintray-0002-471482f0
python -m robot.run replay twinrooms-0015-b6b149db
python -m robot.run replay sightmove-0179-e4c73564
python -m robot.run replay readback-0025-498e4967
python -m robot.run replay bumpseek-0029-c071635c
```

These exercises include a continuous kitchen action, a changed plate
scene, synthetic sensing, delayed wrist response and a failed recovery.
Read the expected events in the records. The native replay checks
assets, outcome, event list and saved metric values, using the verified
source at the recorded revision. It does not require matching wall time,
GPU utilization or compressed video bytes. Inspect each discrepancy.
The audit checks recorded inputs and analysis, without rerunning every
trajectory. It reports the number of ledger entries including interruptions,
negative controls and camera repeats. That number is never the denominator
for task reliability.

### Record, repeat or start a new comparison

- Find an ID in the [evidence index](evidence/index.md), a CSV, a figure's
  report or a film manifest. A run ID identifies a single attempt. Its
  prefix before the last two hyphens identifies the batch. Look in
  `evidence/runs/<batch>.*.jsonl` and `evidence/configs/<batch>.json`.
  Use the exact `replay` field, including the GPU wrapper where specified.
- A regular `batch` command skips finished cases, follows the frozen
  source and retries outstanding cases only. It cannot measure fresh
  replication of a completed batch. A replay of an interrupted attempt
  follows the completed retry when available. A missing case stays open.
- `python -m robot.run batch twintray --dev --workers 2` exercises the
  current code as independent scratch trials in `.local/development`.
  `--dev` uses a new local batch ID. An old scene on the current code
  can also be a useful regression. Its source can differ from the original.
- For new publishable work, document the hypothesis, controls, stopping
  rule, decision metric, assistance and planned output in
  [the protocol](paper/experiments.md) first. Use a new scene/batch name.
  Commit the runner, source, inputs and any scoring code on the authorized
  development line. Run without `--dev`. Inspect the new config and
  records. Keep all failures, interruptions and parent IDs. New graphics
  are separate recordings and add no observations to the primary rate.

## Three evaluations on matched hardware

| Mode | Information and actuation | Interpretation |
|---|---|---|
| M | Accurate geometry and object state, reference motion, finite simulated mechanism, contact and actuator dynamics | A failure under one reference can be an approach, timing, calibration or model problem. Establish command feasibility before claiming a hardware limit. |
| E | Matched task and known scene, executed with the study's sampled state, feedback, latency, loss and control limitations | Compare M-only and E-only passes and the first divergent state. A gain in E can also indicate sensitivity to contact. |
| A | Limited deployable inputs as described for each experiment. Truth for scoring only. Some studies supply category, initial station or task identity | Identify missing perception, unobservable state, stale estimates and recovery limits. No whole-home autonomy claim. |

Treat development, held-out, guided, fixture-assisted, synthetic and
physical results separately. A controller can use a different internal
representation. It must honor the same information boundary. Count every
scheduled request in its declared cell including a refusal or a safe stop.
Use additional conditional rates to diagnose the mechanism. Record the
number of policies, retries and interventions separately. Never count
individual retries as independent successful requests.

## G7 · Previously unseen rigid requests

The [registered protocol](paper/experiments.md) froze five blocks,
`homesone` through `homesfive`. [The generator](scripts/transfer_set.py)
starts at 12,420,000 and adds `100 × draw + 4 × task index + cell index`.
Draws 0 through 24 are grouped five at a time. Task order is
[home_layout.FULL](robot/home_layout.py). The four cell names in order
are `same`, `item`, `room` and `both`. Each mode has **25 requests per
task and cell, 100 per task, 375 per cell and 1,500 total**. Reuse each
scene across M and E only. There are 3,000 primary records. This set
contains no A or cloth runs. G8 and G9 answer other questions.

The generator uses independent object and room streams. Within-category
changes include size, proportions, mass, yaw, contact friction and,
where applicable, section count, taper or brush stiffness. Changed
objects use 1.13–1.29 scale and 0.22–0.39 grip friction. Changed rooms
alter support geometry, aisle, clutter and poses and include side returns
and overhead units. [Original ranges](robot/home_layout.py),
[domain corrections](robot/home_domain.py) and [held-out changes](robot/home_holdout.py)
all matter. These are synthetic families under controlled shifts.
They do not estimate the frequency of real homes or unseen object classes.

### Action definitions

Start empty, both arms installed, chassis free. The chosen arm, parking
offset, grasp, approach and withdrawal must be compatible with the scene.
Objects remain free except for drawer and cupboard joints. Coordinates
are in the task frame with x forward, y left and z up.
[Reference code](robot/home_motion.py) constructs these destinations.

| Task key | Required work in addition to the common gates |
|---|---|
| `cup`, `mug` | Individually turn by 0.66 rad and place at Δx −26, Δy −149 mm. A mug has a handle. |
| `bowl`, `plate` | Reorient by 0.66 rad and shift −202 mm along y. Evaluate landing and excess support force. |
| `spoon` | Pick a flat utensil and transfer by (−26, −149) mm. Apply the support force screen. |
| `block` | Move a small free block by (−26, −149) mm. |
| `scrubber` | Grasp the original rigid sponge proxy, wipe, return to start and withdraw. |
| `drawer` | Grasp and pull the slide, target 156 mm. Final opening at least 120 mm. |
| `cupboard` | Open the hinged leaf, target 0.56 rad. Final opening at least 24°. |
| `shelf` | Withdraw a jar 176 mm toward the robot and release on the target surface. |
| `handoff` | Exchange arms, move to the mirrored y coordinate, and achieve simultaneous hold for at least 135 ms in the last 150 ms of sharing. |
| `bin` | Use both arms on the wide load and shift it 85 mm toward the robot. |
| `sink`, `rack` | Retrieve a free vessel from each confinement, shift −313 mm in y and place one lip height higher. These are separate extractions. |
| `palmbrush` | Pick up, wipe and return a spring-loaded household brush proxy. |

### Gates applied to each request

1. **Construction and stow.** Report the minimum support and room
   margin, initial article penetration and robot overlap. A negative
   structural margin or article penetration over 0.01 mm makes a
   scene invalid. A positive robot overlap is a robot failure. Preserve
   the original request and do not draw a replacement.
2. **Reference.** Keep refusals for reach, limits, speed or lack of a
   candidate. Record the selected route, initial state, program hash,
   clearance and all attempted stops. Predicted negative clearance
   disqualifies a trajectory even if it reaches the goal. Also report
   the sensitivity to requiring at least 4 mm clearance. This sampled
   screen can miss collisions.
3. **Action.** [home.py](robot/home.py) checks parking within 15 mm and
   2°, motion before gripping at most 8 mm, required pad contact for
   at least 108 of the final 120 ms of closing and 90% of transport,
   and object-relative drift at most 8 mm. A free item must spend at
   least 50 ms held, clear of support and lifted at least 40 mm.
   Dishes must finish within 10° of commanded yaw. Wipes need 120 mm
   of loaded travel at 2–18 N with a peak no greater than 30 N.
4. **Completion.** A free article must finish within 25 mm of goal,
   tilt ≤12°, speed ≤0.05 m/s and support for at least 250 of the
   last 300 ms. All actions need pad separation for the last 300 ms
   and withdrawal ≥60 mm. [Monitor](robot/monitor.py), reference, joint,
   actuator, wrist, collision, stability and drive gates remain active.
   Examples include modeled duty ≤1, support reserve ≥30 mm and
   accumulated wheel slip ≤30 mm after the initial transient. Record
   the first event and every additional event.
5. **Load.** For plate, bowl and spoon, require sampled excess normal
   support load ≤10 N. This sum of article/support normal forces above
   static weight is sampled at 200 Hz from 0.30 s. It gives no continuous
   bound. The raw event-free pass in a shard can fail this extra screen.

The [G7 analysis](scripts/held_report.py) assigns the first applicable
category in this order — `invalid`, `robot_overlap`, `path`, `predicted`,
`action`, `load`, `complete`. Only the last receives credit. For each
task and cell report count, denominator, 95% Wilson interval, worst
margins among all motions and among credited motions, paired gains and
losses and percentage-point change from `same`. With only 25 cases per
task and cell, zero misses still leaves considerable uncertainty.
Never treat paired M and E as 200 independent homes per task.

### Published scores at the checkpoint

[All results](evidence/unseen.md) · [Figure](evidence/figures/unseen.svg) ·
[160 summaries, including each task and stratum](evidence/unseen.csv) ·
[Original recordings](evidence/unseenfilm.json). The five detail CSVs
listed in the report preserve the action, initial state, selected
reference, measurements as logged and source IDs. The first
three columns of counts below are unconditional on finding a route.

| Stratum | Requests per mode | Credited M | Credited E | E %, descriptive 95% Wilson interval | E with 4 mm required |
|---|---:|---:|---:|---|---:|
| Familiar ranges | 375 | 348 | 345 | 92.0 [88.8, 94.3] | 320 |
| Object shift | 375 | 337 | 336 | 89.6 [86.1, 92.3] | 298 |
| Room shift | 375 | 94 | 94 | 25.1 [20.9, 29.7] | 83 |
| Both | 375 | 93 | 94 | 25.1 [20.9, 29.7] | 83 |
| Total | 1,500 | 872 | 869 | 57.9 [55.4, 60.4] | 784 |

The [raw action](robot/home.py) passed on 873 M and 876 E motions.
Both modes had 73 refusals, 462 negative predicted gaps and 965
commandable starts with nonnegative gaps. No invalid or initially
overlapping starts. From those 965, M lost 93 actions and E lost 91
plus five on the load gate. All five M-only passes were bowls or
plates. The two E-only passes were brushes. A raw pass can be excluded
for overlap or load. Do not pool 36 interrupted attempts or the nine
recordings with the 3,000 completed primary runs. The [closeout](paper/experiments.md)
documents the visibility of a raw progress count before completion.

[Route sampling](robot/home_routes.py) tests selected pairs at phase
boundaries and intervals up to 75 ms. The returned gap is capped at
4 mm. It excludes self-collision. The dynamic monitor records the
first disallowed pair immediately. It flags a collision after 20 ms of
sustained interference. There were 22 E collision events despite a
nonnegative screen. All 22 had a 4 mm estimate and 19 were handoffs.
Two credited cupboard motions had briefer disallowed contact. Keep
**867/1,500** as an exploratory E count rejecting any observed disallowed
touch. The preregistered result is 869/1,500. A hardware design needs
independent continuous clearance and contact protection.

### Historical G7 reproduction

The exact source commit of all five primary blocks is
`b3352b2b18d5489bda3f264fc9da125be9541c67`. The tagged runner
automatically resolves it from history. The following sample covers a
successful turn, an overhead cabinet hit, a load-only exclusion, a
handoff collision and a credited cupboard opening with brief contact.

```bash
source scripts/env.sh
python -m robot.run replay homesone-0301-af1d10a3
python -m robot.run replay homesone-0302-004ce36b
python -m robot.run replay homesone-0308-51e5c2c9
python -m robot.run replay homesone-0401-3d4a1175
python -m robot.run replay homesfour-0515-85ed171f
```

To enumerate the complete historical suite without running it, generate
a list in a clean installation after the independent self-comparison.
This list contains no film repeats, interruptions or development draws.

```bash
python - <<'PY'
from scripts.compare_homes import DEFAULT, audit, index, rows
from pathlib import Path
data = list(rows(DEFAULT))
audit(index(data, baseline=True), DEFAULT / "unseen.csv")
ids = [r["run"] for r in data]
assert len(set(ids)) == len(ids) == 3000
Path(".local/g7-ids.txt").write_text("\n".join(ids) + "\n")
PY
```

Only for a separately scheduled full reproduction, replay one listed ID
at a time with the same command and locked environment. Keep a verified
completion log keyed by run ID. Stop on the first mismatch and preserve
the existing `.local/replays` and that command's full output. Explicitly
report source, compiler and load differences. Do not interpret a matching
`fail` as a replay problem. The full suite took hours on the original
machine even with multiple workers. The summary audit and sampled replays
are the recommended first check.

## Compare a proposed architecture

A fresh design should be free to change its arm count, links, passive
compliance, hand, lift, navigation and planner. Preserve the **external**
request, initial household geometry, perturbations, goal, scoring and
information available to each mode. Copying the old joint commands into
another mechanism would conflate inverse kinematics with capability.

1. Before observing candidate results, record dimensions, cost, power,
   payload and thermal assumptions, allowed sensors, aids, solver and
   clock, allowed preparation, attempt and planning budgets and
   the decision threshold. Distinguish necessary adaptation from a
   change to the benchmark. Retain the old controller on the original
   architecture as a control. Where feasible run a hardware-only change,
   a controller-only change and their combination.
2. Start with the [G6 development cases](evidence/twin.md). Check
   feasibility of a reference, collision envelopes and task contact,
   including retrieval, release and retreat. Seek an inexpensive
   physical discriminator if the result turns on estimated material,
   tolerance or actuator data. Report full added delivered cost and
   losses on other task families.
3. For an **exact historical regression**, read the original request
   from [the five scene files](scenes/) and generate the environment
   with `robot.home_domain.conditions` at the checkpoint. Preserve
   the original room hash. Derive different commands for a new robot.
   Keep both arms or the entire replacement mechanism present on
   one-handed tasks. Run M and E on the same new hardware, with an
   independently checked path and the same starting state per pair.
   Compare A separately with matched sensors and no scene truth.
4. Compute rates on the scheduled requests. Pair identities by task,
   stratum, mode and seed and verify the room hash. Count improvements
   and regressions separately, including when their net difference is zero. For a new claim,
   show an interval for the paired difference using a predeclared
   analysis such as a stratified bootstrap resampling matched requests
   together. Use the same resampling unit for both modes. Report all
   tasks and protect safety margins and previously working actions.
   A simultaneous change to solver and mechanism needs crossed controls.
5. After examining G7, these requests are public regressions. Freeze
   fresh disjoint seeds, unseen items and room families before testing
   transfer again. Use at least 100 new requests per task, and more
   for high reliability. Do not optimize on the new tests. Save the
   full attempted sample including failures and repeat the interpretive
   checks on physical measurements when authorized.

### Portable comparison tool

[scripts/compare_homes.py](scripts/compare_homes.py) is a read-only
standard-library check. It independently assigns credit, verifies the
published 160 summary rows and joins by request identity. It accepts
a directory containing `homesone.csv` through `homesfive.csv` or one
CSV with all candidate rows. First compare the checkpoint to itself.

```bash
python -m scripts.compare_homes evidence > .local/self-compare.csv
python - <<'PY'
import csv
with open(".local/self-compare.csv") as stream:
    rows = list(csv.DictReader(stream))
assert len(rows) == 160
assert all(int(r["gains"]) == int(r["losses"]) == 0 for r in rows)
PY
```

For another implementation save the unchanged checkpoint evidence in
the comparison environment and replace the positional input with the
candidate path. For example, from the verified reference checkout

```bash
python -m scripts.compare_homes .local/candidate.csv --baseline evidence > .local/paired-comparison.csv
```

A candidate must supply these fields for **every** scheduled request.

| Column | Meaning |
|---|---|
| `run` | Unique attempt ID linked to the candidate's input, source and result. |
| `task,cell,mode,seed` | Identical request key. Preserve M and E labels and distinct IDs. |
| `room` | Full lowercase SHA-256 digest of the same original environment. Do not hash the replacement robot into this field. |
| `valid` | Original scene validity, separate from any robot overlap. |
| `robot_overlap_mm` | Nonnegative initial robot penetration. Zero if clear. |
| `executed` | 1 for a motion, 0 for a refusal. Include both. |
| `screen_mm` | Minimum predicted margin in mm. Empty only when no command runs. |
| `passed` | Raw action gate including all physical monitors. No retries or interventions eligible here. |
| `peak_N` | Finite nonnegative peak excess reaction on executed plates, bowls and spoons only. Leave other cells empty. |

Use 0/1 or True/False for booleans. Keep the full candidate ledger,
controller, timing, command and state hashes, force and failure traces
for independent inspection. The tool audits the join and arithmetic.
It cannot detect fabricated measurements, detect truth leaking into A
or validate a different contact solver. If scene geometry, assistance,
clock or scoring differs, label the new test and run both controls on it.
Do not silently reuse old totals.

## Additional reference panels

| Source and reproducible scope | Baseline and key failure |
|---|---|
| [F1 vacuum](evidence/floor.md), [mechanical gates](design/floor.md) | 42 matched combinations per jaw type, 0 independent and 8 linked passes. The linked Twin with coordinated drive passed through 10 N at nominal settings. Grip, wrist duty, tip reserve and wheel slip limit harder pushes. Prepared start. |
| [F2 architecture](evidence/architecture.md) | Retimed analytical feasibility, nominal/stress out of nine. Aha estimate 1/0, Twin 9/7, boom 9/7, serial 2/1. Keep fixture and packaging assumptions. |
| [G6 hand and room](evidence/twin.md) | M and E each 14/15 nominal, 49/60 varied. The continuous drawer, block and cup sequence preserves state between actions. Check [action rows](evidence/kitchen_actions.csv). |
| [G6f wipe](evidence/wipe.md) | Rigid sponge 0/10. Assumed compliant pad 10/10 at each depth. Handled brush 8/10 with return, despite 10/10 on work. Keep the rigid sponge in G7. |
| [G8](evidence/sight.md), [G8d](evidence/sides.md) | Same 75 development requests. M and E 63/75, A one frame 54/75 and A including estimated sides 60/75. Five wrist strikes resolved. The depth camera is a physical addition to the model. |
| [G8e](evidence/readback.md) | 75 E, 75 one-frame A, 75 with sides. Adding 20 ms readout delay to the 20 ms command condition changed no accepted result. Peak excess increased up to 5.467 N. Compare each policy only to itself. |
| [G9](evidence/recovery.md), [G9b](evidence/park_watch.md) | Block, spoon and cup under early, late or no lateral perturbation. Known M/E each 9/9, single image 3/9, timed image 6/9, one conditional retry 7/9 with six retries. Fixed 1 s parked look 9/9, two planning overruns. Count those deadlines separately. |
| [F18 device benchmark](evidence/compute.md) | Open slots, Euler, median world steps/s of 1,051 CPU v4, 1,118 Warp ×1 and 65,151 Warp ×128. The latter gives 509 per world. All three configurations failed the rest screen 3/3. Replicated worlds measure throughput. |
| [Cotton motion](evidence/cotton.md) and [VBD](evidence/markers.md) | Shell 3/15 on new motions. Newton VBD 0/3 per material on common motions. Three trajectories overlap. Controlled motion of other fabrics cannot validate grip. |
| [G3a cloth refinement](evidence/micro.md) | Six guided acquisitions passed the action gates. A 1 mm local edge retained height within 0.06 mm of the matched 2 mm result, yet force changed by over 10%. Compare topology, thickness, force, time integration and lateral drift. |
| [Earlier screens](evidence/earlier.md) | 368 completed, 102 interrupted. Keep three active stacks in eight separate from the hover pass. Assisted appliance clock agreement survives on 8/40. No aggregate score across these studies. |

### Regenerate reports from the published rows

These are **analysis** commands. They rewrite generated files. Use a
clean trusted baseline and inspect the diff. They require the native
Python environment and the checked-in manifests. No camera repeats
are needed for this path.

```bash
source scripts/env.sh
python -m scripts.twin_report
python -m scripts.sight_report
python -m scripts.side_report --records-only
python -m scripts.readback_report
python -m scripts.recovery_report
python -m scripts.park_watch_report
python -m scripts.earlier_report
python -m scripts.coupled_report
python -m scripts.held_report
git diff --stat -- evidence
python -m scripts.verify --tracked
```

For another study follow its [protocol](paper/experiments.md) and the
linked original generator in [the evidence map](evidence/index.md).
Graphics, tracking and the physical pass may have different checks.
Do not regenerate recorded originals from replays or count the selected
videos twice. Use [local artifact procedures](LOCAL_ARTIFACTS.md)
for the footage, CAD and public data prerequisites.

## Perception, delayed feedback and recovery

These development controls hold the rigid robot and the installed
camera mass fixed within each comparison. They use 15 nominal plus
60 varied starts, or the separately specified nine disturbances.
Keep the supports, clutter, free articles, local timing and final
withdrawal. The supplied category and synthetic opaque depth simplify
the problem. Use [the protocol](paper/experiments.md) for the full
sensor, observation and motion rules.

### G8 · From the same frame to a complete action

1. `onboard` tests 75 scenes at each of three colliding camera
   mounts. At stow generate 512 × 384 depth with 1 mm coding, a
   0.28–3 m range, 5.5% random dropout, calibration and depth errors.
   A sufficient target region has at least 40 pixels spanning at
   least four on each axis and ten on the longer axis. Recast rays
   without the robot for scoring occlusion only. Right and center
   each covered 75/75. A static observation earns no manipulation credit.
2. `eyefit` uses the identical right-post images, requested category,
   calibration and category priors. Require errors ≤10 mm in planar
   position, ≤5 mm in support or opening height, ≤5 mm in grasp width,
   ≤6 mm in free article height and ≤6° modulo 180° for relevant
   axes. The fit passes 73/75. Include both misses in motion. Never
   pass reference object IDs, true room planes, image labels, noise
   parameters or pose errors to the estimated-scene policy.
3. `sightmove` pairs 75 M, 75 E and 75 A attempts. M and E get exact
   geometry. A sees one frame, estimates article, support and
   obstacles and uses nominal mass and friction. Reject an unavailable
   fit, an invalid reference or a predicted conflict. Count every
   refusal. Apply the action, stability, release and excess-load gates
   above. Both known-pose modes completed 63, the estimate 54.
   `sidescan` changes the nearby wall inference on the same image,
   completing 60. The accepted count includes seven gains and one
   loss, with 11 refusals overall. Keep the view and task-specific
   planning separate when evaluating a replacement sensor.
4. A grip warning uses the last 120 ms before lift or pull. Median
   aperture below 2 mm, bilateral contact for less than 90% of this
   window or of carry can indicate a miss. In G8 these are recorded
   warnings. The initial E and A work delays motor commands only.
   `readback` adds four samples of delay at 200 Hz to local grip and
   wrist observations on each E and A comparison. Preserve the 20 ms
   command delay, losses, end-state checks and all 225 opportunities.
   Compare peak forces and missed warnings even when pass counts tie.

### G9 · A bump, a retry and an additional observation

Use `bumpblock` and `bumpseek` together. A block, spoon and cup each
have a no-force control and two motion starts. During a 3.5 s wait,
the early and late disturbances apply mass × 8.6 m/s² toward −Y for
120 ms at 0.42 or 2.23 s. The displacement follows contact dynamics.
Keep the target relative to the actual post-wait pose. Use the post-wait
state for M and E. Give A the initial frame, an alternative timed look
at 1.75 s or one conditional retry. Keep the 20 ms measurement delay.
A receives no trigger time or disturbance ground truth.

For the retry, stop closure on a shortfall greater than the larger of
4 mm or 7% of nominal width, or on failing the local final-window check.
Reopen, hold the pre-lift pose for 1.6 s and reverse to stow, preserving
all state. Wait 0.6 s, observe again and permit at most one new attempt.
The original physical gates apply continuously. Never erase a prior
collision, reaction, slip or stability failure because the object ends up
in place. Count one opportunity per policy per disturbance. The five
policies scored 9, 9, 3, 6 and 7 of 9 respectively.

`parkcup` and `parkrest` use a second view from the stopped base,
registration by commanded travel and a fixed stop for the revised
motion. Admit no discontinuity at the join. Allow one second of
simulated hold and no retry. Preserve a warning withdrawal as a miss.
Report 9/9 task outcomes alongside **7/9 within the measured planning
allowance**. Recheck wall time on the replacement machine. The recorded
replay comparison excludes wall time. Post-park disturbance remains open.

The following are two pairs of development examples, first an inferred
side wall on a plate approach, then the displaced cup. The motion starts
are matched within each pair. The sensing and recovery programs differ.

```bash
source scripts/env.sh
python -m robot.run replay sightmove-0179-e4c73564
python -m robot.run replay sidescan-0029-c1b59e13
python -m robot.run replay bumpseek-0029-c071635c
python -m robot.run replay parkcup-0000-4acb6df0
```

See the [image comparison](evidence/sidefilm.json), [retry originals](evidence/retryfilm.json)
and [after-parking originals](evidence/parkview.json) for the continuous
recordings. Freeze fresh draws, hidden post-observation motion and
compute limits before claiming generalization of these policies.

## Material and compute controls

Use the [licensed archive instructions](LOCAL_ARTIFACTS.md) before a
measured-specimen replay. [Marker records](evidence/markers.csv) and
[the shell rows](evidence/cotton.csv) identify the version, controller
and clock. Match the exact sample and frame range. The two upper corners
drive the material. Evaluate the other markers in the measurement frame
after 0.5 s. For the independent shell require free RMS ≤15 mm, 95th
percentile ≤30 mm, free RMS below a rigid translation and yaw of the
initial shape, and ≤0.1 mm error at the driven corners. Count the
**movement** as the sample. Preserve the solver, contact search and
strain exclusions. The [localized pull controls](evidence/biaspull.csv)
missed 24/24 while full-edge checks passed 16/16. Using a material fit
outside the tested boundary conditions needs new evidence.

The adequate-search shell pair measured 601 steps/s CPU and 23,354
steps/s GPU. Both missed the motion criteria. The [F18](evidence/compute.md)
throughput comparison uses another model and a different clock. Its free
towel rest screen requires at most 3 mm displacement, no more than 25%
strain, full integration and finite, warning-free results. Report total
world steps/s, speed per world, compilation cost, monitored wall time,
peak host and device memory and ordered replay agreement separately.
Keep device utilization and thermal events with the run. A faster
batch of wrong solutions cannot qualify household contact.

## Moving-arm cloth protocol

Compare [the coupled study](evidence/coupled.md) using the same room
and nominal reference within a task. A flat tapered sheet represents
a collapsed sock. The table towel is 240 × 320 mm. The three-article
start puts an upper sock above a skewed cloth and a lower towel. All
begin with open empty hands on uninterrupted supports. M knows the
initial poses. The shelf camera and practical article recognition are
outside this test.

- Separate 25 mm native MuJoCo 3.3.7 flex from the moving arm coupled
  to a fine Warp shell under MuJoCo 4.1.0. They differ in constitutive
  law, contact and integrator as well as spacing. Mesh evidence comes
  from within-solver 4 mm to 2 mm comparisons. Sock pairs compare
  4 and 8 kHz wrist exchange at 2 mm. Use [the registered protocol](paper/experiments.md)
  and [coupled pairs](evidence/coupled_pairs.csv) for the exact draws.
  Shell integration runs at 240 kHz after activation, with reaction
  at the robot exchange period. No kinematic attachment.
- Require ≥90% paired loading during each scored interval, ≥40 mm
  sustained lift over 350 ms, ≥5% material area raised 25 mm,
  patch motion ≤12 mm, release, settling and withdrawal ≥40 mm.
  In a pile also require <8 mm lower lift, <10 mm lower drift and
  <0.05 N lower-layer load during hold. Keep the collision, force,
  strain, penetration and coupling diagnostics. A pass is a pickup
  and release on a nominal article. It establishes no complete fold.
- Mesh agreement requires equal decisions, no numerical fault and
  differences within 5 mm sustained height, 5 mm tracked displacement
  and 5 percentage points raised fraction. Check each force change
  against 10% separately. A matched failure can satisfy the agreement
  check. A relative difference at tiny contact force needs the absolute
  values alongside it.
- Single-article shell outcomes were 9/10 across the selected
  tip, mesh and clock variants. R2 towel drift changed from 12.302 to
  11.337 mm, swapping the outcome and changing sampled force by 14.2%.
  The corrected native singles passed 0/4 and the native pile controls
  0/2. The four shell pile attempts all failed. The native R8 and R2
  trials resumed at rigid steps 26,800 and 29,200 respectively, reaching
  71,720 each. Native accumulated times include the saved portions.
  No repeated sample estimates household reliability.
  Keep the old mixed-contact-dimension cases out of this comparison.
- Use [the per-attempt rows](evidence/coupled.csv) for exact replay
  commands and [the original views](evidence/contactfilm.json) for video.
  The paired towel runs below are optional, compute-intensive GPU
  replays. No physical or material calibration follows from a match.

```bash
source scripts/env.sh
bash scripts/gpu-run.sh replay towelink-0000-f277c78b
bash scripts/gpu-run.sh replay towelink-0001-098ddda4
```

When changing sign conventions, contact interpolation or mesh,
rerun measured sag, stretch, bending and layer controls. Include
holdouts against **physical** fabric measurements where available,
mesh and clock ladders and a no-hand control. Count numerical
failures and report their effect on each decision. Reserve hardware
selection for a conclusion robust to solver choices and the
[passive test](hardware/surface.md).
