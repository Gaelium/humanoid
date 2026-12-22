# Independent review of Fable

## Scope and provenance · 16 December 2026 UTC

The common ancestor is `codex-checkpoint-01`,
`0db3004dc9689f8f8f0aa4af2199df5ce8d044ee`. Fable reference
`9824e719022a6a34198d291a9e92998af14a4aaa` matched the remote head
when checked. The local copy of its Git objects agreed. The inherited
robot, scripts and scenes have no changes at that revision. The evidence
identifiers below refer to this commit unless identified as local. We
used only named observations from earlier development batches. No local
implementation enters the controller. The reserved evaluation remains sealed.

The [paired table](CROSS_BRANCH_COMPARISON.md) and
[analysis output](cx/results/cxarchive01.json) separate source digests,
room matches, counts, uncertainty and timing. `cxarchive01` is a
retrospective rescore. It provides no independent dynamic repetition.
A fresh run must identify its own source and scene digests. Fable's 248
reported tests remain a report. The reserved evaluation generator and
its tests are outside this review.

### Reproduce

With both histories present, from the Codex checkout in the native
environment, use the first group for the shared evidence. Only where the
original local observation files are available and read access is authorized
can the second group reproduce the additional analysis. The environment
variable points at the runs directory, not at a Python source root.

```bash
source scripts/env.sh
python -m unittest tests.test_cx_archive tests.test_cxsense_audit tests.test_cxcloth
python -m cx.archive
python -m cxsense.audit
python -m cx.comparison
python -m cxcloth.audit --out .local/cxcloth/review.json

python -m cx.archive --observations "$FX_OBSERVATIONS" | diff -u cx/results/cxarchive01.json -
python -m cxsense.audit --runs "$FX_OBSERVATIONS" | diff -u cxsense/audit.json -
```

Choose a fresh output filename when repeating the textile check. See
[optional state procedure](cxcloth/protocol.md#commands) for cloth.
Historical artifact digests refer to the files used on the analysis date.
New observations must stay distinct.

## G7 performance and fairness

**Claim supported for the recorded mix.** The manifests for fxdev06,
fxbimanual03, fxhandoff03 and fxwipe03 identify separate modified working
snapshots at the checkpoint, with SHA-256 prefixes `dbe1f8ad673e`,
`d537f871afcb`, `9902d341a6b2` and `53fe805dbef1`. Each row belongs
to exactly one of these histories. We rechecked 3,000 requests against
the five original CSVs by task, cell, seed and mode. Every room digest
matched. Full-precision local measurements agreed with the published
rounding and decisions. Across 1,310 cases executed by both controllers
per mode, all initial state hashes matched. Both reset to a neutral gap.
A hash of time, position, velocity and activation omits geometry, mass,
drive laws, subsequent commands and forces.

- Delayed control reached 1,348/1,500 vs 869. There were 480 gains
  and one regression (`fxwipe03-homesthree-0117-E`, palm brush, deep
  contact and slider speed). Familiar rooms went from 681 to 749 of
  750, changed rooms from 188 to 599. All changed-room shelf cases
  were refused. Mechanical execution reached 1,346 vs 872 with 476
  gains and two palm brush losses. Adopt these records as comparison
  targets and preserve the checkpoint scorer.
- The public Fable exports do not repeat the independent G7 preflight
  for each plan. The checkpoint has valid starts and zero initial robot
  overlap throughout. Preserve this assumption only for the historical
  B rescore. Audit each rebuilt model, including refusals. The previously
  reported clearance values use different sampling and contact rules.
  The checkpoint caps its screen at 4 mm. Fable's single-arm screen
  can omit the close approach, release and withdrawal from the reported
  minimum. Its world excludes some stowed robot pairs, allows specific
  grazes, and its handoff audit skips the drive and several jaw segments.
  Never interpret a positive screen or a passing 20 ms event gate as proof
  of collision freedom. Preserve first contact independently of credit.
- Timing on the saved records gives 1.53 s median, 79.16 s p95 and
  506.51 s maximum per request (one plan per M/E pair). Summed planning
  worker wall time was 5.67 hours. The 2,700 dynamic attempts used
  46.63 worker hours. Median planned movement was 21.73 simulated
  seconds. Scheduling and hardware affect wall time. Defer any speed
  comparison until a matched timing run.
- `fable/g7.py` imports an absent `fable/safe.py` only if the optional
  retimer is requested on a successful plan. Preserve the defect at
  this commit, keep the option disabled for ordinary comparisons and
  make a separately named repair if later needed. No safety credit.

## Hardware-only C and free heading

The local fxhwctl-flatmixed-01 observations with the checkpoint controller
reproduce 906/1,500 vs 869 E (+86, −49) and 908 vs 872 M (+82, −46).
All 3,000 preflights are valid with zero robot penetration. Of the 49 E
losses, 17 are drawers and nine cupboards. On 35 losses the **screen
witness** is a relocated yaw case against a side or opposite return.
These pairs show a geometry conflict. The logs alone do not prove
the first dynamic impact or exclusive causation. The original selection
screen omitted furniture. Evaluate D on all tasks and check enclosure,
transmission, mass and inertia before choosing the design. Preserve broad
hands as the mechanical control.

Local fxturn-probe-01 adds four plans (three blocks, one spoon) among 114
refusals, loses none of 136 previous plans, executes zero and reaches
734.21 s worst planning time. Reject under the five-plan rule. The
committed PickPlace still defaults to `turns=True`. Run that actual default
for B and distinguish an explicit fixed-heading comparison.

## Recovery

The committed fxrecover07 and local fxrecover07/08 logs share source
`f736740764e0`. Matching the four independent policies on 28 admitted
requests × five conditions confirms identical room, initial and model
hashes and disturbance settings. This admission set excludes hard
planning cases. `retry` is the checkpoint rule implemented in Fable's
harness. It is a stronger control than an old image followed by a two
second wait. The original G9 denominator differs.

Recomputing final pose, tilt, speed, support and release and checking the
union of logged events gives the reported 92/112 correct vs 58, zero
silent failures vs 39 and 37 strict vs 28. Correct includes a declared
failure after removal. With articles still present, the monitor places
64/84 vs 31/84. Of 28 removals it declares 28 vs 27. Without disturbance
both place 23/28. A placement can still fail other gates. The adapted
strict score updates the reference and rebuilds the scorer after an
external push before closure. The literal checkpoint score does not
transfer. In the force variant 100 of 140 rows are copied. Actual
three-axis wrist force availability remains open. Prioritize the
non-force monitor, verify the physical response to pushes and count
stationary, empty-handed stops and retry costs separately.

## Perception, chores, textiles and cost

- **G8.** [Independent camera audit](cxsense/review.md) verifies
  fxsight07 A 67/75 vs 54/75 and S 70/75 vs 60/75 on matching frames.
  Relative to the later S baseline, Fable A gains 11 and loses four
  (net seven). Only two distinct seeds are present. Local fxsight11
  contradicts the reported equal credit. Each mode loses two of five
  bowls at the 10 N load gate despite all raw motion passes. Planning
  reaches 308.636 s. Reject the margin option. Test the visibility
  estimator with one camera before considering more hardware.
- **Dishwasher.** The four cells of committed `fable/evidence/fxdish01.json`
  report 20/20 each. This is an assisted staged single plate.
  Fable uses 0.17 m lower stops, a different hand, ideal wrist drives and
  known plant variation. Pinch is scored to 86° on opening and from
  85.8° on closing. The rest rides on an open pad. The bracketed reference
  scores the entire 90°. Keep this as a useful assisted control.
  Require transfer to a common hand and full support checks. No matched
  task improvement or complete household chore follows from 80/80.
- **Cloth.** Independent [cxcloth01 recomputation](cxcloth/README.md)
  of fxcloth02 verifies 1/9 measured drapes within 0.05, 15.82 mm RMS
  pinched mesh disagreement and 2.90 mm timestep disagreement. Codex
  corrected the principal cylinder conversion (27/27 vs 6/27).
  Isotropic pinch failure persists. Defer gripper decisions.
- **Cost.** Fable's two-arm estimate of USD 4,859.92 adds 8% assumed
  tax to USD 4,296.22 and USD 220 freight separately. The allowance to
  the target is only USD 140.08. The relay assumption, actual packaging,
  wet operation, assembly tolerances and protective provisions remain
  unresolved. Reprice the build before treating it as feasible.

## Compiled geometry and isolation · 16 December 2026 UTC

`python -m cx.inspect_model` reproduces the
[compiled comparison](cx/results/cxmodel01.json) and the optional defect
from the verified subset. The optional path fails with ImportError after
a sentinel plan. The full Git tree also lacks the requested module. No
repair was applied. Compilation of the changed-room cup (homesone index
2) confirms identical stowed state and all body masses. Each 0.70 kg
forearm's center of mass moves 38.17 mm back and 26.87 mm down. The
two large principal moments change from 0.01119 and 0.01089 to 0.01683
and 0.01679 kg m². MuJoCo recomputes them from the edited geometry.
Thus C and D include inertia effects despite unchanged masses.
Use a separate explicit-inertia control to isolate collision geometry.
The A-side palm is 132 mm wide vs 160 mm originally. Repackaging and
the yaw transmission still need engineering evidence.

## Fresh dynamics · targeted stage

[Eight public requests](cx/diagnostic.md) in cxcontrol01 and cxg701
confirm 16/16 A and C delayed decision stages and 16/16 B gate outcomes
against the four historical sources on the selected requests. B differs
on both final states for the selected bowl. C reproduces the delayed
yaw-case interference in all three selected losses. D clears all three.
Retain B and D in the complete trial, including the palm brush regression
in B. Eight deliberately selected cases support no population claim.
Retain the original A controller, including its short-contact exceptions,
and measure zero-touch sensitivity separately.

## Delivered cost · independent desk review

The [priced bill, references and tests](hardware/cx_cost/README.md)
verify all 89 lines of the Fable file at the pin. The historical price
reproduces exactly, but the dry lean repeat reaches $6,022.24 at assumed
8% tax and $266 delivery. The optimistic alternatives still require
scope, sourcing or architecture changes. The moving cable and protection
estimates alone are $783.42 higher before tax. Hand packaging, mast stroke,
converter voltage, braking, wet protection and deck space remain open.
Reject treating $4,859.92 as a verified complete build. Keep the earlier
cost cases separately reproducible for investigations of tradeoffs.

## Single-frame action replay

[cxview02](cxsense/cxview02.md) on nine selected requests reproduces
all 18 archived fxsight07 A and S decisions, including both refusals
and four uses of the same A and S estimate. All 16 executed references
match path and terminal hashes, including reuse. Comparing to the
separate fxsight08 observations also shows a limitation of path hashes.
The programmed segments omit gap, effort and the feedback law. Four
of the alternative A paths have identical hashes, but only one has
an identical terminal state. Require actuator commands and controller
inputs as well as trajectories before reusing a deterministic control.
Retain S. H ties its score with an added 10 N gate failure.

## Independent monitored recovery dynamics

The first [40 fresh recovery sessions](cx/diagnostic.md#four-admitted-recovery-requests)
from the single committed pin reproduce the recorded fxrecover07/08
observations for every selected request, including every final hash.
Under disturbance, watch gains four correct outcomes, removes five
silent failures and adds one adapted strict credit. One present item
still fails to reach a correct outcome. Retain the monitor for a
larger test with actual synchronized waiting. It increases simulated
task time and has no demonstrated performance on the refused scenes.

## Host confirmation and transfer checks

Native fetch of origin/fable-development on 16 December 2026 UTC confirmed
the complete source ID above. The checkpoint remains the merge base.
The first 20 Codex commits reached GitHub at `93fe29a` with their
original IDs, including the original source-hash registrations.

The [optical comparison](cxsense/cxangle01.md) uses the earlier S fit
as a control. Removing a sign ambiguity gave eight additional correct
estimates on 48 new, disclosed development views. Direct stem evidence
avoided wrong accepted angles but increased refusals. Some handle pixels
remained in every view. This does not test full occlusion. Retain a
single camera pending results under genuine occlusion, latency and
integrated movement. The [4 kHz pile replays](cxcloth/results05.md)
confirm the missing outboard load in both simulated controls before
first pad collision. These studies add diagnostic evidence only.

## Codex observations on the frozen Fable planner · 16 December 2026 UTC

At `9824e719022a6a34198d291a9e92998af14a4aaa` the one-frame
fxsight07 aggregate measures executed outcomes on the existing panel.
A successful side-plane fit still leaves mug orientations unresolved.
[The independent audit](cxsense/cxangle02.md) isolates a 0.77 rad
eligibility condition in the inherited fitting code and an ambiguous
half-turn. On identical frames, dropping the condition alone added
ten wrong acceptances. Requiring direct stem evidence recovered 23
targets from the restricted stem control with no new wrong acceptances.
Retain both controls and test guidance in dynamics. No reassignment of
the published G8 credits or physical camera recommendation.

[The plate replay](cxsense/cxplate01.md) reproduced both native terminal
states in cxview02 under the frozen planner. A brief excess at 4 kHz
was detected at just three of the 20 possible 200 Hz offsets. Preserve
Fable's scoring cadence for comparisons. Report the independent full-rate
observer separately. The slower grip is a Codex experiment in execution,
with no change to the plan or the isolated optional safety import.

[Loaded-finger traction](cxcloth/results06.md) and [fixed-site
integration](cxcloth/results07.md) constrain the Codex pile simulator.
Neither supplies fresh physical validation for the Fable drape solver.
Check moving material, bilateral engagement and coupled dynamics before
changing jaw force or surface material.

## Reassessment after the owner review · 16 December 2026 UTC

The $4,859.92 working estimate in Fable `9824e719022a6a34198d291a9e92998af14a4aaa`
is credible as a provisional procurement outline. Reproduce Fable R,
B and the [reassessment](hardware/cx_cost/reassessment.md) with
`python -m hardware.cx_cost.reassess --bridge` and `--items`. On
comparable dry scope, remove $87 spares and $200 rework before tax
and replace the proposed relay with a mount for the owner's laptop.
This reduces B to $4,485.16. New expected installed cost $5,380.98
includes estimates of $359 additional brake and stop provisions,
$241.76 harness and $156.50 electrical and deck provisions relative to
B before tax. Keep these functions pending evidence for alternatives.
Maintain the original bill unchanged. Current asking prices, inherited
prices, estimates, purchased quantities and unpriced functions have
different evidentiary status. A wet-capable complete build remains
unverified. No paid orders were made.

## Reproducibility of the simulated camera and motion controls

Fable's G8 gains and the original checkpoint's side-plane method depend
on the native camera implementation. In [cxray01](cxsense/cxray01.md),
200 ray sets and 320 noisy images compiled from identical XML and state
were equivalent between 4.1 CPU and CUDA on in-range optical depth.
There were 37 geometry ID ties or disagreements and zero article boundary
differences. Neither 4.1 backend reproduced any original image. Preserve
the native 3.3.7 input stream for historical comparison. A new renderer
must be scored with both controllers on matched new inputs. Likewise,
the [rapid release test](cx/GPU.md) failed angular rate limits at two
states. No robot motion or safety result is ported between solvers.

[The cxray02 crossover](cxsense/cxray02.md) isolates 34,794 changed ray
results in four casts. Two independent legacy pruning interventions
together reconcile the modern in-range masks and distances against an
unpruned legacy control. Four sets of 64 individual legacy ray queries
also match. All 280 earlier direct rechecks retained the same decision
and reason despite the altered coverage. This supports a separate new
optical control. It does not establish unchanged article pose or actions.

## Reach checks and hardware packaging · 16 December 2026 UTC

**Reachability.** Fable's inverse in `9824e719022a6a34198d291a9e92998af14a4aaa`
already evaluates arrays. It makes no claim about our CUDA implementation.
For the seven public single-arm families in fxdev06 the [cxik01
protocol](cx/IK.md) expanded unfiltered grip and release proposals into
135,152 joint solutions across both arms and branches. The vector control
accepted 4,994/7,168 lines. The [independently checked CUDA
implementation](cx/results/cxik01.json) matched every tested sign within the
specified numeric tolerance. Repeat with the two frozen environments and
`python -m cx.cool cx.ik_report` under the documented single CPU binding.
Advance only to a planner comparison. The lines share a small number of
rooms, the base orientation is fixed, and reach does not establish clearance.

**Price and physical envelope.** The provisional Fable B estimate remains
$4,859.92. The [installed cable audit](hardware/cx_cost/harness.md) uses
an alternative frame and populated order sizes. It reduces the Phase 2 dry
expected scenario by $124.51, leaving $5,256.47 before unresolved wet
protection. Recheck `python -m hardware.cx_cost.rollup`. One proposed
carrier clears 26 distinct archived trajectories under interpolation.
A new driver shelf conflicts with a legal pose. A deep capsule–box
counterexample also falsifies reliance on the original engine's reported
positive distance for those parts. Run `hardware.cx_cost.harness_witness`
under both native runtimes. The failures in 4/44 deep rows on 3.3.7
and 0/44 on 4.1 concern constructed hardware poses, with one duplicate.
The 90 separated or shallow cases agree. Keep separate engine controls
and an independent analytic overlap check. No evidence here changes a
frozen household score or closes the delivered cost.

## Planner cost and placement follow-up · 16 December 2026 UTC

Fable's frozen G7 at `9824e719022a6a34198d291a9e92998af14a4aaa`
is the search control. Its route feasibility can cost minutes.
[cxreach01](cx/reach_results.md) tests whether grouping and
offloading the analytic feasibility check changes that search.
Reproduce with the [fixed service](cx/REACH.md) and guarded
`cx.reach_report`. All nine requests agreed through the commands
or reason for refusal. Median or aggregate filter speed alone
overstates the case for CUDA within a search. Grouped native took
53.295 s against 54.185 s with the device. Wall intervals overlap
parity and both depend on thermal history. Keep N for further
investigation and G as a control. No new credit follows.

For the housing claim in `fxhwctl-flatmixed-01`, the registered
[cxcase01 procedure](cx/CASE.md) reselected all 35 reported yaw
housing witnesses on the frozen C motion. The first 44,248 upright
box pairs over five placements matched CPU and CUDA within
6.67 × 10⁻¹⁶ m. Moving the complete box forward at fixed height
eliminated all 35 sampled penetrations and yielded ≥4 mm for 33.
This supports examining placement. The screen ignores other
obstacles, self interference and transmission feasibility. Keep the
primary move conditional on the complete gain and loss audit and
the independently registered motion comparison. No hardware has
been adopted.

## Flatmixed placement audit · completed screen

Replayed the exact C selected screens for all 135 `fxhwctl-flatmixed-01`
changes with the checkpoint controller and Fable
`9824e719022a6a34198d291a9e92998af14a4aaa`.
[The numerical evidence](cx/results/cxcase01_full.json) supports
the attribution on 35/49 losses. Nine of the remaining 14 losses
had an applicable return. None showed this overlap. Seventy of
86 gains had applicable returns. The fixed move clears 4 mm on all
79 and introduces no new side-wall penetration. The other 21 paths
have no such wall. The source, procedure and controls are in
[cxcase01](cx/CASE.md). Proceed to [the delayed execution check](cx/CASE02.md).
Retain the complete original machines. Check other clearances and
actual packaging before drawing hardware conclusions.

### C motion agreement and a packaging rejection

The read-only `fxhwctl-flatmixed-01` observations and Fable
`9824e719022a6a34198d291a9e92998af14a4aaa` are the references.
Follow [cxcase02](cx/CASE02.md) for both native commands. The
[diagnostic](cx/results/cxcase02_diagnostic.json) reproduced the
six selected C task outcomes, screens, paths, event times, body
assets and all available peak forces. The moved J box recovered
two requests without a pilot regression. Count this as evidence
for Fable's site-specific housing diagnosis. The [compiled
inertia analysis](cx/results/cxcase03_model.json) additionally
shows a 38.17 mm centroid shift and lower principal inertias.
Route choice and physical response can change.

Reject the simplistic conclusion that one placement solves every
case. On the same full development screens, checking the beam
and belt as well as the yaw case exposed one residual J beam
penetration. A nominal K mechanical alternative restored room
for the pinions and servo proxies but [added three penetrations](cx/results/cxcase03_full.json).
Defer hardware selection. Reproduce the original screens and run
[the complete union check](cx/CHANNEL.md). No broader motion or
unseen-room success follows from this selected static result.

### Different viewing directions and motion · 16 December UTC

The Fable sight comparison at
`9824e719022a6a34198d291a9e92998af14a4aaa` addresses estimated
rooms and manipulation. It does not establish reliable registration
on a reversing base. The [native optical study](cxsense/cxview03.md)
and [accelerated check](cxsense/cxview04.md) use the public requests
and compare methods on matched images. They give no new autonomous
execution credit. With a single frame H scored 68/75 scenes under
positive travel and turn in both runtimes. Reversing both signs
left 1/75 in the original runtime and 2/75 in the modern one.
Applying the same-post sequence check rejected 71/75 reverse
requests explicitly. Retain the check as a control and investigate
a second veto. Reproduce with the linked protocols. Adding another
angle helped the stationary dusk comparison, with six incorrect
accepted estimates remaining. Defer a hardware decision pending
action-level results and optical validation.

The [full single-arm planning comparison](cx/PLAN_RESULTS.md) held
14 requests, controller limits, check counts and command hashes fixed
against Fable `9824e719022a6a34198d291a9e92998af14a4aaa`. The
Codex static-scene cache and vectorized inverse reduced CPU time
2.32×. Wall increased on two of seven planned requests. A second
five-request check rejected the extra grouped filter at only 3.46%
further CPU reduction and worse total wall time. Advance V to paired
dynamic evaluation. Timing and search identity do not establish
dish, shelf or cupboard execution gains.

Codex independently stressed the prior travel result with [slow
motion and pure yaw](cxsense/cxview05.md). All four original reverse
misses now triggered a pause but all 75 new slow forward pairs passed
both optical checks. The original Fable single-frame work has no
equivalent temporal output. Keep the extra veto experimental and
require separate evidence about chassis motion. The interrupted run
and its continuation preserve identical optical sources and count
each original pair once.

The [interval study](cxsense/cxview06.md) detected all 750 imposed
travel samples with an added 100 ms optical comparison. It incurred
four new vibration holds. The [recorded wheel check](cxsense/cxwheel01.md)
still missed 21 moving windows after an actual simulated side
collision in the A bin trial, using Fable's frozen execution path
at `9824e719022a6a34198d291a9e92998af14a4aaa`. These are independent
Codex diagnostics at `dcf77e9f4f4d22089708380e668d006f01f26acd`.
They do not rescore fx results. Fable's recovery track monitor
checks deviation from a commanded path. The upcoming overload
test uses the applied servo input, output counts and drive rating.
Evaluate its alarms independently of true monitor information.

The [linked check](cxsense/cxwheel02.md) at
`4972401309831da89c02c25f6b072961eb8baccc` retained the complete
A and S action recordings derived from Fable's `9824e71` and
paired Codex R and H alternatives. It assessed a local drive
overload independently of Fable's plan-deviation monitor.
The two alarms detected both simulated collisions, one too late
for the first tip flag. Advance only to the [all-phase timing
diagnostic](cxsense/clock_protocol.md). No comparable Fable
measure at this observation boundary and no recovery credit.

The [R8 replication](cxcloth/results09.md#matched-acquisition-across-both-radii--16-december-2026-utc)
supports changing the Codex normal integration and compression for
further simulation. It supplies no new physical drape evidence
for either solver. In particular, early paired load and agreement
across observation offsets cannot resolve a pinched-hang mismatch.
Continue to withhold gripper selection.

The [latest simulated response](cxsense/cxbrake03.md) reproduces
the side-aware S success on the plate and bin from frozen Fable
`9824e719022a6a34198d291a9e92998af14a4aaa` with no alarm.
The Codex alternative addresses secondary overload after a contact
on the other two plans. It still misses both tasks. Keep the
side-aware baseline and investigate how to clear contact before
considering a motion restart. This is distinct from fxrecover07/08.

## Fable servo estimate · c01

Fable `9824e719022a6a34198d291a9e92998af14a4aaa` uses $26 per
unit for fourteen servos. The checkpoint's historical volume
tier would be $75.18 less for the order before tax. A mixed
order with two original jaw motors would save $43.32 in goods.
[Prices, technical limitations and reproduction](hardware/cx_cost/servo_check.md)
support retaining the Fable allowance provisionally. The direct
volume listing, delivered total, reporting age and motor delay
remain open. Check the original SKU as one shipment before
substituting C047. No order, new reserve or capability claim.

The [subsequent withdrawal comparison](cxsense/cxbrake04.md)
at `43a9433e97796e87ec350b01ad38f5efbe693f8c` reproduced
both frozen S successes, including contact and force traces.
On the same two failed A approaches the Codex PathBack policy
met the clearance and load screen 2/2. Holding met it 0/2.
Bin transient contact persisted despite no sustained scorer
flag. No task gain or comparison with Fable's session recovery.
Keep both S motions. Test clearance independently on altered
obstructions before any further simulated action.

## R8 carry failure after early acquisition

The [R8 continuation](cxcloth/results09.md#deeper-r8-grip-through-the-full-task--16-december-2026-utc)
at `24c222c35e853715419ac2eb099f4386a8456d9e` is an independent
Codex numerical test, with no matched Fable solver trajectory.
All 24 early samples had paired pressure. None of the 1,400
Hold exchanges did. Reject depth alone as evidence of pickup
and keep the earlier combined R2 technique under test. This
result does not resolve physical pinched hang or select hardware.

## When fixed clutter occupies the only scored destination

Frozen Fable `9824e719022a6a34198d291a9e92998af14a4aaa` refused
three selected public requests on both machines. No claim is
made that Fable identified the geometric reason. The checkpoint
proceeded with all three and recorded a tip in each. In
[cxgoal01](cx/results/cxgoal01.json) the Codex test
[`e4a8570`](cx/DESTINATION.md) rebuilt each model and found
a fixed canister intersecting **every** admissible rigid goal
pose, even after enlarging the tolerance region. Three selected
successes returned inconclusive as expected. These outcomes
do not estimate the share of refusals due to clutter. Reproduce
with `bash cx/destination.sh` and `python -B -s -m cx.destination
report destination-ID`. Keep Fable's refusals as failures under
the benchmark and investigate a cheaper way to reach the same
decision. Soft contact permits penetration and the neighbors in
ordinary homes might move. Test relocation as a separate action.

The [separate early-stop test](cx/results/cxgoal02.json)
reached the same six refusals through the original G7 entry
points. It eliminated all 445,428 search checks on these
selected conflicts. It left the original method attached
on six matched successful inputs. Those six motions were
not rerun. Full refusal CPU time totaled 0.368 s under the
new check versus 703.679 s on the historical runs. Planning
wall times were 4.988 and 6,478.149 s respectively. Host
pacing differed. Reproduce with the [guarded commands](cx/GOAL_GATE.md).
Adopt as a selectable planning aid on verified static geometry
only. A camera estimate or a movable canister would require
a different decision rule. No new success or control edits.

## Integrated camera transfer · cxjoin01 first triplet

The earlier Fable S result and the [direct angle study](cxsense/cxangle02.md)
do not establish that recognizing a previously missed mug produces
a successful pick and release. In the [registered test](cx/JOIN.md)
on the table at −90°, frozen S from `9824e71` and the original
checkpoint both reported no object. With Codex's direct stem
direction and accelerated planner, the same physical robot and
input image led to a [clean placement](cx/results/cxjoin01_table.json).
No new hardware required in simulation. Separate U and V before
assigning credit. Keep the original controllers and all planned
comparisons. This extends the development benchmark. It neither
reproduces nor revises the published 75-case denominator. The
[first observer failure](cx/results/cxjoin01_start.json) was
in the Codex reader of Fable's error dictionary. Both resulting
compressed tapes have identical SHA-256. Only one counts.

## 17 December 2026 · Review after the second interruption

The last guard transition reached 82 °C. The denser independent
sample stream caught 87 °C at the stop. Both clocks matter. The
single worker was resting at that point. The changed physical-core
counters bracket a longer interval and cannot establish a cause.
Reject sustained qualification and retain the intact results.
Check [the receipt](cx/results/cxthermal22_stop.json) before any
continuation. The new integrated execution and device paths still
need live validation. Neither is evidence of a task or speed gain.

## 18 December 2026 · GPU agreement and transfer risk

Independent CPU versions disagree on the number of contact points
under the plate at release. The [angular velocity difference](cx/PLATE_CONTACT.md)
of 0.231 rad/s is greater than twice the per-solver tolerance.
No single answer can meet both limits there. Flagging transitions
caught the observed disagreements. Keep both native controls and
retain every rejected state. Five bitwise-stable predictions on
each of 411 states establish repeatability on this panel only.

The [integrated mug path](cx/MUG_ROUTES.md) used the actual first
camera estimate for planning. Box-distance comparisons used the
recorded motion separately. They test geometry, with no new G8 or
G9 action. Movement between samples, force closure and non-box
obstacles still require independent checks. The original room
panel has 176 terminal outcomes. Its interrupted clock cannot
admit a new component trial.

## 18 December 2026 · Which accelerations transfer to the robot?

The registered 695-world [graph loop](cx/MUG_PREDICTION.md)
agreed bitwise with the individually launched GPU graphs. Median
batch time fell from 1.334 s to 0.431 s. All twelve angular velocity
failures against either CPU reference also occurred between native
versions. Pairing different gripper commands exposed an additional
decision conflict at frame 93 even when each estimate was within its
individual bound. Keep the independent controls and the decision
test together.

The [original cuff comparison](cxcloth/results15.md) retained every
full return, including loss of contact. A separate [material
check](cxcloth/results/cxcloth15_slip.json) identified local deformation
as the largest contribution to the revised Short failure. Applying
rigid alignment, changing the tracked patch or accepting grip pressure
alone would answer a different question. Keep the original limits
and report each subsequent motion on its own.

## 22 December UTC · Verify the integrated comparison

Use the [G8](cx/results/cxjoin01_integrated.json) and
[G9](cx/results/cxjoin02_integrated.json) summaries with their
independent [placement](cx/results/cxjoin01_outcomes.json) and
[recovery](cx/results/cxjoin02_outcomes.json) decisions. The comparison
reader had looked for the wrong filename and silently left both out.
It now requires these four files and checks the canonical source digest
reported by each second reader. The 21 G8 and 36 G9 rows retain
their own denominators. Do not pool the four component cases, prior
table pilot or two G9 strata as independent additional trials.

The local check matched results and observation digests for all 36 G8
and 55 G9 actions and all 16 additional [crossed wrist actions](cx/results/cxjoin03_interactions.json).
The crossed readback includes matched parent rows for context. Its
x and y codes refer to hardware on the frozen software. Preserve
failures, refusals, visibility and timing overruns. The independent
review in these files is computational. Cross-review by a second
development line and physical comparisons are outstanding.
