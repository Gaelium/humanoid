# Household robot comparison

## Integrated household tests · 22 December 2026 UTC

The [one-camera controller](cx/INTEGRATED_RESULTS.md) completed all
eight selected mug placements. A pre-motion check also recovered the
moved side cup that defeated frozen Fable. Keep the original wrist
with the integrated software for the next simulations. No other
wrist improved its strict count on the crossed cases.

| Selected strict outcomes | Checkpoint | Frozen Fable | Integrated |
|---|---:|---:|---:|
| [G8 mug placements](cx/results/cxjoin01_outcomes.json) | 3/8 | 4/8 | 8/8 |
| [G9 nominal](cx/results/cxjoin02_outcomes.json) | 7/9 | 9/9 | 9/9 |
| G9 side | 1/4 | 3/4 | 4/4 |

All three columns use the same selected cases within each row.
The [paired data](CROSS_BRANCH_COMPARISON.csv) separate components,
the earlier table pilot, nominal and side conditions. The separate
changed-mug test still failed in a changed room. Three passing
heel controls and one new bar grasp do not add to these denominators.
Generalization, wall-time reliability and physical readiness remain open.

## What the records establish · 16 December 2026 UTC

Fable's largest improvement came in changed rooms. It gained **411 of
750** delayed-control decisions there and lost none on the inspected G7
panel. The four source snapshots used to run those tasks differ. Credit
this improvement to Fable. A repeat with one committed implementation is
under way. The targeted checks appear below. No Phase 2 household task gain is claimed yet.

[Machine-readable rows](CROSS_BRANCH_COMPARISON.csv) include task and
condition splits, absolute Wilson 95% intervals, paired gains and losses
and their uncertainty. Run `python -m cx.comparison` to check both tables.
Use `--write` to update them after review. [Methods, provenance, caveats
and exact batch IDs](INDEPENDENT_REVIEW.md) distinguish reconstructions,
new simulations and physical measurements.

| Metric | Original checkpoint | Frozen Fable | Current Codex | Net gain over Fable | Net gain over checkpoint |
|---|---:|---:|---:|---:|---:|
| Mechanical execution, G7 | 872/1,500 | 1,346/1,500 historical | pending | — | — |
| Delayed control, G7 | 869/1,500 | 1,348/1,500 historical | pending | — | — |
| Autonomous execution, G8 one depth frame | 54/75, 60/75 with side planes | 67/75, 70/75 with side planes historical | pending | — | — |
| Changed rooms, G7 delayed | 188/750 | 599/750 historical | pending | — | — |
| Changed items, G7 delayed | 430/750 | 672/750 historical | pending | — | — |
| Manipulation recovery, 112 disturbances | different G9 cases | 92 right, 37 strict vs 58 and 28 retry emulation | pending | — | incompatible |
| Laundry handling | moving pile 0/6 | pinch convergence failed | no integrated fold | — | — |
| Principal rigidity test | unavailable | 6/27 | 27/27 | +21, no losses | — |
| Complete household chores on integrated machine | unverified | unverified | unverified | — | — |
| Planning latency, G7 | no matched timer | 1.53 s median, 79.16 s p95 historical | pending | — | — |
| Physical feasibility | unqualified | unqualified | unqualified | — | — |
| Estimated delivered cost, USD | 2,777.56 incomplete | 4,859.92 provisional | 5,380.98 expected dry | incompatible | incompatible |

“Historical” means the score can be reconstructed from artifacts stored
at the pinned Fable commit. The single-source controller must earn its
own score. Changed rooms and items are development strata. They share
the 375 cases in which both change. They are not independent estimates
of generalization. Neither line has a verified generalization result
for this phase.

## Paired development comparisons

Letters in the mode column mean exact scene and mechanical execution
(M), exact scene with delayed control (E), estimated scene from one
depth frame (A), or that frame with estimated side planes (S).
For G7, both historical and C comparisons use the original checkpoint
as control. G8 compares matching modes. Recovery compares watch to
Fable's implementation of retry. Silent failures improve when the count
falls. A gain means an improved binary outcome, even for this inverse
metric. A dash above marks an unavailable comparison.

<!-- cx:paired -->
| Panel | Control | Candidate | Gains | Losses | Net improvement in points [95%] |
|---|---:|---:|---:|---:|---:|
| G7 E · Fable historical · all | 869/1500 | 1348/1500 | 480 | 1 | +31.9 [+28.9, +34.8] |
| G7 E · Fable historical · changed | 188/750 | 599/750 | 411 | 0 | +54.8 [+50.1, +58.9] |
| G7 E · Fable historical · familiar | 681/750 | 749/750 | 69 | 1 | +9.1 [+6.1, +11.8] |
| G7 E · Fable historical · changed item | 430/750 | 672/750 | 243 | 1 | +32.3 [+27.8, +36.4] |
| G7 M · Fable historical · all | 872/1500 | 1346/1500 | 476 | 2 | +31.6 [+28.5, +34.5] |
| G7 E · C flatmixed · all | 869/1500 | 906/1500 | 86 | 49 | +2.5 [+0.0, +4.9] |
| G7 E · C flatmixed · changed | 188/750 | 214/750 | 70 | 44 | +3.5 [-1.0, +7.9] |
| G7 E · C flatmixed · familiar | 681/750 | 692/750 | 16 | 5 | +1.5 [-0.6, +3.5] |
| G7 E · C flatmixed · changed item | 430/750 | 445/750 | 43 | 28 | +2.0 [-1.6, +5.6] |
| G7 M · C flatmixed · all | 872/1500 | 908/1500 | 82 | 46 | +2.4 [+0.0, +4.8] |
| G8 A · fxsight07 | 54/75 | 67/75 | 13 | 0 | +17.3 [+5.3, +32.0] |
| G8 E · fxsight07 | 63/75 | 70/75 | 9 | 2 | +9.3 [-2.7, +25.3] |
| G8 M · fxsight07 | 63/75 | 71/75 | 9 | 1 | +10.7 [+0.0, +25.3] |
| G8 S · fxsight07 | 60/75 | 70/75 | 11 | 1 | +13.3 [+1.3, +28.0] |
| Recovery · completed | 31/112 | 64/112 | 33 | 0 | +29.5 [+22.3, +36.6] |
| Recovery · delivered | 31/112 | 62/112 | 31 | 0 | +27.7 [+20.5, +33.9] |
| Recovery · placed | 31/112 | 64/112 | 33 | 0 | +29.5 [+22.3, +36.6] |
| Recovery · right | 58/112 | 92/112 | 34 | 0 | +30.4 [+23.2, +37.5] |
| Recovery · silent | 39/112 | 0/112 | 39 | 0 | +34.8 [+25.9, +43.8] |
| Recovery · strict | 28/112 | 37/112 | 9 | 0 | +8.0 [+4.5, +12.5] |
<!-- /cx:paired -->

G7 intervals for the net difference subtract simultaneous exact
binomial limits for the two discordant proportions. They describe
an independent-request approximation. For G8, resample task categories
with all five observations together. For recovery, resample complete
four-disturbance request groups within their four tasks. Both use
10,000 replicates. The intervals describe sensitivity to these samples.
No interval resolves benchmark reuse, model bias or unfamiliar homes.

## Architectural controls and costs

| Configuration | Hardware | Controller | Evidence |
|---|---|---|---|
| A | outboard155 | original | checkpoint, original rows preserved |
| B | outboard155 | 9824e71 default | targeted complete, full pending |
| C | flatmixed | original | local hardware-only rows rescored |
| D | flatmixed | 9824e71 default | targeted complete, full pending |
| E | outboard155 | new Codex | pending |
| F | best supported candidate | new Codex | pending selection |

The familiar-room delayed loss in Fable's historical mix is a palm brush.
Hardware-only C gains 86 delayed credits and loses 49, including 17 drawers
and nine cupboards. The yaw case is implicated by the planning screen in
35 losses. Physical packaging is unresolved. The [camera audit](cxsense/review.md)
also finds a two-credit regression per mode in the five-bowl planning-margin
probe. Do not combine option gains arithmetically.

A typical historical G7 planned movement lasts 21.73 simulated seconds
and the longest plan calculation took 506.51 seconds. Different machine
loads and parallelism preclude a speedup calculation. The
[cloth correction](cxcloth/README.md) tests two principal curvatures on
nine fabrics at three pitches. Those are repeated numerical checks.
Any hand choice still needs measured drape and dynamic validation.


## Eight diagnostic requests, development only

The same room and starting coordinates are used on each row. The
[diagnostic report](cx/diagnostic.md) explains why these intentionally
selected seeds cannot estimate the population effect. The CSV includes
paired intervals and discordant cases in its own G7 targeted block.
No result here contributes extra observations to the complete panel.

| Configuration | M | E | E with no disallowed touch | E gains / losses vs A | Median plan seconds |
|---|---:|---:|---:|---:|---:|
| A | — | 5/8 | 3/8 | — | 0.375 |
| B | 8/8 | 7/8 | 7/8 | 3 / 1 | 0.526 |
| C | — | 5/8 | 5/8 | 3 / 3 | 0.403 |
| D | 8/8 | 8/8 | 8/8 | 3 / 0 | 0.765 |

All four configurations used different planning logic or simulation
assets. The CPU scheduling load also varied across launches. Neither
the times nor the sample justify a hardware selection. Under the
[first cost sensitivity](hardware/cx_cost/README.md), the cheaper
dry repeat with the owner's laptop missed the target by $1,022.24.
The protected 132 mm hand cannot enclose both existing roll drives in
their current positions. A complete household cost is unknown.

## Nine one-frame diagnostic requests

The [matched camera action pilot](cxsense/cxview02.md) gives 5/9 for the
original A, 6/9 for the original S, 6/9 for frozen A and 7/9 for frozen S.
Codex H also scores 7/9, with a mug gain and a plate loss vs frozen S.
The 95% task-mix interval on the net change spans −60.00 to +17.65 points.
A 5 ms sample during grip exceeded 10 N excess support load in H. This
failure prevents deployment of the estimated geometry as a general
replacement. An exploratory Fable configuration scored 8/9 according to
archived observations. The pilot uses five mugs. Keep the nine requests
separate from the 75-request historical evidence.

## Independent recovery diagnostic

The [paired sessions](cx/diagnostic.md#four-admitted-recovery-requests)
match the archive in 40/40 terminal states. Watch vs retry gives 15 vs
11 correct outcomes, zero vs five silent failures and eight vs seven
strict credits in 16 disturbed pairs. This is a subset of the Fable
comparison. The CSV lists these observations separately from the archive.
There is no Phase 2 controller gain in this repeat.

## Cost basis · 16 December 2026 UTC

Keep Fable's $4,859.92 as the provisional working baseline. In the
[reconciliation](hardware/cx_cost/reassessment.md) the original parts
repriced to $3,894.40. Adding Fable's changes gives $4,859.92. Removing
its spare kit and rework reserve and replacing the relay computer with
an owner laptop cradle gives $4,485.16. Retain the historical $6,022.24
dry sensitivity. The revised expected case falls by $641.26 with
separate procurement, quantity and fabrication assumptions.

| Delivered, one installed dry mobile machine | Economical | Expected | Conservative |
|---|---:|---:|---:|
| Total USD | 5,142.37 | 5,380.98 | 6,177.71 |
| Excess over target | 142.37 | 380.98 | 1,177.71 |

These are sourcing scenarios. No coverage probability is assigned.
The $4,963.78 stock-tube option requires an unproven manufacturing
route. Preserve brakes, monitoring and other protective functions in
every case. Tools, first-use setup, spares and rework remain separate.
Wet and occupied-space protection and qualification costs remain open.
See [machine-readable assignments](hardware/cx_cost/reassessment.csv).

## Component changes on the Codex line · 16 December 2026 UTC

In the [48 directed mug estimates](cxsense/cxangle02.md), the same
right-frame image and object parameters were used for each optical
control. The four layouts and twelve angles per layout are development
data. The CSV recomputes the paired change under all 256 equally likely
ordered resamples of the four layouts. The intervals describe variation
with layout mix. Wilson bounds on individual methods treat the 48
requests as independent and are descriptive only.

| Optical estimator | Correct targets | Incorrect accepted | Refused |
|---|---:|---:|---:|
| S, inherited folded axis | 8/48 | 17 | 23 |
| U0, remove the angular cutoff only | 21/48 | 27 | 0 |
| B, require a visible stem with original cutoff | 15/48 | 0 | 33 |
| U, require a visible stem without cutoff | 38/48 | 0 | 10 |
| UT, same post repeated if needed | 38/48 | 0 | 10 |
| UV, opposite post if needed | 42/48 | 0 | 6 |

These B and S labels are local optical controls. Comparing U to B gives
23 gains and no loss, +47.92 points [43.75, 50]. U lost four correct
targets relative to U0 while gaining 21 and avoiding 27 false accepts.
UV gained four over UT, short of the five-case sensor threshold.
[Paired transfer simulations](cxsense/transfer_protocol.md) remain separate.

The [plate transfer](cxsense/cxplate01.md) used the same two frozen
Fable plans at four closure rates. At 9 mm/s both passed vs one at
15 mm/s on one shared request. Both other profiles lost acquisition.
The larger of the two peak excess support loads fell from 10.684 N to
6.019 N at 4 kHz. One plan's maximum individual pad force rose 0.073 N.
Neither a single plate nor two estimates of it support an independent
success interval.

The [stationary textile check](cxcloth/results07.md) improved from
3 to 131 passes in 132 loaded finger poses at 8.98% more sites. Both
rules passed 132 detached poses. The 128 gains and no losses measure
normal-load and pressure-center agreement on correlated samples from
two failed attempts. The second finger still missed the article.
No additional chores, real-world transfers or held-out trials are
claimed for these changes.

## CUDA controls and regressions

The [continuous measurements](cx/results/cxdevice01.json) supplement the
paired credit table. Batch world steps, ray casts, image checks, force
samples and pickup trials have separate denominators. No Fable timing
was collected in these exact workloads. Every cross-line timing gain
is therefore unavailable.

| Codex development control | Reference | Candidate | Regression or limitation |
|---|---:|---:|---|
| Plate 64-world batch, wall median | 71.33 ms CPU 4.1 | 38.27 ms CUDA 4.1 | 2/64 failed at least one angular-rate comparison |
| Depth direct check, 320 pairs | 11.2129 ms CPU | 0.4201 ms CUDA | Both paused under all three degraded profiles |
| Cleaning, 320 images | 1.3663 ms CPU | 0.3097 ms CUDA | 3 slower pairs |
| Ray casting, 200 casts | 166.33 ms CPU 4.1 | 3.315 ms CUDA 4.1 | 0/320 match to 3.3.7, 320/320 to 4.1 |
| Moving cuff R2 and R8, complete load dropouts | 4,511 | 0 | 17 misses, 2 extra weak contacts, no opposing contact |

Timing windows include thermal pauses. See [GPU controls](cx/GPU.md)
and [ray study](cxsense/cxray01.md) for setup costs, sensitivity and
numerical scope. These are Codex changes only. The CPU historical
controller scores remain authoritative for matched task histories.

### Scope of the latest component gains

The [frozen Fable vector inverse and Codex CUDA inverse](cx/results/cxik01.json)
agree on 4,994 reachable and 2,174 rejected lines. Median aggregate
times were 23.335 and 0.851 ms respectively over eight warm repetitions
on the same development panel. The grouped result is a 27.43× filter
speedup. Each request independently gives 6.92–7.78×. Original checkpoint
filter timing and net end-to-end gain are unknown. Setup took 485 ms
on the first aggregate. No claims about independent rooms follow from
the 7,168 correlated paths.

The original 2 mm barrel [control](cxcloth/results09.md) matched the
historical reactions through first Lift. No two-sided acquisition
occurred in any of its 24 scoring samples. The [material test](cxcloth/results11.md)
found no qualifying patch in 40 closure frames. Fable's alternative
textile model lacks a comparable run here. Keep line checks, time
samples and simulations separate from work completed in a home.

[Inboard harness scenario](hardware/cx_cost/harness.md) costs
$5,017.86 economical or $5,256.47 expected dry. Under owner hand
finishing the economical sensitivity is $4,924.98. The expected
scenario is $124.51 below the preceding Phase 2 dry estimate.
Unresolved packaging and wet protection prevent a comparable
installed price or proof of budget compliance.

### Additional matched controls · 16 December 2026 UTC

The [planner comparison](cx/reach_results.md) preserves the frozen
Fable decisions on nine public G7 requests. Relative to the preceding
Codex cache, native batching reduced summed wall time by 17.657 s,
CUDA batching by 16.767 s. The family-mix intervals include no
speedup. No new task successes or generalization claim follow.
[Camera version](cxsense/cxoptic01.md), [moving foreground](cxsense/cxmotion02.md)
and [second view](cxsense/cxblind01.md) regressions remain separate
from autonomous completion.

The [machine-readable R2 comparison](cxcloth/results/cxcloth09_R2.csv)
shows 0/24 versus 24/24 bilateral acquisition observations for the
checkpoint and combined Codex change. Extra compression alone also
gave 24/24, with collision and zero qualifying patches. Only the
combined path gave a patch in 18 of 40 frames with no collision
through first Lift. This is an engineering interaction on one pile.
Fable has no comparable coupled run. Time samples do not supply
a confidence interval. Full pickup credit is separate. See
[force limits and costs](cxcloth/results09.md).

### Full pickup and placement · 16 December 2026 UTC

The [full combined path](cxcloth/results/cxcloth09_both2_full.json)
passed the inherited pile evaluator in M on the known 2 mm case.
This is a single partially lifted article followed by release. It
is neither laundry folding nor a complete chore. [Audit](cxcloth/results/cxcloth09_both2_audit.json)
found 6,120/6,120 bilateral carry exchanges, 73.54 mm minimum hold
height and zero lower load. No Fable equivalent exists on this
stack and these exchanges are dependent.

[The fixed-position study](cx/CASE02.md) uses the checkpoint
controller and Fable's flatmixed collision bodies. Relative to C,
J removed 35/35 sampled housing penetrations and achieved ≥4 mm on
33. No new wall threshold loss among the 70 applicable historical
gains. An additional 16 gains lack such a wall. J inherits the beam
and hand changes. Codex moved the case, with no new motion credit
on the basis of the [filter output](cx/results/cxcase01_full.json).

In the subsequent [six-pair motion diagnostic](cx/results/cxcase02_diagnostic.json)
C matched every comparable historical observation and J completed
two additional requests with no interference. Credit was 2/6 to 4/6,
two gains (drawer and handoff), zero losses, +33.3 points with a
descriptive paired interval of −48.8 to +81.6. Median planning
times were 0.298 and 0.198 s. The machine table lists each subset
and the combined pilot. Count each request once. This comparison
isolates two housing placements on C using the checkpoint controller.
It does not establish a gain over the frozen Fable planner.

The [original two-way replay](cxcloth/results/cxcloth09_nodes2_full_audit.json)
failed exactly as archived. Both cells used 34,201 exchanges.
The new path succeeded on the single matched development case.
The full panel of [static room checks](cxbench/cxrooms01.json)
accepted 240/240 unique requests on both bodies. That figure
measures initial validity alone. It carries no task credit.

The next [K clearance study](cx/CASE02.md#wider-guard-follow-up)
measured all three forearm boxes. It found one earlier J beam
overlap and three additional K guard overlaps. K clears 4 mm in
30/35 witnesses versus 33/35 on J. K is deferred without motion
credit. The [complete five-cell pile table](cxcloth/results/cxcloth09_r2.csv)
also separates acquisition from sustained contact. Depth alone
acquired 24/24 but retained only 551/6,120 carry exchanges. All
five share a single Codex scene. There is no equivalent Fable
trial on this two-way setup.

The [public-room pilot](cx/ROOMS.md) tested four new requests
each on A, B, C, D and J, with respectively 1, 4, 1, 4 and 2
touch-free credits. B over A and D over C each gained three and
lost zero. The paired change interval spans −51.3 to +99.7 points.
C over A gained the cup and lost the drawer. J over C regained
the drawer, +25.0 points [−66.2,+84.8]. B and D use frozen Fable.
J retains the checkpoint planner. All 20 started and finished,
including the failures. See [routes](cx/results/cxrooms02_diagnostic.csv).
The shared public generator and small sample support development
comparisons only.

The [pressure comparison](cxcloth/results14.md) holds one R2
motion and scene fixed. With original sites and hardware, changing
the Codex aim and compression converted one failed placement to a
full simulated pickup with 8.52 mm slip. Three alternative contact
integrations retained that outcome, with one >2 mm difference in
minimum height. These are linked numerical controls. Fable lacks
a matched full-motion control here. No change to laundry task
denominators or hardware selection.

## Optical timing and coverage · 16 December UTC

[Public native policies](cxsense/cxview03.csv) and [modern matched
pairs](cxsense/cxview04.csv) separately measure estimated scenes.
The second post on the temporal controller gained nine and lost
one dusk scene in native 3.3.7, and gained eight and lost one
in 4.1.0. Both runtimes recovered two nominal scenes with no
losses and missed the reverse-motion gate. See [paired intervals
and latencies](cxsense/cxview04.md). Both are new Codex image
tests. Their denominators cannot be joined to controller passes
or credited to the frozen Fable branch. The 21.50× measured
speedup covers the primary ray operation only.

## Single-arm planning time · 16 December UTC

[Paired times and decisions](cx/results/cxplan01_full.json) cover
seven successful plans and seven refusals. V compared with frozen
Fable B on original hardware preserved all commands and decisions,
with summed CPU 167.640 vs 389.160 s and elapsed 198.412 vs
474.451 s. The wall ratio was 2.39× [1.98, 3.36]. Rack and spoon
individual wall times regressed. A second [five-case check](cx/results/cxreach02.json)
of N versus V saved 3.46% CPU but added 19.985 s elapsed. See
[decisions and limitations](cx/PLAN_RESULTS.md). These are selected
planning times. The checkpoint lacks a matched planning-only arm.

The [plate grid diagnostic](cxsense/cxstep01.md) used identical
frozen Fable execution settings on the right-image R plan. All
closed-loop prefixes reached the acquisition gate. At 15 mm/s the
200 Hz support monitor saw only the coarsest grid's excursions,
while the solver recorded >10 N excess on all three grids. Slowing
to 9 mm/s lowered the peaks on all six matched comparisons but the
positive excess integral failed to converge. Keep all historical
scores intact. Do not credit a prefix as a transfer.

[Adjacent image bins](cxsense/cxview05.md) supply an extra Codex
motion check after the primary depth comparison. On the same inputs
it raised explicit pauses from 71 to 75 of 75 in two travel conditions
and from zero to 75 in slow reverse, with no loss in nominal or dusk
scene estimates. Slow forward remained at 0/75, positive and negative
turns in place at 28/75 and 52/75. No matched historical arm for this
observation-only veto. No manipulation or generalization credit.

A [longer optical history](cxsense/cxview06.md) raised detection
from 605 to 750 across ten repeated travel profiles, at a cost
of four extra stationary holds. The machine-readable table now
includes each profile and the 100 ms pair alone. Compare signs
separately for motion detection and false pauses. The [wheel
experiment](cxsense/cxwheel01.md) missed 21 of 952 moving windows
in recorded actions. Those windows overlap and belong to a
different denominator. There is no Fable or checkpoint equivalent
to the Codex temporal outputs. No new task credit.

[Linked actions](cxsense/cxwheel02.md) used the same 20 physical
tapes for every diagnostic. Camera plus wheels missed 8/952 moving
windows versus 21 for wheels alone. The new arm latch plus wheels
missed zero, with 120 more quiet holds. The bin flag came after
the first simulated tipping event. These are recorded-state
checks. No altered trajectory was scored. [The R8 reference](cxcloth/results09.md)
reproduced the original contact failure.

The [paired grip matrix](cxcloth/results09.md#matched-acquisition-across-both-radii--16-december-2026-utc)
changes Codex early evidence only. Two R8 settings reached 24/24
without early collision. The original R8 controller reached 0/24.
All are single nominal-pile controls. Sampling offsets are repeated
readings of the same trajectories. Keep the Fable solver and
physical textile assessment separate.

## Motion monitoring and simulated stops · 16 December 2026 UTC

On the same 20 development recordings, the [200 Hz digital
observer](cxsense/cxwheel04.md) gained 20 correct classifications
against the earlier Codex static comparison, including removal
of 18 false alarms. Both contact trajectories informed the design.
No comparison of this detector to a Fable detector is available.

The [simulated response](cxsense/cxbrake02.md) used the original
Fable action program and scorer. Both Codex responses retained
0/2 task credits on the two A failures. The original S alternative
was unchanged at 2/2. Both holds removed both traction flags.
One response increased contact impulse on a plate and one added
wrist faults on both actions. Neither advances. The controls,
[new scores](cxsense/cxbrake02.json) and [decision times](cxsense/cxwheel04.json)
are separate from the household completion table and held-out tests.

The [factorial response analysis](cxsense/cxbrake03.md) retained
the same Fable A and S motion plans. The Codex Slow/Proximal
response eliminated both support and both traction flags on the
interrupted A trajectories. The first-second sampled impulse
fell 86.6% and 96.4% relative to uninterrupted A, timed from
first disallowed contact. Neither cleared contact or completed
the task. The unmodified side-aware S controls were 2/2 again.
[Machine-readable controls and deltas](cxsense/cxbrake03.json)
include the late trigger's remaining support fault and all
wrist regressions. These selected cases are insufficient to
estimate a new recovery rate. No increase in household credit.

## Cost sensitivity · 16 December 2026 UTC

An [order-level comparison](hardware/cx_cost/servo_check.md)
retained the original fourteen servos, Fable quantities and
the existing transport budget. With the historical bulk tier
the conditional inboard estimate decreases $34.41 economical
and $81.19 expected. Installed cost, hardware capability and
the common cost row are unchanged pending delivered pricing
and qualification. No second freight or reserve allowance.

## Remaining contact on the same two failures · 16 December 2026 UTC

[PathBack](cxsense/cxbrake04.md) passed 2/2 simulated clearance
checks against Stay 0/2 and LiftBack 1/2. Remaining impulse
fell 51.6% and 69.0% versus Stay. Peak load unchanged.
The matched frozen Fable S controls still finished 2/2.
All interrupted A responses were 0/2. No matched checkpoint
withdrawal or recovery-rate estimate. The [paired record](cxsense/cxbrake04.json)
retains the brief bin contact despite loss of the sustained flag.
The household table is unchanged.

## Grip versus completed laundry motion · 16 December 2026 UTC

The [R8 progression](cxcloth/results/cxcloth09_r8_progress.csv)
gained all 24 acquisition samples and 862 of 6,120 carry
exchanges. Both original and deeper R8 achieved 0/1 complete
pickups and zero sustained Hold samples. The nominal combined
R2 success is a different hand simulation on that same geometry.
No Fable or physical counterpart. Keep the separate garment
panel and all household denominators unchanged.

## Screen timing on the original plate trajectory · 17 December UTC

At [64 matched states](cx/results/cxbox01_control.json), the
frozen Fable box stage took 581.14 µs of CPU per call and the
Codex face prefilter plus original checks 370.59 µs, down
36.2%. Both retained all 2,046 original near pairs with exact
ordered distances. These are repeated computations on a
single trajectory. There is no independent household denominator
or corresponding original checkpoint stage. Do not enter this
ratio as an end-to-end planning latency gain.

## Short cuff acquisition · 17 December UTC

[Matched short pattern](cxcloth/transfer_observations.md) before
carry, Codex only. One failed control and one revised grasp
meeting all 480 force samples. The samples belong to one
continuous time series. No change to complete laundry
or cross-line task totals. No Fable or checkpoint equivalent.

## Rigid goal conflicts · 17 December UTC

Three [development cases](cx/results/cxgoal01.json) selected
after common failure, one mug, one bowl and one plate. Each of
A, B, C, D and J scored 0/3. A, C and J recorded tip events
on all three, B and D refused all three. Their searches used
225,597 and 219,831 checks respectively. The Codex geometry
result explains a limitation of each goal, independent of
whether it explains the first failure in each trajectory.
No denominator change, new attempts or generalization inference.

### Matched refusal and long-cuff results

Codex [early rejection](cx/results/cxgoal02.json) used 0 path
checks over the same six Fable refusals. All six still failed.
An additional six controls tested the absence of a veto only.
The [long sock](cxcloth/transfer_observations.md) acquired
pressure at all 480 closing samples but recorded a collision.
No complete laundry outcome yet. The CPU and GPU repeats and
individual samples do not increase the household denominator.

## First camera-guided mug transfer · 17 December UTC

**One of eight development scenes.** On the [first matched
triplet](cx/results/cxjoin01_table.json), all three systems
received byte-identical depth data from the same right camera,
same simulated robot and table, same pose, lighting and noise.
The first two systems returned no object. The integrated candidate
lifted the mug 57.28 mm, moved it to its destination, released it
and settled within 0.93 mm. The monitor recorded no interference,
safety or task event. Delay 25 ms, 58 dropped packets, zero human
interventions. The scope is a single simulated transfer. A complete
kitchen chore and field validation remain open.

| Controller | Strict | Planning CPU s | Action s in simulation | Guarded wall s |
|---|---:|---:|---:|---:|
| Original checkpoint sidescan | 0/1 | No plan | No action | 6.80 |
| Frozen Fable S | 0/1 | No plan | No action | 6.70 |
| Fable with Codex U and V | 1/1 | 0.311 | 17.38 | 174.65 |

The net change versus either control is one gain and zero losses.
The paired 95% interval spans −97.5 to +100 percentage points.
Do not generalize from it. The integrated path required 197 checks,
12.0 mm screened clearance, 2.47 s of paced planning and 16.26 CPU s
for perception, planning and execution together. Wall times include
load limits. The primary guard saw 85 °C during the integrated
invocation. This does not qualify a higher speed. The failed
observer start, measured separately, earned no credit. The
repeated video data matched all 348 original frames byte for byte.
The seven other layouts and orientations and the component arms
are still pending. The pilot is a subset of the planned study.

## 17 December 2026 · Integrated follow-up registration

The new [exclusive schedule](cx/ISOLATED_JOIN.md) keeps the frozen
Fable controls and Codex components on identical registered inputs.
Report the complete G8 and G9 panels separately. Exclude cross-schedule
wall-time ratios. Preserve contact, command, trajectory and safety
discrepancies. The stopped room trial adds no paired comparison here.
The first table comparison remains provisional.
