# Codex and Fable · Complete household movements

Public development trials on the simulated outboard155 robot with
independent lifts, broad hands and one right camera. All scores in this
report require the physical end state and the original safety checks.
An alarm, plan or geometric solution earns no placement credit.
Independent verification here means rechecking the measurements,
original scoring, guard records, input identities and continuous tapes
through a separate reader. It does not establish performance in a home.

## G8 · One view through release on four surfaces

The [36 registered actions](JOIN.md) are complete. The integrated
controller delivered **8/8** mugs, frozen Fable **4/8** and the
checkpoint **3/8**. No human intervention, new event or strict loss
occurred. The advantage over Fable is concentrated at −90°, where
its body-axis fit rejected every target. Both controllers finished all
four −45° placements. The checkpoint also rejected the −45° bar path
for lift, reach and speed. These are eight selected challenges.
The same object, paired layouts and fixed seed limit extrapolation.

| Layout / heading | Checkpoint | Fable | Integrated | Integrated final error mm | Motion s | Plan CPU / elapsed s |
|---|---|---|---|---:|---:|---:|
| Table −90° | Unseen | Unseen | Pass | 0.932 | 17.38 | 0.311 / 2.473 |
| Table −45° | Pass | Pass | Pass | 1.515 | 17.38 | 0.321 / 2.494 |
| Counter −90° | Unseen | Unseen | Pass | 1.712 | 17.01 | 0.346 / 2.883 |
| Counter −45° | Pass | Pass | Pass | 0.586 | 17.01 | 0.344 / 2.884 |
| Bench −90° | Unseen | Unseen | Pass | 1.658 | 16.83 | 0.346 / 2.880 |
| Bench −45° | Pass | Pass | Pass | 1.924 | 16.78 | 0.349 / 2.877 |
| Bar −90° | Unseen | Unseen | Pass | 1.245 | 21.52 | 4.915 / 40.146 |
| Bar −45° | No path | Pass | Pass | 0.136 | 21.91 | 1.317 / 10.769 |

Each integrated transfer lifted the mug by at least 56.7 mm, ended
with the gripper free and recorded 0.30 s support. Across all variants,
27 motions supplied 9,707 verified frames. Nine refusals remain in
the comparison. The first table triplet predates isolation. The earlier
[failed observer](results/cxjoin01_start.json) has no second task credit.

### Component decisions

* **Camera.** In the table and counter subset, replacing the mug
  heading estimate alone recovered the two −90° refusals. Retain
  single-frame direct stem observation as a candidate for further
  simulated mug handling. It needs no second sensor or extra force.
* **Planner.** For all four pairs, inputs, candidates, commands,
  motion, contacts, events, state and tape matched. Reuse of static
  checks lowered total planner CPU from 1.506 to 1.321 s. Matched
  elapsed time across indices 1, 2 and 3 fell from 9.539 to 8.262 s.
  The clock difference excludes index 0 from the elapsed ratio.
  The two bar plans remain slow. At −90° the planner considered
  761 candidates and made 5,443 physical queries. Evaluate GPU
  proposal ordering with full native revalidation.
* **Wrist.** The original, flatmixed and forward layouts each
  placed all four mugs on the table and counter. Neither change
  added a strict success. Keep the original architecture provisional
  pending the recovery and crossed tests. The [dry cost](../hardware/cx_cost/rollup.md)
  remains $5,380.98 expected. Keep clearance, wiring and assembly
  constraints open.

The original 3.3.7 CPU dynamics were required to keep the two
controllers and the actuator channel directly comparable. The
[GPU contact solver](MUG_PREDICTION.md) still has an angular velocity
veto. Each isolated request retained the 1:7 pace and its own
five-minute admission. Peak package temperature in these groups
was 72 °C. Bench −90° includes a service hold. The isolated seven
integrated actions used 125.22 s CPU and 1,118.13 s worker elapsed,
excluding admission. There was no concurrent GPU run. No real-time
or hardware qualification follows.

See [paired observations and timings](results/cxjoin01_integrated.json)
and the [independent decision check](results/cxjoin01_outcomes.json).
To recheck the local evidence use the [isolated reader](ISOLATED_JOIN.md)
for the full panel. The archived source and sealed controls remain
separate from subsequent development actions.

## cxplace01 · First motion gated by an actual GPU decision

A new [−78.75° table transfer](PLACE.md) passed all native checks.
The robot took a single image, grasped, lifted 57.292 mm, lowered,
released and cleared the mug. It settled 0.370 mm from the target,
with 0.118 mm drift, 0.30 s of support and the fingers free.
The delayed drive channel lost 58 frames. There was no interference
or other event. The [348 verified frames](results/cxplace01_action.json)
cover 17.38 simulated seconds. This is one additional development
action, outside the eight primary G8 cases.

The [reference](results/cxplace01_control.json) fixed the image,
program and native box distances before a separate
[GPU pass](results/cxplace01_plan.json). Warp reconstructed 151,686
points from 196,608 pixels with identical bytes. Of 160 proposals,
137 were kinematically complete. The native program was in the
approved set on arm A and elbow branch +1. All 548,800 IK evaluations
agreed within tolerance. The deployed gate used the GPU estimate,
verified membership and required an identical command. All 2,572,240
box distances across the two tested openings agreed with 3.3.7.
The nearest value remained at the 12 mm band limit. The native
controller retained all other collision and dynamics checks.

| Work | Measured wall s | With separate admission s |
|---|---:|---:|
| Native measurement, plan and geometry reference | 50.37 | 50.37 |
| Warp planning guard | 26.04 | 326.08 |
| Decision confirmation | 0.92 | 0.92 |
| Native contact execution guard | 138.80 | 438.84 |
| Independent action reader | 3.78 | 3.78 |

The five stages total about 820 s with guard admission. The process
ran across separate commands and checks. Native action worker time
was 16.84 s CPU, 137.48 s elapsed. The first device cloud call
including compilation took 4.462 s. IK and path selection took
4.32 ms, box screening 13.97 ms, with CUDA events of 1.74 and
1.50 ms. These are single observations. [One worker sample](results/cxplace01_plan_usage.json)
read 1% SM. The short calls give no sustained utilization estimate.
Peak worker memory was 256 MiB and GPU temperature 42 °C. Maximum
package temperature was 70 °C in the native measurement, 62 °C in
the Warp guard and 64 °C in the action. No GPU dynamics steps are
claimed here. The stage costs preclude an end-to-end speed claim.

## G9 preparation · Independent arm clearance

A separate [geometric check](WATCH_ROUTES.md) resolved the cause of
the capsule sign conflict in two historical block approaches. Clipping
the finite arm axis against the panel faces confirmed all 119 missed
crossings. At tick 1,105 of the first approach the native gap was
+0.012 mm even though the segment passed through the panel. The
independent penetration estimate was 83.459 mm. The wait-and-push
approach had 61 similar misses. Retain both distances and reject
both paths. No change to the controllers, physics engine or gate.

The [Warp and geometric reference results](results/cxroute04.json)
agree on all ten unique programs within 1 nm, including the interval
bounds between 200 Hz commands. Six programs cleared the 2.5 mm
test and two cleared the 8 mm test with the full compatibility
requirement. Four routes using camera-estimated sides have lower
bounds of 7.325–7.697 mm. These require a tighter motion bound or
a new path before any 8 mm clearance claim.

There were 1,301,982 shape-pair interval checks in 38.35 ms of GPU
calls, 8.27 s including the geometric comparisons between calls,
20.22 s in the guard or 320.26 s with cool admission. Three
[worker SM readings](results/cxroute04_usage.json) in the measured
span each showed 1%. Peak allocation 192 MiB, peak CPU 57 °C and
GPU 42 °C. This is a collision check on recorded commands. No
dynamics steps, placements or recoveries were added.

## G9 preparation · Forecasting movement during a wait

The [two disturbance histories](WATCH_PULSE.md) support a second
look immediately before driving. The first cup pulse started at
tick 83. The cup crossed the 10 mm threshold at tick 104 in both
native controls and Warp. Both camera checks saw movement (19.31 mm
at tick 200 and 19.00 mm at 400). In contrast, the block pulse
started at tick 284. The midpoint exposure saw 1.33 mm, the final
exposure 23.97 mm. All three solvers first crossed at tick 304.
The camera and movement detector were taken from the native
controller. The extra measurements did not drive the robot.

| 770 worlds per scene | [Cup](results/cxrigid06_cup.json) | [Block](results/cxrigid06_block.json) |
|---|---:|---:|
| New world steps | 4,881,800 | 1,786,400 |
| Above 10 mm halfway / at end | 382 / 382 | 0 / 769 |
| Tilted above 12° in forecast | 2 | 0 |
| Robot contacts | 0 | 0 |
| GPU versus original failures | 0/317 | 112/116 |
| GPU versus second CPU failures | 304/317 | 111/116 |
| Original versus second CPU failures | 304/317 | 34/116 |
| Timed wall / CUDA event s | 417.63 / 122.14 | 53.56 / 44.79 |
| World steps/s, timed / whole guard | 11,689 / 10,397 | 33,352 / 18,145 |
| Guard / with admission s | 469.55 / 769.61 | 98.45 / 398.50 |
| Worker SM mean / peak | 64.91% / 76% | 63.50% / 78% |
| Worker allocation MiB | 2,250 | 2,250 |
| CPU package / GPU peak °C | 83 / 56 | 69 / 55 |

The cup GPU path agreed with the original at every 5 ms endpoint.
The [original cup](results/cxrigid06_cup_native.json) and
[second CPU](results/cxrigid06_cup_host.json) differed by 1.145 mm
at the end, more than twice the 0.25 mm tolerance. The
[original block](results/cxrigid06_block_native.json) and
[second CPU](results/cxrigid06_block_host.json) also diverged during
the push. Their final angles differed by only 0.054° but the GPU
differed from both by at least 0.948°. Keep both vetoes. The CPU
controls reproduce the measured command waveform and characterize
solver sensitivity. 3.3.7 used 8,000 steps per scene, 4.1.0 only
the affected 6,340 and 2,320 steps. No CPU trial repeated for timing.

The **6,668,200** GPU world steps include an unaffected control in
each batch. Replayed commands hold actuator feedback constant across
counterfactuals. These are open-loop predictions with one common
initial condition for each object. They cannot substitute for the
controller, scoring contact model or an actual recovery. The graph
used 1,456.84 MiB of scratch per run and peaked at 60 and 48
constraint rows respectively. Peak free-memory draw left 5,200 MiB
available on each run.

The [cup worker](results/cxrigid06_cup_usage.json) returned 245 SM
samples during timing. A service hold coincided with a 271 s gap.
The 83 °C peak occurred during rest with the local worker at 53 °C.
The [block worker](results/cxrigid06_block_usage.json) returned 90
SM samples with at most 1 s between them. Means use the reported
samples and exclude desktop activity. The same CPU cap and unchanged
hardware counters applied throughout.

## Grasp ordering · One changed command prevents use

The [GPU ranking](GRASP_ORDER.md) matched independent 3.3.7
calculations on all eight G8 mug estimates and one new −78.75° bar
estimate. This covered **8,984** combinations of grasp, arm and
elbow branch, 35,936 IK poses and 5,794,480 box gaps. All signs,
thresholds, permutations and repeats agreed. Selection including
upload and retrieval took 0.487 s for 18,455 combinations/s.
CUDA events accounted for 0.114 s. Setup across all inputs took
9.12 s. The guard measured 28.66 s, or 328.73 s with admission,
313 and 27 combinations/s respectively. One worker sample read
1% SM, too sparse to estimate sustained utilization. Peak allocation
160 MiB, CPU 67 °C and GPU 43 °C. These were planning queries
with zero dynamics steps. The independent kinematic and distance
controls took 83.17 s under the guard, peaking at 71 °C.

The first native comparison stopped at the bench when the original
planner rejected its first base position. Its console recorded
complete matches and warm totals of 2.874, 68.883, 3.251 and
3.251 s for the first four cases. A packagekit service hold affected
the second. Their intermediate plans were in memory and lost.
The authenticated originals accepted the first branch of the
first grasp in all four and the permutation left it first, confirming
these commands independently. Retain the interrupted guard record
with digest `5207282b0871e92db026626e1152283f6c6323325aa71d21cb95af97efeb3c10`.
The [dispatch correction](grasp_dispatch.py) preserves the original
order at any other stop. It checked only the five outstanding cases.
Both bench cases skipped one stop, then returned identical commands.
The comparison guards peaked at 72 and 63 °C respectively.

| Camera input | Original / ranked candidates | Original / ranked warm elapsed s | Command |
|---|---:|---:|---|
| Table and counter | 1 / 1 each | Different initial pace and one service hold | Same |
| Bench | 1 / 1 each | 5.76 / 6.22 | Same |
| Bar −90° | 761 / 1 | 40.146 / 4.008 | **Changed** |
| Bar −45° | 721 / 1 | 10.769 / 3.274 | Same |
| Separate bar −78.75° | — / 1 | — / 3.284 | Feasible only |

The five easy inputs with matching schedules used 14.02 s originally
and 81.60 s including the service hold. Even the four counter and
bench plans together grew from 11.53 to 12.72 s. The two bar plans
fell from 50.92 to 7.28 s including proposals and retrieval, or
7.70 s with their individual graph setup costs. This excludes
one-time environment startup and safety admission. At −90° the
planner retained the 9 N command, 104 mm opening and 12 mm screen
but produced a different path lasting 22.17 s instead of 21.52 s.
The search can consume random draws on earlier feasible detours.
An identical seed alone cannot guarantee an identical path. Keep
the veto. The ninth proposed command has no execution credit.

See the [GPU calculations](results/cxorder01.json),
[worker measurements](results/cxorder01_usage.json) and
[command comparison](results/cxorder01_comparison.json).

### Defer only the lowest tier, after the first grasp

The [narrower rule](GRASP_DEFER.md) restored every command including
the prospective angle. It leaves all six first-candidate successes
on the unmodified branch. This is a prefix argument on authenticated
records, so no timings were taken on those six. Three 3.3.7 replans
checked the deferred sequence and one unmodified native plan supplied
the missing comparison for −78.75°. There were no dynamics steps
or new GPU calls. These used the existing proposals, charges and
exact ranking from cxorder01. The guard took 73.38 s at up to 63 °C.

| Bar angle | Original / deferred candidates | Original / deferred physical checks | Original / deferred planner CPU s | Original / deferred warm elapsed s |
|---|---:|---:|---:|---:|
| −90° | 761 / 85 | 5,443 / 5,289 | 4.915 / 4.562 | 40.146 / 38.092 |
| −45° | 721 / 45 | 898 / 751 | 1.317 / 0.964 | 10.769 / 8.172 |
| −78.75° | 649 / 41 | 944 / 807 | 1.242 / 0.920 | 10.221 / 7.397 |

The [original two bar cases](results/cxorder02_comparison.json)
fell from 50.915 to 46.264 s including the applicable warm costs,
or 46.678 s including graph setup. **9.14%** falls short of
10%. No movement is eligible under this rule. The physical point
checks in the −90° case still dominate the workload.

## A stale command in integrated cup recovery

The [G9 command comparison](DELAY.md) replayed all 457 states
from the late cup and all 456 corresponding prior-command variants.
All 913 inputs remained distinct in float32. Each native solver
supplied 18,260 steps with exact XML, positions and velocities.
This requires the pinned CPU controls to detect disagreements that
would disappear in two copies of the same accelerated solver.
See [MuJoCo 3.3.7](results/cxrigid07_native.json),
[4.1.0](results/cxrigid07_host.json) and the
[independent GPU readback](results/cxrigid07.json).

| Compared to | Failing endpoints | Largest angular gap, rad/s |
|---|---:|---:|
| 3.3.7 versus 4.1.0 | 16 | 0.57063 |
| GPU versus 3.3.7 | 10 | 0.34439 |
| GPU versus 4.1.0 | 14 | 0.55306 |

The CPU failures occur on both command sources at frames 46–53.
At 14 endpoints the two CPU angular rates differ by more than
twice the allowed 0.10 rad/s. No one answer can pass both.
Differences appear from the first contact step. The original
fixture explicitly enables multiccd. The [MuJoCo 3.13 change to
single-shot cylinder contacts](https://mujoco.readthedocs.io/en/4.1.0/changelog.html#version-3-13-0-september-8-2026)
is relevant to the different contact counts. That history alone
cannot establish the cause of a particular divergence.

At frame 210 the largest pad shift was **0.243009 mm** on 3.3.7,
**0.253240 mm** on 4.1.0 and **0.253262 mm** on device. Each individual
endpoint passed, yet the response to the preceding command crossed
0.25 mm in only two solvers. The article remained on fixed support.
Neither a low average error nor a correct contact-transition check
is sufficient to make this decision. No controller was changed.

| Referral | Referred pairs | Retained | Known failures retained |
|---|---:|---:|---:|
| Support change or combined support | 17 | 439 | 1 |
| Also all fixed support | 335 | 121 | 0 |
| Also decision band and aliases | 335 | 121 | 0 |
| Exploratory change or combined support, band and aliases | 33 | 423 | 0 |

The fourth row combines existing device bits **after** seeing the
data, without blanket fixed-support referral. It is a candidate for
testing on other articles only. There were zero agreed positive
responses to retain in this take. All nine violations remain failures.
Continue independent verification of every forecast.

The conditional graph used 1,727.35 MiB of 1,984 MiB scratch.
Five identical timed passes took 5.390 s for 91,300 world steps
(16,940/s), with 18,260 distinct. Median batch 0.4833 s and
median CUDA time 0.4685 s. The guard took 63.08 s (1,447 timed
steps/s) and 363.29 s including admission (251/s). The nine
worker SM samples in the timing interval averaged 12.67%, peak
19%. Peak VRAM was 2,314 MiB, CPU 67 °C, GPU 50 °C. Native
validation took 20.48 and 15.14 s within the guards at up to
72 and 69 °C. The single native passes are controls, with no
matched end-to-end speed claim. No new placement or general
physics adoption follows from these steps.

## Native validation of GPU-ranked bar grips

[Excluding only the original unconditional construction and
opposed-finger pairs](results/cxorder03_comparison.json) removed
18 of 1,687 box candidates on each static query. All 6,844
eligible queries preserved the ordered list of 216,682 remaining
contact triples, all commands and counts. The three warm plans
took 38.741, 8.161 and 7.869 s. For the first two, a combined
46.902 s warm and 47.316 s cold gives **7.88%** and **7.07%**
savings against 50.915 s. Both are below 10%. A separate shadow
check took 119.450 s across all three inputs. The successful
guard ran 183.77 s and reached 68 °C. The [earlier stopped
worker](SCHEDULING.md) supplied no data. These use the previous
GPU results and perform no new dynamics. Keep the bar motion
blocked under this rule.

## Corridor clearance between measured poses

The [curvature bound](results/cxroute05.json) retains five of ten
paths at 8 mm, up from two under the earlier lever bound. All
five also pass the original native screen. The two first block
paths each differ from the independent calculation at one 12 mm
clipping decision despite errors of at most 3.06e−16 m in the
affected tables. Both remain excluded. The two prior full-geometry
vetoes also stand. The [worker](results/cxroute05_usage.json)
evaluated 1,301,982 distinct pair intervals twice, taking 0.452 s
across device calls, 21.432 s across the computation including
host work between calls, 57.807 s in the guard and 357.85 s with
admission. Three worker samples each read 1% SM, peak 192 MiB,
43 °C GPU and 68 °C CPU. This is a check on recorded motion.
It contributes no new placement.

### Common timing versus independent joint delays

[The conservative 1 nm charge](results/cxroute06.json) produced
exact agreement at every threshold across both calculation methods
and two identical GPU passes. The largest error was 4.19e−16 m.
The two original failures reproduce. At ticks 3,909 and 3,491 on
the first block paths, the CUDA chord was 1.33e−17 m and the
native chord zero. The endpoints were clipped to 12 mm. Keep all
earlier results and the two independent capsule vetoes.

| Maximum spread of axis lags | Over 8 mm | Over 2.5 mm |
|---|---:|---:|
| 0 ms | 6/10 | 6/10 |
| 5 ms | 0/10 | 3/10 |
| 10 ms | 0/10 | 3/10 |
| 20 ms | 0/10 | 0/10 |

The limiting pair on all six positive paths at 5 ms was panel 0
and box 19 on link 9. The synchronous limits involved other links.
This calculation debits differential motion from the 12 mm clipped
nominal distance even for distant parts. Losing a lower bound does
not establish a collision. Before imposing a motor synchronization
requirement, check the uncapped projections onto the stationary panel
normals and center the time reference within the possible delays.

The [process measurements](results/cxroute06_usage.json) count
5,210,238 distinct interval and delay tests and 10,420,476 with
repetition. The calls took 0.885 s in total, 11.78 million tests/s.
The full span was 23.89 s, 48.20 s under guard, 348.27 s with
admission, or 14,960 distinct tests per elapsed second. One worker
sample reported 1% SM. Peak memory 192 MiB, GPU 43 °C, CPU 68 °C.
No dynamics, deadline compliance or hardware operation.

## Testing the cup rule on two other articles

The integrated robot recovered the early block and late spoon in
one attempt each, in 23.35 and 23.42 simulated seconds. Recorded
states from those two actions supplied a prospective test of the
[fixed referral rule](LAG_TRANSFER.md). At each recorded pose,
apart from frame zero, compare the current and preceding recorded
commands over a 5 ms physics forecast. Both CPU versions evaluate
every endpoint to identify solver-specific errors. This is separate
from the delayed physical command channel and earns no task credit.

| Recorded article | Distinct states / pairs | Retained / referred | Missed disputes | Unanimous positive responses | Original support rule retained |
|---|---:|---:|---:|---:|---:|
| [Block](results/cxrigid08_block.json) | 933 / 466 | 417 / 49 | 0 | 0 | 108 |
| [Spoon](results/cxrigid08_spoon.json) | 937 / 468 | 420 / 48 | 0 | 0 | 103 |

Of 934 pairs, 837 were retained. No positive was available on
either article to test response sensitivity. This is evidence for
identifying uncertain forecasts. Keep every independent control
and the camera confirmation. Do not infer task safety or replace
the original physics with a GPU pass.

* At block frame 217 only 3.3.7 gave a negative response. Pure
  transition referral missed it. At frame 275 both command sources
  exceeded the angular velocity tolerance against 3.3.7. Native
  engines disagreed by up to 0.3610 rad/s. The device passed every
  independent endpoint on 4.1.0, peak angular gap 0.03184 rad/s.
* Spoon frames 45, 47, 49 and 50 gave eight disputed endpoints,
  including four disagreements between native engines. CUDA
  disagreed with 3.3.7 on six and 4.1.0 on eight. Maximum angular
  gaps were 0.2643 and 0.2790 rad/s. All pair decisions matched.
  These discrepancies include failures even when the native
  endpoints agree. They cannot all be attributed to engine version.

| Worker cost | Block | Spoon |
|---|---:|---:|
| Distinct / five timed passes, steps | 18,660 / 93,300 | 18,740 / 93,700 |
| Sum of timed calls, s | 7.993 | 5.393 |
| World steps per timed second | 11,672 | 17,374 |
| First to last timed call, s | 11.763 | 8.868 |
| Guard / with admission, s | 59.49 / 359.56 | 502.49 / 802.52 |
| Distinct steps per second with admission | 51.9 | 23.4 |
| SM mean / peak during span, % | 13.11 / 18 | 16 / 20 |
| Worker samples during span | 9 | 11 |
| Peak worker memory, MiB | 2,314 | 2,314 |
| Peak CPU / GPU, °C | 67 / 49 | 73 / 50 |

The first graph in each case used 913 states and 1,727.35 of
1,984 MiB scratch. The last 20 and 24 states required separate
graphs. All timed results reproduced exactly. Spoon setup alone
took 460.99 s on its first graph, including 391.37 s across four
uncached collision kernels and 50.59 s for primitive narrow phase.
Keep those costs in actual development time. [A stopped admission](SCHEDULING.md)
and its recovery are additional to the completed spoon guard.
The [block 3.3.7](results/cxrigid08_block_native.json) and
[4.1.0](results/cxrigid08_block_host.json) native validation
loops took 20.04 and 16.47 s. The [spoon 3.3.7](results/cxrigid08_spoon_native.json)
and [4.1.0](results/cxrigid08_spoon_host.json) loops took 19.63
and 16.32 s. No timing repetitions on CPU.

## Exact native check of the faster bar planner

[Testing the axes one at a time](GRASP_SCAN.md) admitted 182,124
of 11,422,636 candidate box pairs to the unchanged narrow phase
over three eligible plans. Both the ordered candidate lists and
216,682 resulting contact triples matched. All three native
commands, counts and state digests matched. Six first-grasp
successes stay on the original branch. This uses the authenticated
GPU ranking and charges its original costs. There were no new
GPU calls or dynamics.

| Layout | Warm elapsed, s | With setup, s | Separate shadow check, s |
|---|---:|---:|---:|
| Bar −90° | 37.304 | 37.324 | 97.792 |
| Bar −45° | 8.171 | 8.565 | 18.931 |
| Bar −78.75° | 7.398 | 7.834 | 18.097 |

The [original two cases](results/cxorder04_comparison.json)
totaled 45.475 s warm versus 50.915 s, **10.685%** less. Cold
savings were 9.872%. A single timed pass puts the warm result
just above the gate and leaves the planning deadline unresolved.
The guard took 198.10 s with a package peak of 70 °C. Proceed to
one [separate bar placement](BAR_TRANSFER.md) after the main
comparisons. Revalidate both full plans before motion.

## How much delay can a planned side return tolerate?

[The uncapped stationarity calculation](PANEL_TIMING.md) and
[independent CPU vertex reference](results/cxroute07.json) agree
on all 7,811,892 distinct pair, interval and delay tests. The
largest discrepancy was 4.45e−16 m or less. Repeats were identical.
All six nominally clear commands retain more than 8 mm for each
of 0, 1, 2, 5, 10 and 20 ms. All four unresolved or colliding
commands stay excluded, including both native vetoes. No earlier
result changes. Two things improved the bound together, a centered
timing reference and distances uncapped along panel normals.

Distances below are lower bounds in mm rounded down. Spare space
is **one shared budget** above 8 mm for the worst combined relative
displacement from panel dimensions, position, joint tracking,
flex and other errors inside this model. Equality exhausts it.
The last column is the nominal separation at the former limiting
pair and tick for 5 ms. The new worst pair can occur elsewhere.

| Command | Link at 5 ms | Gap at 5 ms | Spare at 5 ms | Spare at 20 ms | Former witness |
|---|---:|---:|---:|---:|---:|
| 201 push_wait sides | 9 | 39.48 | 31.48 | 19.85 | 55.26 |
| 2 first sides | 5 | 32.31 | 24.31 | 23.23 | 182.30 |
| 2 push_wait sides | 5 | 19.99 | 11.99 | 10.91 | 175.78 |
| 200 first plain | 16 | 10.52 | 2.52 | 0.30 | 762.77 |
| 200 push_wait sides | 16 | 10.52 | 2.52 | 0.30 | 761.90 |
| 201 first sides | 5 | 9.60 | 1.60 | 0.52 | 78.50 |

Start a future timed check with 201 push_wait sides at one tick.
For 200 and 201 first sides, prioritize measuring the panel position
and the swept hand or link envelope. A common motor requirement
stricter than 5 ms cannot be justified by the previous clipped
test alone. These are kinematic bounds for the designated pairs
and piecewise linear trace. Moving fingers, an unmodeled payload
and closed-loop tracking require separate evidence.

[Worker measurements](results/cxroute07_usage.json) give 15,623,784
checks with repeats in 1.266 s of calls, 12.34 million/s. The
measurement span was 38.40 s. The full guard took 78.15 s including
22.78 s compiling the new kernel. With admission this was 378.35 s
or 20,647 distinct checks/s. No worker SM samples were available.
Peak worker memory was 192 MiB, CPU 69 °C and GPU 43 °C. Zero new
simulation steps or completed tasks.

## Changing only the interior worktop collider

[The follow-up](TOP_CONTACT.md) isolated the contact between the
mug foot and the top of the table. Every start, including the
device's rounded start, and all 13,900 subsequent samples per
engine kept the enclosing sphere at least 115.73 mm inboard
laterally and 2.75 mm above the bottom of the slab. The finite
box remained in place for every other object. The original task,
fixture and controls stay unchanged.

| Endpoints at 5 ms | Original failures | Interior plane failures | Original peak / plane peak, rad/s |
|---|---:|---:|---:|
| 3.3.7 vs 4.1.0 | 12 | 0 | 0.33522 / 0.09469 |
| Device vs 3.3.7 | 4 | 0 | 0.23267 / 0.08735 |
| Device vs 4.1.0 | 12 | 0 | 0.33683 / 0.07620 |

[Both native controls](results/cxrigid09_gate.json) satisfy the
single-state limits when using a plane. The revised CPU readings
themselves differ from the corresponding box readings beyond a
limit at 12 endpoints on 3.3.7, zero on 4.1.0. The revised GPU
results fail against 12 of the original 3.3.7 endpoints and one
of the original 4.1.0 endpoints. All occur among the earlier
disputed states. The selection of contact calculation affects
the result even for identical local solid geometry. A closer
agreement cannot establish which response is physically correct.

**Do not substitute.** [Independent readback](results/cxrigid09.json)
still identifies a decision disagreement on frame 93. The largest
paired pad displacement is 0.247090 mm on 3.3.7, 0.251449 mm on
4.1.0 and 0.251098 mm on the GPU. The two CPU values are unchanged
by the collider replacement. The paired article positions agree.
The pad discrepancy persists even after all endpoint comparisons
pass, so retain the 0.25 mm criterion and independent command
controls. Eighteen other positive responses agree across all
engines. Contact transitions alone kept 321 of 347 command pairs
and missed frame 93. Additional fixed support referral kept 105
and excluded every positive.

Applying the [previous block and spoon referral](LAG_TRANSFER.md)
to the stored decision bits after this test would keep 310 pairs
and nine agreed positives. It refers frame 93 and all previously
disputed angular endpoints. This retrospective calculation on
the original development mug cannot qualify a live rule.

Each CPU version ran once to distinguish a collider effect from
GPU arithmetic. The [3.3.7](results/cxrigid09_native.json) and
[4.1.0](results/cxrigid09_host.json) loops took 15.91 and 11.83 s
under supervision, peaking at 64 and 61 °C. Device repeats matched
the warm trial bit for bit. Five passes of the 695 worlds gave
69,500 timed steps in 3.943 s, 17,628/s, of which 13,900 steps
were distinct. The median batch took 0.476 s, including a
per-step geometric witness, with 0.362 s median on CUDA. One
batch took 2.128 s wall and 0.365 s on CUDA. Keep that outlier.
The guard took 54.06 s or 1,286 timed steps/s and 354.16 s
including admission or 196/s. Five timed worker SM samples
averaged 8.4%, peak 13%. Peak allocation was 2,282 MiB, scratch
1,314.96 MiB of 1,984 MiB, free 5,155 MiB minimum. CPU 68 °C
and GPU 50 °C peaks. No new household execution.

## Side-room identity stop

The [aborted start](results/cxjoin02_side_stop.json) after the
first side cup checkpoint ended in the observer on the first
Fable planning call. The saved worker log spans 31.902 s with
27.937 s suspended. Peak package was 63 °C, monitored lanes
46 °C. Elapsed from the prior checkpoint exit to the end of the
stopped session was **332.013 s**. There is no scored observation,
terminal result or replay. Keep the separate checkpoint tip and
traction failure. Its wheel and first image agree with the
[static control](results/cxjoin02_side_conditions.json).

The base XML embeds the room's tire friction in two wheel shapes.
The planner has only a camera and the nominal tire estimate. The
[side-room observer](SIDE_CONDITION.md) checks **both raw digests**
and compares the complete robot after projecting the planning
description to the registered contact condition on a detached
copy. Every raw planning digest, assumed and actual coefficient,
and reverse check is retained on each call. The physical tire
values remain unknown to the planner. Its commands, models and
the frozen comparison are unchanged. The declared machine field
for these cases is the common-surface comparison. Do not assert
a literal match of the two original XML files.

The zero-step [reconstruction](side_condition.py) took 12.35 s
under CPU supervision. [Independent stop review](side_action.py)
took 14.01 s and rechecked the four machine pairs and the first
completed checkpoint. Both readers peaked at 64 °C. Keeping the
native renderer and solver definitions was necessary to verify
the exact image and machine inputs. Neither compared CPU speed.

## G9 recovery · Completed public development comparison

The [independent reader](results/cxjoin02_integrated.json) and
[score reconstruction](results/cxjoin02_outcomes.json) verified
55 actions and 28,463 frames. On the 13 selected cases the
integrated controller completed all 13 on its first physical
attempt. Its pre-motion camera check flagged all eight imposed
movements and accepted all five undisturbed scenes. Maximum final
placement error was 3.197 mm. No new warning versus either control.
The result is provisional pending cross-review. It cannot establish
reliability in unfamiliar homes.

| Controller | Nominal | Side | Total | Planning wall overruns |
|---|---:|---:|---:|---:|
| Original checkpoint | 7/9 | 1/4 | 8/13 | 9 |
| Frozen Fable | 9/9 | 3/4 | 12/13 | 8 |
| Integrated | 9/9 | 4/4 | 13/13 | 8 |

The extra gain over Fable was the disturbed side cup. Fable's
retry encountered a collision and tip. The integrated controller
replanned from stow and returned the cup within 1.069 mm. On the
undisturbed side cup it retained the plan and finished within
0.889 mm. On the disturbed block it used one attempt in 28.08 s
versus two in 35.01 s. The original checkpoint refused both side
blocks for predicted overlap. Keep both refusals. These side
cases retain altered tire contact and remove the two loose
neighbors as specified. No cluttered trials were replaced.

On the six nominal disturbances median simulated motion time fell
from 29.80 to 23.35 s (21.64%). The side pair's 5.52% reduction
missed the registered speed objective. One failing comparison
ended early. The extra observation costs 0.4 s when nothing moves.
All four pre-motion-only versus integrated comparisons and all
four frozen versus speed-only comparisons were exact. Static reuse
reduced total planning CPU time by factors of 1.148 and 1.141,
respectively. All three main controllers had zero process-time
overruns. Wall overruns remain relevant to deployment.

The CPU trials preserve the registered 3.3.7 renderer, contact
and camera feedback. Unresolved near-threshold differences preclude
substituting accelerated dynamics for the reference. No broad
benchmark resumed. Keep the two interruptions before the successful
undisturbed side group in [the scheduling record](SCHEDULING.md).
The separate geometric contact-width reader refused G9 at its
single machine digest check. The original room and two side
conditions have three raw fingerprints. Preserve this check and
the unchanged G8 findings. No G9 width claim or hardware change.

## Wrist comparisons · Keep the integrated controller on the original wrist

[Crossed readback](results/cxjoin03_interactions.json) verified the
16 remaining controls against the original matched cases. The
native CPU solver preserved the historical cameras, contacts and
monitor. A GPU prediction cannot establish a hardware contrast
under the registered rules. These are selected subsets of G8
and G9. Do not count earlier observations twice.

| Four requests each | Frozen software, original / flatmixed / forward | Integrated software, original / flatmixed / forward |
|---|---:|---:|
| G8 single-view | 2 / 2 / 2 | 4 / 4 / 4 |
| G9 recovery | 3 / 4 / 3 | 4 / 4 / 4 |

On the moved side cup, frozen software with flatmixed recovered
on attempt two within 1.910 mm. The forward housing with frozen
software still encountered a collision and tip. Integration
recovered on all three layouts. No revised wrist improved the
integrated result. Only the integrated original cleared the
predeclared screen for further review. Keep the broad R2 reference
and installed cost estimate provisional. Two environments per
panel cannot resolve general reliability or physical readiness.

## Do the G9 recovery grasps need the full heel?

The [supplemental measurement](RECOVERY_SPAN.md) kept the
original three raw machine identities separate, checked every
tire coefficient against the specified condition, and recovered
one identical set of compiled finger parts, masses and contact
settings. The earlier single-machine rejection remains correct.
The [separate readback](results/cxspan03_recovery.json) covers
all 6,116 saved frames of the 13 integrated tapes. It located
31,507 contacts, all with nonpositive distance. The A hand carried
every observed opposed pair. No B-hand support can be inferred.

| Condition and object | Opposed frames | Potential loss at 104/64 or 64/64 mm | Definite loss at 64/48 mm |
|---|---:|---:|---:|
| Nominal cup | 376 | 0 | 0 |
| Nominal block | 377 | 0 | 0 |
| Nominal spoon | 375 | 251 | 251 |
| Side cup | 250 | 0 | 0 |
| Side block | 248 | 0 | 0 |

**Retain the 64 mm tip.** There was no definite loss at 64/64 mm
on any tape. On spoon, both the original and shortened heel left
the same 4,122 points uncertain at the tip edges. Every one of
the 125 opposed frames on each disturbed spoon and one frame on
the still spoon had an uncertain pair. The enclosing half-span
reached 32.0453 mm at the rounded tip. With 48 mm tips both heel
options would remove every possible pair in those 251 frames.
This is a warning about reusing recorded contacts. New geometry
may form different contact points. No dynamic failure is inferred
from trimming a saved footprint.

The [three registered mug actions](HEEL.md) can test the 64 mm
heel while preserving tip width. Keep the existing assembly as
reference. Native 3.3.7 forward positions were necessary to read
the original binary models and reproduce their contact manifolds.
A different GPU solver cannot supply those controls. The isolated
read took 31.57 s including rest, CPU peak 69 °C, zero simulated
steps and no new task credit. Provisional pending Fable review.

## Near-broadside at the high counter · one new strict placement

[Current Warp ordering](results/cxplace02_order_result.json) matched
all nine historical labels, numerical witnesses and permutations.
[Binding](results/cxplace02_order.json) preserves the comparison and
both device receipts across the change in hardware counters. The
[GPU process](results/cxplace02_order_usage.json) evaluated 8,984
grasp and arm proposals in 0.125 s of selected calls. With setup,
checks and admission the guard took 322.60 s. Peak allocation
160 MiB. Two samples during the comparison reported 1% SM.
No change to cxorder04 timing or task count.

The [separate −78.75° action](results/cxplace02.json) used the
original broad R2 and one fresh depth image. The GPU-selected
order deferred 152 candidates, skipped none and returned an
identical command to the independent native planner. All 806
optimized clearance calls, 26,491 nearby box pairs and 27,170
contact triples matched. Planner calls fell from 1,141 to 1,004.
The instrumented planner took 2.204 s CPU and 17.763 s wall with
the checks enabled. No real-time claim.

The integrated controller chose A with a side grip and 9 N effort.
After the original lossy command channel, the mug rose 56.760 mm,
drifted 0.523 mm and ended 2.345 mm from the goal. It separated
from the hand with 0.300 s support and no interference or event.
Full motion 21.91 simulated seconds, 439 verified frames, 192.11 s
guarded CPU wall excluding admission, peak 70 °C. The original
MuJoCo 3.3.7 dynamics are required to keep the placement comparable.
One extra strict success, no new reliability estimate.

This angle exposes a risk missing from the earlier G8 width sample.
A produced 1,116 contacts including 543 at the heel. A 64 mm heel
would exclude the recorded opposed pair in 136 of 137 frames.
The original 104 mm heel has zero definite losses but 117 frames
uncertain at the edges. Keep the broad A as reference. Test this
[known contact](HEEL_WITNESS.md) separately if A passes all three
original reduced-heel actions. A newly feasible route can create
new contacts.

## GPU forecast of the high transfer · retain both native controls

[3.3.7](results/cxrigid10_native.json) and
[4.1.0](results/cxrigid10_host.json) each integrated 877 unique
states for 20 steps, 17,540 steps per engine. The original CPU loops
took 19.734 and 15.897 s, their guarded invocations 32.10 and
23.80 s. They are independent controls for the contact response.
The two native outputs themselves differed beyond tolerance at
14 endpoints. Ten angular comparisons have disjoint acceptable
intervals. The [independent GPU read](results/cxrigid10.json)
found 9 failures versus 3.3.7 and 8 versus 4.1.0. All seven
affected command pairs occurred at Grip. Command-response
decisions also differed at Reach frames 182 and 186 and Transfer
frame 316. No threshold was moved.

The GPU rule kept 389/438 pairs. It referred 49, comprising
98 unique worlds, including every dispute and all 12 agreed
positives. The required retained-positive condition failed.

| Stage | Pairs | Referred | Disputes | Agreed positives |
|---|---:|---:|---:|---:|
| Reach | 129 | 17 | 2 | 12 |
| Enter | 30 | 1 | 0 | 0 |
| Grip | 34 | 18 | 7 | 0 |
| Transfer | 46 | 7 | 1 | 0 |
| Place | 31 | 4 | 0 | 0 |
| Release | 25 | 2 | 0 | 0 |
| Approach, lift, withdrawal, settle, park and stand by | 143 | 0 | 0 | 0 |

One graph used 1,659.25 MiB of 1,984 MiB scratch and at most 80
constraint rows. The [worker](results/cxrigid10_usage.json)
performed 87,700 timed steps across five identical passes in
4.839 s, 18,123/s. Unique work was 17,540 steps. The full guard
took 52.35 s or 352.52 s including admission, 249 timed steps/s
or 49.8 unique steps/s. Peak worker 2,314 MiB, minimum free
5,132 MiB. Six fresh samples reported mean 12% SM and peak 16%.
CPU peak 67 °C, GPU 49 °C. No command changed or native work saved.

## Changed mug · GPU perception and trajectory checks · 21 December

The [two saved controls](MUG_RETURN.md) used the same right camera,
broad R2, outboard155 and 9 N grip. Only the directed handle estimate
changed in the planner input. The new stem decisions had 66 and 52
supporting points and no rival votes. All masks, bins, repeat angles
and input digests matched the independent CPU results. Both plans
selected A, branch 1. The device found 14 and 129 complete options
among 160 proposals respectively. It checked 551,040 inverse kinematics
queries per case. No near pair was omitted. Both opening endpoints
matched the native 8 mm check. The 12 mm reported minimum is the edge
of the comparison band. It gives no additional clearance precision.

| Known case | Box comparisons | Box CUDA time | Selected calls | Worker wall | With admission |
|---|---:|---:|---:|---:|---:|
| [Changed mug and room](results/cxplace03_both_plan.json) | 3,054,128 | 1.96 ms | 7.271 s | 31.38 s | 331.59 s |
| [Changed mug only](results/cxplace03_item_plan.json) | 2,989,600 | 1.75 ms | 0.029 s | 23.58 s | 323.79 s |

Each guard completed one camera and path screen, zero dynamics steps.
The first stem call alone took 6.475 s. The second case took 0.0034 s
for that call. Different requests and cache states preclude a speedup
claim. The [first PID log](results/cxplace03_both_plan_usage.json)
and [second PID log](results/cxplace03_item_plan_usage.json) yielded
no fresh SM readings. Leave utilization unmeasured. Each process
peaked at 288 MiB with 7,147 MiB minimum free. CPU peaks 61 and 66 °C,
GPU peak 41 °C, unchanged counters. The native screen approved both
commands for a separate delayed-action trial.

### Retention was lost during descent

Both actions ran through the delayed channel on the original 3.3.7
plant. GPU forecasts still disagree with both native controls. These
actions test whether the directed estimate alone repairs the transfer
at 9 N. The two complete independent readbacks retained the original
8 mm limit. No substitute motion or intervention.

| Condition | Prior S drift | Integrated drift | Rise | Final error | Strict result | Frames |
|---|---:|---:|---:|---:|---|---:|
| [Both changed](results/cxplace03_both.json) | 11.611 mm | 12.304 mm | 56.944 mm | 1.112 mm | Fail, slip | 376 |
| [Item only](results/cxplace03_item.json) | 2.180 mm | 5.470 mm | 56.947 mm | 2.677 mm | Pass | 404 |

Each acquired for 120 ms, released fully and settled with 300 ms of
support and no monitor interference. The two native calls took 19.63
and 18.48 s CPU, 161.73 and 151.92 s guarded wall, 461.88 and 452.07 s
with admission. Peak package 61 °C. One success each for S and the
integrated method. **No promotion.** The optical fix left the same
selected top grasp in the difficult room. The item-only grasp rotated
by about half a turn. Drift increased in both.

The [independent pose read](mug_hold.py) of [four tapes](results/cxplace03_hold.json)
uses the first recorded Lift sample as a proxy for the unsaved exact
grip reference. No time integration. Maximum reconstruction difference
0.052 mm. The original scorer recorded first loss of the pad pair
at 14.735 s on the changed-room integrated action. The slip flag at
15.360 s marks the decision at release. It cannot locate the onset.

In the changed room the device-assisted motion stayed within 0.484 mm
through sampled Transfer. At 14.80 s, the mug was still 8.668 mm above
its initial height with no sampled support contact, one pad touching
and 7.331 mm of relative motion. At 14.85 s the first sample with
support showed 11.868 mm, including 11.859 mm along the mug axis.
The item-only motion also lost paired contact briefly on descent.
Its corresponding peak was 5.467 mm. These 20 Hz samples cannot
order events inside a 50 ms gap or establish why grip force changed.
Keep the higher-rate score. Prioritize removing premature opening or
loss of normal load during Place before changing the handle estimator,
finger material or nominal force. Verify the delayed command and actual
jaw separation first.

### Jaw feedback cannot yet establish retention on these motions

The [recorded motor and opening check](results/cxplace03_opening.json)
used the original encoder quantization and binary contact strips
including tip aliases. [The reader](mug_opening.py) did no integration.
Both A motors still requested closure at 9 N on all 215 sampled carry
states for the two new actions, and all 216 in the S controls. No tip
or strip alias changed these contact observations. The command is not
a measurement of normal force at the fingertip.

Relative to any reference inside the last two measured closing
samples, the maximum recorded opening differences were 0.4 mm
for both methods in the changed room and 0.2 mm for S versus
0.3 mm integrated in the familiar room. None reached the existing
2.5 mm G9 band. The integrated binary pair was incomplete on three
and two samples respectively. At 20 Hz this evidence cannot exclude
a shorter excursion, reproduce the 200 Hz detector or determine the
time available to recover. Keep the original G9 controller and band.
Do not rely on opening alone for axial slip. The next
[command comparison](MUG_DESCENT.md) asks whether a 5 ms forecast
can help decide between two arm targets at the unchanged grip effort.

## A narrower heel on arm A · cxheel01

All three [registered transfers](HEEL.md) passed with the narrower
hand on A. Reducing both A heel spans from 104 to 64 mm removed
42.083 g in the mass and inertia model. The 64 mm tip, wrist,
carrier, forearm and B hand stayed unchanged. The fresh camera
images and full commands changed on all three cases. The selected
path changed on both side approaches. Each mug finished free of the
hand with 0.30 s of support and no contact fault, event or intervention.

| Independent readback | Rise mm | Drift mm | End error mm, original → reduced | Frames | CPU s | Guarded action s | With admission s | Peak °C |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| [Table −90°](results/cxheel01_0.json) | 57.255 | 0.117 | 0.932 → 0.949 | 348 | 16.91 | 140.75 | 441.09 | 62 |
| [Bar −90°](results/cxheel01_6.json) | 56.742 | 0.447 | 1.245 → 1.299 | 444 | 21.19 | 177.61 | 477.83 | 63 |
| [Bar −45°](results/cxheel01_7.json) | 56.704 | 0.537 | 0.136 → 0.147 | 441 | 21.49 | 177.50 | 477.75 | 66 |

The [GPU contact screen](results/cxspan02.json) eliminated two other
profiles. Only a newly planned motion on the changed plant could
check the effects of different inertia, camera visibility and grasp
selection. The three motions used isolated 1:7 MuJoCo 3.3.7 on the
CPU because [device contact forecasts](results/cxrigid10.json)
still disagree. Preserve the small increases in final error. The
three selected cases do not settle the separate [high-bar edge
contact](HEEL_WITNESS.md), fabrication tolerances or real load path.
The original hand remains the reference.

### High bar at −78.75° · cxheel02

The [separate edge case](results/cxheel02.json) passed on A. The
original side60x174 grasp became side51x174 at the same angle.
The path, camera image and command changed. The mug rose 56.729 mm,
drifted 0.465 mm and finished free, supported for 0.30 s, 2.387 mm
from the target compared with 2.345 mm [before](results/cxplace02.json).
No event or human intervention occurred. This shows the existing
controller can adapt the grasp to this simulated hand and finish
the selected task. It leaves the old grasp unresolved.

The [20 Hz readback](heel_witness.py) checked all 441 frames.
The old poses would lose opposed pairs on 136 of 137 samples if
simply clipped to 64 mm. After replanning, the actual reduced hand
had 136 opposed samples, none with definite span loss. **All 136
depend on a boundary contact.** Of 1,381 active points, 1,101 were
uncertain by the projection rule. The furthest heel interval reached
32.022 mm against the 32 mm nominal half-span. A simulated hold
cannot settle edge rounding, compression, wear or placement tolerances.
Keep the broad reference. For any future passive dimensional check,
record the usable contact span and radius at both outside corners.

The one native CPU action used 21.22 CPU s, 181.88 guarded s
and 482.10 s including admission, peak 65 °C. It retained 1:7 and
the original 3.3.7 contact model. The historical GPU selection
matched the original native command and supplied no new command.
Four intentionally selected transfers with the lighter A hand do
not change the original G8 or G9 totals or establish a success rate.

## Can a GPU forecast select a descent command? · cxrigid11

**Keep both native checks.** The [registered 5 ms comparison](MUG_DESCENT.md)
produced no agreed axial shift outside ±0.25 mm during Lift, Transfer
or Place on either motion. Independent conversion of the same device
features agreed within 2.28 × 10⁻¹³ mm, well inside the 1 nm limit,
with no direction mismatch. The test does not establish why the
changed-room grasp lost support. Do not change the descent from
these predictions or count them as task executions.

| Motion | Phase | Pairs | Referred by mask 5 | Device range of signed change, mm | Unflagged disputes |
|---|---|---:|---:|---:|---:|
| [Both changed](results/cxrigid11_both.json) | Lift | 31 | 4 | −0.001071 to +0.000240 | 0 |
| | Transfer | 46 | 2 | −0.005801 to +0.000717 | 0 |
| | Place | 31 | 15 | −0.081047 to +0.000984 | 0 |
| [Item only](results/cxrigid11_item.json) | Lift | 31 | 4 | −0.001191 to +0.000298 | 0 |
| | Transfer | 45 | 0 | −0.010030 to +0.000835 | 17 |
| | Place | 31 | 15 | −0.078146 to +0.000239 | 1 |

All retained placement pairs had unresolved axial direction.
Across **all** phases the earlier response rule retained 308 of
375 and 348 of 403 pairs. It caught all 10 numerical disputes
in the first case and only 9 of 27 in the second. The misses at
frames 276–292 and 313 are disagreements in the existing response
test. Preserve all 18. Do not transfer the rule to the robot.

Device endpoints were within the 3.3.7 limits on these inputs.
Against 4.1.0 the device failed at seven and eight endpoints.
The two native engines differed beyond limits at six and eleven
endpoints. Two and four angular velocity pairs respectively have
disjoint 0.10 rad/s acceptance regions. No single prediction can
pass both for those states. Treat agreement at the command level
as a separate test, even when individual endpoints pass.

### Measured cost and numerical controls

The [3.3.7](results/cxrigid11_both_native.json) and
[4.1.0](results/cxrigid11_both_host.json) references each took
15,020 native steps for the changed room. Their integration loops
took 18.398 and 13.064 s. The second motion required 16,140 steps
per engine, [19.171 s](results/cxrigid11_item_native.json) and
[14.280 s](results/cxrigid11_item_host.json). These independent
one-pass controls locate disagreement between the solvers. Their
outputs did not enter the GPU forecast or its referral decision.

| Fixed 1:7, one worker | Both changed | Item only |
|---|---:|---:|
| Unique worlds × steps | 751 × 20 | 807 × 20 |
| Five timed repeats, steps | 75,100 | 80,700 |
| Timed solver wall, s | 3.913 | 4.033 |
| Timed solver steps/s | 19,192 | 20,010 |
| Median of five batch calls, s | 0.426 | 0.456 |
| Separate axial projection wall, s | 4.789 | 0.00172 |
| Entire worker / with admission, s | 58.895 / 359.040 | 52.425 / 352.560 |
| Unique steps/s including admission | 41.83 | 45.78 |
| Worker PID mean SM during solves / samples | 14.0% / 7 | 12.8% / 5 |
| Full PID mean SM / samples | 9.55% / 11 | 6.64% / 11 |
| Peak process VRAM / graph scratch used, MiB | 2,282 / 1,421 | 2,314 / 1,527 |
| Peak CPU package / GPU, °C | 68 / 49 | 66 / 49 |

Each warm pass and all five repetitions had matching hashes.
The warm pass adds no timed work. Count each unique physics step
only once in end-to-end throughput. Process samples peaked at 17%
on each run, with maximum gaps of 20.65 and 20.90 s over the
worker lifetimes. No desktop activity or estimate for missing
samples enters these rates. Cold setup and verification dominate
a single request even though a warm batch is fast.

### Which measurement explains the 18 missed referrals?

**Angular velocity in every case.** The [paired
readback](results/cxrigid11_response.json) resolved the original
five response components for all 10 and 27 disputed pairs. It used
the [stored endpoints](mug_response.py) and no new integration.
Each row below compares current and stale commands starting from
the same state. The trigger remains strictly above 0.10 rad/s.

| Item only, previously missed pairs | 3.3.7 | 4.1.0 | GPU |
|---|---:|---:|---:|
| Transfer 276–292, norm of angular velocity difference, rad/s | 0.10588–0.16743 | 0.08706–0.15113 | 0.03063–0.08994 |
| Place 313, same units | 0.11041 | 0.10055 | 0.08933 |
| Pairs over the angular limit | 18/18 | 15/18 | 0/18 |

All 18 passed the individual endpoint checks. Subtracting two
accepted endpoints can still produce the wrong decision. Neither
the contact count nor the near-limit rule caught these cases.
Both jaws touched the article at the recorded start and at both
predicted endpoints on a common 3.3.7 geometry check, for all three
sets of poses. None had active fixed support during the forecast.
This check cannot establish a common contact force or continuous
two-jaw engagement.

At frame 313 the A pad midpoint shifted down by 0.04691, 0.04689
and 0.04670 mm respectively. The mug origin shifted down by
0.01947, 0.02179 and 0.03058 mm. Across all 18, the largest signed
axial change in magnitude was 0.02744 mm. There is still no resolved
descent direction. Continue to require both native responses on a
held object. Keep GPU optical and path decisions subject to their
separate full-precision checks.
