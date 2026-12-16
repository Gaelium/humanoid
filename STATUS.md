# Project status

Read [the specification](Household_Robot_Codex.md) first.

**Paused on 13 December 2026 at `codex-checkpoint-01`.**
Start at [the checkpoint](#checkpoint-01), then read [RESUME](RESUME.md)
for recovery and verification commands. The [engineering handoff](ENGINEERING_HANDOFF.md)
distinguishes requirements from current choices. [Benchmarks](BENCHMARKS.md),
[local dependencies](LOCAL_ARTIFACTS.md) and [open questions](OPEN_QUESTIONS.md)
support independent work. Earlier “next” entries are historical.
The owner will manage any alternative clone and branch.

The [requirements table](design/coverage.md) includes the
ordinary-home roadmap. Only simulation and analysis so far.
The provisional Twin uses two arms, a linked jaw with staged
compliance and a shared broad heel with a narrower tip.
Tool geometry, loaded drive response, fabric contact, safety
and delivered cost require further evidence.

## Starting point · 2026-12-12 UTC

Fresh checkout at c2e448b, verified origin Gaelium/humanoid
and live default branch main. No pre-existing experiments or hardware.

## Workbench

Ubuntu 22.04.5, Linux 6.8, i9-14900HX (24 cores, 32 threads), 31 GiB RAM,
RTX 4070 Laptop (driver 560.35.05, 8188 MiB total, 7174 MiB free at probe,
compute capability 8.9). Sandbox has no GPU device. CPU MuJoCo 3.3.7,
CPython 3.10.12. Setup instructions in [README](README.md).

Initial allocated 0.000254 GB. After installation 0.457 GB observed,
peak sampled 0.457 GB, normal room 79.543 GB, soft room 99.543 GB,
315.98 GB free on one drive. Largest category .venv 0.456 GB. No cleanup.
Next pilot reserves 0.05 GB. Four tests passed (ledger and storage), including two
processes and simulated thresholds.

The first milestone covers a headless floor stroke with privileged state.
Record failures and refine the reference before inferring mechanical limits.
See [coverage](design/coverage.md), [protocol](paper/experiments.md) and
[evidence](evidence/index.md). No physical trials or purchases.

## M1 · vacuum contact and reversal

Best provisional motion uses Twin, paired linked fingers and coordinated
drive. No architecture selected. The free-tool stroke runs with 1 ms physics
on the CPU. [Results](evidence/floor.md), [F1](evidence/figures/vacuum.svg),
[model](design/floor.md), [footage](video/edit.md). Synthetic assumptions only.

* In 42 matched cells per jaw mechanism, independent slides passed 0 and
  linked slides passed 8. These counts include deliberately excessive loads.
  With linked slides the Twin single-hand, two-hand and coordinated nominal
  force maxima among tested points were 2, 5 and 10 N. The Aha reconstruction
  only passed at 2 N with two hands. Replacing the grip alone did not fix
  overloads. At 15 N the coordinated roll RMS exceeded its assumed limit
  by 23%. At 40 N wheel slip reached 111 mm and tip reserve fell to 2.5 mm.
* The 10 N pass failed in one of six contact/timestep settings. Even 2 N
  bounced on the stiffest edge. Re-test with controlled downward bias and
  broader hand spacing. Test Swiffer swivel and wet drag next. Still need
  acquisition, switch, whole chores, hardware comparisons and validation.
* 144 scored development runs, 5 separate recorded repeats. No exclusions.
  Three replays exact, five original clips and 48.5 s rough cut verified.
  Six unit tests pass. Eight-worker sweeps ran at 3.88–12.67 attempts/s
  (up to 78 MiB peak per worker). Up to 401 MiB per rendering worker.
* 0.468 GB sampled current and peak, 79.532 GB normal room and 99.532 GB soft
  room. 314.81 GB free. .venv 0.456 GB, .local 0.011 GB. No cleanup.
  Pilot movie 0.64 MB and CSV 24 kB, headless record under 3 kB.
  Next 200-cell sweep budget 0.056 GB including temporary copies.

## M2 · hand spacing and swivel

[F1c–i table](evidence/extension.md) and [figure](evidence/figures/extension.svg).
523 additional scored development cases and four independent film repeats.
Use a 420 mm grip spread on the stick and a 10.05 s reference for the next
screen. At 970 mm the 2 mm vertical bias passed 18/18 solver/load cells.
At 850 mm the nominal solver passed 45/45 geometry cases across 18–46 mm
shafts, three friction values and 2/10/15 N. The 1020 mm grip passed 22/45.
They assume accessible round stations. No upright or hose qualification.
The simulated hose crossed the chassis hazard region in all four trials.

The free-swivel mop required reversed hand order, base advance and extra
shaft yaw to steer without an adapter (18/24 on level floor including two
timesteps, 0/24 with a bevel). A spring proxy plus floor bevel passed 7/12.
It still jammed on a 4 mm vertical edge. No clip installation or dock test
yet. Next compare architectures at the opposing workspace demands in F2a.

676 records, 9 verified originals and a 94 s local cut, exact replay of
`floorfilm-0002-72de9d69` and `linked-0037-9bd8eea5`. Seven tests pass.
Peak headless worker 83 MiB. Project 0.478 GB, sampled peak 0.479 GB,
79.522 GB normal and 99.522 GB soft room. Drive free 314.75 GB.
.venv 0.456, .local 0.018, evidence 0.002 GB. No cleanup. Next screen
reserve 0.053 GB. Cross-sandbox PID visibility failed a manual check.
File leases now protect reservations across namespaces. Verified two live
sessions accounted for 124466890 reserved bytes together, then zero on exit.

## M3 · preliminary architecture selection

[Decision](design/comparison.md), [matrix](evidence/architecture.md). Carry
Twin forward. The retimed boom and Twin both fit 9/9 nominal and 7/9 stress
paths. Twin's folded static width is 605.4 mm. The fixed widened boom needs
1110 mm. Revisit telescoping slides if joint duty or cost proves prohibitive.
The highest sustained floor loads still fail grip and elbow screens. Next
are a cost-constrained drive revision, actual wet dish contact, counter force
control and cloth release. No stowing trajectory or complete chore yet.

10 tests and 965 records checked, including 288 paired analytical cases
and one static pose. 108–111 screens/s with six workers at <99 MiB each.
0.479 GB sampled current and peak, 79.521 GB normal room, 99.521 GB soft
room. 314.73 GB free. .venv 0.456 GB, .local 0.019 GB, evidence 0.002 GB.
No cleanup. Next 100-case contact batch estimate 0.053 GB.

## M4 · priced R1 and loaded reversal

Use `belt` for the next experiments. [T2](hardware/BOM.md) estimates
$2,481 delivered versus $2,819 CAN, with $1,138 in estimated lines and
a $2,863 adverse scenario. No vendor quote or hardware release. Review
[drive assumptions](design/drives.md) and [F3](evidence/drives.md). Both
options fail the highest drags. Swapping hand order rescued the belt
15 N case. The corrected marker loop passed 100/100 fresh position resets
(95% Wilson 96.3–100%). Worst final error 1.891 mm, directional spread
1.753 mm, settling 315 ms and drift 0.130 mm in the defined observation
model. Next are wet free-body transfers, rack and door, sink and counter
contact. No camera, wear, liquid or physical reliability validation.

12 tests, 1,157 compact records. The 100 × 20 reversal evaluation took 69.6 s,
max worker 79.5 MiB. Current 0.482 GB sampled, 0.482 GB peak, 79.518 GB
normal room, 99.518 GB soft room. 314.64 GB free on one drive. .venv
0.456 GB, .local 0.021 GB, evidence 0.003 GB. No cleanup. Next kitchen
pilot 0.05 GB. Historical replays load the exact original source from Git
under .local/source and verify its checksum, without changing the checkout.

## M5 · plate contact and handoff

[Plate results](evidence/dish.md) and [F4 chart](evidence/figures/dish.svg).
R1.1 shifts the two lift weights 43 mm rearward to remove a hidden mast
overlap. The tray and open rack are fixed, with one active arm. No full
dishwasher cycle yet. Both directions passed all 16 low-friction cases
per direction in a common slot. Eight of 32 fail a separate grip reserve
requirement. Use ≤600 g discs and μ ≥0.15 provisionally. All 12 overload
cases with a force ratio below 1 slipped. Directly test friction and rim
shape before moving breakables. Default collision modeling also caused
16 losses in a matched grid where distributed contact passed all 16.
Revisit pad geometry and a guarded test lift before transport.

14 tests. 1,364 records verified, including 202 new development trials
and five camera repeats. Exact replay of the median-load selection.
14 continuous originals, local 134.8 s edit. Up to 76.0 MiB per headless
worker at 1.34–3.83 attempts/s across ten workers. Rendering up to 383.1
MiB per worker. Current and sampled peak 0.491 GB, 79.509 GB normal and
99.509 GB soft room. Drive free 314.55 GB. .venv 0.456, .local 0.028,
evidence and Git 0.003 GB each. No cleanup. Next pilot reserve 0.051 GB.
Test pad pressure, edge coverage, cup clearance and complete cloth folds
before resolving the remaining mechanical interfaces.

### M5 force correction

Use the v2 rows in [F4](evidence/dish.md) for the weaker-pad normal load.
The original extraction skipped wheel contacts when indexing force data.
All 202 repeated transfers preserved every other metric, outcome and
asset digest. The independent pressure trial uncovered this issue. Release
and slip footage remains valid. Count each original/v2 pair once.

## M6a · pressure control

The [first pad tests](evidence/counter.md) passed 0/6 with fixed height and
6/6 with wrist trim. The deep-counter grid passed 15/32. At +6 mm the
fingers contacted the backing in all 16 cases. One other case missed a
corner. A 110 mm tall cup inside the marked area moved in all eight
obstructed runs. The forearm hit it on the detour. Try a higher grip
and check the moment penalty. 18 tests and 1,618 records checked. 0.492
GB sampled peak and current, 79.508 GB normal room, 99.508 GB soft room.
Drive free >314 GB, .venv 0.456 GB, .local 0.028 GB. No cleanup. Next
test estimate 0.051 GB. No new footage counted in the pressure pilot.

## M6b · pressure and clearances

Use a [165 mm grip and symmetric detour](design/scrub.md). Across 32
matched deep counter cases the original detour passed 19 and the revised
one with longer strokes passed all 32. Worst coverage 96.2%, edge 91.7%,
corner 77.8%. Nominal 610 mm depth recheck 12/12. [F5](evidence/counter.md).
The base model uses one active arm here, with a known cup center. Next
qualify realistic sensing and both arms. The [first towel screen](evidence/runs/towel.0000.jsonl)
failed all four cases. Slots enabled real grasps but cloth caught the palms.
Change the approach and release, validate cloth numerics, and test the
local watchdog before autonomous qualification.

25 tests, 1,814 checked records. Exact replay of padfilm-0003-e6271da1.
18 uninterrupted originals verified against their sources, 166.8 s cut.
Revised routes ran at 0.34 attempts/s across 8 workers with competing
cloth jobs, up to 80.8 MiB per worker. Current 0.506 GB, sampled peak
0.511 GB. 79.494 normal and 99.494 soft room, drive free 314.49 GB.
.venv 0.456, .local 0.041, evidence and Git 0.004 GB each. No cleanup.
The next communications batch reserves 0.089 GB. No real actuation.

## M7 · local command gate and power loss

Use the [ordered stop](design/stops.md) and target a 200 Hz stream. The
[original gate](evidence/link.md) allowed only 47 of 100 simulated 50 Hz
jobs to continue under 10% packet loss. At 200 Hz the revised gate kept
100/100 fresh 40 s jobs running at this loss and 67/100 at 40% loss. No
unintended restart across 1,700 new streams. These are host tests only.
In [160 dynamics screens](evidence/stop.md), unpowered wheels coasted up
to 448 mm in the initial set. Switching off brake release before cutting
drive power passed 12/12 loaded link-loss stops. Hard trips passed 6/12.
Target 30 ms engagement or faster. One wheel brake alone still allows a
17° turn at 0.18 m/s. There is no physical safety qualification.

R1.1 with spring brakes [costs](hardware/BOM.md) an estimated $2,544.04.
Pooled imports could fit at $2,491.30. $1,170 still needs quotes, and
simulated brake torque and timing need a real test. Continue with the
towel mesh comparison, continuous dishwasher cycles, and a sink fixture.

30 tests, 6,668 indexed records, 18 originals checked. Replayed the
59 ms disconnect and regenerated both figures. Unpublished series in
progress are excluded from this count. Current and sampled peak 0.526 GB.
79.474 GB normal room, 99.474 GB soft room. Drive free 316.97 GB.
.venv 0.456 GB, .local 0.052 GB, evidence 0.011 GB and Git 0.005 GB.
No cleanup. Three 107 s camera repeats reserve 0.170 GB.

## M8a · towel release

The [first sweep](design/towel.md) cleared the board and registration
gates at 9 × 7. It passed 8/9 mesh and offset cases, with 79.1 mm median
error on the 11 × 9 mesh. [F6](evidence/fold.md) includes all earlier
failures. Shorter carry is under test. No stacked or spread articles.
The two [originals](video/edit.md) match both sets of scored metrics.

32 tests. 6,679 indexed records and 20 verified originals, 186.3 s local
cut. Fine cloth case ran for about 900 s, up to 78.2 MiB per worker.
Project 0.546 GB, sampled peak 0.554 GB, normal room 79.454 GB, soft room
99.454 GB and drive free 316.95 GB. .venv 0.456 GB, .local 0.072 GB,
evidence 0.011 GB. No cleanup. Next fixture grid estimate 0.051 GB.
A terminated shell interrupted five trials each in three concurrent
grids. All markers were retained. Resumption now reloads verified
sources even after code changes and counts interruptions separately.

## M8b · single-item dishwasher

[The V tray](design/appliance.md) and 24 mm pinch are the current
choice. Both it and the flat tray passed 24/24 in the [matched grid](evidence/appliance.md).
The V tray centers the unloaded plate better. Use a vertical clearance
leg, a 3 mm extra pull and a fitted sleeve. A bare handle, excessive
spring return, tight cabinetry, other shapes, loaded racks and physical
seals remain limitations. Test the restricted descent speed, grip and
sensing on this route. The [support audit](evidence/stop.md) corrected
eight estimates without changing a single outcome. The next tests
evaluate sink contact, standing tools and trigger travel.

7,000 indexed records including 10 interrupted markers and 160 support
repeats. 37 tests passed including the added descent test. Exact rimheight
case 47 replay. 23 originals and 213.4 s rough cut verified. Last grid
ran 0.19 attempts/s with 6 workers and competing cloth, up to 79.8 MiB
each. Peak camera worker 390.3 MiB. Current 0.552 GB, sampled peak
0.560 GB. 79.448 GB normal room and 99.448 GB soft room. Drive free
316.94 GB. .venv 0.456 GB, .local 0.077 GB, evidence 0.012 GB, Git
0.006 GB. No cleanup. Next 16-case headless grid reserves 0.051 GB.

## M9–10 · wash, rinse and retrieve stored tools

[Sink insert](design/sink.md) with two independent sprung rails, a
32 mm lower clean tray and a physical valve operated by the spare hand.
[All eight final paths](evidence/sink.md) passed, with at least 92.9%
geometric brush coverage and 91.3% rinse coverage. The low-friction
stationary hold changed from fail to pass on the lighter plate at a
finer timestep. An actual wet grip and cleaning test is necessary.

[Floor station](design/stand.md) starts and ends with empty hands.
Use a 420 mm grip spread, 15 N provisional stick limit and 10 N level
mop limit. A 4 mm square edge defeated the mop in all eight full
attempts. A 40 mm bevel passed 5/8 with or without added swivel stiffness.
[Working-interval RMS](evidence/stand.md) removes 20 N from the repeated
vacuum envelope. The 95 mm trigger offset never operated the switch.
The available bare-tool parking result requires a forward hinge stop.
Unknown shape, drag, switch, balance, appliance and cabinet fit still
block compatibility claims. No household data or physical trials.

7,286 indexed records through these two milestones. All 7,320 local
records including the ongoing panel studies passed the full audit.
43 tests passed. Exact replay of the 600 g, 1 ms wet valve case and
15 N vacuum original. [33 verified originals](video/edit.md), 306.1 s
cut, largest camera worker 398.8 MiB. Active-duty tests ran at 0.49/s
with seven workers. Project 0.594 GB, peak 0.602 GB, 79.406 GB normal
and 99.406 GB soft room. Drive free 316.90 GB. .venv 0.456 GB, .local
0.116 GB, evidence 0.013 GB, Git 0.007 GB. No cleanup. Next six-cell
cloth test reserves 0.051 GB. Test the second crease, then qualify
sensor-limited and autonomous versions on matched held-out cases.

## M11 · first crease and transverse panel

A shorter 715 mm [carry](evidence/fold.md) now passes at 7 × 5,
9 × 7 and 11 × 9. Only one of five release settings works at 11 × 9.
The [driven cross fold](evidence/panel.md) failed 46/46 attempts
including four solver failures. The first crease and release cleared
their local conditions in all 42 completed integrations. A pressing
hand limited slide but the panel jammed. Retire this mechanism and test
two parallel folds in thirds, followed by a stacking attempt.

7,350 indexed records through F11, 54 tests, [35 verified originals](video/edit.md)
including two complete panel failures. Local edit 324.1 s. Six 9 × 7
and six 7 × 5 panels took 637 s with twelve workers, peak 81.6 MiB
each. 0.609 GB current, 0.619 GB peak, 79.391 GB normal and 99.391 GB
soft room. Free drive 316.88 GB. .venv 0.456 GB, .local 0.128 GB,
evidence 0.015 GB, Git 0.008 GB. No cleanup. The next four recordings
reserve 0.211 GB. The floor controller tests and F13 inputs are under
evaluation separately.

## M12 · delayed commands, depth and trigger

[Sensor boundary](design/observations.md) and [development scores](evidence/registration.md).
The initial depth fit met the 5 mm and 1° gates in 94/100 stick and
100/100 mop images. With a surveyed seam, four synthetic profiles
were distinguished in 200/200 tests. The first controller missed a
displaced switch. A 1.6 N preload and aperture check stopped all six
subsequent misaligned tools before departure. The local jaw regulator
eliminated five late activations, taking the matched pilot from 49/54
to 54/54. Verify switch ordering on unpowered hardware. Stops are
incomplete and need a physical release procedure.

The [precision audit](evidence/precision.md) found 738 rounded input
summaries. Frozen configurations rebuilt all 738 assets and 400/400
image digests exactly. Replay now resolves the immutable case before
execution. Four early camera repeats used rounded inputs. Keep them as
separate variants. The edit uses [exact replacements](video/edit.md).
A mistaken module setting also launched 200 moving comparisons, scored
separately. No data discarded.

8,175 indexed records through F12, 60 tests, exact camera and late
activation replays. 39 edited originals, four separate variants, 351.7 s
local cut. The 54-case local loop took 44.86 s with 12 workers, peak
138.4 MiB each. Current 0.632 GB, peak 0.649 GB, normal room 79.368 GB
and soft room 99.368 GB. Drive free >316 GB. .venv 0.456 GB, .local
0.146 GB, evidence 0.019 GB and Git 0.009 GB. No cleanup. The F13a
three matched holdouts reserve 0.177 GB together. A falling mop has
already appeared. Test the parking rail and world-frame inclination,
then qualify a new design on fresh samples. F14 first-third and rear
leaf tests are running separately.

## M13a · first 900 station holdouts and parking regressions

[Full paired table](evidence/flooreval.md). Each mode passed 100/100
on the synthetic stick route and 100/100 with a lower-drag beveled
mop. Level mopping scored 99 M, 99 E and 95 A. Five releases tipped
in A. The final image rejected every one. A [physical support rail](evidence/parking.md)
prevented the fall on the five selected seeds, taking paired performance
from 8/15 to 15/15. Unknown real tools, hinge dynamics and sustained
cleaning remain open. Test assisted storage on fresh starts. A heavier
stick may creep out from under a rail. Include a low rear stop.

9,259 indexed records through F13e, 65 passing tests, 1,638 exact
assets and 400 camera digests in [reproduction audit](evidence/precision.md).
[43 verified originals](video/edit.md), four alternate recordings,
387.55 s local edit. Bare mop batch 0.32/s and peak 218.4 MiB per worker.
Current 0.655 GB, peak 0.673 GB, 79.345 GB normal and 99.345 GB soft
room. Drive 316.8 GB free. .venv 0.456 GB, .local 0.164 GB, evidence
0.023 GB, Git 0.010 GB. No cleanup. Three assisted batches reserve
0.177 GB. F14 cloth and F15 counter tests are in progress.

## M13b · changing the storage geometry

The [rail series](evidence/rail.md) passed all M and E mop cases but
only 99/100 level and 93/100 beveled A. Both images failed the shape
check in each of the eight incomplete cycles. A separate 120 s test
showed why a short reference pass was insufficient. With no impact,
all six selected tools tipped beyond 12° in 2.06–31.64 s. The rail plus
heel held within 2.03 mm on all twelve tests including bumps. A new
17 mm departure and 2 mm stop gap passed 36/36 selected mop cases
across the three modes. Fit to actual housings and breakaway friction
remain unknown. [Two-bay geometry](design/stand.md).

10,050 indexed records through the storage studies. 76 tests passed
and the new stop replay matched every metric. The 300 bevel attempts
ran at 0.28/s with peak worker 179.8 MiB. Three new originals with
post-release head close-ups bring the [edit](video/edit.md) to 46
and 419.95 s. Project 0.686 GB, peak 0.706 GB, normal room 79.314 GB,
soft room 99.314 GB and drive free 316.78 GB. .venv 0.456 GB, .local
0.183 GB, evidence 0.031 GB and Git 0.012 GB. No cleanup. Three new assisted
groups reserve 0.177 GB. The level and beveled groups resumed after
interruptions and now run sequentially. The first assisted vacuum
comparison revealed a premature press. Test a lower, longer probe with
contact verification and retain the original failure.

## M14 and M18 · an apparent fold fails a simulator check

The same two-armed R1.1 with a free rear leaf passed 2/8 indexed
tuck attempts on a deliberately aligned 35-node mesh. The thinner
variant failed. The 70-node screen of earlier trajectories was 0/4.
A downward-speed check is still needed. [Full test matrix](evidence/thirds.md).
No stack, mixed-pile or household validation. Suspend the prior pickup
height. A matching Euler scene changed peak drift from 0.81 to 17.40 mm
between CPU releases. The [accelerated comparison](evidence/compute.md)
agreed with v4 within 0.189 mm. Test higher-resolution material
response against public mocap, and support over finger reliefs against
a physical coupon. Do not explain these failures with perception.

GPU access works in the authorized host context. No system changes.
The [isolated runtime](accelerated/README.md) uses CUDA 12 Warp on
the RTX 4070 Laptop. For slotted Euler, medians were 1,051 CPU v4
steps/s, 1,118 one-world GPU and 65,151 aggregate at 128 worlds.
Peak worker 716.8 MiB, GPU process 1,518 MiB, 62 °C maximum across
F18. Two ordinary replays failed exact equality by up to 0.0001 mm on
saved points. The ordered-atomic replay matched exactly but required
about 50 times longer than an ordinary GPU step. Its 32-world
workspace exceeded VRAM and int32 indexing. Use explicit CPU controls
and retain failed exact replays. The 3.3.7 environment stays intact.

10,191 indexed attempts, 86 passing tests plus two isolated Newton
checks. Legacy replay matched. Two new verified originals bring the
[edit](video/edit.md) to 48 segments and 444.15 s. The assembly edit
now exceeds the short target. Keep it as a source sequence and make
a shorter narrated selection. Snapshot during F19 was 2.527 GB, peak
2.946 GB including CUDA build files, 77.473 GB normal and 97.473 GB
soft room. Drive free about 314.96 GB. .local 2.018 GB, .venv
0.456 GB, evidence 0.035 GB, Git 0.014 GB. No cleanup. Next device
batch reserves 2.051 GB including JIT. F13 and F15–17 results are
being checked separately. The observed vacuum interlock rejection
requires a paired control and bounded non-moving recovery.

## M13 and M19 · confirmed contact and rejected slot assumption

R1.1 remains a planning build with unverified holding and water
protection. [Assisted storage](evidence/press.md) on passive supports
finished both mop routes at 100/100 per mode. The vacuum passed
100/100 M, 100/100 E with two extra tactile checks and 99/100 A.
31098 stopped before departure on 2/20 contact readings versus 20/20
in each matched control. Four interruptions resumed at the original
revision. Both earlier controller failures and the transient and
persistent fault checks are included. Diagnose the remaining case
without weakening contact requirements.

[Newton](evidence/slots.md) rejected the prior grip height at every
slotted setting. Vertex contact can miss face overlap. Next verify
full-surface contact on a continuous board and compare methods of
raising an unprepared layer. Slots and folding leaves now count
only as assisted baselines. Keep the flat tool and dish pad functions
through any redesign. Further tests on public reference material,
the countertop, dishwasher and sink are being checked separately.

12,586 indexed attempts. 95 CPU tests and 3 optional Newton CPU checks
passed. All 4 [NVIDIA cloth recordings](evidence/slotfilm.json)
matched their no-render metrics and flags. 57 verified full motion
sources in the [assembly](video/edit.md) plus a [166.7 s selection](video/short.md).
Current 3.215 GB and peak 3.216 GB, normal room 76.785 GB and soft
room 96.785 GB. Drive free about 314.25 GB. .local 2.699 GB, .venv
0.457 GB, evidence 0.041 GB and Git 0.016 GB before commit. No cleanup.
Next device group reserves 2.051 GB, plus 0.040 GB per captured trial.

## M19g, M20–21 and M23a · separating cloth and numerical error

The two-arm platform remains provisional. The [support study](evidence/faces.md)
found mid-surface penetration despite clear vertices. Full-surface
contact removed that defect. No 5 mm grid with openings passed.
Retain slots only as assisted controls. Six [motion predictions](evidence/markers.md)
missed the measured cotton gates. [F21a and F23a](evidence/coupons.md)
show 0/10 VBD material screens, 64/64 independent Warp numerical
checks and 16/56 matching measured targets on the independent solver,
plus eight ballistic controls. The three matching CPU cases passed,
with GPU wall times 8.6 to 14.7 times shorter. Testing an unmarked
interior and a free edge under contact is underway. Results change
with integration rate. Next check interlayer friction and refresh
cadence, validate a second material direction and retain the tool
and dish faces until any modification survives regression. The
vacuum tactile fault, kitchen and laundry qualification remain open.

12,749 indexed attempts. 104 CPU tests and 11 isolated CPU checks
passed. Rechecked the four recorded slot views. New figures and
the [edit plan](video/storyboard.md) are indexed. Storage snapshot
4.305 GB, peak 4.305, normal room 75.695, soft room 95.695. About
313.1 GB free on the project drive. .local 3.783 GB, .venv 0.456 GB,
evidence 0.040 GB and Git 0.019 GB. No cleanup. Next accelerated
group reserves 2.051 GB plus 0.040 GB per captured trial.

## M22 and M23b–c · free layers and bare-surface pickup

Keep R1.1 provisional. [Free upper sheet motion](evidence/layer.md)
matched the analytical acceleration within 0.073 mm when supported.
[Eight-way contact trials](evidence/grip.md) found no nominal grip
common to both solvers. The independent shell had six of sixteen
single-piece passes after the contact refresh change. With two
pieces, three interiors and one compliant flat edge passed.
Three also met the separate speed screen. The CPU and GPU disagree
about excessive wheel penetration. [Keep the wide face](design/gripper.md)
and test the R8 nose, layer friction, time step and actual loaded
patch travel. Dual-hand trials underway have transported an edge
but disturbed the stationary half. Track both hems. Keep assisted
results distinct. The vacuum interlock, wash force peak on seed
38017 and mesh contact regression are open.

12,886 indexed attempts. 113 CPU tests and 12 isolated CPU checks
passed. Four new continuous originals matched the reference flags.
The 92 CUDA pickups including filmed repeats averaged 94.5% device
use over 16,872 samples, peak process 2,228 MiB, 60 °C maximum.
The guard waited 3.3 s in total. Storage snapshot 4.717 GB,
peak 4.720 GB. Normal room 75.283 GB and soft room 95.283 GB.
Drive free 312.73 GB. .local 4.192 GB, .venv 0.456 GB, evidence
0.043 GB, Git 0.021 GB. No cleanup. Next six-film batch reserves
2.291 GB. [Shot index](evidence/pinchfilm.json).

## M15–17e · camera checks and short impulses

[Kitchen assessment](evidence/kitchen.md). Retain R1.1 and the
1.7 s approach. Retimed counter, loading and unloading each cleared
100/100 per mode. Requires a calibrated setup, manual sleeves, a
vacant rack slot and a single disc. Worst loading x error 14.21 mm
against 15 mm allowed. No physical spill or soil-removal tests.
The fresh sink set passed 100 M, 99 E and 99 A. Both failures
exceeded 15 N. A 51.06 g moving rail resolved that overload in
development. Fresh tests exposed front rim contact on 39067.
The original 3 mm nominal gap is insufficient. Check the complete
disc against both rims and idle brushes before freezing the layout.

The first free-table half-fold screen is still under review.
Inward feed during initial lift improves stationarity on one small
piece. Jaw speed, penetration, alignment and verification on finer
meshes remain open. Mesh contact geometry affects tool grip, and
further trials of the longer switch dwell and analytical shapes
are underway. Do not order parts from the provisional bill.

14,908 indexed attempts. 116 CPU tests and 12 isolated checks passed.
64 verified full originals in the [assembly](video/edit.md), now
585.3 s, plus the separate short edit. Retained the previous
assembly locally. Snapshot and peak 4.915 GB with 75.085 GB normal
and 95.085 GB soft room. About 312.52 GB free on the project
drive. .local 4.384 GB, .venv 0.456 GB, evidence 0.046 GB and
Git 0.022 GB before commit. No cleanup. Next device experiment
reserves 2.051 GB plus 0.040 GB per recorded original.

## M24a–b · empty hands over a bare surface

[Release study](evidence/free.md). All twelve original settings
failed. One small flat article in sixteen follow-ups cleared the
basic gates with fixed 18 mm cylinders and 56 mm inward feed.
The median mismatch was 35.64 mm and loaded jaw speed 44.22 mm/s.
None met the stricter 15 mm median target and 40 mm/s limit with
all other gates. Both the hand and the available initial slack
matter. A powered fingertip held fabric after opening. The broad
R8 nose limited drift and then disturbed the landing. Test a
different opening path with guide inertia and damping, compare
the same pad as a tool holder and measure one- and two-sheet
release on ordinary surfaces. Coupled robot validation is open.
A longer vacuum preload still missed one camera start (41066)
in the ongoing holdout. Leave the interlock active.

All five dual-hand recordings agreed with their original flags
and metric bounds. Four of six Newton edge recordings met the
repeat tolerances. 14,948 indexed attempts. 117 CPU tests and
13 isolated checks passed. Across 33 CUDA folds, utilization
averaged 85.0%, peak process memory 1,184 MiB and maximum
temperature 62 °C. Matched 48 kHz integration measured 26.6×
the CPU rate. Snapshot and peak 5.008 GB. Normal room 74.992 GB,
soft room 94.992 GB, disk free 312.43 GB. .local 4.474 GB,
.venv 0.456 GB, evidence 0.048 GB and Git 0.024 GB. No cleanup.
Next 22-condition batch reserves 2.051 GB.

## M25a, c, d · screen the hand across chores

[Support matrix](evidence/patch.md). Retain a 104 mm planar grip
with an R8 end for further testing. It cleared 45 matched rigid
trials using two analytical contact shapes. The convex mesh lost
every cleaning grasp. Both produced approximately 34 N mean
shaft load, yet axial contact span collapsed to zero on the mesh.
A 72 mm pair failed all six sink tasks. The 44 mm pair lost both
dishwasher routes as well. Avoid selecting a narrow tip from the
cloth results alone. A physical pressure imprint and a cheap disc
retention test are decisive. The actual tools remain unmeasured.

A spring-centered upper palm improved vacuum seating in development.
The combined assembly just exposed interference of the new slider
with the adjacent forearm on the mop motions. Audit the whole swept
palm, including the older fixed case. No hardware release. A
locked cylinder cleared stricter alignment on a single flat
article but remains within 0.02 mm of the tracking limit. Further
trials are pending.

15,317 indexed attempts. 122 CPU tests and 14 isolated checks
passed. Snapshot and peak 5.117 GB, normal room 74.883 GB, soft
room 94.883 GB, 312.31 GB free on disk. .local 4.576 GB, .venv
0.456 GB, evidence 0.052 GB and Git 0.026 GB. No cleanup. Next
drop batch 2.051 GB and six recordings 0.291 GB reserved at launch.

## M17f–h · sink margin under a wet-grip prior

[Layout and force study](evidence/basin.md). The lighter brush
fixed the load screen and exposed a front-wall collision, two
failures among 300 simulations. Relocate rinse by 17 mm and rails
by 28 mm. With the new 8 mm clearance check the moved cell passed
100/100 per mode on different paired starts. Smallest gap 14.67 mm,
max brush load 12.64 N. No water or measured wet friction. Preserve
the older arm results for station layout. New swept checks find
parent interference that blocks a whole-machine claim.

The corrected wrist pilot cleared all fourteen starts after a
configuration error in the first pilot. Both batches are retained.
The full comparison and unsupported overlapping cloth runs are
underway. The immediate objective is a common tool, dish and
laundry grip. Keep the operator and physical build gates closed.

15,949 indexed attempts, 129 CPU tests and 14 isolated checks
passed. The prior valve-off original at 29.20 s agrees with its
record. Storage 5.449 GB including concurrent work, peak 5.449 GB.
Normal room 74.551 GB, soft room 94.551 GB, disk free 310.54 GB.
.local 4.902 GB, .venv 0.456 GB, evidence 0.056 GB, Git 0.027 GB.
No cleanup. Next paired recording reserves 0.131 GB. Each of
the next two device studies reserves 2.051 GB separately.

## M13r–w · seat the grip without pressing the button

[Timing and centering](evidence/centering.md). The extra 200 ms
wait still missed two of 100 new camera starts on the fixed palm.
Force changes alone compromised either seating or activation
margin. A common transverse guide at 680 N/m allowed all 24
selected loaded cycles at 1.07 N and the original friction setting.
It reached its stop in 19. Require an instrumented stop test.
The original arm intersects the working housing on later screening.
Keep earlier wrist results as mechanism evidence. The raised arm
with relieved plate has now passed its 60 guided development
routes. Fresh assessment is under way. No physical runs.

16,727 records. 130 CPU tests and 14 isolated checks passed.
[Six new continuous repeats](video/edit.md) match the original
metrics, with five added guide diagnostics on the final shot.
70 verified originals in the 644.15 s local edit. Previous cut
retained. Storage 5.570 GB, peak 5.598 GB. Normal room 74.430 GB,
soft room 94.430 GB, disk free 310.41 GB. .local 5.022 GB,
.venv 0.456 GB, evidence 0.057 GB, Git 0.028 GB. No cleanup.
Next rigid batch reserves 0.059 GB and CUDA refinement 2.051 GB.

## M25e and M28a–b · the space behind the fingers

[Seven-route audit](evidence/bridge.md). The original working palm
failed a 5 mm swept clearance check in all 120 audited starts.
The 120 mm raised forearm, lowered plate and 40 mm spindle cleared
the selected 60 routes with the transverse guide, 50 with fixed
hands. The measured gap reached 7.30 mm. An upper guide at full
travel produced a 25.44 N reaction. This simplified geometry leaves
too little volume for motors. Keep it for comparison. Secondary
springs, real motor envelopes, a remote yaw transmission, tool and
dish holdouts and finer ordinary-surface laundry contacts are in
progress. The first enlarged housings collided with the hand or
the tool tube. No physical release.

Preserve the ongoing tests. The [roadmap](design/roadmap.md) and
[coverage table](design/coverage.md) add later two-arm handheld
washing, commercial implements, direct transfer, upper racks,
object families and whole unseen homes. These are future gates.

17,311 indexed attempts, 138 CPU tests and 15 isolated checks
passed. Eight new continuous source repeats match. [Edit](video/edit.md)
now spans 720.15 s with 78 originals. Confirmed the 10.16 mm drift
frame at 10.20 s in armfilm case 2. Prior edit retained locally.
Storage 6.873 GB, peak 6.902 GB, projected 9.371 GB with concurrent
reservations. Normal room 73.127 GB, soft room 93.127 GB, disk free
309.10 GB. .local 6.316 GB, .venv 0.456 GB, evidence 0.064 GB,
Git 0.031 GB. No cleanup. Next 300 rigid cases reserve 0.059 GB,
next three filmed CUDA folds reserve 2.171 GB.

## M28d and M29a · soften the stop and preserve the rim

[Guide sensitivity and dish trials](evidence/float.md). The
24 N/mm secondary springs start 2.0 mm from center, limiting peak
travel to 2.613 mm on the matched development commands. No stop
contact on the revised 60, 41 on the original. All twelve smaller
step repeats passed. Ten of forty fault injections recovered with
one measurement extension. Thirty were inhibited, counted incomplete.
The common 44 mm face failed all 18 dish motions. The 104 mm
backing with an 18 mm narrow end failed the same unload in M/E/A.
Shorter tips and a packaged arm are being tested. Also running
free-surface spread, fold refinement and stacking. No real attempts.

17,582 indexed records including three interrupted narrow-step
starts. 143 CPU tests, 15 isolated checks and exact replay of
armfilm 2 passed. Fixed an initialization race after an invalid
source digest on the first unload batch startup. No simulation
started on that configuration. Its metadata remain local.
Usage 7.048 GB, peak 7.050 GB, projected 9.675 GB. Normal room
72.952 GB, soft room 92.952 GB and disk free 308.925 GB. .local
6.484 GB, .venv 0.456 GB, evidence 0.067 GB and Git 0.032 GB.
No cleanup. Next CUDA stack reserves 2.051 GB, next rigid
comparison 0.052 GB.

## M29c, M30a–d and M32a · the jaw drive blocks qualification

[Clearance, wet support and motor demand](evidence/package.md).
R1.3 is a belt arm with a 120 mm raised beam, a yaw pair displaced
240 mm toward the elbow, 151 mm wrist reach and a floating upper
grip. The 104 mm full R8 face cleared all 60 development commands
under the old force law. Adding motor measurements reproduced
the original physics exactly. All ten measured controls demanded
more than the estimated free speed, reaching 735.72 mm/s versus
47.17 mm/s per side. **Use earlier force-only results for geometry
and comparisons. They cannot qualify a chore.** The 10 and 14 mm
stepped profiles cleared seven initial tests each. Full arm and
ordinary-surface cloth work continue. No physical releases.

Follow up by imposing voltage, sampling, measured servo inertia
and friction, preserving the timing corrections and checking
contact convergence. Initial loaded results are step-sensitive.
The F28c control holdouts remain active under their frozen old
model. Finish their original protocol.

17,742 indexed attempts. 153 CPU tests and 15 isolated checks pass.
Regenerated the package plot and verified armfilm 2 hashes and
10.156 mm motion at 10.20 s. Eight new continuous repeats in
progress. Storage 7.424 GB and peak 7.424 GB, projected 10.175 GB.
Normal room 72.576 GB, soft room 92.576 GB, drive free 308.54 GB.
.local 6.85 GB, .venv 0.456 GB, evidence 0.076 GB, Git 0.034 GB.
No cleanup. Next 10 rigid comparisons reserve 0.051 GB, next
five filmed CUDA stacks 2.251 GB.

## M32b–i and M33 · choose a measured inertia range

[Clock, guide and timing evidence](evidence/rack.md) and
[third-party pendulum reproduction](evidence/pendulum.md).
The 14 mm stepped lip clears 60/60 in geometry tests. The 10 mm
lip struck the wet plate twice. A physically implausible −79.97 mm
depth coincided with a real contact. Independent measurements in
the simulation found a 0.040 mm overlap and 18.48 N peak. The
low-inertia motor missed all 24 unpowered drop tests. The
load-dependent model met the error gates on 19/24. High fitted
electrical efforts are unsuitable as motor ratings. Hold the
drive selection open.

R1.3 full and 14 mm stepped faces now share one position-driven
shaft per hand with an elastic transmission. The selected 15 mm/s
command and 31.5 N working ceiling passed 12 switch checks at
both steps. Complete F34 loaded comparison in progress. Keep F28c
under its original model. GPU spread refinement continues on a
separate gripper rig. No physical robot, purchases or actuation.

18,517 indexed attempts. 163 CPU tests and 15 isolated tests
passed. Regenerated both plots and verified the original armfilm
3 clip and trace hashes, four contacts and 0.152 mm slip at
10.20 s. Storage and peak 7.447 GB, projected 10.097 GB, normal
room 72.553 GB, soft room 92.553 GB, free disk 307.90 GB.
.local 6.864 GB, .venv 0.456 GB, evidence 0.082 GB, Git 0.036 GB.
No cleanup. Next CUDA stack reserve 2.051 GB, 40 rigid cases
0.052 GB.

## M34a–e · staged springs and release timing

[190 results](evidence/series.md) plus six interrupted attempts.
A [progressive coupling](design/transmission.md) seated the
weak switch where both linear springs failed. Use the 15 mm/s
setting with 31.5 N per side, subject to the 36 N gate. The
two loaded hands gave 30/40 passes, including all selected
mop, scrub and rack motions. Faster opening helped late vacuum
releases. Keep the 14 mm projection and the full R8 comparator.
The new spring and encoders are unpriced and unbuilt. The
cloth experiments still use the earlier light drive.

Keep washrelease 2, including its anomalous 26 mm penetration.
F34f–g are checking release convergence and contact geometry.
F28c and F27d are continuing on their original revisions.
Test exact repeated GPU sums next. No hardware operation.

18,713 indexed attempts. 169 CPU tests and 17 isolated checks
passed. Regenerated the spring figure and verified original
armfilm 2 and 3 video and trace hashes, four contacts and
10.156 vs 0.152 mm slip at 10.20 s. Storage and peak 7.479 GB,
projected 10.118 GB, normal room 72.521 GB and soft room
92.521 GB. Disk free 307.98 GB. Largest categories .local
6.888 GB, .venv 0.456 GB, evidence 0.086 GB and Git 0.039 GB.
No cleanup. Next 12 rigid cases reserve 0.051 GB. Next 24
CUDA comparisons reserve 2.051 GB.

## M28c–d · frozen assisted-hand evaluation completed

[700 matched starts](evidence/unified.md) from the earlier
direct-effort revision. Reference and delayed commands passed
700/700 each. Camera passed 696/700 immediately, three on a
second image, and one load stopped. Replayed the stop exactly.
All eight diagnostic repeats matched. The camera underestimated
rim height by about 6.6 mm. Neither motor feasibility nor
unseen environments were tested in this series. Use the later
secondary guide spring and M34 progressive grip as working
hypotheses. Preserve the physical tests in the hub plan.

20,841 indexed attempts including 20 new interrupted starts.
174 CPU tests and 17 isolated checks passed. Regenerated the
clearance plot and verified armfilm 2 and 3 and both traces
at 10.20 s. No cleanup. Current and peak 7.497 GB, projected
12.119 GB, normal room 72.503 GB, soft room 92.503 GB and free
drive 307.96 GB. .local 6.901 GB, .venv 0.456 GB, evidence
0.088 GB, Git 0.041 GB. The GPU guard halted spreadstep at
18/21. Resumed the same cases from a fresh process. Next
24 CUDA tests reserve 2.051 GB. Next 240 rigid trials reserve
0.058 GB. Wet contact and cloth convergence still open.

## M24c–e · bare-table release and refinement

[47 CUDA attempts](evidence/placement.md) and
[a 74 s edit](video/cloth.md) in `.local/cloth.mp4`. Moving the
palm back 18 mm resolved one coarse release, and damping helped
the opening rate. Neither control cleared refinement. Merely
adding pressure samples to the same mesh lost the wide grip.
No common-drive credit for the light guided hands. Keep the
staged shaft hypothesis. Continue numerical tests, ordinary
loose starts, separation and stacking. No physical validation.

The original 3.3.7 solver reproduced a 26 mm contact error.
The static tighter checks and the 4.1 engine look promising,
pending complete dynamics and signed tray position checks.
F34j is running all 240 loaded commands. One CPU rendering
job stopped, both unfinished recordings were preserved
separately. Complete packfilm after the current GPU run.

20,888 indexed attempts. 176 CPU tests and 17 isolated tests
passed. Regenerated the withdrawal plot. Verified three clips
and traces, placefilm 1 at 3.20 and 10.85 s and 1,480 output
frames. Storage and peak 7.515 GB, projected 9.774 GB, normal
room 72.485 GB, soft room 92.485 GB, drive free 307.94 GB.
.local 6.912 GB, .venv 0.456 GB, evidence 0.090 GB, Git 0.044 GB.
No cleanup. Next eight-case film reservation 0.371 GB and next
24 CUDA comparisons 2.051 GB.

## M30 and M32 source verification · 2026-12-12

The [eight continuous recordings](video/hand.md) reproduce all
measurements and events. They include a switch press, excessive
slip and an aborted dish transfer. No qualification change.
The first four are software-rendered. The remaining jobs selected
NVIDIA EGL. Two interrupted attempts remain indexed. A resumption
displays the earlier ID and replay title. Keep both IDs visible.
Local videos and all traces checked, 9,959 frames. Regenerated
[the envelope plot](evidence/figures/package.svg). The wet disk
was still touching both pads one frame before the controller stopped.

F36a–b adds the F34 shaft to the separate guided cloth rig.
A bench unit test caught a missing radian declaration in the
standalone test only. Corrected before publishing attempts. All
12 CPU pairs meet the cross-solver tolerances. CUDA confirmation,
then pickup and separation remain open. F35a resumed after a
process exit 143 at first compilation. The staged loaded-hand
sweep, sink refinements and endpoint checks remain separate.

20,898 indexed records, 176 CPU and 19 isolated checks passed.
Storage and peak 7.637 GB, projected 9.847 GB, normal room
72.363 GB, soft room 92.363 GB, drive free 307.81 GB.
.local 7.031 GB, .venv 0.456 GB, evidence 0.093 GB, Git 0.045 GB.
No cleanup. The next guarded device batch reserves 2.051 GB.

## M27a–d · loose drops and spreading · 2026-12-12

[All 66 cases and one interrupted attempt](evidence/spread.md).
Twelve ungrasped waves flattened. Thirteen of sixteen overfolds
provided useful starting states. Six of eight active pulls
cleared the area threshold, only one passed all gates. No hand
passed across refinements. The powered roller stopped twice at
5.33 s. A filmed repeat turned a failed locked-cylinder case
into a pass. All four missed repeatability. Check F35a before
ranking mechanisms. Two process exits 143 retained during F35a,
resuming cached kernels from the same frozen source. In the
parallel loaded-hand sweep several dishwasher unloads left
under 2 mm to the carrier. Test more reach past the guide.

20,965 indexed records. Regenerated the [coverage figure](evidence/figures/spread.svg)
and verified all four source recordings. Reviewed spreadfilm 3
at 5.40 and 14.50 s. Its edge mismatch overlay measures opposing
edge separation. New spread captures will use the smaller span.
The test inventory caught a temporary filename collision. The
three previous spread tests are byte-identical to the last
published milestone. Both new tests have their own module.
178 CPU and 19 isolated checks passed.

Storage and peak 7.733 GB, projected 9.942 GB, normal room
72.267 GB, soft room 92.267 GB, drive free 307.71 GB.
.local 7.125 GB, .venv 0.456 GB, evidence 0.094 GB, Git 0.045 GB.
No cleanup. Next 12 shaft comparisons reserve 2.051 GB.

## M34f–i and M37b · two contact defects · 2026-12-13 UTC

[Exact pose and dynamic checks](evidence/contact.md). The
30.24 kN reading is invalid. A reported 26 mm overlap on
3.3.7 was separable by 0.000245 mm translation. A 1 nm
tolerance removed that defect on two selected pad grids but
reversed one of three simultaneous normals in a later brush
test. Both depth readings and the distance API can agree in
that case. The 4.1.0 CPU solver passed both native pose grids.
Check full signed endpoint motion in F34k before any switch.

F37a tests longer stems with the mass accounted for. First
bounds confirm less than 2 mm clearance at 151 mm reach.
The 155 and 159 mm stems must finish both face comparisons
before selecting a candidate. F34j resumed 38 unfinished cases
after exit 143, preserving 202 finished and 15 interrupted.
F35a continues on CUDA. Keep the two environments distinct.

21,048 indexed attempts. 184 CPU and 19 isolated checks passed.
Rebuilt the [contact plot](evidence/figures/contact.svg). Checked
armfilm 5 at 14.50 s against the force trace. The shot identifies
the assisted fixture only. No recording resolves the 0.125 ms
event. Storage and peak 7.831 GB, projected 10.091 GB, normal
room 72.169 GB, soft room 92.169 GB, drive free 307.61 GB.
.local 7.219 GB, .venv 0.456 GB, evidence 0.098 GB, Git 0.046 GB.
No cleanup. Next 12 device cases reserve 2.051 GB.

## M34k · signed dish endpoints · 2026-12-13 UTC

[Paired releases](evidence/wash.md). All 38 historical results
reproduced. In the newer CPU solver 24 selected paths met the
prior task gates. Only 8/16 adjacent steps agreed on all metrics.
First clearance can move by 11.5 ms with at most 0.025 mm change
of signed final position. New brush direction checks already
question some of these passes. Keep the force gate and measure
recontact. Do not switch the main environment.

F37c case 8 interrupted in a changed depth binding. A one-meter
plane test passed in both versions. Continued with 8–23 in
wetray. Retain 0–7 in wetlib. F37a resumed after two process
terminations during this milestone. No results discarded.
F35a continues on the RTX 4070. No hardware actions.

21,102 indexed attempts. 191 CPU and 19 isolated tests passed.
Regenerated the [time-step plot](evidence/figures/wash.svg)
and checked armfilm 5 at 47.50 s against its original trace.
Storage and peak 7.838 GB, projected 9.990 GB, normal room
72.162 GB, soft room 92.162 GB, drive free 307.60 GB.
.local 7.221 GB, .venv 0.456 GB, evidence 0.100 GB, Git
0.048 GB. No cleanup. Next device pulse tests reserve 2.051 GB.

## M34j · the hand under load · 2026-12-13 UTC

[Assisted task matrix](evidence/loaded.md). Complete reference
80/80, execution 75/80, depth 73/80. Both tip shapes finish
at 114/120. A stepped shoulder recovers four washes and loses
four unloads. Neither shape clears the matrix. Retain the
151 mm design as a control and continue the longer stem tests.
Peak spring load of 35.604 N leaves less than 0.4 N under
the assumed 36 N ceiling. Keep real drive tests ahead of a
purchase. No reliability credit from repeated starts.

F37d's single-contact control failed all 24 dynamic checks
despite passing two rim pose grids. Keep plate pad contacts
distributed. F37e retained two interrupted capture headers
after process exit 143, resuming the original selection.
The device pulse trials finished. Free cloth with the actual
drive equations is running on CUDA. F35a repeatability
improved but no fixed-order start passed all task gates.

21,357 indexed attempts including 15 interrupted in loadedhand.
193 CPU and 19 isolated tests passed. Reviewed the [paired
plot](evidence/figures/loaded.svg) and earlier packfilm 4 at
57.45 s with its trace. Storage and peak 8.006 GB, projected
10.420 GB, normal room 71.994 GB, soft room 91.994 GB,
drive free 307.43 GB. .local 7.386 GB, .venv 0.456 GB,
evidence 0.102 GB, Git 0.049 GB. No cleanup. Next 15 CUDA
stack refinements reserve 2.051 GB.

## M35a · repeatability on loose cloth · 2026-12-13 UTC

[Four captured-start repeats](evidence/repeat.md). All four
fixed-point triples matched on the complete 100 Hz trace and
scores, against zero FP32 triples. The fixed trajectories
still failed. First inspect the crossing in the locked
cylinder case that passed drift. Reduce search interval in
case 10. Use the assisted tests as controls only. The shaft
comparison passed 12/12 on each device. F36b continues with
27 finished after exit 143. The longer stem pilot resumed
with 35 of 36 finished. Both use their frozen snapshots.
F37f local brush contacts reproduced both static grids.

21,383 indexed attempts. 195 CPU and 21 isolated tests passed.
Regenerated the [repeat plot](evidence/figures/repeat.svg).
Checked spreadfilm 1 at 5.40 s against its own trace.
93.4% average device utilization on the repeats. Peak 62 °C
and 296 MiB process allocation, 66 software and zero hardware
thermal samples. Storage 8.018 GB, peak 8.022 GB, projected
10.381 GB, normal room 71.982 GB, soft room 91.982 GB,
drive free 307.42 GB. .local 7.393 GB, .venv 0.456 GB,
evidence 0.104 GB, Git 0.051 GB. No cleanup. F36c's 24
actuator timing motions reserve 2.051 GB.

## M36a · common rack and spring dynamics · 2026-12-13 UTC

[Cross-solver pulse and release](evidence/shaft.md). Native
MuJoCo versus Warp passed all 12 matched pairs on each device.
The 36 cross-device and step comparisons also passed. M6 at
20 N differed appreciably in RMS torque. Retain the higher
estimate for preliminary sizing. The 2.3 N request produces
over 3 N seated force. The next step is cloth retention with
the actual servo dynamics. Single-axis Warp CPU throughput
exceeds that of a serial GPU kernel.

Both faces passed their first 155 mm pilot and are now in the
other tasks. The reachrack worker group restarted after an
exit 143 with its interruption records. The local brush change
passed the 24 complete paths. Refinement is underway. These
are still assisted controls. No changes to household furniture.

21,407 indexed attempts. 197 CPU and 21 isolated tests passed.
Reviewed the [bench plot](evidence/figures/shaft.svg) and earlier
packfilm 6 at 3.90 s against its trace. Peak and current storage
8.025 GB, projected 10.443 GB, normal room 71.975 GB, soft
room 91.975 GB, drive free 307.41 GB. .local 7.398 GB, .venv
0.456 GB, evidence 0.105 GB, Git 0.052 GB. No cleanup. The
next 24 actuator timing motions reserve 2.051 GB.

## M37a · longer fingers, same guide · 2026-12-13 UTC

[Dishwasher pilot](evidence/stem.md). All 12 controls
reproduced. The six clearance failures have under 2 mm
upper bounds and zero measured guide force. Both longer
versions passed all twelve. Test the 28 mm stem first,
155 mm wrist reach, 29.33 g added over both hands.
The stepped face still slipped by up to 6.37 mm. Continue
the other unload, loads, tools and washes before selection.
Keep the 32 mm stem as a control. The first two F37e
captures match original metrics and event times. At 14.25 s
the 173 repeat shows the 28.60 N peak with instantaneous
forces already below 4 N. Recheck the 155 mm film on completion.

21,457 indexed attempts. The pilot includes 14 interruptions.
The 16 kHz wash group and extended tool sweep encountered
exit 143 in parallel work. Resume with their original inputs.
201 CPU and 21 isolated checks passed. Regenerated the
[matched figure](evidence/figures/stem.svg). Storage 8.033 GB,
peak 8.035 GB, projected 10.451 GB, normal room 71.967 GB,
soft room 91.967 GB, drive free 307.40 GB. .local 7.405 GB,
.venv 0.456 GB, evidence 0.106 GB, Git 0.053 GB. No cleanup.
The next 24 actuator timing motions reserve 2.051 GB.

## M37f · live wash contacts · 2026-12-13 UTC

[Wash force and release](evidence/wet.md). Twelve exact
3.3.7 controls include a reversed 12.93 N contact. In 4.1.0
the 24 paths passed 5 with multiple contacts throughout,
zero with a global single contact and 24 when restricting
the change to brush and plate. Reproduce with the scoped
serial CPU model. The two 150-pose grids match the single
contact exactly. All 24 releases showed renewed pad load, up to
5.89 N. One was still loaded at 200 ms. The signed endpoint
is stable to 0.010 mm but only 5/8 step comparisons agree.
Extend sensing to withdrawal before inferring release quality.
These remain fixture-assisted development cases. Rechecked
the original 175 repeat, 52.10 s and the [plot](evidence/figures/wet.svg).

21,560 indexed attempts. Includes a camera binding interruption
and four lost worker attempts. The reachrack group stopped again
at exit 143. Resume the remainder after another worker finishes.
Keep fewer groups live. Matched actual rigid model and guided
slide masses at 155 mm in tests. An isolated test exposed an
omitted design on the bare bench. Restore the original 109 g
there and test both masses on the two physics implementations.
204 CPU and 21 isolated checks passed. Storage 8.142 GB,
peak 8.145 GB, projected 10.508 GB, normal room 71.858 GB,
soft room 91.858 GB, drive free 307.28 GB. .local 7.508 GB,
.venv 0.456 GB, evidence 0.110 GB, Git 0.054 GB. No cleanup.
Next five cloth recordings reserve 2.251 GB.

## M36b–c and M37e · loaded grip and continuous takes · 2026-12-13 UTC

[Loaded cloth pinches](evidence/bite.md). The shared rack
clears 11/16 centers, including 8/8 stepped, and zero edges.
Direct case 3 passes the gap check and exceeds 40 mm/s on
one finger. Count 17/48 under historical limits and 16/48
with the additional check. Each slower M1 route recovers one
center. Neither saves the edge. Compare finer contact and
integration in rackmesh, then 155 mm insets in rackinset.
Each selection remains provisional. No fixture on the table.

[Five GPU recordings](evidence/rackfilm.json) and [four CPU
recordings](evidence/loadedfilm.json) reproduce exact measurements
and events. Checked selected frames and traces on all nine.
Unload 151 versus 155 mm reads 0.15 versus 8.01 mm at the
two selected release instants. Check the full margins on the
other load and unload paths. Wash release now has a registered
comparison of stage damping and pad compression through retreat.

21,644 indexed attempts. 208 CPU and 21 isolated checks passed.
The 72 GPU pinches averaged 94.1% device utilization. Peaks
61 °C, 31.8 W, 328 MiB process. 142 software, 0 hardware thermal
samples. Storage 8.324 GB, peak 8.324 GB, projected 10.532 GB,
normal room 71.676 GB, soft room 91.676 GB, drive free 307.10 GB.
.local 7.686 GB, .venv 0.456 GB, evidence 0.112 GB, Git 0.056 GB.
No cleanup. 33 refinements reserve 2.051 GB.

During verification three concurrent CPU groups stopped with exit
143. Each resumed in a shared runner with its original snapshot.
In reachrack case 33 the 155 mm hand still fails the gap screen
on the second unload at 1.618–1.620 mm. Include 159 mm and
retain this case before considering any hand selection.

## M37e supplement · 2026-12-13 UTC

[Side-by-side reel](video/paired.md) built from nine original
recordings. 1,236 decoded frames, 20 fps, 61.8 s, local
`.local/paired.mp4`. Source and edit time checks plus visual
inspection of all five pairs and closing card. Running
totals remain 21,644 attempts. CPU checks now include the
paired clock and coordinated rim target cases. The 21 isolated
checks remain unchanged. 36 additional rim comparisons and
32 wash release trials underway. The five combined jobs
were reduced to fewer worker groups after exit 143. Every
previously finished case was preserved.

Storage 8.344 GB, peak 8.344 GB, projected 10.603 GB, normal
room 71.656 GB, soft room 91.656 GB, drive free 307.07 GB.
.local 7.704 GB, .venv 0.456 GB, evidence 0.113 GB,
Git 0.057 GB. No cleanup. The next 56 GPU inset trials
reserve 2.052 GB.

## M37g · 155 mm regression · 2026-12-13 UTC

[240 paired measurements](evidence/reach.md). Use the stepped
155 mm reach for development with both motors. It keeps all
twelve unloads but slips up to 6.37 mm. The full width slips
up to 1.19 mm but fails one guide margin. Eight previous
unloads recover and one regresses. 168/168 tools and counter,
24/24 loads, 23/24 unloads on 3.3.7. All 24 local brush
paths on 4.1.0 pass the previous gates. The later contact on
175 reached 13.72 N. The sampled pitch peak reaches 4.927 N m
on the mop. Check paired motor rate and torque at every
integration step before relying on this margin. Review the
[figure](evidence/figures/reach.svg) against 52.80 s of the
paired edit. This is one seen setup with assists.

21,908 indexed attempts, including 36 new interruptions.
212 CPU and 21 isolated checks passed. Rackmesh and rimtarget
exited 143 and resumed from their retained attempts. Storage
8.346 GB, peak 8.346 GB, projected 10.448 GB, normal room
71.654 GB, soft room 91.654 GB, drive free 307.07 GB.
.local 7.705 GB, .venv 0.456 GB, evidence 0.114 GB,
Git 0.057 GB. No cleanup. Next GPU inset trials reserve
2.052 GB.

## M38a · wrist authority · 2026-12-13 UTC

[Rebuilt limits and full-rate drive replays](evidence/wrist.md).
The nominal saturation count missed 24 ceiling matches in
240 historical motions on 155 mm hands. Corrected the future
counter and exactly recovered prior measurements in 36/36
replays. All 24 mop runs clipped upper pitch on return, up
to 496.25 ms. The vacuum needs as much as 2.301 N m on a
60% roll share. Zero of 36 cleared every drive check under
both assumed load splits. Keep both hands and the 155 mm
step provisional. Test the paired motor inertia and drag next.
Regenerated the [plot](evidence/figures/wrist.svg) and
verified packfilm 2 at 35.05 s. It shows the old retreat.

F37h selected increased damping on a rigid backing for the
finer steps (27/32 including alternatives). F37i recovered
the missed unload with a 28 mm target (36/36, five earlier
attempts interrupted). Repeat on both loads and the other
unload. The GPU refinement and the fine release group each
resumed after exit 143. The first 5 mm cloth edge also
exceeded speed. Retain every interruption.

22,017 indexed attempts. 221 CPU and 21 isolated checks
passed. Storage 8.361 GB, peak 8.361 GB, projected 10.564 GB,
normal room 71.639 GB, soft room 91.639 GB, drive free
307.06 GB. .local 7.709 GB, .venv 0.456 GB, evidence 0.119 GB,
Git 0.061 GB. No cleanup. Next two wrist recordings reserve
0.131 GB. GPU inset trials reserve 2.052 GB.

## M36d and M37h · refinement · 2026-12-13 UTC

[Cloth](evidence/mesh.md) passed seven of eleven selected
starts at all four settings. No start passed the full numerical
comparison. The 33 new GPU runs averaged 96.0% device use and
reached 69 °C, with no numerical flags and five interruptions.
Next compare the same material between changing contact patches.
Retain [rigid backing](evidence/withdraw.md) for now. 42/42
supported plate withdrawals cleared their load checks, 37/42
passed overall and only 4/10 refinement pairs agreed. Seven
earlier attempts were interrupted. Both regenerated figures
and the two F38a [wrist recordings](evidence/wristfilm.json)
were inspected. Keep their failed drive checks visible.

22,074 indexed attempts. 228 CPU and 21 isolated tests passed.
8.609 GB used and peak, projected 10.710 GB, normal room
71.391 GB, soft room 91.391 GB, drive free 306.80 GB.
.local 7.951 GB, .venv 0.456 GB, evidence 0.125 GB and Git
0.062 GB. No cleanup. Marker transfer and wrist follow-up
in progress. The next 56 grip offsets reserve 2.052 GB.
The additional 36 rim regressions passed. Verify the paired
clearance changes and record the split next.

## M38b–c and M37i · 2026-12-13 UTC

[Drive choices](evidence/plant.md). Keep 155 mm provisional,
44/36 yaw, 44/20 pitch and 44/34 roll. Lengthen the active
stroke by 40%. All 36 assisted starts cleared the ideal loop.
A 20% extension clipped four times in sensed vacuum turns.
The 40% option has only 0.0193 N m joint reserve in one case.
Ten gear and eighteen slower attempts were interrupted and
resumed. Checked both plots and wristfilm 1 at 21.35 s.
Next, held voltage with gear-specific sensing at 1 or 5 ms.
The 4 kHz ideal control initially agrees within 0.004 N m.

[Assisted lower rack](evidence/rim.md). The 28 mm target
raised the minimum guide bound to 5.389 mm with no extra reach.
24/24 loads and 24/24 unloads passed with the original wrist.
The [rim chart](evidence/figures/rim.svg) includes each trial.
Keep the same two household tasks separate from unassisted
pickup. The paired movies, sampled drive and inset study are
running. Marker results passed 3/15 transfers. Assess the
three intermediate mesh stops before drawing conclusions.

22,318 indexed attempts. 239 CPU and 21 isolated tests passed.
8.799 GB used and peak, projected 11.032 GB, normal room
71.201 GB, soft room 91.201 GB, drive free 306.61 GB.
.local 8.134 GB, .venv 0.456 GB, evidence 0.130 GB and Git
0.064 GB. No cleanup. The next twelve patch observations
reserve 2.051 GB.

## M38d, M26a–b and M37i footage · 2026-12-13 UTC

[Held voltage](evidence/pwm.md) passed 84/84 paired development
starts. Retain 155 mm, 44/36 yaw, 44/20 pitch, 44/34 roll and
1.40 stroke time. At the proposed 5 ms clock, least joint
reserve at 4 kHz is 0.0597 N m. Check the narrow margin with
actual paired gearing and a timed bus. The larger motor can
spend 5.58 s above 0.9 A. These are armature estimates only.
Replaying the 204 remaining transfers with this model.

[Measured cotton](evidence/cotton.md) passed 3/15 movements
after parameter selection on a separate prefix. Intermediate
33 × 49 refinements stopped, including both favored settings.
Classify speed separately and vary only interior initialization
next. CUDA delivered 23,354 steps/s against 601 CPU on the
matched wider search. Two [assisted unload films](evidence/targetfilm.json)
recorded on NVIDIA EGL after two interruptions. Verified both
plots, release at 69.50 s in both traces and the completed
retreat with the revised command.

22,495 indexed attempts. 243 CPU and 22 isolated tests passed.
8.839 GB used and peak, projected 12.995 GB, 71.161 GB normal
and 91.161 GB soft space remaining. Drive free 306.56 GB.
.local 8.166 GB, .venv 0.456 GB, evidence 0.134 GB and Git
0.067 GB. No cleanup. Next face audit reserves 2.051 GB.

## M36e · 2026-12-13 UTC

[Placement and grip](evidence/inset.md). The 155 mm candidate
matched the earlier edge and center flags in 16/16 pairs.
Retain the 14 mm shoulder for contact screening. The stepped
nose passed 28/56 starts in total. No opening and placement
had qualifying samples on both sides. Keep every failure.
One attempt interrupted, resumed. Check the ten first M1
geometry and comparison triangles, denser contact, and 22 mm
intermediate positions before using a placement in a fold.
Verified the plot and earlier rackfilm 4 at 3.15 s.

The first F26c CPU pair identifies a speed guard at step 233.
Reconstructing unobserved material from the first frame let
the 33 × 49 case finish with RMS 14.161 mm. The fit reached
its iteration limit. CUDA controls and fine mesh pending.
The 5 ms drive trials and F35b contact checks continue.

22,552 indexed attempts. 249 CPU and 22 isolated tests passed.
8.936 GB used and peak, projected 11.091 GB, normal room
71.064 GB and soft room 91.064 GB. Drive free 306.47 GB.
.local 8.258 GB, .venv 0.456 GB, evidence 0.137 GB, Git
0.068 GB. No cleanup. Next 40 placements reserve 2.052 GB.

## M38f · 2026-12-13 UTC

[Assisted valve timing](evidence/valve.md) moved 18/24
complete simulated washes to 24/24 with the 250 ms advance
and 8/8 at half step in M. Verified the figure and both
[55.15 s recordings](evidence/tapfilm.json) against the
original failed and passing runs. The 79.8% request exceeds
the 79% cap. Keep the 72% revised command. The plate reaches
the tray in both. F38e tool and rack transfer and F38g
packet timing remain independent. No handheld wash claim.

Amended the [placement note](evidence/inset.md) for the
previously omitted region at the inside step. Registered
F36h for the new check and F36i for two staged drives on
cloth. The F35c convex ends matched 194 independent triangle
checks. The F35b fine full-width start stopped at 5.36 s.
Diagnose excessive speed separately from nonfinite values.

22,618 indexed attempts. 259 CPU and 25 isolated tests passed.
8.966 GB actual, 8.971 peak, 11.120 projected, 71.034 GB
normal and 91.034 GB soft space remaining. Drive free 306.43 GB.
.local 8.277 GB, .venv 0.456 GB, evidence 0.145 GB and Git
0.070 GB. No cleanup. Next patch audit reserves 2.051 GB.

## M35b and M38g · 2026-12-13 UTC

[Full contact audit](evidence/intrusion.md). No passes in
16 loose spreads. The independent calculation confirmed
7/7 first entries, several invisible at the pressure sites.
The 5 mm roller on drop one failed only the input speed
gate. The other fine roller drifted 12.804 mm even with
99.98% final coverage. Verified the edge plot and the
earlier spreadfilm 1 setup at 8.20 s. New signed films,
a velocity stop check, a 1 s longer wait and fully rounded
ends are registered. Continue the common material check
and held-marker transfer on the RTX. The contact runs
averaged 96.5% GPU utilization with a 69 °C peak.

[Transport clocks](evidence/wire.md) passed 88/88 including
four exact controls. All 132 new F38e tool starts passed.
Verify delayed commands on all other motions. F38e unload
143 exceeds the 10 mm drift limit. Diagnose plate travel,
projection and sensitivity before attributing it to vision.
Two more F38e unloads pending. Resumed the interrupted CPU
batches and preserved pending records. The new comparison
does not validate electrical timing.

22,854 indexed attempts. 263 CPU and 26 isolated tests plus
the later four spread checks passed. Actual and peak 9.037 GB,
projected 11.191 GB. 70.963 GB normal and 90.963 GB soft room.
Drive free 306.35 GB. .local 8.383 GB, .venv 0.456 GB,
evidence 0.151 GB and Git 0.030 GB. No manual cleanup.
Next four CUDA films reserve 2.211 GB.

## F38e · 2026-12-13 UTC · sampled drive transfer

[233/240 matched assisted starts](evidence/transfer.md) pass
jointly. M and E each reach 78/80, A 77/80. The six empty
wrist voltage flags have a separate F38f fix. Case 143
exceeds the 10 mm drift criterion by 0.036905 mm and still
places the 220 mm disc. Continue the timed motion comparison
and check projection and timestep sensitivity. The closest
stick turn leaves 0.0597 N m modeled reserve. Keep both
fingertips on packed155. No unassisted qualification.
Confirmed the earlier targetfilm 1 unload at 69.50 s and
rebuilt the transfer plot. All 12 incomplete driverack
attempts are archived.

The F36j light seat still needs force regulation. The F36k
CPU screen selected 2.4 N/mm up to 1.5 mm at 100 µm scale
for a finer stop-shift test. Material grid checks and
selected spread recordings continue on CUDA.

22,914 indexed attempts. 264 CPU and 27 isolated tests
passed. Actual and peak 9.070 GB, projected 13.330 GB.
70.930 GB normal and 90.930 GB soft room. Drive free
306.31 GB. .local 8.408 GB, .venv 0.456 GB, evidence
0.156 GB and Git 0.032 GB. No cleanup. Next four CUDA
films reserve 2.211 GB.

## F36g, F36j CPU and F36k · 2026-12-13 UTC

[Material maps](evidence/sites.md) confirm exact repeats
of 12 lifts. Eight of 24 comparisons by pad have no shared
initially loaded sample on common coordinates. Only two per
side are shared for case 40 across the coarse pressure orders.
Keep the previous no-convergence result. Checked rackfilm 1
at 3.20 s, the site map and the spring plot. Utilization
averaged 96.3%, peak 68 °C during the CUDA repeats.

[Shared clock and spring](evidence/knee.md) tests give 27/36
original CPU pairs in agreement. Under regulation gates the
new 2.4 N/mm to 3.60 N profile with 100 µm feedback reaches
40/40 on a shifted compliant stop versus 20/40 previously.
Keep packed155 with both fingertips and the existing drive
as the task reference. Transfer the alternative to CUDA,
bare cloth and all 320 assisted motions in F36l and F38j.
The new spring costs 0.335 mm of extra travel at 36 N.
Packaging, scale, wet transfer and actual pad mechanics
remain unresolved. F38h passes the 48 standard-step rack
motions. The timing-dependent drift requires follow-up.
Resumed washfine after a terminated session.

23,106 indexed attempts. 267 CPU and 27 isolated tests
passed. Actual and peak 9.170 GB, projected 11.537 GB.
70.830 GB normal and 90.830 GB soft room, 306.216 GB free.
.local 8.501 GB, .venv 0.456 GB, evidence 0.160 GB and
Git 0.034 GB. No manual cleanup. Next CUDA rejection
diagnostics reserve 2.051 GB.

## F39a–b and F35b footage · 2026-12-13 UTC

[Hub screen](evidence/hub.md) selects case 22 for fit
tests only. The 14.55 and 17.90 mm arms support four
opposed stock springs in two stages. Calibration takes
the static calculation from 74 to 128 of 128 combinations
through ±25 µm residual travel error. None meets all
force gates at ±50 µm. Check mounting, reversal, sensing
and direct load measurement before recommending hardware.
This does not close the cost shortfall. Next, model the
actual cartridge, guide and passive test fixture.

[Four original recordings and the cut](video/contact.md)
show two crossings and two drift-only failures. Original
metrics exactly reproduced. Checked frames, trace clocks,
end card and all 1,684 decoded frames. Reviewed the spring
figure. Continue the CUDA signed stop diagnosis and hanging
sheet comparison. F38h currently passes 240/240 assisted
starts at 4 kHz and eight sink cases at 8 kHz. Remaining
step checks are open. A separate known-state plate transfer
at 8 kHz drifts 10.98 mm. Keep the earlier failures.
Resume the three interrupted F38j wash workers.

23,154 indexed attempts. 271 CPU and 27 isolated tests
passed. Actual and peak 9.287 GB, projected 11.441 GB.
70.713 GB normal and 90.713 GB soft room. Drive free
306.093 GB. .local 8.612 GB, .venv 0.456 GB, evidence
0.165 GB and Git 0.036 GB. No cleanup. The next 24
CUDA hanging starts reserve 2.051 GB.

## F39c–e · 2026-12-13 UTC

[Slide and gear results](evidence/gear.md) select the
MGN9H format with a shorter web for fit only. It passes
the regular static load screen but misses the threefold
impact test. Initial mesh checks pass 0/36. Refinement
recovers one exact fit and the running margin on the
60 µm mesh at ±20 µm assumed fabrication errors.
Leave the 100 µm coupon in the first assembly and test
up to 108.03 µm one-way play including the hub. Check
the direct force path. Keep the task hand unchanged.
F39f found a motor support collision, now clear at
three poses after a 0.8 mm recess. Next, verify pockets,
access and exported parts, then test the larger bounds
on all motions. F38j wash passed 24/24. Resume the
interrupted finer repeats. CUDA continues the cloth
edge diagnosis. Reviewed rackfilm 0 at 3.20 s and
the regenerated guide plot.

23,241 indexed attempts. 275 CPU and 28 isolated tests
passed after an interrupted suite. Actual and peak
9.617 GB, projected 11.719 GB. Normal room 70.383 GB,
soft room 90.383 GB, drive free 305.760 GB. .local
8.932 GB, .venv 0.456 GB, evidence 0.172 GB and Git
0.037 GB. No cleanup. Next eight sink repeats reserve
0.051 GB. Reserve 0.25 GB for the fit exports.

## F35d and F35f · 2026-12-13 UTC

[Edge diagnosis](evidence/edge.md) agrees at 96 and
192 kHz on a finite proposed speed over 10 m/s at vertex
195 during the failed spread. The earlier broad alarm
included this case. The four replays supply no new
spread starts. Direct hand work accounts for 123–133 µJ
on the point in the final 5 ms, then none over the last
0.1 ms. Test incident material and contact energy on
the same starts in F35g. Verified the 10 mm comparison
at 5.35 s in facefilm 0 and the regenerated edge plot.
F38j has 48/48 standard rack and 8/8 finer sink passes.
No change to the proposed task hand. F39f exported all
12 fit parts and read 41 assembly solids. Complete the
repeat, mass and cost check before a new motion screen.

23,245 indexed attempts. 278 CPU and 29 isolated tests
passed. Actual and peak 9.715 GB, projected 11.941 GB,
normal room 70.285 GB, soft room 90.285 GB. Drive free
305.658 GB. .local 9.024 GB, .venv 0.456 GB, evidence
0.177 GB, Git 0.038 GB. No cleanup. The two additional
GPU region checks reserve 2.051 GB after the current
cloth sequence.

## F38h–i · 2026-12-13 UTC

[Delayed commands](evidence/serial.md) pass 240/240
assisted starts at 4 kHz. At 8 kHz one of 80 M commands
fails wet plate retention at 10.90 mm even with all
drive limits satisfied. [Unload observer](evidence/creep.md)
finds two losses in 45 variants before bus delay. Both
lose real tangential distance in simulation. The lowered
offset misses the development target. Compare a larger
load-bearing patch, retaining the narrow tip and full-width
options. Keep the provisional hand unchanged. Reviewed
both plots and targetfilm 1 at 69.50 s. Resume F38k
after six interrupted cases. Resumed F38j after the tool
workers stopped with 88 complete. The first full CAD build
verified all 12 STLs, 41 assembly solids and the three
poses. Check replication and the effect on motion.

23,613 indexed attempts. 279 CPU and 29 isolated tests
passed. Actual and peak 9.729 GB, projected 11.835 GB.
Normal room 70.271 GB and soft room 90.271 GB. Drive
free 305.645 GB. .local 9.034 GB, .venv 0.456 GB,
evidence 0.180 GB and Git 0.039 GB. No cleanup.
The next four paired recordings reserve 0.511 GB.

## F39f, F35g and paired wet-transfer recordings · 2026-12-13 UTC

[Cold hand fit](evidence/fit.md) replicated from source after
one interrupted rebuild. The three interference-free revised
poses, all 12 STL hashes and 41 STEP solids repeated. Verify
the 50 µm follower clearance on an unpowered sample. Added
known mass is about 21 g stepped or 41 g full within
the retained palm assumption. The [updated ledger](hardware/hand-cost.md)
puts the least expensive untested complete configuration at
$2,693.06. Investigate simpler guides and drive sharing,
keeping safety hardware. Continue F39g against the ideal
early-release spring. A smaller gap could bind at full
travel. F38j rack and sink primary passes coexist with
30 stick trigger misses. Finish the finer rerun and
compare the F38l motion traces. No architecture promotion.

The [edge diagnostic](evidence/region.md) repeats two finite
speed stops and reconstructs incident forces within 1 mN.
Model contact storage falls by 216–231 µJ in the final 5 ms.
Test normal and shear unloading. Reviewed the regenerated
plot and both CAD views. [driftfilm](evidence/driftfilm.json)
matches four original trials including both failures.
Reviewed 75.00, 80.50, 68.30, 68.35 and 69.65 s across
the two pairs.

23,619 indexed attempts. 285 CPU and 29 isolated tests
passed. Actual and peak 9.937 GB, projected 14.092 GB.
Normal room 70.063 GB and soft room 90.063 GB. Drive free
305.431 GB. .local 9.230 GB, .venv 0.456 GB, evidence
0.186 GB, Git 0.045 GB. No cleanup. The next 27
cartridge cases reserve 0.051 GB and the 48 stick trials
0.052 GB. GPU work continues with 2.051 GB per batch.

## F36h, F36j–m stop tests and F39g–h · 2026-12-13 UTC

[Five verified cloth crossings](evidence/shoulder.md) at
both the narrow strip and heel. All ten finer acquisitions
pass, with changed timestep. Complete F36n at the same
time resolution. Continue the registered inset, powered
hand, lift and fillet tests. [The shared clock](evidence/seat.md)
transfers Middle to CUDA in all 48 stop checks. Early
passes 48 CPU checks. F39g rules out an earlier pickup
using the existing drum. A [2.70 mm limit](evidence/cell.md)
and revised calibration points restore four test loads,
but 172 of 610 intermediate commands miss. Hold the
mechanical choice pending direct sensing and load tests.

F38j finished at 210/240 and 77/80 on the finer M subset.
The finer misses are wet-dish slip cases 110, 111 and 134.
Finish scoring the paired stick releases. Both F38l
candidates exceed 1.60 mm on E 199. F38m adds 3 mm/s
of opening speed with all original limits. Check response
on the complete stick set before retaining any change.
Reviewed three figures, verified driftfilm 1 at 80.50 s.
No cleanup or equipment changes.

23,824 indexed attempts. 293 CPU and 29 isolated tests
passed. Actual and peak 9.946 GB, projected 12.049 GB.
Normal room 70.054 GB and soft room 90.054 GB. Drive free
305.418 GB. .local 9.232 GB, .venv 0.456 GB, evidence
0.191 GB, Git 0.046 GB. Next 24 pressure cases reserve
0.051 GB. F36n needs 2.051 GB for 30 GPU trials.

## F38j–m · 2026-12-13 UTC

[320 paired Middle drives](evidence/middle.md). Four exact
replays reproduced the largest regressions and controls.
[No robust clock change](evidence/clock.md) on the wet rim.
[Traced stick releases](evidence/trigger.md) narrow the
choice to the ideal Early spring with 24 mm/s opening for
the stick. It peaks at 1.514 mm in the 12-run screen.
The sensor and geometry issues in F39g–h remain open.
Complete F38n–p under the same spring including two
shorter projections at the wet rim. GPU F36f scored 27/40.
None of 61, 71 or 81 mm qualifies across the required
neighbors. Investigate F36i two-hand losses and F36n
mesh checks before new body or fixture decisions.

24,263 indexed attempts. 295 CPU and 29 isolated tests
passed. Reviewed trigger, speed, timing and spring plots
and driftfilm 1 at 77.00 s with 10.904 mm drift.
Actual and peak 10.053 GB, projected 12.211 GB. Normal
room 69.947 GB and soft room 89.947 GB. Drive free
305.310 GB. .local 9.330 GB, .venv 0.456 GB, evidence
0.198 GB, Git 0.048 GB. No cleanup. Next 96 rigid
trials reserve 0.053 GB. F36i continues under 2.051 GB.

## F26c and F36f · 2026-12-13 UTC

No selected acquisition point. [27/40 new grips](evidence/band.md)
on an unmodified plane. Nine face crossings and four complete
losses after contact. Repeat at the same positions with
reversed diagonal phase and matched pitches in F36o–p.
Test the Early stop and cloth on CUDA in F36q. In F36i the
original half fold passes only on direct closure. Both powered
hands lose the edge. All twelve loose spreading references
miss. Check the timing of both hands and run F36r without
moving the wrist commands. Stack tests are in progress.

For the [published cotton motion](evidence/startup.md)
14/28 trajectories finish. All 14 stops exceed speed
in the first 50 ms, including the finest fitted mesh.
Measure reaction at previously constrained marker nodes.
Avoid inferring local pose accuracy from this coarse fit.
Rebuilt both figures. Reviewed facefilm 0 at 8.25 s with
two geometry flags and 14.01 mm drift.

24,331 indexed attempts. 299 CPU and 29 isolated tests
passed. Actual and peak 10.063 GB, projected 12.221 GB.
Normal room 69.937 GB and soft room 89.937 GB. Drive free
305.294 GB. .local 9.330 GB, .venv 0.456 GB, evidence
0.201 GB, Git 0.055 GB. No cleanup. Continue F38n–p under
the existing storage reservations. The next 28 GPU trials
reserve 2.051 GB. No hardware run or system change.

## F39i–j · 2026-12-13 UTC

[Direct sensing](evidence/padsense.md) with one bar behind
each pad fails fit by 5.7 mm and adds $92.34. Keep the
lower previous estimate of $2,693.06 with unresolved
sensing. Even the 10 kg option misses 33/610 load targets
on the warm high-shear condition. The [blocked-grip
calculation](evidence/loadstop.csv) has 38/120 combinations
under both upper limits. Investigate a mechanical force
release and a thinner load path. Keep the unloaded coupon
first. No safety qualification or powered hardware.

The F36i GPU results now include one guided direct fold,
zero of twelve spreads and seven of twelve stacks. Test
the registered F36r timing and F36s center refinement.
F36l cloth work continues. F38n 192/192 ordinary passes
but only 191 meet the reserve. E 196 at 8 kHz reaches
1.609362 mm. Finish F38q and F38o–p, plus marker force
diagnostics at the start of the measured motion.

24,547 indexed attempts. 304 CPU and 29 isolated tests
passed. Reviewed the pressure figure and driftfilm 0 at
77.00 s, two pads and 8.25 mm drift. Actual and peak
10.148 GB, projected 12.353 GB. Normal room 69.852 GB
and soft room 89.852 GB. Drive free 305.205 GB. .local
9.408 GB, .venv 0.456 GB, evidence 0.206 GB, Git 0.055 GB.
No cleanup. Next 64 rigid transfers reserve 0.052 GB
and the next 21 GPU attempts 2.051 GB.

### 2026-12-13 UTC · F38n and q · fixed-lag vacuum return

[All 192 returns and 24 repeated traces](evidence/release_grid.md)
clear the operating gates. One reserve miss on E 196 at
8 kHz. Neither 25 nor 26 mm/s earns another regression.
Retain Early 24 for assisted stick handling and test 24 and
18 N parked demands before the same release. The lower hand
and the actual 25 ms command lag stay. Early on the other
tools, GPU cloth and cotton starting loads continue. No
design qualification or permission for powered work.

24,783 indexed attempts including 20 preserved interruptions
from pressbroad. 309 CPU and 29 isolated tests passed.
Reviewed the paired figure and the older packfilm 5 at
2.90 s, trace and overlay 2.01 mm, switch failed early.
Actual and peak 10.159 GB, projected 12.314 GB. Normal
room 69.841 GB and soft room 89.841 GB. Drive free
305.196 GB. .local 9.416 GB, .venv 0.456 GB, evidence
0.209 GB, Git 0.056 GB. No cleanup. Next 64 rigid transfers
reserve 0.052 GB and the next 21 GPU runs 2.051 GB.

### 2026-12-13 UTC · F26d and F36i · where the grip survives

[Two guided hands](evidence/twohands.md) pass all four
powered center stack starts, 2/4 powered edge stacks, no
powered half fold or spread. Keep faster closure and center
capture as separate experiments. No full routine credit.
[Initial gradients](evidence/marker_load.md) localize the
largest free acceleration to released markers on 9/9 fits.
F26e selected 2 mm bounded point displacement for checks
against measured motion. Static fits and the vacuum hold
test are waiting for their dynamic comparisons. Early
transfer, GPU cloth and mechanical development continue.

24,831 indexed attempts. 313 CPU and 29 isolated tests
passed. Reviewed both plots and the older facefilm 0 at
7.00 s, trace and overlay 14.01 mm pickup drift. GPU peak
63 °C for twohands, 73 software and zero hardware thermal
samples. Actual and peak 10.176 GB, projected 14.384 GB.
Normal room 69.824 GB, soft room 89.824 GB, drive free
305.175 GB. .local 9.426 GB, .venv 0.456 GB, evidence
0.212 GB, Git 0.059 GB. No cleanup. Next 21 GPU attempts
reserve 2.051 GB, 32 rigid trials 0.051 GB.

### 2026-12-13 UTC · F39k–l and F36l · force and retention

[65/256 conditional impacts](evidence/shaft_energy.md)
clear both force limits. 55 reach the hard stop. The
largest two-clock energy check error is 0.091 µJ or less.
No full-load passive trip window with 18% downstream
loss. Measure force and transmission before committing
to the disconnect. [Middle pinch](evidence/midcloth.md)
passes 14/14 on M1 with no numerical agreement across
12 grid pairs. Preserve the near and loaded site
measurements. Next check actual follower clearances
and test both cloth contact sampling and center folds.
Vacuum, dish regression, CPU marker and GPU drop studies
continue. No change to physical permissions.

25,160 indexed attempts. 321 CPU and 29 isolated tests
passed. Reviewed both figures and rackfilm 4 at 3.20 s,
86.71 mm top rise and 6.26 N per finger. Actual and peak
10.265 GB, projected 14.473 GB. Normal room 69.735 GB and
soft room 89.735 GB. Drive free 305.086 GB. .local 9.506 GB,
.venv 0.456 GB, evidence 0.220 GB, Git 0.060 GB. No cleanup.
Reserve 0.250 GB for local CAD and 2.051 GB for eight GPU
cases.

### 2026-12-13 UTC · F39m · check loose parts before the drive

[18/180 track envelopes](evidence/follower.md) clear the
geometric checks. Four pairs survive ±15 µm, none survive
±25 µm. Keep the 1.50 × 4.80 × 5.18 mm trial block in the
[passive kit](hardware/cad/strip.md). No physical print or
load qualification. On the two selected tracks check ±45 µm
seat errors and measure the onset of force before a complete
hand. The wet plate still moves too far on one of the 64
Early rack routes. Shorter tips, vacuum unloading and GPU
cloth drops continue. No change to the assisted baselines.

25,340 indexed attempts. 326 CPU and 29 isolated tests passed.
Eight STEP and STL parts rebuilt, 36 sampled poses plus controls
checked, A4 drawing and tolerance figure reviewed. Rechecked
facefilm 1 at 8.50 s against trace and hash. Two crossings and
8.56 mm pickup drift. Actual and peak 10.272 GB, projected
12.429 GB. Normal room 69.728 GB, soft room 89.728 GB. Drive
free 305.075 GB. .local 9.508 GB, .venv 0.456 GB, evidence
0.223 GB and Git 0.061 GB. No cleanup. Allow 0.053 GB for
the seat screen and 2.051 GB for the next cloth batch.

### 2026-12-13 UTC · F38o and F39n · contact and force

[Early in six assisted motions](evidence/early.md) passes
191/192 operating gates, 187/192 with the tighter rack
target. Move beyond the 14 mm projection. Check the
supporting area outside the cloth contact and repeat at
both rates. [Static seat fit](evidence/seats.md) recovers
four test loads across all modeled signs at 0–45 µm residual.
No fit passes the ramp. The staged transmission remains
provisional. No actuator or human-contact qualification.
Vacuum preload, shorter heels and GPU cloth work continue.

25,568 indexed attempts with twelve interruptions in this
milestone. 331 CPU and 29 isolated tests passed. Reviewed
both figures and driftfilm 1 at 75.00 s against trace and
hash, 10.01 mm drift with two contacts. Actual and peak
10.277 GB, projected 12.434 GB. Normal room 69.723 GB,
soft room 89.723 GB. Drive free 305.067 GB. .local 9.509 GB,
.venv 0.456 GB, evidence 0.226 GB and Git 0.061 GB.
No cleanup. Next 48 rigid cases reserve 0.052 GB and
eight new GPU cloth cases reserve 2.051 GB.

### 2026-12-13 UTC · F36u and F38p · pressure and motion

[Static integration](evidence/flatrule.md) loses contact
at 448/12,288 offsets with order two. Order twelve has
zero losses and ≤2.95% worst vertical error. Repeat with
moving fabric at the same 0.833 mm material spacing on
two meshes. [Wet heel](evidence/heelspan.md) at 10 mm
passes all 16 transfers but fails agreement twice. The
12 mm projection slips on both a load and an unload.
Keep the full control, 64 and 80 mm noses under study.
No hardware commitment. Parked vacuum and GPU drops continue.

27,250 indexed attempts. Added 1,632 static envelopes,
32 transfers and 18 interrupted attempts. 339 CPU and 30
isolated tests passed. Reviewed both plots. Rackfilm 4
at 2.80 s matches the recorded trace, 82.14 mm upper
rise and 0 mm lower rise. Actual 10.296 GB, peak 10.300 GB,
projected 12.454 GB, normal room 69.704 GB, soft room
89.704 GB. Drive free 305.046 GB. .local 9.515 GB, .venv
0.456 GB, evidence 0.235 GB, Git 0.066 GB. No cleanup.
Reserve 2.051 GB for ten dense pressure runs and 0.052 GB
for the next rigid screening set.

## 2026-12-13 UTC · assisted release under lower final load

[F38r](evidence/parkload.md) reduces only the supported upper
request. The 24 N hold met all 192 ordinary and reserve
checks with 1.402 mm worst switch travel. One pair worsened
by 0.019 mm. Continue through the structured handle errors.
[F38t](video/switch.md) preserves the 8 kHz diagnostic sample
at −400 through +795 ms on both grips. Both uncut takes and
the two close views reproduce their source results. Verified
the 700-frame edit, both guard frames and the plot. The
simulated trigger still needs a measured displacement curve.

27,494 indexed attempts including 24 interruptions, 24 traces,
192 broader checks and four illustrative recordings added here.
342 CPU and 30 isolated tests passed. Actual and peak 10.322 GB,
projected 12.476 GB, normal room 69.678 GB, soft room 89.678 GB.
Drive free 305.018 GB. .local 9.529 GB, .venv 0.456 GB,
evidence 0.243 GB, Git 0.069 GB. No cleanup. Reserve 2.051 GB
for the next CUDA group and 0.063 GB for a stop regression.
Pin bench analysis, plate width and cloth runs continue.

## 2026-12-13 UTC · moving pin and coil transmission

[F39o](evidence/pinbench.md) leaves 15 regulation misses in
416 approaches. All sixteen matched original controls reproduce
the native measurements. One of 208 decision pairs changes
at 48 kHz. [F39p](evidence/pinbins.md) adds 960 rate, stop,
encoder and pin cases, with 32 exact controls. All selected
coils pass at nominal pin geometry. Introducing geometric
errors brings back 25 failures. Keep the two inverse laws
as controls and test passive clearance matching at both
rates and read slots. The ideal pressure and torque models
do not include a measured physical shoe.

28,870 indexed attempts. 345 CPU and 30 isolated tests passed.
Reviewed both plots. Also corrected the independent triangle
check to use the actual stepped pad width. All five geometry
tests passed including a new 64/80 mm witness. No change to
the solver or 44 mm results. Plate, switch and cloth tests
continue. Actual and peak 10.344 GB, projected 12.590 GB,
normal room 69.656 GB, soft room 89.656 GB. Drive free
304.992 GB. .local 9.532 GB, .venv 0.456 GB, evidence 0.258 GB,
Git 0.073 GB. No cleanup. Reserve 0.093 GB for 1,410 moving
stops and 2.051 GB for the next eight CUDA motions.

## 2026-12-13 UTC · rounded end caps on an uninterrupted surface

[F35c](evidence/filletload.md) has four passes in 21 CUDA
spread attempts. No detected face intrusion on 72 completed
tip traces. Three finite velocity stops and three unsettled
starts remain failed. Peak utilization 100%, weighted mean
96.8%, 70 °C and 396 MiB process peak. Reviewed the drift
plot against the matched controls and reconstructed the
three rejected velocities. Retain the 12 mm drift limit.
No roller qualified on both refinements. The free settling
comparison continues. The ported pin law now has a separate
native versus Warp check underway before cloth transfer.

28,891 indexed attempts. 346 CPU and 32 isolated tests passed.
Actual 10.445 GB, peak 10.449 GB, projected 14.694 GB, normal
room 69.555 GB, soft room 89.555 GB. Drive free 304.888 GB.
.local 9.617 GB, .venv 0.456 GB, evidence 0.268 GB, Git
0.077 GB. No cleanup. Reserve 2.058 GB for the 256 friction
comparisons and 0.051 GB for the resumed 16 switch starts.

## 2026-12-13 UTC · passive gap compensation

[F39q](evidence/pinmatch.md) has 576/576 passes when the
early pin has the larger gap and the late pin the smaller
gap. Reversing the assignment caused 45 misses. Reuse
384 results without re-counting. All 66 exact observation
controls matched. The two end gaps assume exact fitting.
Next check ±5 µm achieved errors independently on both
tracks and keep the friction alternatives separate.

30,301 indexed attempts. Added 1,410 stop records. Reviewed
the paired plot. 346 CPU and 34 isolated tests passed.
All four pin law tests passed after adding the independent
grid. Actual 10.462 GB, peak 10.464 GB, projected 14.784 GB,
normal room 69.538 GB, soft room 89.538 GB. Drive free
304.868 GB. .local 9.627 GB, .venv 0.456 GB, evidence
0.274 GB, Git 0.078 GB. No cleanup. Reserve 0.112 GB for
the 2,048 signed trials. The next 13 CUDA runs reserve
2.051 GB. Two interrupted CPU and GPU studies have resumed
at the first incomplete cases.

## F38s and F39t · 2026-12-13

Advance the 14 × 64 mm R8 end on the 104 mm heel to
[shared-hand trials](evidence/nosearea.md). Its worst wet
plate drift is 0.668 mm across eight paired M routes with
a 28 mm offset. The end now carries at least 60% at peak.
The 14 × 80 mm end also passes. The 8.5 × 44 mm one misses
one paired agreement gate. Neither wider option has cleared
the other tasks. Only 0.146 N modeled spring room on the
64 mm return. Retest with the estimated mass distribution.

[Independent signed track errors](evidence/pinwindow.md)
pass all 2,048 centered stop checks with 0.080 N minimum
mean force margin. Test the extremes across a full pitch,
then the dependence on breakaway friction. The seat fit
requires a measured clearance within 5 µm. Unverified in
hardware. Keep passive printed fit checks first.

32,436 indexed attempts including 39 interrupted plate runs,
48 new plate scores and 2,048 stops. Reviewed both plots.
351 CPU and 34 isolated tests passed. Actual and peak
10.497 GB, projected 12.763 GB, normal room 69.503 GB,
soft room 89.503 GB. Drive free 304.835 GB. .local 9.632 GB,
.venv 0.456 GB, evidence 0.297 GB and Git 0.084 GB. No
cleanup. Each of the next two rigid batches reserves under
0.053 GB. The next CUDA batch reserves 2.051 GB. Interrupted
settling and sink runs resume from remaining cases.

## F38u, w, x and F39u · 2026-12-13 UTC

[Assisted stick returns](evidence/switches.md) meet the
1.60 mm and 36 mm/s checks on all 144 complete attempts.
The mark changes the estimated pose in every A pair. Nine
A starts miss 1.50 mm, all with a −0.4 mm diameter error.
A 202 at 4 kHz leaves 0.0333 mm to the 1.60 mm limit.
Retest that physical switch with the 64 mm end. Forty
pairs under M and E repeat exactly because these modes
bypass registration. Real tool geometry remains open.

[Shifting a fitted stop](evidence/pinphase.md) under
the rated 20 N request reverses one decision. At +25 µm
slot B exceeds 22 N by 0.106 N. Reject the full ±5% pair
rule. Try opposite rate groups without changing control.
The final 40 positions give the same 23 counts in the
three matched cases. Earlier motion can still differ.

33,025 indexed attempts, including 432 stop checks, 144
returns and 13 interrupted returns. Reviewed both plots.
354 CPU and 34 isolated tests passed. Actual and peak
10.521 GB, projected 12.979 GB, normal room 69.479 GB,
soft room 89.479 GB. Drive free 304.805 GB. .local 9.634 GB,
.venv 0.456 GB, evidence 0.310 GB, Git 0.092 GB. No
cleanup. F39v reserves 0.076 GB, F39w 0.180 GB and
the next GPU batch 2.051 GB.

## F35e, F39v and F39w · 2026-12-13 UTC

[Another second of settling](evidence/spreadwait.md)
brings guided spread from 0/8 to 3/8. Locked cylinders
on one free drop pass both resolutions. Drift changes
4.309 mm and pressure 45.49 kPa. The second drop fails
both on slip. The 104 mm R8 end penetrates on both.
No contact convergence. F35h adds a witness over the
extra second and tests the powered pair. CUDA averaged
97.1% sampled device use, peaking at 70 °C with 22
software and zero hardware thermal samples. Guard wait
1.3 s. Keep current guards. No driver change.

[Opposite rates](evidence/pinpair.md) pass all 864 shifted
stops, including 108 repeats of earlier combinations.
Retain both pairings for intermediate rates and larger
seat errors. [The two 64 mm ends](evidence/end64.md)
clear four static CAD poses each. The 1 mm wrap option
uses 47.89 g core, 13.11 g cover and 4 g for attachment
per end. Use its actual moments and larger housing in
the load screen. Extra 75 g on the carrier and 10 g per
slide remain assumptions. The updated hand allocation
uses 340 g of the original 2 kg spool budget. Economy
estimate $2,693.06 with pooled shipping, $193.06 over.

[Unpowered fit kit](hardware/cad/end64.md) at
`.local/fit/end64/end64-fit.zip` verified. The smaller
[strip](hardware/cad/strip.md) remains the first passive
check. Do not power or load these fit pieces. The
geometric assembly still uses the earlier cassette.
F38v has finished 48 tools, 16 sink and 16 registered
dishwasher trials. Wait for all vacuum returns and
compare paired drift, speed and loads before promoting.

33,899 indexed attempts including two additional interrupted
CUDA attempts. Both CAD builds matched exactly. Reviewed
the new plots and fit sheet. 358 CPU and 34 isolated tests
passed. Actual and peak 10.684 GB, projected 12.890 GB,
normal room 69.316 GB, soft room 89.316 GB. Drive free
304.641 GB. .local 9.785 GB, .venv 0.456 GB, evidence
0.316 GB and Git 0.097 GB. No cleanup. The resumed plate
comparison reserves 0.053 GB. The 162 CUDA shaft cases
reserve 2.055 GB.

## F26e, F39r, F39s and F39y · 2026-12-13 UTC

[Allowing 2 mm at the starting points](evidence/footprint.md)
recovers all 13 five-second GPU motions. Mean paired
RMSE worsens by 0.003891 mm. Keep diagnostic use only.
Rollout rate at 33 × 49 is 15,803 steps/s GPU versus
181 on CPU. CUDA averages 98% sampled utilization, peaks
at 72 °C with 35 software and zero hardware thermal
samples. F26f tests the residual before any calibration.

[The paired pin drive](evidence/pinport.md) gives the
same 121/162 on CPU and GPU. CPU executes the scalar Warp
loop 44 times faster. On GPU the sampled peak process use
is 160 MiB and peak temperature 58 °C. All 40 reduced
1.07 N cases miss. In the matched subset making only the
slide compliant in the friction equation recovers all 20.
Carry both slide endpoints to the 64 mm cloth trials.
The [passive test](hardware/slide.md) predicts 0 versus
1.54 mm at 5°. No measured slide motion. Keep the
[fit strip](hardware/cad/strip.md) as the first print.

F39x has 46/756 misses at free clearance. Finish the
fitted sweep and compare the 192 interior cases. F38v
and F38y now have complete vacuum series. F38z resumes
after 32 completed transfers. The 64 mm hand is still
an engineering candidate at an estimated $2,693.06.
No product selection or powered test.

34,605 indexed attempts including one interrupted GPU
motion. Reviewed three figures. 369 CPU tests passed,
34 isolated tests passed after an interrupted first
invocation. Actual and peak 10.948 GB, projected
13.123 GB, normal room 69.052 GB, soft room 89.052 GB.
Drive free 304.371 GB. .local 10.025 GB, .venv 0.456 GB,
evidence 0.335 GB and Git 0.101 GB. No cleanup. The next
dense pressure batch reserves 2.051 GB. The active
plate batch reserves 0.053 GB.

## F38v, F38y and F39x · 2026-12-13 UTC

[The 64 mm tip](evidence/common.md) clears 192/192 on
seven assisted motions. The full control also clears
192, the 44 mm end 187. All use synthetic prepared scenes. M, E and limited A have minimum
plate distances 8.934, 5.746 and 4.224 mm. The weakest
spring margin is 0.0645 N. All 39 registered switch
checks and timing repeats clear 1.50 mm. Repeat with
actual moments and a larger housing. F38z is running.
F40a adds E and A to the guard study.

[Spring selection](evidence/pingap.md) leaves 46/756
misses with a free 0–45 µm gap, 1/756 with the looser
fitted seat. The balanced fitted subset passes 432/432
including 108 shared cases. All 192 interior tests pass.
Keep the 20 N misses. Test a stronger primary and softer
secondary over finite rate intervals. No measured guide,
spring selection yield or delivered-cost improvement.
Keep the $0.39 unpowered strip first.

36,534 indexed attempts including six interrupted rack
and four interrupted sink attempts. Reviewed both plots.
373 CPU and 34 isolated tests passed. Also checked both
new geometry tests on the isolated stack. Actual and
peak 10.962 GB, projected 13.190 GB, normal room 69.038 GB,
soft room 89.038 GB. Drive free 304.356 GB. .local 10.028 GB,
.venv 0.456 GB, evidence 0.343 GB and Git 0.104 GB. No
cleanup. F40a reserves 0.054 GB, F39z 0.072 GB, next
GPU batch 2.051 GB. Continue the incomplete cloth,
plate and spring challenges from recorded attempts.

## F36q, F39z and F41a · 2026-12-13 UTC

[Early on CUDA](evidence/earlycloth.md) clears 48/48
stops and 16/16 guided lifts with release. All eight
single-factor pressure or mesh comparisons miss numeric
agreement. Matched loaded sites account for 25.2% or
49.5% of their union. Two F36v controls show measurement
changes across source revisions. Keep the within-Early
result independent. Recheck all 28 older lifts on the
new source after the current work. Keep releases on a
continuous surface separate from assisted folding.

[Independent rate intervals](evidence/ratewindow.md)
pass all 720 new motions plus 432 earlier controls. At
20 N the nearest free mean reaches 21.92766 N and the
peak exceeds 22 N. Keep both seats for the next check.
[The Early fit](evidence/early_fit.md) clears nine poses.
Two CAD builds and independent read-back checks agree.
The [cold fit](hardware/cad/early.md) includes a local
41-solid STEP reference and a drawing. Do not fit this
spring to the earlier drum. Keep the $0.39 unpowered
strip first. A 47.50 N nominal reaction at the revised
stop still exceeds 36 N. No change to the $2,693.06
pooled estimate or physical status.

377 CPU and 34 isolated checks passed. Reviewed the two
plots and the fit sheet. 37,328 indexed attempts including
ten new interruptions.
Actual 11.232 GB, peak 11.254 GB, projected 13.388 GB,
68.768 GB normal and 88.768 GB soft room. Drive free
304.082 GB. .local 10.280 GB, .venv 0.456 GB, evidence
0.353 GB and Git 0.112 GB. No cleanup. The F36y batch
reserves 2.051 GB and a single CUDA replay 2.120 GB.
Continue F38z and F40a with the expanded housing while
checking contact sensitivity and free cotton motion.

## F26f, F36v and F40b plan · 2026-12-13 UTC

[On the measured cotton prefix](evidence/residual.md)
the persistent component perpendicular to the hanger
alone contributes 51.53–51.97% of squared position
error across four mesh and clock combinations. The
shift test never changes the score. Check a curved
reference, the flat control and the opposite sign on
the same data. Preserve the held-out failures.

[Dense lifts](evidence/densepick.md) keep the same
62,713 pressure sites per layer at both node pitches.
Eight passes, zero of four numerically agreeing mesh
pairs. The original two comparison starts pass again
but differ across sources. Recheck on one frozen
revision before attributing the change to springs.
This comparison concerns pickups and release only.
It cannot qualify folding. Keep the 64 mm wrap as
a candidate pending cloth and contact evidence.

All 80 F38z transfers completed. F40a and F40b extend
the guard and weight study to tracking, registration
and other supported tasks. The first straight center
folds moved the far half and retained a high crease.
Continue with the alternative path and monitor both
original and orientation-specific failures.

37,348 indexed attempts including two additional
interruptions. Inspected both new figures. Actual
11.327 GB, peak 11.330 GB, projected 13.483 GB,
68.673 GB normal and 88.673 GB soft room. Drive free
303.982 GB. .local 10.365 GB, .venv 0.456 GB, evidence
0.357 GB and Git 0.115 GB. No cleanup. F26g CPU and
CUDA each reserve 2.051 GB. F40b tool batch 0.058 GB.

385 CPU and 36 isolated tests passed. Nine dedicated
checks passed on both stacks.

## Center release and housing checks · F36t and F38z

[Midline pickup](evidence/midfold.md) retains all 12 through
transport. Both placement scores finish at zero passes.
On the two wider powered straight releases the hem gap
grows 6.80–7.17 mm. Check one-sided opening, depth and
reach in F42a. [Assisted plate transfers](evidence/loadprofile.md)
all pass on M. The modeled housing costs ≥4.17 mm in the
paired comparison. Added mass leaves as little as 0.8345 mm
above the threshold. Continue F40a and F40b before accepting
the envelope. No physical operations.

37,456 indexed attempts with 16 more interruptions. Eight
targeted tests passed on each stack. Inspected both plots.
Actual and peak 11.420 GB, projected 15.684 GB, 68.580 GB
normal and 88.580 GB soft room. Drive free 303.890 GB.
.local 10.453 GB, .venv 0.456 GB, evidence 0.362 GB and
Git 0.116 GB. No cleanup. Reserve 2.051 GB for F42a.

## Free edges and recorded stacking · F36r and F36s

[No powered edge transfer](evidence/gatheredge.md)
cleared the tighter placement requirement. Six of 21
clear the original tests. At 18 mm/s both Early drives
carry the cloth to positive X offsets of 28–31 mm.
Shorten the transfer and cross bus with spring timing
on one source in F42b and F42c. Keep earlier mismatches.
[Three stacking recordings](evidence/stackmotor.md)
confirm two nominal passes, one speed miss and two
trace changes. Reviewed the local 64.4 s cut at
`.local/center-stack.mp4`. The start uses separate
flat sheets. The convergence test is pending.

F40a has an 8 kHz E unload with a 1.3395–1.3477 mm
guide gap. Preserve that miss. Check the volume of the
closest housing corner without changing any arm pose.
F41b.2 moves the board edge after four body overhangs.
Require repeat CAD, optical signal tests and a cost
revision before any change to the modeled controller.

37,480 indexed attempts. Ten dedicated tests passed on
each stack. Inspected the plot and complete recording
metadata. Actual and peak 11.547 GB, projected 13.943 GB.
68.453 GB normal and 88.453 GB soft room. Drive free
303.754 GB. .local 10.568 GB, .venv 0.456 GB, evidence
0.368 GB and Git 0.120 GB. No cleanup. Reuse the tool
batch's 0.058 GB reservation when resuming. Reserve
2.051 GB each for F42b and F42c.

## Opposed sensing and housing follow-up · F41b–c and F40c

The [revised reader assembly](hardware/cad/readers.md)
rebuilds byte-identically at 63 solids. The first
board has four 0.00349 mm overhangs. The revised bodies
leave ≥0.60 mm edge margin but the rear board is
just 0.10 mm inside the upper palm boundary.
[Idealized readout](evidence/opposed.md) leaves only
3.75 µm in one moving case. Test printed contrast,
mounting and motion separately. No closed-loop credit.
[Complete conditional estimate](hardware/readout.md)
is $2,736.10 for the pooled economy version, up $43.04
delivered from the obstructed encoder assumption.

The F40a sweep has exposed separate geometry and
spring misses under tracking errors. E index 150 with
added mass reaches 36.025 and 36.029 N against 36 N.
The new F40c diagnostic preserves those decisions
while bounding three possible front heights at 4,
8 and 16 kHz. Keep the load limit under every geometry.
No modification to the reference transfer.

37,480 indexed attempts. Nine observer and five readout
tests passed in each environment. Inspected both figures
and checked the assembly import. Actual 11.551 GB,
peak 11.560 GB, projected 13.764 GB. Normal and soft
room 68.449 and 88.449 GB. Drive free 303.752 GB.
.local 10.569 GB, .venv 0.456 GB, evidence 0.370 GB
and Git 0.121 GB. No cleanup. The 48 F40c transfers
reserve 0.052 GB. Allow 0.080 GB for F41d.

## 2026-12-13 UTC · F36w and F41d

[64 mm pickup](evidence/widecloth.md) at the table
passes 17/17 on the RTX 4070. Four of four pin-friction
comparisons agree. Zero of seven mesh pairs agree.
Keep both end widths, do not claim convergence and
continue the paired hand tests. Mean device use 95.0%,
peak 69 °C and process peak 360 MiB. [Reader targets](evidence/read_pattern.md)
retain the 1,200 dpi hypothesis. A 25 µm one-tab shift
fails and a lost channel can keep plausible amplitude.
No powered assembly. Test redundancy and common mounting
next. Two byte-identical local kit builds with a PDF
viewer raster discrepancy retained.

37,497 indexed attempts. 403 native and 36 isolated
CPU tests passed. Actual and peak 11.633 GB, projected
13.846 GB. Normal and soft room 68.367 and 88.367 GB.
Free 303.666 GB. Local assets 10.646 GB, .venv 0.456 GB,
evidence 0.375 GB and Git 0.122 GB. No cleanup.
Reserve 0.113 GB for 117 switch and 288 floor-tool
tests, 2.170 GB for three GPU captures. Finish F40
before reducing plate grip load or trimming the cover.

## 2026-12-13 UTC · F40a and the F40d handle comparison

[Plate and door audit](evidence/plateguard.md) rebuilt
the 16 E and A assisted starts over four builds at two
rates. 113/128 pass including 16 reused controls.
13/128 lose the plate margin, all with positive distance.
4/128 exceed 36 N. Two overlap. All 128 spring peaks
belong to the closing handle before panel movement.
At 240 mm unloading, M1 with the mass allowance reaches
36.029 N. Test the final handle cap independently of
plate force on both ideal and pin cartridges at three
rates. The 0.381 mm worst distance leaves a deficit
larger than the full 1 mm F40c trim. Keep that test
and measure internal clearance to a deeper front relief.

37,630 indexed attempts including 21 F40a interruptions.
32 focused tests passed. Actual and peak 11.640 GB,
projected 13.911 GB, normal and soft room 68.360 and
88.360 GB. Free 303.614 GB. .local 10.648 GB, .venv
0.456 GB, evidence 0.379 GB and Git 0.122 GB. No cleanup.
Reserve 0.052 GB for the 36 handlecap cycles and keep
the F40b and F40c jobs and GPU captures in progress.

## 2026-12-13 UTC · F43a–c cut panels and 200 Hz timing

[Open boundaries and load probes](evidence/stitch.md)
give four exposed ports for the tee and three for pants
at 5 and 10 mm pitch. Eight isolated CPU cases with
768 prescribed responses pass. An independent group
of 60 live CPU steps confirms force transfer and center
of mass motion. The first 16 commands fail descent
before dynamics. At 2.0 s return all pass the reference
screen. Retain both. GPU seam and handling tests
pending after the running F35h and F36x batches.
No physical garment credit. F40c is comparing three
clocks. F40e and F40f cover and load work continues.

37,654 indexed attempts. Nine pattern and gripper tests
plus the isolated Warp CPU step test passed. Inspected
the [pattern plot](evidence/figures/stitch.svg).
Actual and peak 11.781 GB, projected 14.372 GB.
Normal and soft room 68.219 and 88.219 GB, free
303.470 GB. .local 10.775 GB, .venv 0.456 GB,
evidence 0.387 GB and Git 0.128 GB. No cleanup.
Reserve 0.320 GB per CAD build and 2.051 GB per
non-capture accelerated batch, run sequentially.

## 2026-12-13 UTC · F35h free-drop transfer

[Powered comparison](evidence/drumload.md) and
[67.4 s guided control cut](evidence/waitfilm.json).
One of two starts clears both meshes and slide loss
models. Seven of eight powered runs pass. Retain the
12.100 mm miss. All three recorded state digests and
full measurement maps match. F35i registers a separate
material-motion probe and the general 64 mm tip on
these starts. F40e repeats the cold CAD fit. F40f
refines load estimates. F40g and F40h now have
frozen inputs for rack rolling and active covers.
The 72 return cycles include partition and mass
controls. Preserve F40b–d and the garment queue.

37,666 indexed attempts. Thirteen drop tests plus
29 different shield, plate, fit and solver checks
passed. Actual and peak 11.858 GB, projected 14.409 GB,
normal and soft room 68.142 and 88.142 GB, free
303.388 GB. .local 10.843 GB, .venv 0.456 GB,
evidence 0.393 GB and Git 0.130 GB. No cleanup.
The first resized cut stays local as a rejected output.
Thermal guard recorded 1.4 s wait on drumload.
Resume interrupted workers from their pinned sources.
Reserve 2.051 GB for each sequential GPU comparison,
0.280 GB per structural solve and 0.053 GB for shieldrack.

## 2026-12-13 UTC · F36x and F43a two-hand gates

[Two-hand comparison](evidence/widepair.md) at 10 mm
pitch. Four of 14 complete, all stacking separate flat
sheets. Four center lifts retain the cloth but miss
placement. The wide end loses both flat edge folds
before transport. [Seam forces](evidence/stitchcuda.md)
pass on CPU and CUDA. Worst difference 0.000068 N/m.
Running corrected F43c panel handling. F36z repeats
every motion on a finer mesh. F44a separates width,
support, friction and downward loading. Both are
registered. F40j thin-section and web alternatives
continue against the original two direct solves.
F40b–d and rack rolling still need completion.

37,689 indexed attempts including one F36x interruption.
The 11 width and reference tests and three matched
record checks passed. Actual and peak 12.095 GB, projected
14.926 GB. Normal and soft room 67.905 and 87.905 GB.
Free 303.147 GB. .local 11.074 GB, .venv 0.456 GB,
evidence 0.398 GB, Git 0.131 GB. No cleanup. Reserve
2.051 GB per sequential GPU batch, 0.280 GB per
independent elasticity solve and 0.053 GB for shieldrack.

## 2026-12-13 UTC · F40e–m bracket, support and release

[Fit and bench sheet](hardware/fea/README.md) ·
[Elasticity](evidence/elastic.md) · [Dynamic response](evidence/decay.md).
Adopt the 0.35 mm inner reinforcement for the next
comparison only. Nominal moving masses including 65 g
shoes are 110.10 and 112.68 g. All nine passive poses
clear. In the screw restraint model 36 N moves the drive
0.090 mm but the center contact 0.810 mm. Stress and
joint closure are unresolved. At 50 ms the generalized
motion criterion misses 24 of 96 and the entire shoe
misses 32. All settle within 200 ms, with no change to
the original record. The 2.32 MB inspection archive
repeats byte for byte. Replayed both recorded 32 kHz
local-support releases with exact agreement.

Next apply these extremes to the same eight M plate
grips with both integration rates, before changing a controller.
Keep the rigid reinforcement as the paired baseline.
F40b–d and F40g–h compare the guide enclosure on the
other tasks. F43c is complete and awaits the paired
report. F35i is running on the RTX 4070. Preserve the
fine mesh and grip geometry comparisons. Estimated total
with the readout starts at $2,736.10 with material and
delivery assumptions. No physical qualification.

37,881 indexed attempts. All 444 CPU and 37 isolated
environment checks passed. Actual and peak 12.259 GB,
projected 14.578 GB, normal and soft room 67.741 and
87.741 GB. Free 302.977 GB. .local 11.227 GB, .venv
0.456 GB, evidence 0.407 GB, Git 0.132 GB and scenes
0.022 GB. No cleanup. Reserve 0.053 GB per 80-case
native study and 2.051 GB per sequential GPU batch.

## 2026-12-13 UTC · F43c, F43d and F40n setup

[Cut panels on bare table](evidence/cutlift.md).
Six local lifts of 16, four within 12 mm tracking,
one complete local return on sewn pants. No full
extraction or qualified fold. No 1 mm inset works.
At 48 mm the loose upper layer separates in four
cases. All miss speed or material motion. F43d has
20 numerical and seam comparisons plus six capture
cases staged. Test physical slide resistance and
continued folding next. Keep original F35i and F44a
contact probes in sequence. RTX 4070 sampled 88.6%
mean, 66 °C peak, 232 MiB peak process usage and
1.7 s of pacing across 16 runs. 39 software thermal
samples, no hardware ones.

F40n active with 80 matched reinforced plate cases.
Twelve new unactuated coordinates carry the original
tip mass. Compiled inertia, passive response,
mirroring, enclosing volume and both forced contacts
pass. Fifteen rigid and 11 garment checks passed.
F40g rack queries finished. Next match their stages
and clocks, keeping the 0.50 mm rolling hypothesis
separate. F40b–d and F40h work continues.

37,897 indexed attempts. Actual and peak 12.267 GB,
projected 14.583 GB. Normal and soft room 67.733 and
87.733 GB. Free 303.132 GB. .local 11.229 GB, .venv
0.456 GB, evidence 0.412 GB and Git 0.133 GB. No
cleanup. Reserve 2.051 GB per GPU sweep, 2.291 GB
for cutfilm and 0.053 GB per native study.

## 2026-12-13 UTC · F40c and F40g, F45 seat protocol

[Cover](evidence/covercheck.md) and [plate](evidence/outbound.md)
complete. 32/32 unmodified controls reproduce the original
results. A 1 mm trim clears 43/48 passages at sampled poses,
while 29/48 pass all original gates. No detected hand housing
contact. Plate X varies 24.47 mm across clocks. Only the largest
unmeasured rolling length keeps all three within 1 mm. Retain
the split cover comparison. Prescribe rack motion separately
before adjusting the wrist. Eight focused report and observer
tests and five flexible assembly tests pass.

A 0.20 mm unseated slot limits the interpretation of the
F40l–n support study. Added F45a,b to compare the original
span and a longer bearing with both seated. All F40n starts
get a third clock after the first disagreement. Continue
the cloth lifts and ordinary-surface transfers alongside.

37,985 indexed attempts including 16 additional interruptions.
Actual and peak 12.302 GB, projected 15.046 GB, normal and soft
room 67.698 and 87.698 GB. Free 302.929 GB. .local 11.258 GB,
.venv 0.456 GB, evidence 0.416 GB, Git 0.134 GB. No cleanup.
Reserve 2.051 GB per GPU sweep, 0.053 GB per native study,
0.480 GB for seated solids and 0.120 GB for their local kit.

## 2026-12-13 UTC · F45a,b contact and passive fit

[Seated end](evidence/seated.md) and [fit guide](hardware/seat.md)
complete. Both assemblies pass nine poses. The older unfastened
gap is real in CAD. The 38 mm support adds 4.07 g per slide
and shortens the 36 N worst lower bound on total tension from
450 to 50.83 N. It leaves the 64 mm nose and the heel unchanged.
Allow another $0.80–4 per robot for the extra fasteners as a
sensitivity, excluding sealing and machining. F45c repeats the
comparison with elastic anchors and opening patches. Six focused
balance and interface tests pass. The first loaded mesh still
exceeds the planned 0.10 mm displacement threshold, so no build
selection follows. Keep the paired cloth and plate studies active.

37,985 indexed robot attempts plus the static calculations.
Actual and peak 12.326 GB, projected 14.823 GB. Normal and
soft room 67.674 and 87.674 GB. Free 302.905 GB. .local 11.276 GB,
.venv 0.456 GB, evidence 0.418 GB and Git 0.139 GB. No cleanup.
Reserve 0.240 GB per condensed support, 2.051 GB per GPU
study and 0.053 GB per native simulation sweep.

## 2026-12-13 UTC · F40b non-plate mass controls

[Four build profiles](evidence/houseguard.md) retain the
ordinary vacuum, Swiffer, counter and supported wash results.
All 456 matched 4 and 8 kHz slip differences within 0.0653 mm.
Four extra switch target misses in the 36 mm family with a
negative offset. F40p adds a matched 56-run control with
both marks. Full 96-model sink compilation checked separately
under 4.1.0. Three additional pairing tests pass. Keep
the original plate limitations and assisted labels.

F45c joint test in progress. The F35i observer confirms all
eight unchanged drop repeats including the 12.10 mm failure.
The first stepped repetitions fail contact checks. Review
penetration and original material retention across both
meshes before changing the hardware.

38,796 indexed attempts including 86 additional interruptions.
Actual and peak 12.335 GB, projected 14.832 GB, normal and soft
room 67.665 and 87.665 GB. Free 302.907 GB. .local 11.282 GB,
.venv 0.456 GB, evidence 0.420 GB, Git 0.139 GB. No cleanup.
Reserve 0.053 GB per native study, 0.240 GB per support solve
and 2.051 GB per GPU sweep.

## 2026-12-13 UTC · strategic update, whole-robot priority

Read the general-purpose amendment to the brief. Next major
milestone is the integrated G1 [household benchmark](design/household.md)
and continuous demonstrations. Keep the live GPU cloth and CPU
plate, switch and jaw runs. Hold additional component batches,
including the registered F35j and F43e tests, unless a whole-machine
failure justifies them. The 16 local F45c response archives are
complete in .local/fit/joint. Preserve the 248-case equilibrium
study. Defer further pressure refinement. The outstanding issue
is whether such an alternative changes the machine's useful tasks.
Prioritize floor access, independent rigid object handling, ordinary
fabric contact, recovery and unseen layout transfer now.

## 2026-12-13 UTC · G1a–f, whole-machine development

Use [G1 results](evidence/home.md) and the [stage chart](evidence/figures/home.svg)
for the current decision. The same 155 mm hands open, release and
retreat normally on the successful tests. Eleven of 15 nominal rigid
actions pass M at 4 and 8 kHz and E at 4 kHz. The bowl, plate, spoon
and rectangular sponge fail. Plate drift changes 1.89 mm across
rates. The retail-envelope palm brush reaches 214 mm of loaded
work in E. Its stiffness, dimensions and dry grip require measurement.
Retain the prior $2,736.10 readout scenario as provisional. No
change to purchased parts and no physical trials.

A 53.54 s uninterrupted kitchen test opens a drawer with A,
retrieves its loose block with B and then reorients a cup with A.
The first two commands hit the side rail in all eight runs. The
63 mm grip leaves 6.6 mm assembled guide clearance. All four final
runs pass with identical state hashes across both action boundaries
within each run. Maximum terminal errors 2.62 mm on the block and
3.13 mm on the cup. `python -m robot.run replay traytip-0002-ebe9bd5d`
matches assets, outcome, events and all metrics. 475 CPU and 37
isolated tests pass. The homefilm-0004 spoon failure reproduces
the complete metrics before release of the full local gallery.

Next compare exact poses in new homes and on new objects,
measure transfer after standoff changes, screen floor reach,
add sensed recovery and test a cheap unpowered hand discriminator.
Keep contact simulations distinct from the reach study. Continue
frozen jobs from the earlier priority including unassisted CUDA
fabric controls. No new component sweep is scheduled.

Actual 12.508 GB, peak 12.512 GB and projected 15.716 GB.
Normal room 67.492 GB and soft room 87.492 GB. Disk free
302.61 GB. .local 11.432 GB, .venv 0.456 GB, evidence 0.429 GB,
Git 0.152 GB. No cleanup. Incomplete footage retained locally.
Reserve 0.59 GB for six long takes, 0.27 GB for 7,200 geometry
screens and 2.051 GB for a CUDA study.

The gallery of 15 E runs matches its source physics and metrics,
5,104 local frames in total. Verification caught a name collision
with the older 1,800-row kitchen CSV. Restored the original
from the verified remote reference with identical blob hash
0287792d471bf362a98b26a67bb74da6c769be7d and gave the 36
new stage rows a separate [file](evidence/homechain.csv).

## 2026-12-13 UTC · G1 footage, G2a and G2b

[Kitchen sequence originals](evidence/trayfilm.json) agree on
input, output, physics metrics and final state. Verified all
6,426 original frames and the [2,477-frame cut](evidence/home_cut.json).
The complete E success begins at 12.50 s in .local/household.mp4.
The uncut trial is .local/clips/trayfilm-0002.mp4.
G1 is nominal development evidence.

[G2a](evidence/homescope.md) evaluated 7,200 fresh endpoint
requests including three textile families. Parking choice
adds 762 opportunities. The current arms cannot touch the
flat sock. A [provisional outboard design](hardware/access.md)
adds $29.91 and 309 net opportunities, without clearance,
force or safety qualification. The original design remains
the control. G2b found mast contact on all four horizontal
deployments from identical stow. 7/15 passed in M and E.
Fifteen targeted geometry and motion tests pass. Next check
G2c complete deployments on both machines, novel households,
tire clearances and cloth contact. Earlier jobs remain active.

Actual and peak 12.639 GB. Projected 15.002 GB. Normal and soft
room 67.361 and 87.361 GB. Free 302.473 GB. .local 11.542 GB,
.venv 0.456 GB, evidence 0.447 GB, Git 0.154 GB. No cleanup.
Reserve 0.055 GB per 120 control attempts and 2.051 GB for a
GPU study. Films, raw results and CAD exports remain local.

## 2026-12-13 UTC · G2c–f deployment, complete

Start with [G2 deployment](evidence/deployment.md). The corrected
swing restores 11/15 in each mode on both frames. The varied rigid
pilot gives 24/60 original and 23/60 outboard in M. In the floor
test, keep the wider posts with the 1,440 mm counterweight sum
and arm and base choice as the provisional candidate at $2,766.01.
It passes unloaded access 7/7 M and 5/7 E. The two E misses, tire
width, guide retention and costs are open. The original $2,736.10
variant cannot descend to the sock. No cloth or physical success
is implied. G2d clearance flags have a documented query defect.
G2e compares corrected controls with identical end-state hashes.
Replay `floorwheel-0007-fc8d380d` matched. Native 489 and isolated
37 checks passed. No purchases, actuation or system changes.

Next, retain staged runs, test geometry-aware routes and two-way
contact before optimizing the hand. `micropick` is running on the
4070. Keep the physical check and held-out work separate.
Storage actual and peak 12.733 GB, projected 15.041, normal and
soft room 67.267 and 87.267 GB, free 302.376 GB. Biggest categories
.local 11.628, .venv 0.456, evidence 0.452 and Git 0.158 GB. No
cleanup. A 120-case rigid batch reserves 0.054 GB, six accelerated
cloth attempts 2.051 GB. Raw video and CAD stay local.

## 2026-12-13 UTC · G4 and G5a–b

[Routes and fingertips](evidence/routes.md) gain 8 then 2 in the
same 60 requests, reaching 34/60 in M. Nominal M and E both retain
11/15. Replay `roomroute-0094-a8beaaba`. Six uncut replays match,
including two shelf failures. The [unpowered kit](hardware/surface.md)
is generated locally and untested. $22.02 is a planning estimate.
No purchase or physical motion. Native 504 and isolated 37 tests
passed for this milestone. Next compare rim approach, load during
release, spoon slip and confined-space entry before fresh homes.
The two cloth scales and earlier mechanical runs continue.

Actual and peak 12.763 GB, projected 15.222. Normal and soft
room 67.237 and 87.237 GB. Free 302.338 GB. .local 11.649,
evidence 0.457, .venv 0.456 and Git 0.162 GB. No cleanup.
Reserve 0.054 GB per 120 control attempts and 2.051 GB per
accelerated study. CAD exports, clips and raw traces stay local.

## 2026-12-13 UTC · G5c–f

[Contact and setdown](evidence/entry.md) uses the same two R2 arms
and outboard frame at the provisional $2,766.01 cost. Both modes
pass the nominal spoon handle and bowl including the added screen
in the audited controls. Nominal plate E exceeds the screen during
closure. Only 2/8 R2 varied wrist dish requests meet both tests.
Replay `rimreach-0011-31caa279`. All 4,080 frames of nine recordings
checked against the source runs. One bowl view has partial arm occlusion.
Native 507 and isolated 37 checks passed. Next finish the G6 confined
approaches and compare guide clearance to the assembled geometry.
The 1 mm edge pilot finished, with the matched 2 mm clock pending.
No physical tests, purchases, component selection or system updates.

Storage actual and peak 12.782 GB, projected 15.191. Normal and soft
room 67.218 and 87.218 GB, free 302.315. .local 11.665, evidence
0.458, .venv 0.456 and Git 0.163 GB. No cleanup. Allow 0.054 GB for
120 rigid attempts, 2.051 GB for a GPU run and keep exports local.

## 2026-12-13 UTC · G6 integrated demonstration and G3a cloth check

[One complete robot](evidence/twin.md), outboard lifts, low returns,
remote wrists and two R2 ends. The provisional cost is $2,766.01
including $29.91 for the wider posts. It passes 14/15 nominal
requests and 49/60 on the reused development starts in each of M
and E. Gains of 15 over the previous 34 leave two infeasible high
shelves, three modeled overlaps, four missed rigid wipes, a handoff
regression and one brush return miss. No autonomous credit. Four
continuous kitchen repeats passed with matching state boundaries.
Replay `twintray-0002-471482f0`, `twinrooms-0015-b6b149db` for
clutter and `wipeload-0001-6a505cc8` for [pad compliance](evidence/wipe.md).
All 21 originals match their motion records. Decoded 10,568 frames.
Verified the 174.35 s local edit `.local/twin.mp4` and earlier G1
cut against the source digests. Host interruptions are retained.

The [same wipe](evidence/wipe.md) goes from 0/10 to 10/10 with
an assumed compliant sponge at the same press. Keep the rigid failure
and [measure the pad](hardware/dry-pad.md) before redesigning a wrist.
The [local 1 mm textile study](evidence/micro.md) preserves edge lift
but changes peak load by 11.2% versus 2 mm at the same clock. All six
guided CUDA trials ran. Complete-body coupling and coarse CPU flex
continue, as do earlier drive and rack comparisons. No physical
validation, purchases, global installation or powered hardware use.
Native 515 and isolated 41 checks passed. The faster native command
`python -m scripts.check_cpu --workers 5` uses normal test discovery.

Next freeze 25 starts per rigid action and cell on previously unused
seeds. Score both modes, with sensing, safety refusal and recovery
evaluated separately. Avoid tuning to the held-out outcomes.
Actual and peak 13.068 GB, projected 15.271. Normal and soft room
66.932 and 86.932 GB. Free 302.288 GB. .local 11.940, evidence
0.465, .venv 0.456 and Git 0.167 GB. No cleanup. Allow 0.068 GB
per 600-start rigid block and 2.051 GB for each accelerated study.

## 2026-12-13 UTC · G8a–c observation to complete motion

Keep the 232 g [right-post camera](hardware/view.md) on the G6
outboard machine provisionally. Both it and center have 75/75 usable
[stowed views](evidence/onboard.md), left 69. Allow $2,777.56 with
the existing camera, or $2,919.06 if an unverified separate relay
proves necessary. Both are estimates. Camera model, connectivity,
real calibration and mobile operation remain unqualified.

[One range frame](evidence/sight.md) gives 73/75 target estimates
within tolerance and 54/75 complete actions. Known-scene mechanical
and delayed modes each give 63. Replay `sightmove-0179-e4c73564`
for the plate striking a wall, `sightmove-0172-e66f4d28` for undetected
mug slip. The aperture check would have caught three false indications
of a secure grip but too late to prevent the wall strikes. No retry.
The 150.95 s [paired sequence](evidence/sight_cut.json) runs five
comparisons at 1× from ten verified originals (4,744 frames). Local
`.local/sight.mp4` verified at 1920 × 1080 after correcting encoder
padding. The first proof is preserved outside the public manifest.

Next compare side geometry from the same image before changing
actuation. G7 on fresh known-scene draws remains locked. The native
and reciprocal textile trials, drive and rack work continue separately.
No physical trials, purchases or global changes. Native 531 checks
and isolated 43 checks passed. Storage actual and peak 13.319 GB,
projected 15.841. Normal and soft room 66.681 and 86.681 GB. Free
302.020 GB. .local 12.178, evidence 0.473, .venv 0.456 and Git 0.171 GB.
No cleanup. Allow 0.068 GB per 600 rigid, 0.17 GB per six native flex,
2.051 GB per accelerated run and 0.34 GB per edit.

## 2026-12-13 UTC · G8d · Infer sides before moving

Use the right camera with [near side estimates](evidence/sides.md)
in development. Same hardware, tasks, observations and cost. The
change takes depth-guided execution from 54 to 60 of 75, including
46/60 varied. All 5 wrist impacts became completed motions, plus
one bowl and one rack recovery. One mug regressed when unseen height
forced a veto. There were two missed walls on spoon starts. Eleven
total refusals are incomplete. Replay `sidescan-0049-d496cd94` for the
other arm on the cupboard and `sidescan-0021-6b72eaa2` for the veto.
[Seven originals](evidence/sidefilm.json) and 3,326 frames checked.

Correction to G8c–d. The 20 ms delay affected commands. The flags
read local strips and opening directly, as did the vertical control
with wrist sensors. G8e adds an independent 20 ms readout channel.
G9 tests a force-driven object shift and one full withdrawal and
retry. Keep the G7 transfer test unchanged. Continue the coupled
textile, native flex and earlier mechanical trials. The 2 mm region
changes the R2 towel's drift decision. Avoid a geometry change before
checking that discrepancy. No purchases or physical trials.

Native 539, isolated 44 passed. Measured and peak 13.520 GB,
projected 16.097. Normal room 66.480 GB, soft room 86.480 GB.
Free 301.814 GB. .local 12.374, evidence 0.476, .venv 0.456 and
Git 0.173 GB. No cleanup. Allow 0.068 GB for 600 rigid attempts,
2.051 GB per accelerated trial and 0.63 GB for seven EGL originals.

## 2026-12-13 UTC · G9 · Reobserve before reaching

The best development candidate now uses the existing right camera at
stow and once more after parking. See [moving objects](evidence/recovery.md)
and [observing after travel](evidence/park_watch.md). Across nine
matched starts M and E both completed nine. With depth A completed
3/9 from the first frame, 6/9 with a second at 1.75 s and 7/9 after
six conditional retries. Both cup retries exceeded the support and
slide speed limits. A second frame at the parked base led to 9/9
in simulation, but two spoon plans overran the modeled one second
allowance. The perturbations all precede motion. The starts repeat,
no blind trial or safety claim. Recheck timing and later disturbances
before adopting the procedure. No new camera or powered test.

Twelve continuous G9 originals, 7,274 frames. Two more at the parked
stop, 969 frames. [Matched cut](evidence/retry_cut.json) runs 157.15 s.
Native 546 and isolated 49 checks passed. Usage and peak 13.663 GB,
projected 16.110. Normal room 66.337 GB, soft room 86.337 GB. Disk
free 301.654 GB. .local 12.511, evidence 0.479, .venv 0.456 and
Git 0.175 GB. No cleanup. Allow 0.068 GB per remaining rigid block,
2.051 GB per accelerated job and 0.71 GB for the G7 recording set.

Checkpoint in preparation at the owner's request. Prioritize G7, G8e,
G3c–d and existing runs. The G3e fold implementation has passed path
and scoring checks. The GPU cases are registered and intentionally
unstarted. Preserve them for later. Leave the project paused after
the handoff and final verification.

## 2026-12-13 UTC · G8e and remaining earlier development records

[Delayed readout](evidence/readback.md) retains 63/75 known E,
54/75 one-frame A and 60/75 with sides under the full scoring
gates. All 24 wrist-regulated motions ended differently at a
20 ms return delay. Peak excess on `readback-0025-498e4967`
rose to 8.872 N. Keep the physical response question open.
[Earlier studies](evidence/earlier.md) include all 368 completed
requests and 102 interruptions. The 4, 8 and 16 kHz assisted
plate comparison closes with only 8/40 meeting all agreement
and success criteria with the rigid control. All 96 compliant
records crossed an extrapolation flag. No new physical rating.

Recorded 26 previously registered configurations with no attempts
(446 inputs) in [the pause inventory](evidence/paused.json). This
protects their frozen histories and exact indices without scoring them.
Tests passed 551 native and 49 isolated. Rehearsed installation from
a tracked export of 694761a with the existing Git objects, a new venv,
GPU dependencies and CAD. Native checks, isolated CPU solver checks,
the published audit (47,803 records, 193 documents), exact watchdog,
failed cup and v4 CPU replays passed. The surface-kit ZIP regenerated
byte for byte. The fresh test used no other checkout or branch.

16.804 GB current, sampled peak 16.806, projected 19.143, 63.196 normal
and 83.196 soft room. Drive free 298.507 GB. Local files 15.647 GB,
evidence 0.483, native environment 0.456, Git 0.176. No cleanup.
Next reserve 0.068 GB for the last G7 block and up to 0.71 GB
for the predetermined selection. Continue outstanding cloth runs,
analysis and pause preparations only.

## 2026-12-13 UTC · G7 closed, 3,000 primary attempts

The [locked generalization test](evidence/unseen.md) used 1,500
matched scenes, reference M 872/1,500 and delayed E 869/1,500.
All cases have unique terminal results at b3352b2. The 36 interruptions
are retained. A progress display showed a raw second-block aggregate.
No policy, test or selection was adjusted. The [paper record](paper/experiments.md)
separates the exploratory contact check and report correction.

E completed 345/375 familiar, 336/375 changed item, 94/375 changed
room, 94/375 both. Of 562 changed-room misses, 73 lacked a command and
462 had a predicted clash. All 22 E collision events missed by the
threshold survived the 4 mm screen, including 19 handoffs. Two credited
cupboards had briefer disallowed touches. Prioritize moving the base,
lowering the approach or changing the arm package under the same
contacts and complete swept path. These tests used truth for geometry.
Reserve new held-out examples for future claims.

All nine [originals](evidence/unseenfilm.json) reproduced source
metrics and events. Decoded 3,863 frames and preserved two interrupted
takes. Five of the nine meet G7 gates. The bowl failed the added load
check before lifting. All 160 comparison rows matched independently.
Native 563 and isolated 49 checks passed.

17.506 GB current and sampled peak, projected 19.926, normal room
62.494, soft room 82.494, disk free 297.797. Local 16.332, evidence
0.487, venv 0.456 and Git 0.188 GB. No cleanup. Allow up to 3.5 GB
for isolated GPU verification and 1.8 GB for the final clean source
export. Finish the active textile comparisons and checkpoint only.

## 2026-12-13 UTC · G3b–d, complete moving-arm textile comparisons

[Twenty primary contact attempts](evidence/coupled.md),
[eight paired changes](evidence/coupled_pairs.csv), six matched
[continuous recordings](evidence/contactfilm.json), 2,506 frames.
Four earlier native single-item records with the original contact
dimensions and all 31 interruptions are preserved separately.

Both corrected native pile cases reached 71,720 steps. Together with
the corrected single sheets the native outcome was 0/6. The coupled
shell gave 9/10 single-sheet variants and 0/4 pile variants. Both
ends met pad to pad at 11.44 s in the pile views. A change from
4 mm to 2 mm local spacing reversed R2 towel credit at the 12 mm
patch limit. Only four of the eight pairs meet both 10% force
criteria. Neither model warrants physical sizing. Test settled
height and first contact, then validate acquisition and wrong-layer
motion on an authorized passive sample before changing ends.

Across 14 primary coupled trials, 66,346 samples averaged 83.5%
board utilization. Peak temperature was 73 °C, peak process allocation
198 MiB and guard waits 124.8 s. The driver reported 3,233 software and
zero hardware thermal samples. Device speed is workload-specific.
All active batches finished. Verification saw no outstanding attempts,
GPU compute clients or project locks. The 570 native and 49 isolated
checks passed in the working tree.

18.297 GB sampled usage and peak, 61.703 normal and 81.703 soft room.
Disk free 297.002 GB. Local files 17.119, evidence 0.487, Git 0.193,
venv 0.456 GB. No cleanup. Allow up to 1.8 GB for final verification.
The only next activity in this session is the owner-directed handoff.

## Checkpoint 01

**13 December 2026, owner-directed pause.** The verified baseline is
the annotated Git tag `codex-checkpoint-01`. Consult the
[engineering handoff](ENGINEERING_HANDOFF.md), [benchmarks](BENCHMARKS.md),
[installation and artifacts](LOCAL_ARTIFACTS.md), [open questions](OPEN_QUESTIONS.md)
and [resume instructions](RESUME.md). No hardware has been operated
or purchased. The provisional design with the right-post camera
mount totals $2,777.56 before a possible data relay.

- [G7](evidence/unseen.md), published in `e5df93b`, closed 3,000
  primary runs over 1,500 paired rigid requests. M completed 872,
  delayed E 869, both using known geometry. E completed 681/750 on
  familiar room types and 188/750 on changed rooms. No path or a
  predicted clash accounts for 535 of the latter's 562 misses.
  Check the entire path of both arms before selecting a new envelope.
- [Perception](evidence/sides.md) completed 60/75 with inferred near
  sides on reused starts. [Parked reobservation](evidence/park_watch.md)
  completed nine disturbed or static starts, seven within the measured
  planning allowance. These counts cannot substitute for autonomy in G7.
- [Contact study](evidence/coupled.md), published in `10e0f3c`, closed
  the last outstanding pile runs. Zero of four coupled and neither
  of the two native pile attempts achieved separation. R2 towel success
  remains sensitive to local resolution. No decision to buy, print or
  power the proposed hardware.
- [Archive](evidence/checkpoint_01.json) contains 51,606 ledger entries
  in 1,140 shards across 631 configurations. All source revisions are
  reachable. Eight original numeric states were copied and verified.
  Every started case has a terminal result or preserved successor.
  [26 unattempted configurations](evidence/paused.json) contain 446
  requests. The G3e fold is among them. No scheduler, project worker,
  pending result or GPU compute allocation was left running.
- Verification included 570 native and 49 isolated tests, Git
  connectivity, dependency checks, historical replays, a CUDA result
  check, regeneration of G7 from a clean export, and the complete media
  audit. The [offline guide](LOCAL_ARTIFACTS.md#viewing-and-regenerating-footage)
  links 23 films with 19,779 decoded frames. An export reads the Git
  history of this checkout. No independent clone or branch was created.

After the numeric archive, 18.298 GB sampled usage and peak, 61.702
normal and 81.702 soft room. Disk free 297.001 GB. Local files 17.119,
evidence 0.487, Git 0.194 and venv 0.456 GB. No cleanup. Final clean
export verification reserves up to 1.8 GB. No experimental allocation
is scheduled after the checkpoint. Count any future independent checkout
in the same overall budget.

**Stop here.** The owner will manage independent development separately.
When explicitly asked to resume, reproduce this tag first. Evaluate
the other line against it, preserve both original histories and import
only separately reviewed, tested changes.

## 16 December 2026 UTC · Phase 2 resumption and independent audit

The owner's amendment in [the brief](Household_Robot_Codex.md) resumes
Codex development. The preceding stop remains the historical checkpoint.
See the [new handoff](NEXT_AGENT_HANDOFF.md), [engineering record](CODEX_PROGRESS.md),
[comparison](CROSS_BRANCH_COMPARISON.md) and [review](INDEPENDENT_REVIEW.md).
Checkpoint checks passed except the compiler metadata on one watchdog
replay. CPU tests passed. No CUDA access in this environment.

The common outboard155 machine remains a simulation control. All 3,000 G7
room hashes match across recorded histories. Delayed results are 869 to
1,348 of 1,500 in the historical Fable mix. These are development rows.
No complete free-living chore or qualified build yet. Repeat from a
single source, including flatmixed, and test monitored recovery.
[Textile study](cxcloth/README.md) improves principal stiffness mapping
while the physical drape and pinched convergence gates remain open.

Combined storage 21.994 GB sampled, 58.006 GB under normal budget, 78.006 GB
to maximum. Local artifacts 18.276, independent checkout 2.538, evidence
0.487, native environment 0.456 and top-level Git 0.194 GB. Disk free
290.659 GB. No cleanup. Reserve 1 GB for initial numerical and replay
checks. GPU conditions and host job visibility require a separate check
before shared accelerator use.

## 16 December 2026 UTC · return to the original checkout

The first 20 commits through `93fe29a` are published on codex-development.
A fresh fetch confirms Fable `9824e719022a6a34198d291a9e92998af14a4aaa`
and the original common checkpoint. The restored branch passed all 120
tracked Phase 2 tests. The two [continuous paired recordings](video/edit.md)
remain local. [Camera and laundry checks](NEXT_AGENT_HANDOFF.md)
do not qualify new hardware. The updated dry build estimate is $6,022.24
before unresolved wet operation costs.

Storage after restoration was 22.153 GB combined, 57.847 GB below normal
and 77.847 GB below maximum. Host GPU check found 7,222 MiB free of
8,188 MiB at 44 °C with no compute process. No GPU worker was launched.
See [CPU precautions](cx/PROTOCOL.md). A temperature abort during the
plate study preserved the first of eight records. The CPU package
reached 100 °C one second after that worker was suspended. A subsequent
short observation without running a simulation also saw 95 °C.
Check the host and preserve interruptions when resuming.
