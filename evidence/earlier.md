# Completed development records from the earlier studies

These trials began under the [earlier protocols](../paper/experiments.md).
The records were closed separately from the common-robot evaluation.
Each row preserves its original pass criteria, including repeated inputs
at different clocks. Keep the resulting counts separate from the G
transfer test. A loaded fixture, guided stage or material check cannot
establish a whole-robot capability in an unfamiliar room.

![Legacy outcomes by scope](figures/earlier.svg)

[Per-run table and replay commands](earlier.csv). Numerical flags
are the shared cloth solver flags. All other failures are kept too.
An event can occur alongside other events in the same attempt.

| Study | Group | Scope | Passed | Numerical | Most frequent flags |
|---|---|---|---:|---:|---|
| F40p | `returnswitch` | rail, heel, marked diameter | 56/56 | 0 | — |
| F40d | `handlecap` | assisted appliance | 12/36 | 0 | guide_clearance (18), gap_margin (18), spring_force (12) |
| F40h | `shieldrack` | assisted appliance | 61/72 | 0 | spring_force (6), guide_clearance (5), gap_margin (5) |
| F40n | `shoecycle` | assisted appliance | 60/80 | 0 | slip (16), guide_clearance (16), collision (16), gap_margin (16) |
| F40n | `shoefast` | assisted appliance | 32/40 | 0 | slip (8), guide_clearance (8), collision (8), gap_margin (8) |
| F26g | `restcpu` | material reference | 2/3 | 0 | rigid_better (1) |
| F29 | `nosecloth` | pickup stage | 13/20 | 1 | slide (6), contact (5), lift (5), face_into_hand (1) |
| F35i | `liftpatch` | spread stage | 7/16 | 8 | slide (9), face_into_hand (8), dwell (8), lost_fold (8) |
| F29 | `stepspread` | spread stage | 0/2 | 0 | slide (2) |
| F29 | `steprange` | spread stage | 1/8 | 2 | slide (4), lost_fold (4), face_into_hand (2), dwell (2) |
| F42b | `edgeplace` | fold stage | 4/8 | 0 | incomplete (4), alignment (3), ordering (3), area (3) |
| F42a | `creaseopen` | fold stage | 0/16 | 0 | anchor (16), incomplete (2) |
| F29 | `stepfold` | fold stage | 2/2 | 0 | — |
| F31 | `stackpilot` | stack stage | 3/8 | 0 | slide (4), center (4), alignment (3), overlap (3) |

## What these results change

The marked 36 mm stick with the switch 20 mm back completed all
56 assisted requests, including 8 A requests. Marked diameter, heel
stop and rail remain assumptions. This does not qualify the owner's
tools. The unload contact failures persisted at both 28 and 30 N
caps (6/12 passes each, versus 0/12 uncapped). Check handle reaction
and housing clearance together before selecting the shield.

Only the two shorter negative placement offsets (12 and 28 mm)
succeeded on both guided edge cases. All sixteen crease interventions
failed the stationary-half motion gate. Both stepped/round half-fold
examples succeeded, while spreading still lost the grip or exceeded
patch motion. Only three active stacks passed from eight attempts.
The passive hover control `stackpilot-0000-da017429` is a separate pass.
Two were leading-edge transfers, one used the middle. A near-perfect
projected area does not by itself demonstrate retained contact.

Changing the rest-angle prior gave 13.79–14.39 mm
marker RMS error in this measured-data control. The three runs share
the same source. Passing a comparison with a rigid reference is
insufficient material validation. Keep the material measurement
and manual gripper tests ahead of a powered build.

## F40n · Refining the same assisted cycle

Forty combinations at each integration rate. The unit
is an appliance start paired with one of five end variants. The
eight starts repeat across variants. Compare each condition with
the same motion and material parameters. See [clock pairs](end_clocks.csv).

| kHz | Same events | Slip within 1 mm | All agreement gates | Both pass | With agreement and stable rigid reference |
|---|---:|---:|---:|---:|---:|
| 4-8 | 34/40 | 35/40 | 25/40 | 28/40 | 18/40 |
| 8-16 | 39/40 | 35/40 | 26/40 | 32/40 | 19/40 |
| 4-16 | 33/40 | 29/40 | 13/40 | 28/40 | 8/40 |

Only 8/40 pass with agreement on all three comparisons and
the corresponding rigid control. Equal totals can conceal different
misses. Require the same events and outcomes, edge travel within
both 0.025 mm and 5% of the finer peak, clearance and final center
error changes within 2 mm, spring force within 1 N and slip within
1 mm. Use the norm of changes in the three recorded absolute final
offsets. Signs are unavailable. The clearance is the lower bound
at the rim. The rigid control has zero end motion by construction.

Max slip disagreement 2.908 mm on `shoecycle-0044-f3c08dbd`
and `shoefast-0022-005b77b7`. 96/96 flexible records exceeded 36 N or 1 mm
in the reduced model. These are extrapolation warnings. Avoid inferring
part strength from the simulated pass count or the rigid control.

## Device measurements

81 CUDA trials on NVIDIA GeForce RTX 4070 Laptop GPU, each with device-resident
states, nonzero compute-process allocation and CUDA event timing.
Across 85,178 readings the device averaged 94.4% utilization.
Maxima were 100%, 70 °C, 48.3 W and 876 MiB for the process.
The whole device used up to 1502 MiB. Host worker peak was
1644.9 MiB. The driver reported
174 software and 0 hardware thermal samples.
Recorded guard waits totaled 6.4 s.
Process and board peaks are sampled. Utilization includes other clients.
Timing excludes setup and includes synchronization and pacing.
CPU evaluations ran concurrently on this laptop. Rates are
indicative of this workload. [Environment and limits](../accelerated/README.md).


Regenerate using `python -m scripts.earlier_report` after activating
the native environment. Rerunning a CUDA attempt requires the separate
locked environment and device access. The complete logs below include
the hover control and interrupted records.

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [returnswitch](configs/returnswitch.json) | [1](runs/returnswitch.0000.jsonl) · [2](runs/returnswitch.0001.jsonl) · [3](runs/returnswitch.0002.jsonl) · [4](runs/returnswitch.0003.jsonl) | 56 | 56 | 0 | 5 |
| [handlecap](configs/handlecap.json) | [1](runs/handlecap.0000.jsonl) · [2](runs/handlecap.0001.jsonl) · [3](runs/handlecap.0002.jsonl) · [4](runs/handlecap.0003.jsonl) · [5](runs/handlecap.0004.jsonl) · [6](runs/handlecap.0005.jsonl) | 36 | 12 | 0 | 8 |
| [shieldrack](configs/shieldrack.json) | [1](runs/shieldrack.0000.jsonl) · [2](runs/shieldrack.0001.jsonl) · [3](runs/shieldrack.0002.jsonl) · [4](runs/shieldrack.0003.jsonl) · [5](runs/shieldrack.0004.jsonl) · [6](runs/shieldrack.0005.jsonl) · [7](runs/shieldrack.0006.jsonl) · [8](runs/shieldrack.0007.jsonl) | 72 | 61 | 0 | 41 |
| [shoecycle](configs/shoecycle.json) | [1](runs/shoecycle.0000.jsonl) · [2](runs/shoecycle.0001.jsonl) · [3](runs/shoecycle.0002.jsonl) · [4](runs/shoecycle.0003.jsonl) · [5](runs/shoecycle.0004.jsonl) · [6](runs/shoecycle.0005.jsonl) · [7](runs/shoecycle.0006.jsonl) · [8](runs/shoecycle.0007.jsonl) · [9](runs/shoecycle.0008.jsonl) · [10](runs/shoecycle.0009.jsonl) | 80 | 60 | 0 | 18 |
| [shoefast](configs/shoefast.json) | [1](runs/shoefast.0000.jsonl) · [2](runs/shoefast.0001.jsonl) · [3](runs/shoefast.0002.jsonl) · [4](runs/shoefast.0003.jsonl) · [5](runs/shoefast.0004.jsonl) | 40 | 32 | 0 | 26 |
| [restcpu](configs/restcpu.json) | [1](runs/restcpu.0000.jsonl) | 3 | 2 | 0 | 1 |
| [nosecloth](configs/nosecloth.json) | [1](runs/nosecloth.0000.jsonl) | 20 | 13 | 1 | 0 |
| [liftpatch](configs/liftpatch.json) | [1](runs/liftpatch.0000.jsonl) | 16 | 7 | 8 | 3 |
| [stepspread](configs/stepspread.json) | [1](runs/stepspread.0000.jsonl) | 2 | 0 | 0 | 0 |
| [steprange](configs/steprange.json) | [1](runs/steprange.0000.jsonl) | 8 | 1 | 2 | 0 |
| [edgeplace](configs/edgeplace.json) | [1](runs/edgeplace.0000.jsonl) | 8 | 4 | 0 | 0 |
| [creaseopen](configs/creaseopen.json) | [1](runs/creaseopen.0000.jsonl) · [2](runs/creaseopen.0001.jsonl) | 16 | 0 | 0 | 0 |
| [stepfold](configs/stepfold.json) | [1](runs/stepfold.0000.jsonl) | 2 | 2 | 0 | 0 |
| [stackpilot](configs/stackpilot.json) | [1](runs/stackpilot.0000.jsonl) | 9 | 4 | 0 | 0 |
