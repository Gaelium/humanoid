# F13 · two stops and a verified switch press

These trials start with open jaws at a surveyed rail. The new
station also seats the rear of the head with 2 mm nominal clearance
and adds 17 mm of departure travel. Counted success requires
retrieval, working stroke, turn, return, placement, release and
a short hands-off dwell. Results concern representative synthetic
standalone tools. A station visit does not cover a room.

![Head placement and button order](figures/press.svg)

| Route | M with 95% CI | E with 95% CI | A with 95% CI | A extra images | Interventions |
|---|---:|---:|---:|---:|---:|
| [Stick, first probe](configs/stickrail.json) | 100/100 (96.3%–100.0%) | 99/100 (94.6%–99.8%) | 100/100 (96.3%–100.0%) | 0 | 0 |
| [Level mop](configs/levelseat.json) | 100/100 (96.3%–100.0%) | 100/100 (96.3%–100.0%) | 100/100 (96.3%–100.0%) | 0 | 0 |
| [Beveled mop](configs/bevelseat.json) | 100/100 (96.3%–100.0%) | 100/100 (96.3%–100.0%) | 100/100 (96.3%–100.0%) | 0 | 0 |
| [Stick, seated probe](configs/stickseat.json) | 100/100 (96.3%–100.0%) | 99/100 (94.6%–99.8%) | 100/100 (96.3%–100.0%) | 0 | 0 |
| [Stick, one retry allowed](configs/tickseat.json) | 100/100 (96.3%–100.0%) | 100/100 (96.3%–100.0%) | 99/100 (94.6%–99.8%) | 0 | 0 |

Intervals are Wilson 95% intervals for one mode and route.
A repeated image is counted separately. There is only one
attempted chore per start and mode. Each triplet has identical
scenario inputs apart from mode and exactly equal model hashes.
These paired trials do not triple the number of independent starts.
Interrupted records outside the scored attempts total 11.
No excluded failures. P and F below follow M, E, A in that order.

| Route | PPP | PPF | PFP | PFF | FPP | FPF | FFP | FFF |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Stick, first probe | 99 | 0 | 1 | 0 | 0 | 0 | 0 | 0 |
| Level mop | 100 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| Beveled mop | 100 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| Stick, seated probe | 99 | 0 | 1 | 0 | 0 | 0 | 0 | 0 |
| Stick, one retry allowed | 99 | 1 | 0 | 0 | 0 | 0 | 0 | 0 |

## Every incomplete cycle

| Route | Failed attempt | Seed | First flag s | All flags | Matched interpretation |
|---|---|---:|---:|---|---|
| Stick, first probe | [stickrail-0147-a9279cf0](runs/stickrail.0001.jsonl) | 18047 | 36.895 | switch_order | feedback or dynamic sensitivity |
| Stick, seated probe | [stickseat-0120-e822d77d](runs/stickseat.0001.jsonl) | 27020 | 4.620 | preload_abort | feedback or dynamic sensitivity |
| Stick, one retry allowed | [tickseat-0298-0681a5a0](runs/tickseat.0002.jsonl) | 31098 | 4.620 | preload_abort | observation-dependent outcome |

The first stick series uses a 1.6 N preliminary command and a
2 mm gate sampled every 5 ms. The later stick series requires
physical readings below 1.8 mm every millisecond during preload
and following the allowed opening interval. Both also require
verified compression and normal switch operation. Keep their
denominators and control revisions separate.

| Route | Mode | Peak path error mm | Max park error mm | Peak slip mm | Peak wrist N m | Min tip mm | Max descent m/s | Max active duty |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| Stick, first probe | M | 38.84 | 2.82 | 3.07 | 3.593 | 60.5 | 0.0995 | 0.932 |
| Stick, first probe | E | 41.53 | 3.01 | 3.07 | 3.692 | 60.2 | 0.1016 | 0.945 |
| Stick, first probe | A | 42.10 | 3.69 | 3.02 | 3.681 | 58.0 | 0.1024 | 0.946 |
| Level mop | M | 21.30 | 6.30 | 7.24 | 4.862 | 34.2 | 0.1095 | 0.563 |
| Level mop | E | 23.10 | 5.83 | 7.24 | 4.877 | 33.3 | 0.1126 | 0.562 |
| Level mop | A | 23.06 | 7.63 | 7.70 | 4.873 | 33.8 | 0.1127 | 0.562 |
| Beveled mop | M | 11.79 | 4.98 | 7.22 | 4.830 | 39.5 | 0.1095 | 0.555 |
| Beveled mop | E | 12.70 | 5.04 | 7.32 | 4.873 | 39.5 | 0.1139 | 0.554 |
| Beveled mop | A | 12.93 | 6.98 | 7.77 | 4.865 | 38.9 | 0.1140 | 0.555 |
| Stick, seated probe | M | 38.77 | 2.94 | 2.87 | 3.559 | 59.5 | 0.0995 | 0.921 |
| Stick, seated probe | E | 41.10 | 3.31 | 2.90 | 3.604 | 58.2 | 0.1024 | 0.923 |
| Stick, seated probe | A | 41.55 | 3.72 | 3.06 | 3.741 | 56.5 | 0.1029 | 0.923 |
| Stick, one retry allowed | M | 38.48 | 2.90 | 2.83 | 3.621 | 58.0 | 0.0995 | 0.914 |
| Stick, one retry allowed | E | 40.34 | 2.91 | 2.90 | 3.637 | 57.8 | 0.1022 | 0.912 |
| Stick, one retry allowed | A | 40.37 | 4.12 | 3.05 | 3.695 | 50.6 | 0.1021 | 0.913 |

Extremes above are over recorded phases. Each early touch stop
did not reach the drive phase. Neither skid support nor motor
heating is qualified by this short simulation.

## Reducing premature presses

Seed 18047 at 20 ms feedback was inspected as stickrail-0147-a9279cf0.
Preload pushed the button to 2.020 mm.
With the same physical scene, seatprobe-0010-c37140ac reached
1.667 mm and finished the stroke.
This paired regression combined lower effort, longer dwell and
a contact gate. The intermediate comparisons below isolate the
combinations that still accepted a misplaced switch.

| Decision screen | Force N | Wait s | Ready and all gates | Incorrectly accepted 95 mm offset | Max preliminary mm |
|---|---:|---:|---:|---:|---:|
| [prepress](configs/prepress.json) | 1.00 | 0.65 | 1/18 | 4/6 | 1.175 |
| [prepress](configs/prepress.json) | 1.25 | 0.65 | 15/18 | 2/6 | 1.564 |
| [prepress](configs/prepress.json) | 1.60 | 0.65 | 1/18 | 0/6 | 2.020 |
| [dwellpress](configs/dwellpress.json) | 1.00 | 0.95 | 5/18 | 2/6 | 1.334 |
| [dwellpress](configs/dwellpress.json) | 1.00 | 1.30 | 15/18 | 1/6 | 1.413 |
| [dwellpress](configs/dwellpress.json) | 1.25 | 0.95 | 18/18 | 0/6 | 1.640 |
| [dwellpress](configs/dwellpress.json) | 1.25 | 1.30 | 18/18 | 0/6 | 1.711 |
| [switchguard](configs/switchguard.json) | 1.25 | 0.95 | 39/40 | 1/40 | 1.602 |
| [quietpress](configs/quietpress.json) | 1.15 | 1.60 | 28/40 | 0/40 | 1.565 |
| [quietpress](configs/quietpress.json) | 1.15 | 2.30 | 39/40 | 0/40 | 1.597 |
| [quietpress](configs/quietpress.json) | 1.25 | 1.60 | 37/40 | 0/40 | 1.666 |
| [quietpress](configs/quietpress.json) | 1.25 | 2.30 | 40/40 | 0/40 | 1.695 |
| [seatguard](configs/seatguard.json) | 1.25 | 2.30 | 40/40 | 0/40 | 1.684 |

Each deliberately displaced switch should block departure.
These tests stop at the decision. In the separate full-motion
regressions slowprobe cleared 18/18
and seatprobe 24/24.
The short 0.95 s probe still falsely accepted a missing switch
in switchguard. The later 2.30 s, 1.25 N probe checks both pads
over 100 ms and limits aperture range to 0.4 mm. These settings
are specific to the modeled lever travel and spring.

## A borderline sample

| Record | Mode | Windows | Extra checks | Outcome | Early mm |
|---|---|---|---:|---|---:|
| stickseat-0020-87fd3b1d | M | 1.000000 | 0 | pass | 1.388 |
| stickseat-0120-e822d77d | E | 0.850000 | 0 | fail | 1.623 |
| stickseat-0220-208de8f8 | A | 0.950000 | 0 | pass | 1.624 |
| touchretry-0001-ba71ebe9 | M | 1.000000 | 0 | pass | 1.388 |
| touchretry-0005-a9853330 | E | 0.850 then 0.894737 | 1 | fail | 1.623 |
| touchretry-0009-e8c7d489 | A | 0.950000 | 0 | pass | 1.624 |
| tickretry-0001-fb3dec4f | M | 20/20 | 0 | pass | 1.388 |
| tickretry-0005-6d5e683e | E | 17/20 then 18/20 | 1 | pass | 1.623 |
| tickretry-0009-e490e054 | A | 19/20 | 0 | pass | 1.624 |

On seed 27020 reference and observation passed. Execution
had contact in only 17/20 samples. The first retry held still
for 200 ms but took 19 samples because the boundary rounded past
4.720 s. Integer ticks included the missing sample and measured
18/20. The 90% gate is unchanged. The controller permits a single
second window on 80–89% contact with a stable aperture.
An absent pad signal or changing opening cannot command a retry.

| Controller | Test | Finished | Retries | Aborted before motion |
|---|---|---:|---:|---:|
| [touchretry](configs/touchretry.json) | ordinary | 11/12 | 1 | 1 |
| [tickretry](configs/tickretry.json) | ordinary | 12/12 | 1 | 0 |
| [touchfault](configs/touchfault.json) | absent | 0/10 | 0 | 10 |
| [touchfault](configs/touchfault.json) | once | 10/10 | 10 | 0 |
| [touchfault](configs/touchfault.json) | repeated | 0/10 | 10 | 10 |
| [touchfault](configs/touchfault.json) | shifted | 0/10 | 0 | 10 |
| [tickfault](configs/tickfault.json) | absent | 0/10 | 0 | 10 |
| [tickfault](configs/tickfault.json) | once | 10/10 | 10 | 0 |
| [tickfault](configs/tickfault.json) | repeated | 0/10 | 10 | 10 |
| [tickfault](configs/tickfault.json) | shifted | 0/10 | 0 | 10 |

## Fresh starts after the timing correction

| Mode | First pass without extra touch check | Extra touch checks | Finished after check | Early peak mm | Least margin to 1.8 mm |
|---|---:|---:|---:|---:|---:|
| M | 100/100 | 0 | 0 | 1.6457 | 0.1543 |
| E | 98/100 | 2 | 2 | 1.7007 | 0.0993 |
| A | 99/100 | 0 | 0 | 1.6697 | 0.1303 |

tickseat-0105-92eaaae8 recorded 17/20 and 20/20. Outcome pass.

tickseat-0145-7cfd0ded recorded 17/20 and 18/20. Outcome pass.

The margin to electrical closure is another 0.2 mm in this
model. Neither the contact threshold nor switch travel has been
measured on the actual tool.

11 ordinary cases without a retry exactly reproduced every
previous metric. Fault cases remove three initial contact reports
once or in both windows, with complete loss and a 95 mm switch
shift as separate controls. A correct stop is an incomplete cycle.
A stable tactile signal does not identify the object under the pad.
Require a supervised switch bench before any energized motion.

## Inputs and records

- [stickrail](configs/stickrail.json) · [1](runs/stickrail.0000.jsonl) · [2](runs/stickrail.0001.jsonl) · [3](runs/stickrail.0002.jsonl)
- [levelseat](configs/levelseat.json) · [1](runs/levelseat.0000.jsonl) · [2](runs/levelseat.0001.jsonl) · [3](runs/levelseat.0002.jsonl) · [4](runs/levelseat.0003.jsonl)
- [bevelseat](configs/bevelseat.json) · [1](runs/bevelseat.0000.jsonl) · [2](runs/bevelseat.0001.jsonl) · [3](runs/bevelseat.0002.jsonl) · [4](runs/bevelseat.0003.jsonl)
- [stickseat](configs/stickseat.json) · [1](runs/stickseat.0000.jsonl) · [2](runs/stickseat.0001.jsonl) · [3](runs/stickseat.0002.jsonl)
- [tickseat](configs/tickseat.json) · [1](runs/tickseat.0000.jsonl) · [2](runs/tickseat.0001.jsonl) · [3](runs/tickseat.0002.jsonl) · [4](runs/tickseat.0003.jsonl)
- [contactfilm](configs/contactfilm.json) · [1](runs/contactfilm.0000.jsonl)
- [tickfilm](configs/tickfilm.json) · [1](runs/tickfilm.0000.jsonl)
- [prepress](configs/prepress.json) · [1](runs/prepress.0000.jsonl)
- [dwellpress](configs/dwellpress.json) · [1](runs/dwellpress.0000.jsonl)
- [switchguard](configs/switchguard.json) · [1](runs/switchguard.0000.jsonl)
- [slowprobe](configs/slowprobe.json) · [1](runs/slowprobe.0000.jsonl)
- [quietpress](configs/quietpress.json) · [1](runs/quietpress.0000.jsonl) · [2](runs/quietpress.0001.jsonl) · [3](runs/quietpress.0002.jsonl) · [4](runs/quietpress.0003.jsonl)
- [seatprobe](configs/seatprobe.json) · [1](runs/seatprobe.0000.jsonl)
- [seatguard](configs/seatguard.json) · [1](runs/seatguard.0000.jsonl)
- [touchretry](configs/touchretry.json) · [1](runs/touchretry.0000.jsonl)
- [touchfault](configs/touchfault.json) · [1](runs/touchfault.0000.jsonl)
- [tickretry](configs/tickretry.json) · [1](runs/tickretry.0000.jsonl)
- [tickfault](configs/tickfault.json) · [1](runs/tickfault.0000.jsonl)

[Analysis](../scripts/press_report.py) · [Controller](../robot/stand.py) · [Geometry](../design/stand.md)
