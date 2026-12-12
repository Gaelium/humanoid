# Let the linked jaws shift together

The fixed palm with a longer wait still missed two camera starts.
At a lower command the passive guide seated both pads on the
same eight difficult starts in all three modes. End-stop contact
then appeared under load. These are historical mechanism tests
on the original forearm. A separate housing check now blocks
that assembly. The rail, heel stop, switch and room are synthetic.

![Matched switch and seating study](figures/centering.svg)

## Dwell and jaw friction · stationary F13r

| Spring N/m | Probe N | Jaw loss N | Wait s | Cleared | Retries | Max early mm | Max slide mm | Max stop ms |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Fixed | 1.25 | 0.28 | 2.30 | 8/9 | 1 | 1.6665 | 0.000 | 0 |
| Fixed | 1.25 | 0.14 | 2.30 | 9/9 | 0 | 1.7373 | 0.000 | 0 |
| Fixed | 1.25 | 0.07 | 2.30 | 8/9 | 0 | 1.8199 | 0.000 | 0 |
| Fixed | 1.25 | 0.28 | 2.50 | 9/9 | 0 | 1.6745 | 0.000 | 0 |
| Fixed | 1.25 | 0.28 | 2.70 | 9/9 | 0 | 1.6809 | 0.000 | 0 |

Repeat the same three starts in mechanical M, delayed and noisy E
and single-camera A. Lower loss increases button travel. The 70 mN
guide failed the 1.80 mm early gate on 18047 E. Hold for 2.50 s
on the original guides. The subsequent F13s full return completed
9/9 with 0 retries. Fault controls are below.

## Fixed-palm evaluation · F13t

| Route | M with 95% CI | E with 95% CI | A with 95% CI | A extra images | Interventions |
|---|---:|---:|---:|---:|---:|
| [2.50 s hold](configs/stillseat.json) | 100/100 (96.3%–100.0%) | 100/100 (96.3%–100.0%) | 98/100 (93.0%–99.4%) | 0 | 0 |

Intervals are Wilson 95% intervals for one mode and route.
A repeated image is counted separately. There is only one
attempted chore per start and mode. Each triplet has identical
scenario inputs apart from mode and exactly equal model hashes.
These paired trials do not triple the number of independent starts.
Interrupted records outside the scored attempts total 10.
No excluded failures. P and F below follow M, E, A in that order.

| Route | PPP | PPF | PFP | PFF | FPP | FPF | FFP | FFF |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| 2.50 s hold | 98 | 2 | 0 | 0 | 0 | 0 | 0 | 0 |

| Route | Failed attempt | Seed | First flag s | All flags | Matched interpretation |
|---|---|---:|---:|---|---|
| 2.50 s hold | [stillseat-0266-50f121a6](runs/stillseat.0002.jsonl) | 41066 | 4.820 | preload_abort | observation-dependent outcome |
| 2.50 s hold | [stillseat-0295-620bf19e](runs/stillseat.0002.jsonl) | 41095 | 5.020 | preload_abort | observation-dependent outcome |

| Mode | First window accepted | Extra windows | Max early mm | Max slip mm on returns | Slowest return s |
|---|---:|---:|---:|---:|---:|
| M | 100/100 | 0 | 1.65348 | 2.962 | 38.75 |
| E | 99/100 | 1 | 1.75688 | 2.919 | 38.95 |
| A | 98/100 | 1 | 1.79271 | 3.101 | 38.75 |

41043 E advanced from 17/20 to 18/20 in one extra window.
41066 A had 4/20 and stopped. 41095 A had 16/20 twice and stopped.
Both passed in M and E. The smallest displacement allowance
was 0.00729 mm on 41023 A. No mechanism should depend on this
resolution. The controller only observes contact strips and aperture.
Force histories in the development rows are scoring channels.

## Fixed and floating probes · F13u and v

| Spring N/m | Probe N | Jaw loss N | Wait s | Cleared | Retries | Max early mm | Max slide mm | Max stop ms |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Fixed | 1.25 | 0.28 | 2.50 | 22/24 | 1 | 1.7927 | 0.000 | 0 |
| Fixed | 1.07 | 0.28 | 2.50 | 12/24 | 0 | 1.6037 | 0.000 | 0 |
| Fixed | 1.25 | 0.10 | 2.50 | 22/24 | 0 | 1.8136 | 0.000 | 0 |
| Fixed | 1.07 | 0.10 | 2.50 | 14/24 | 0 | 1.6120 | 0.000 | 0 |
| 260 | 1.25 | 0.28 | 2.50 | 24/24 | 0 | 1.3528 | 3.027 | 1021 |
| 260 | 1.07 | 0.28 | 2.50 | 24/24 | 0 | 1.1665 | 3.018 | 1000 |
| 260 | 1.07 | 0.10 | 2.50 | 24/24 | 0 | 1.2807 | 3.025 | 1144 |
| 680 | 1.25 | 0.28 | 2.50 | 24/24 | 0 | 1.5259 | 2.499 | 0 |
| 680 | 1.07 | 0.28 | 2.50 | 24/24 | 0 | 1.3888 | 2.300 | 0 |
| 680 | 1.07 | 0.10 | 2.50 | 24/24 | 0 | 1.4036 | 2.504 | 0 |

Same eight selected starts, each with M, E and A. Both linked
jaws move on one transverse slide on the upper hand. Nominal
stroke ±3 mm, viscous loss 8 N s/m, static loss 80 mN. The slide
takes 120 g from the wrist budget. No added sensor. Under the
0.28 N loss prior the 260 N/m spring gives the most margin at
1.07 N. The 680 N/m spring avoids stop contact during probing.

## Loaded transfers · F13w

| N/m | Completed | Retries | Stop cases | Longest stop ms | Max mm | Peak m/s | Peak N m | Park mm | Released mm |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 260 | 24/24 | 0 | 23 | 5726.0000 | 3.0957 | 0.0617 | 3.4931 | 3.0140 | 0.0000 |
| 680 | 24/24 | 0 | 19 | 2093.0000 | 3.0660 | 0.0624 | 3.4788 | 2.8377 | 0.0000 |

Stop time totals all samples at or beyond nominal travel within a
cycle. Released travel is measured at the switch. Require impact
and wear measurements before trusting the stop. The two guide
groups used the same 1.07 N command, 0.28 N jaw loss and 2.50 s dwell.

## Injected faults · F13s and w

| Guide N/m | Fault | Completed | Extra windows | Inhibitions | Correct decisions |
|---|---|---:|---:|---:|---:|
| Fixed | once | 10/10 | 10 | 0 | 10/10 |
| Fixed | repeated | 0/10 | 10 | 10 | 10/10 |
| Fixed | absent | 0/10 | 0 | 10 | 10/10 |
| Fixed | offset | 0/10 | 0 | 10 | 10/10 |
| 260 | once | 10/10 | 10 | 0 | 10/10 |
| 260 | repeated | 0/10 | 10 | 10 | 10/10 |
| 260 | absent | 0/10 | 0 | 10 | 10/10 |
| 260 | offset | 0/10 | 0 | 10 | 10/10 |
| 680 | once | 10/10 | 10 | 0 | 10/10 |
| 680 | repeated | 0/10 | 10 | 10 | 10/10 |
| 680 | absent | 0/10 | 0 | 10 | 10/10 |
| 680 | offset | 0/10 | 0 | 10 | 10/10 |

Five delayed and five camera trials per cell. Offset places the
button out of reach. A missing contact signal inhibits departure.
Only one retry is allowed for a borderline count. A correct stop
still leaves the task unfinished. These inputs test branches and
carry no estimate of field prevalence.

F13r and s here refer to the later dwell protocols, distinct from
the integer-window tests in [the earlier evaluation](press.md).
See [inputs and outputs](centering.csv) and [protocol](../paper/experiments.md).
Rebuild with `python -m scripts.palm_report`.

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [touchwait](configs/touchwait.json) | [1](runs/touchwait.0000.jsonl) | 45 | 43 | 0 | 0 |
| [stillcycle](configs/stillcycle.json) | [1](runs/stillcycle.0000.jsonl) | 9 | 9 | 0 | 0 |
| [stillfault](configs/stillfault.json) | [1](runs/stillfault.0000.jsonl) | 40 | 10 | 0 | 0 |
| [stillseat](configs/stillseat.json) | [1](runs/stillseat.0000.jsonl) · [2](runs/stillseat.0001.jsonl) · [3](runs/stillseat.0002.jsonl) · [4](runs/stillseat.0003.jsonl) | 300 | 298 | 0 | 10 |
| [guideloss](configs/guideloss.json) | [1](runs/guideloss.0000.jsonl) | 96 | 70 | 0 | 0 |
| [floatseat](configs/floatseat.json) | [1](runs/floatseat.0000.jsonl) · [2](runs/floatseat.0001.jsonl) | 144 | 144 | 0 | 0 |
| [floatcycle](configs/floatcycle.json) | [1](runs/floatcycle.0000.jsonl) | 48 | 48 | 0 | 0 |
| [floatfault](configs/floatfault.json) | [1](runs/floatfault.0000.jsonl) | 80 | 20 | 0 | 0 |
