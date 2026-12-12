# F13a · full station sequences on previously unseen starts

Each route has 100 physical draws, with and without calibrated
observations on the same robot. The tools are free-standing on a
modeled hinge stop. The 40 mm bevel is a home modification.
Vacuum drag spans 2–15 N. Level mop drag spans 2–10 N. Beveled mop
drag spans only 2–5 N. Do not infer that a bevel improves level
cleaning or that these are room or actual-tool success rates.

| Route | M with 95% CI | E with 95% CI | A with 95% CI | A extra images | Interventions |
|---|---:|---:|---:|---:|---:|
| [Stick, 4 mm step](configs/stickeval.json) | 100/100 (96.3%–100.0%) | 100/100 (96.3%–100.0%) | 100/100 (96.3%–100.0%) | 0 | 0 |
| [Mop, level](configs/leveleval.json) | 99/100 (94.6%–99.8%) | 99/100 (94.6%–99.8%) | 95/100 (88.8%–97.8%) | 5 | 0 |
| [Mop, bevel](configs/beveleval.json) | 100/100 (96.3%–100.0%) | 100/100 (96.3%–100.0%) | 100/100 (96.3%–100.0%) | 0 | 0 |

Intervals are Wilson 95% intervals for one mode and route.
A repeated image is counted separately. There is only one
attempted chore per start and mode. Each triplet has identical
scenario inputs apart from mode and exactly equal model hashes.
These paired trials do not triple the number of independent starts.
Interrupted records outside the scored attempts total 0.
No excluded failures. P and F below follow M, E, A in that order.

| Route | PPP | PPF | PFP | PFF | FPP | FPF | FFP | FFF |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Stick, 4 mm step | 100 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| Mop, level | 95 | 4 | 0 | 0 | 0 | 0 | 0 | 1 |
| Mop, bevel | 100 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |

## Boundaries reached

Worst values over the complete scored set for each row. Columns
measure grip change, maximum head error on the stroke, minimum
smoothed tip reserve, minimum fraction touching the floor, maximum
working-interval RMS divided by the assumed rating, and maximum
wrist cut moment. Full-cycle and moving-duty gates both apply.

| Route | Mode | Slip mm | Path mm | Tip mm | Ground | Duty | Wrist N m |
|---|---|---:|---:|---:|---:|---:|---:|
| Stick, 4 mm step | M | 2.74 | 39.5 | 67.7 | 99.66% | 0.900 | 3.56 |
| Stick, 4 mm step | E | 2.78 | 43.6 | 67.9 | 99.68% | 0.927 | 3.62 |
| Stick, 4 mm step | A | 2.84 | 43.6 | 69.1 | 99.66% | 0.928 | 3.62 |
| Mop, level | M | 6.67 | 21.1 | 34.2 | 98.22% | 0.565 | 4.82 |
| Mop, level | E | 6.69 | 23.9 | 34.5 | 98.33% | 0.565 | 4.87 |
| Mop, level | A | 7.03 | 23.6 | 35.2 | 98.27% | 0.564 | 4.86 |
| Mop, bevel | M | 6.67 | 11.8 | 36.4 | 98.58% | 0.559 | 4.87 |
| Mop, bevel | E | 6.65 | 13.6 | 37.1 | 98.65% | 0.559 | 4.88 |
| Mop, bevel | A | 7.29 | 13.5 | 36.4 | 98.68% | 0.559 | 4.89 |

## Sensor and communication burden

| Route | Worst pose mm / degrees | Mean frame loss | Max consecutive gap ms | False accepted park |
|---|---:|---:|---:|---:|
| Stick, 4 mm step | 3.24 / 0.56 | 2.97% | 25 | 0 |
| Mop, level | 3.14 / 0.87 | 3.10% | 20 | 0 |
| Mop, bevel | 3.42 / 1.23 | 3.16% | 25 | 0 |

## Failure investigation

| Route | Failed attempt | Seed | First flag s | All flags | Matched interpretation |
|---|---|---:|---:|---|---|
| Mop, level | [leveleval-0074-6e6a4d09](runs/leveleval.0000.jsonl) | 12074 | 38.200 | park | reference or mechanics |
| Mop, level | [leveleval-0174-8246f689](runs/leveleval.0001.jsonl) | 12074 | 38.200 | park | reference or mechanics |
| Mop, level | [leveleval-0213-76f3e8ca](runs/leveleval.0002.jsonl) | 12013 | 38.200 | park, unverified | observation-dependent outcome |
| Mop, level | [leveleval-0215-a3ca13be](runs/leveleval.0002.jsonl) | 12015 | 38.200 | park, unverified | observation-dependent outcome |
| Mop, level | [leveleval-0266-706ca79e](runs/leveleval.0002.jsonl) | 12066 | 38.200 | park, unverified | observation-dependent outcome |
| Mop, level | [leveleval-0274-883534b1](runs/leveleval.0002.jsonl) | 12074 | 38.200 | park, unverified | reference or mechanics |
| Mop, level | [leveleval-0291-32be4da3](runs/leveleval.0002.jsonl) | 12091 | 38.200 | park, unverified | observation-dependent outcome |

Times here indicate the first registered flag. The original park
test ran only in the last half second. In the extended trial on
12074 the shaft exceeded its posture limit by 35.89 s, while the
head center remained near the mark. An angle near −174° in the
original heading sensor was a consequence of a fall. The lever
and head need separate checks.

Five A failures occurred after release. In four, the M and E
counterfactuals passed. A small difference in initial registration
can change the release equilibrium. The camera consistently
rejected these final images. Treat the issue as inadequate physical
margin with sensitivity to the reference. No post-fall pickup was
attempted. All five extra end views remained failures.

The A rates reach the initial 95% point target on these narrow
tasks. The lower interval on level mopping is below it. The zero
mechanical failure target was missed and no interval establishes
99% field reliability. See [regressions](parking.md).

## Source shards

* Stick, 4 mm step · [M](runs/stickeval.0000.jsonl) · [E](runs/stickeval.0001.jsonl) · [A](runs/stickeval.0002.jsonl)
* Mop, level · [M](runs/leveleval.0000.jsonl) · [E](runs/leveleval.0001.jsonl) · [A](runs/leveleval.0002.jsonl)
* Mop, bevel · [M](runs/beveleval.0000.jsonl) · [E](runs/beveleval.0001.jsonl) · [A](runs/beveleval.0002.jsonl)

[Figure](figures/flooreval.svg) · [Analysis](../scripts/floor_eval.py) · [Protocol](../paper/experiments.md) · [Precision audit](precision.md)
