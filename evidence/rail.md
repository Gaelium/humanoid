# F13f–h, j · why a pole rail is insufficient

The mop started with a 0–3 mm gap to a fixed rail and a free
forward hinge limit of 0.65 rad. Both routes use open hands, a
0.13 rad parked angle and the F13b world-angle and dwell gates.
One stroke with a turn is the entire assigned route. The two
loads differ (2–10 N level, 2–5 N over a 40 mm bevel).

| Route | M with 95% CI | E with 95% CI | A with 95% CI | A extra images | Interventions |
|---|---:|---:|---:|---:|---:|
| [Level mop](configs/levelrail.json) | 100/100 (96.3%–100.0%) | 100/100 (96.3%–100.0%) | 99/100 (94.6%–99.8%) | 1 | 0 |
| [Beveled mop](configs/bevelrail.json) | 100/100 (96.3%–100.0%) | 100/100 (96.3%–100.0%) | 93/100 (86.3%–96.6%) | 7 | 0 |

Intervals are Wilson 95% intervals for one mode and route.
A repeated image is counted separately. There is only one
attempted chore per start and mode. Each triplet has identical
scenario inputs apart from mode and exactly equal model hashes.
These paired trials do not triple the number of independent starts.
Interrupted records outside the scored attempts total 0.
No excluded failures. P and F below follow M, E, A in that order.

| Route | PPP | PPF | PFP | PFF | FPP | FPF | FFP | FFF |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Level mop | 99 | 1 | 0 | 0 | 0 | 0 | 0 | 0 |
| Beveled mop | 93 | 7 | 0 | 0 | 0 | 0 | 0 | 0 |

## What stopped completion

| Route | Failed attempt | Seed | First flag s | All flags | Matched interpretation |
|---|---|---:|---:|---|---|
| Level mop | [levelrail-0257-cab65442](runs/levelrail.0002.jsonl) | 14057 | 41.695 | unverified | observation-dependent outcome |
| Beveled mop | [bevelrail-0217-71e7fbd6](runs/bevelrail.0002.jsonl) | 15017 | 41.695 | unverified | observation-dependent outcome |
| Beveled mop | [bevelrail-0230-217b8c15](runs/bevelrail.0002.jsonl) | 15030 | 41.695 | unverified | observation-dependent outcome |
| Beveled mop | [bevelrail-0233-0aab439d](runs/bevelrail.0002.jsonl) | 15033 | 41.695 | unverified | observation-dependent outcome |
| Beveled mop | [bevelrail-0252-f5d29a5b](runs/bevelrail.0002.jsonl) | 15052 | 41.695 | unverified | observation-dependent outcome |
| Beveled mop | [bevelrail-0280-57936862](runs/bevelrail.0002.jsonl) | 15080 | 41.695 | unverified | observation-dependent outcome |
| Beveled mop | [bevelrail-0292-104f87c7](runs/bevelrail.0002.jsonl) | 15092 | 41.695 | unverified | observation-dependent outcome |
| Beveled mop | [bevelrail-0298-cc5f1903](runs/bevelrail.0002.jsonl) | 15098 | 41.695 | unverified | observation-dependent outcome |

The last image had to match the surveyed shaft model. It rejects
a radial residual over 4 mm or a tangent-slope mismatch over 0.025.
Each affected case had two shape rejections. All stayed within
the short-window physical limits. Longer storage is a separate test.

| Surface | Mode | Max lean ° | Worst endpoint shift mm | Max slip mm | Min tip mm | Max active duty |
|---|---|---:|---:|---:|---:|---:|
| Level mop | M | 9.01 | 20.36 | 8.06 | 34.6 | 0.561 |
| Level mop | E | 9.02 | 20.51 | 8.03 | 34.4 | 0.561 |
| Level mop | A | 9.06 | 20.75 | 8.08 | 35.1 | 0.561 |
| Beveled mop | M | 9.20 | 21.77 | 8.23 | 36.0 | 0.555 |
| Beveled mop | E | 9.19 | 21.37 | 8.25 | 36.6 | 0.555 |
| Beveled mop | A | 9.16 | 21.30 | 8.63 | 37.2 | 0.555 |

## Heavier stick in the open rail

On eight paired development starts the stick passed 6/24
([all attempts](runs/railpilot.0000.jsonl)). By mode the scores were M 3/8, E 3/8, A 0/8.
The simple drag law has zero force at zero speed. The following
15 s [stationary tests](runs/creep.0000.jsonl) vary the speed
parameter in the denominator. Neither setting models stiction.

| Speed scale mm/s | Rail | With 10 mm heel gap | Peak shift without / with mm |
|---:|---:|---:|---:|
| 17 | 0/8 | 8/8 | 375.55 / 10.01 |
| 4 | 4/8 | 8/8 | 35.10 / 10.00 |

## Stop geometry and moving clearance

[Initial gaps](runs/heel.0000.jsonl) use M. [Departure shifts](runs/stepout.0000.jsonl)
use M and A on the same eight starts. Snags during the stroke count
even when the final pose passes. The peak force includes parking.

| Heel gap mm | Offset mm | Mode | Complete | Snags | Max load N | Max park shift mm | Min running separation mm |
|---:|---:|---|---:|---:|---:|---:|---:|
| 5 | 0 | M | 6/8 | 2 | 19.37 | 5.20 | -0.007 |
| 10 | 0 | M | 7/8 | 1 | 19.41 | 10.02 | — |
| 15 | 0 | M | 8/8 | 0 | 13.93 | 15.00 | 3.091 |
| 2 | 17 | M, A | 16/16 | 0 | 19.35 | 3.65 | 17.521 |
| 2 | 27 | M, A | 16/16 | 0 | 19.35 | 3.69 | 26.989 |

The first raw box distance reading on trial 0 in the [distance audit](runs/project.0000.jsonl)
gave -70.85 mm where the largest separating
projection was -0.0041 mm. On trial 9 it gave zero
at a positive projection of 27.21 mm. Use this projection
as a lower bound on positive separation. Keep independent load
and contact gates. The 10 mm trial has no audited gap.

## Matched mop correction

Eight failed starts plus four stress controls. [All 36 reruns](runs/mopseat.0000.jsonl)
add both the 2 mm stop and a 17 mm departure. They cannot isolate
these two effects or serve as an independent estimate. A results follow.

| Seed | Prior result | Prior shift mm | New result | New shift mm | Estimated mm |
|---:|---|---:|---|---:|---:|
| 14027 | pass | 11.43 | pass | 3.30 | 3.47 |
| 14050 | pass | 6.19 | pass | 4.10 | 4.37 |
| 14057 | fail | 20.75 | pass | 5.12 | 5.41 |
| 15017 | fail | 18.03 | pass | 3.53 | 3.10 |
| 15020 | pass | 5.81 | pass | 1.85 | 1.94 |
| 15030 | fail | 21.30 | pass | 5.85 | 5.31 |
| 15033 | fail | 20.98 | pass | 4.29 | 3.95 |
| 15052 | fail | 20.34 | pass | 3.13 | 2.76 |
| 15055 | pass | 10.06 | pass | 3.20 | 2.90 |
| 15080 | fail | 20.01 | pass | 6.08 | 6.39 |
| 15092 | fail | 18.35 | pass | 4.48 | 5.06 |
| 15098 | fail | 19.90 | pass | 5.92 | 5.71 |

Across the three modes the selected starts went from 28/36 to 36/36.
Smallest moving gap 20.85 mm. Maximum
load 18.39 N. 0 extra images.

## Extended storage without the robot

The two lowest-resistance or highest-shaft-mass selections from
each route were tested [for 120 s](runs/twomin.0000.jsonl).
For each, compare no disturbance and a +x impulse of 0.05 N s
at 3 s. The stick cases crossed the angle limit before the impulse.
First time above 12° is shown for the undisturbed rail-only case.

| Tool and seed | Rail | Rail + heel | First angle flag s | Worst head shift mm, rail / both |
|---|---:|---:|---:|---:|
| swiffer 14027 | 0/2 | 2/2 | 25.99 | 448.6 / 2.00 |
| swiffer 14057 | 0/2 | 2/2 | 19.17 | 526.2 / 2.00 |
| swiffer 15033 | 0/2 | 2/2 | 17.59 | 539.9 / 2.00 |
| swiffer 15091 | 0/2 | 2/2 | 31.64 | 348.2 / 2.00 |
| stick 18002 | 0/2 | 2/2 | 2.06 | 702.3 / 2.02 |
| stick 18058 | 0/2 | 2/2 | 2.32 | 583.0 / 2.02 |

The rail dissipates no energy at the head. With the assumed
smooth resistance, the head can slide as gravity loads the rail.
A real brush or wheel can stick. Measure breakaway force, drift
and stop compliance before trusting this storage geometry.
Two minutes with one impulse direction does not validate retention.

## Source shards

* Level mop · [M](runs/levelrail.0000.jsonl) · [E](runs/levelrail.0001.jsonl) · [A](runs/levelrail.0002.jsonl)
* Beveled mop · [M](runs/bevelrail.0000.jsonl) · [E](runs/bevelrail.0001.jsonl) · [A](runs/bevelrail.0002.jsonl)

[Figure](figures/rail.svg) · [Source](../scripts/rail_report.py) · [Geometry](../design/stand.md) · [Protocol](../paper/experiments.md)
