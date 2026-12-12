# Keep the hand centered and the plate supported

Two independent development comparisons on the F28b arm.
The 680 N/m primary spring remains in both. Each evaluation
mode repeats a physical start. No physical loads were measured.

![Spring force and plate loss](figures/float.svg)

## F28d · secondary springs near the ends of travel

Repeat nine difficult starts for each pair of spring parameters.
Require zero limit engagement. Of eligible springs, select the
lowest peak combined elastic and hard-limit force. The nominal
stroke remains ±3 mm. The first column gives the distance from
center to each secondary spring.

| Gap mm | Added N/mm | Pass | Stop hits | Max mm | Combined N | Energy mJ |
|---:|---:|---:|---:|---:|---:|---:|
| 2.0 | 12 | 9/9 | 2 | 3.013 | 16.540 | 9.243 |
| 2.0 | 24 | 9/9 | 0 | 2.613 | 16.477 | 6.823 |
| 2.3 | 12 | 9/9 | 2 | 3.046 | 16.534 | 6.495 |
| 2.3 | 24 | 9/9 | 0 | 2.909 | 16.588 | 7.323 |

The 2.0 mm, 24 N/mm helper passed 60/60 with the full R8 face.
Stops fell from 41 of 60 to zero. Peak excursion was
2.613 mm. The guide can still engage a hard stop
outside these starts. Measure breakaway, spring engagement
tolerance, creep, dirt and damping before estimating life.

### Sensitivity to the integration interval

Rows show the force peaks separately. The 200 Hz feedback rate
is constant. Each decision below compares 0.5 and 0.25 ms both
to the previous step and to the 1 ms control.

| Case | Helper | Stop N at 1 / 0.5 / 0.25 ms | Spring N | Travel mm | Check |
|---|---|---|---|---|---|
| 31 | False | 25.436 / 24.721 / 23.473 | 2.153 / 2.166 / 2.155 | 3.166 / 3.185 / 3.169 | pass |
| 31 | True | 0.000 / 0.000 / 0.000 | 16.477 / 16.472 / 16.500 | 2.613 / 2.612 / 2.613 | pass |
| 35 | False | 24.841 / 23.769 / 23.390 | 2.169 / 2.150 / 2.157 | 3.190 / 3.162 / 3.172 | pass |
| 35 | True | 0.000 / 0.000 / 0.000 | 15.628 / 15.638 / 15.641 | 2.578 / 2.579 / 2.579 | pass |
| 1 | False | 14.773 / 12.657 / 13.022 | 2.084 / 2.080 / 2.084 | 3.064 / 3.058 / 3.065 | pass |
| 1 | True | 0.000 / 0.000 / 0.000 | 10.020 / 9.765 / 9.807 | 2.351 / 2.341 / 2.342 | pass |

### Switch fault injection

| Fault | Window extensions per start | Result | Count |
|---|---:|---|---:|
| once | 1 | completed | 10 |
| repeated | 1 | preload_abort | 10 |
| absent | 0 | preload_abort | 10 |
| trigger | 0 | trigger_abort | 10 |

All inhibited starts remain incomplete. The result checks the
simulated interlock only. No human recovery is credited.

## F29a · narrow distal contact with a broad backing

Return to the original guide to isolate pad width. Compare the
same 65 g pad, R8 front radius and 16 mm thickness. The step
retains 40 mm of the full-width backing, followed by an 18 mm
nose at 44 mm width. The entire narrow case has only 44 mm of
height available in the plate grip.

| Route | Full 104 mm | Narrow 44 mm | Stepped | Step peak slip mm |
|---|---:|---:|---:|---:|
| Stick | 24/24 | 24/24 | 24/24 | 2.563 |
| Mop level | 6/6 | 6/6 | 6/6 | 7.254 |
| Mop bevel | 6/6 | 6/6 | 6/6 | 7.347 |
| Scrub | 6/6 | 6/6 | 6/6 | 3.138 |
| Load | 6/6 | 0/6 | 6/6 | 8.761 |
| Unload | 6/6 | 0/6 | 3/6 | 10.905 |
| Wash | 6/6 | 0/6 | 6/6 | 6.397 |

The narrow pad fails all 18 dish routes. The step restores 15.
On unload 24000 the plate starts slipping past 10 mm in all
three modes. A common failure in the known-state case directs
the next test toward the length of rim support. Keep closing
force unchanged while measuring the contact patch.

| ID | Mode | Peak slip mm | First flag s |
|---|---|---:|---:|
| steparm-0033-81d28d1a | M | 10.905 | 57.455 |
| steparm-0034-18840fae | E | 10.565 | 57.425 |
| steparm-0035-fe08fa0e | A | 10.487 | 57.410 |

[Per-run exports](float.csv), [original control](bridge.md),
[registered limits](../paper/experiments.md). Rebuild using
`python -m scripts.float_report`. Three interrupted step attempts
are separate from the 60 completed commands.

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [endload](configs/endload.json) | [1](runs/endload.0000.jsonl) | 36 | 36 | 0 | 0 |
| [springarm](configs/springarm.json) | [1](runs/springarm.0000.jsonl) | 60 | 60 | 0 | 0 |
| [springstep](configs/springstep.json) | [1](runs/springstep.0000.jsonl) | 12 | 12 | 0 | 0 |
| [springfault](configs/springfault.json) | [1](runs/springfault.0000.jsonl) | 40 | 10 | 0 | 0 |
| [shortarm](configs/shortarm.json) | [1](runs/shortarm.0000.jsonl) | 60 | 42 | 0 | 0 |
| [steparm](configs/steparm.json) | [1](runs/steparm.0000.jsonl) | 60 | 57 | 0 | 3 |
