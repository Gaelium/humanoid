# One assisted hand across seven routes

F28c frozen evaluation of the **earlier** dual 365 mm arms, R8
backing, 680 N/m floating upper wrist and relieved plate. All 700
reference and 700 delayed commands passed. The camera mode passed
696 on its first observation sequence. Three additional starts
succeeded after a repeat image. One stopped with its rack open.
This was a held-out set of parameters within seven familiar,
surveyed scenes. Layouts, fixtures, primitives and cameras were
familiar. There is no unseen-home test in this set.

The direct-force hands omit motor speed, real switch response and
loaded release. The later [packaging tests](package.md) rejected
the jaw speeds. The [series drive](series.md) has its own results.
Do not transfer the rates below to that design. No cloth tasks,
real water, pickup effectiveness or physical safety outcomes.

![Extremes by route and evaluation mode](figures/unified.svg)

## Matched tests

M uses known state. E includes low-level feedback, disturbances
and communication delay. A also uses synthetic depth observations.
Each route starts with 100 different seeds. A failed observation
can trigger one extra image within the approach.

| Route | M with 95% CI | E with 95% CI | A with 95% CI | A extra images | Interventions |
|---|---:|---:|---:|---:|---:|
| [Stick](configs/unifiedstick.json) | 100/100 (96.3%–100.0%) | 100/100 (96.3%–100.0%) | 100/100 (96.3%–100.0%) | 0 | 0 |
| [Mop level](configs/unifiedlevel.json) | 100/100 (96.3%–100.0%) | 100/100 (96.3%–100.0%) | 100/100 (96.3%–100.0%) | 0 | 0 |
| [Mop bevel](configs/unifiedbevel.json) | 100/100 (96.3%–100.0%) | 100/100 (96.3%–100.0%) | 100/100 (96.3%–100.0%) | 0 | 0 |
| [Scrub](configs/unifiedpad.json) | 100/100 (96.3%–100.0%) | 100/100 (96.3%–100.0%) | 100/100 (96.3%–100.0%) | 0 | 0 |
| [Load](configs/unifiedload.json) | 100/100 (96.3%–100.0%) | 100/100 (96.3%–100.0%) | 99/100 (94.6%–99.8%) | 2 | 0 |
| [Unload](configs/unifiedunload.json) | 100/100 (96.3%–100.0%) | 100/100 (96.3%–100.0%) | 100/100 (96.3%–100.0%) | 2 | 0 |
| [Wash](configs/unifiedsink.json) | 100/100 (96.3%–100.0%) | 100/100 (96.3%–100.0%) | 100/100 (96.3%–100.0%) | 0 | 0 |

Intervals are Wilson 95% intervals for one mode and route.
A repeated image is counted separately. There is only one
attempted chore per start and mode. Each triplet has identical
scenario inputs apart from mode and exactly equal model hashes.
These paired trials do not triple the number of independent starts.
Interrupted records outside the scored attempts total 20.
No excluded failures. P and F below follow M, E, A in that order.

| Route | PPP | PPF | PFP | PFF | FPP | FPF | FFP | FFF |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Stick | 100 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| Mop level | 100 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| Mop bevel | 100 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| Scrub | 100 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| Load | 99 | 1 | 0 | 0 | 0 | 0 | 0 | 0 |
| Unload | 100 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| Wash | 100 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |

On these assumed distributions 100/100 has a Wilson lower limit
above 95%. For 99/100 the lower limit is below 95%. No route
has a 99% lower limit. All of these estimates condition on the
assisted scenes. Do not pool the chores to claim household reliability.

## Extrema and stopping time

| Route | Mode | First / 100 | Gap mm | Guide N | On stop s | Slip mm | Wrist N m | Time s |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| Stick | M | 100 | 7.20 | 16.83 | 3.238 | 2.97 | 3.70 | 38.750 |
| Stick | E | 100 | 7.15 | 16.51 | 3.934 | 3.00 | 3.77 | 38.750 |
| Stick | A | 100 | 7.14 | 15.79 | 3.889 | 3.06 | 3.79 | 38.750 |
| Mop level | M | 100 | 7.49 | 4.18 | 2.921 | 7.13 | 4.80 | 41.700 |
| Mop level | E | 100 | 7.48 | 4.87 | 3.228 | 7.30 | 4.85 | 41.700 |
| Mop level | A | 100 | 7.46 | 4.94 | 3.260 | 7.89 | 4.85 | 41.700 |
| Mop bevel | M | 100 | 7.45 | 1.68 | 0.797 | 7.24 | 4.86 | 41.700 |
| Mop bevel | E | 100 | 7.47 | 3.38 | 0.803 | 7.36 | 4.87 | 41.700 |
| Mop bevel | A | 100 | 7.45 | 2.76 | 0.809 | 7.79 | 4.87 | 41.700 |
| Scrub | M | 100 | 21.80 | 0.00 | 0.000 | 3.91 | 2.18 | 43.200 |
| Scrub | E | 100 | 21.81 | 0.00 | 0.000 | 4.05 | 2.25 | 43.200 |
| Scrub | A | 100 | 21.81 | 0.00 | 0.000 | 4.81 | 2.24 | 43.200 |
| Load | M | 100 | 21.83 | 24.81 | 45.174 | 2.72 | 2.12 | 113.605 |
| Load | E | 100 | 21.81 | 26.65 | 45.108 | 2.74 | 2.31 | 113.605 |
| Load | A | 98 | 21.81 | 26.68 | 45.123 | 2.38 | 2.31 | 113.625 |
| Unload | M | 100 | 21.84 | 24.82 | 44.806 | 1.83 | 2.12 | 116.430 |
| Unload | E | 100 | 21.81 | 25.74 | 44.788 | 1.98 | 2.28 | 116.430 |
| Unload | A | 98 | 21.81 | 25.74 | 44.821 | 1.97 | 2.26 | 116.420 |
| Wash | M | 100 | 21.79 | 0.00 | 0.000 | 3.83 | 1.83 | 52.240 |
| Wash | E | 100 | 21.78 | 0.00 | 0.000 | 4.15 | 1.95 | 52.240 |
| Wash | A | 100 | 21.78 | 0.00 | 0.000 | 3.91 | 1.93 | 52.240 |

First counts successes without an extra observation. Gap is the
minimum monitored housing separation. The remaining columns are
independent maxima, including any available measurements from
the abort. Missing measurements on the veto remain blank in
the [complete table](unified.csv). On stop is accumulated time
at or beyond 3 mm transverse travel, independent of whether a
reaction force was present at every sample. It is a wear warning.

The tightest housing sample was 7.142 mm on
`unifiedstick-0295-702d0b7e`, above the 5 mm gate. The largest end-stop
reaction reached 26.68 N on `unifiedload-0207-be53a727`.
`unifiedload-0051-77153480` spent 45.174 s on the stop.
Use the [secondary spring comparison](float.md) to assess this
load. Zero mechanical flags leaves the wear question open.

## Repeated observations

| Attempt | Stage and missed check | Extra images | Outcome | Time s |
|---|---|---:|---|---:|
| `unifiedload-0200-04bdd509` | rackout=size+size | 1 | fail | 35.465 |
| `unifiedload-0276-299c0bdb` | rackout=size | 1 | pass | 113.605 |
| `unifiedunload-0225-2bfd476e` | transfer=size | 1 | pass | 116.280 |
| `unifiedunload-0248-e7c92a2d` | transfer=size | 1 | pass | 116.380 |

In the failed load the camera estimated 213.075 mm top height
at the tray, then 213.001 mm after the door opened. The small
plate template has a 220 mm nominal top and a 7 mm veto distance.
Both accepted observations are very close to that gate. Two size
checks failed after rack extension, at 35.465 s and before transfer.
Their rejected heights are absent from the historical log. Both
matched non-camera commands completed. Keep that stop in the
score. The new diagnostic below records the missing heights.

## Assists and replay

The floor tools use a passive rail and heel. The counter has
a calibrated work plane, cup and known free pad. The appliance
uses a manual sleeve, rack feature and V tray with one upright
disc. The wash uses two trays and an insert. Independently
qualify pickup from ordinary surfaces, hand-held tools, unfamiliar
kitchens and any transition between these operations.

Generate this report with `python -m scripts.unified_report`.
Repeat the stopped attempt with
`python -m robot.run replay unifiedload-0200-04bdd509`.
[Protocol](../paper/experiments.md) · [Development comparison](bridge.md).

## F28d · replay the rejected frames

For each repeated observation run the same scene again with
height recording enabled. Pair it with the next camera start.
All eight diagnostics reproduced the original assets, scores,
flags, retry counts and every pre-existing metric. The first
row per seed is the original image for the affected stage.
Truth is measured after the decision and unavailable to the controller.

| Seed | Stage | View | Top mm | True mm | Image bias mm | Shape bias mm | Margin mm | Check |
|---:|---|---:|---:|---:|---:|---:|---:|---|
| 61400 | rackout | 1 | 212.961 | 219.588 | -6.626 | -0.412 | -0.039 | size |
| 61400 | rackout | 2 | 212.985 | 219.588 | -6.603 | -0.412 | -0.015 | size |
| 61401 | rackout | 1 | 235.687 | 239.752 | -4.065 | -0.248 | 2.687 | ok |
| 61476 | rackout | 1 | 212.980 | 219.588 | -6.608 | -0.412 | -0.020 | size |
| 61476 | rackout | 2 | 213.009 | 219.588 | -6.579 | -0.412 | 0.009 | ok |
| 61477 | rackout | 1 | 235.662 | 239.752 | -4.090 | -0.248 | 2.662 | ok |
| 61525 | transfer | 1 | 232.713 | 239.866 | -7.153 | -0.134 | -0.287 | size |
| 61525 | transfer | 2 | 235.681 | 239.866 | -4.186 | -0.134 | 2.681 | ok |
| 61526 | transfer | 1 | 217.500 | 219.763 | -2.263 | -0.237 | 4.500 | ok |
| 61548 | transfer | 1 | 212.988 | 219.588 | -6.599 | -0.412 | -0.012 | size |
| 61548 | transfer | 2 | 213.001 | 219.588 | -6.587 | -0.412 | 0.001 | ok |
| 61549 | transfer | 1 | 235.686 | 239.752 | -4.066 | -0.248 | 2.686 | ok |

Top is the 99.3 percentile of accepted points above the surveyed base.
True is the geometric top from the cylinder transform. Image bias
subtracts true height from the estimate. Shape bias subtracts the
template diameter from true height. Negative margins fail the ±7 mm
check. In 5/5 rejected views the absolute camera error exceeded
the physical height error. Compare a direct silhouette fit with the
height quantile in a new development set. Do not relax the veto on
this evidence. These repeated runs add no independent trials.

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [unifiedstick](configs/unifiedstick.json) | [1](runs/unifiedstick.0000.jsonl) · [2](runs/unifiedstick.0001.jsonl) · [3](runs/unifiedstick.0002.jsonl) | 300 | 300 | 0 | 0 |
| [unifiedlevel](configs/unifiedlevel.json) | [1](runs/unifiedlevel.0000.jsonl) · [2](runs/unifiedlevel.0001.jsonl) · [3](runs/unifiedlevel.0002.jsonl) · [4](runs/unifiedlevel.0003.jsonl) | 300 | 300 | 0 | 3 |
| [unifiedbevel](configs/unifiedbevel.json) | [1](runs/unifiedbevel.0000.jsonl) · [2](runs/unifiedbevel.0001.jsonl) · [3](runs/unifiedbevel.0002.jsonl) | 300 | 300 | 0 | 0 |
| [unifiedpad](configs/unifiedpad.json) | [1](runs/unifiedpad.0000.jsonl) · [2](runs/unifiedpad.0001.jsonl) · [3](runs/unifiedpad.0002.jsonl) · [4](runs/unifiedpad.0003.jsonl) | 300 | 300 | 0 | 11 |
| [unifiedload](configs/unifiedload.json) | [1](runs/unifiedload.0000.jsonl) · [2](runs/unifiedload.0001.jsonl) · [3](runs/unifiedload.0002.jsonl) · [4](runs/unifiedload.0003.jsonl) | 300 | 299 | 0 | 3 |
| [unifiedunload](configs/unifiedunload.json) | [1](runs/unifiedunload.0000.jsonl) · [2](runs/unifiedunload.0001.jsonl) · [3](runs/unifiedunload.0002.jsonl) · [4](runs/unifiedunload.0003.jsonl) | 300 | 300 | 0 | 3 |
| [unifiedsink](configs/unifiedsink.json) | [1](runs/unifiedsink.0000.jsonl) · [2](runs/unifiedsink.0001.jsonl) · [3](runs/unifiedsink.0002.jsonl) | 300 | 300 | 0 | 0 |
| [sizesight](configs/sizesight.json) | [1](runs/sizesight.0000.jsonl) | 8 | 7 | 0 | 0 |
