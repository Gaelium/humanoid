# F4 · transfer between two upright slots

Updated for the [contact-index correction](../paper/experiments.md).
Links use v2 rows. All 202 motion outcomes and non-reaction metrics
are checked against the originals. Do not pool those duplicates.
Discard the original reaction column. Video overlays did not use it.

Development grids. All plates start in the source slot with the hand open.
Each direction uses a fresh reset. Door open and rack fixed. Unmodeled
liquid, rim curvature, breakage and surface condition limit interpretation.
The stricter column additionally requires 1.30× static grip reserve.
Counts in the last column overlap. All attempts included.

| Stage | Load | Unload | With reserve, both | Three most frequent events |
|---|---:|---:|---:|---|
| [Palm below edge](runs/dishv2.0000.jsonl) | 0/9 | 0/9 | 0/18 | 18 collision, 18 slip, 17 tip |
| [Raised 50 mm](runs/rimv2.0000.jsonl) | 0/9 | 0/9 | 0/18 | 18 slip, 16 seated, 16 placement |
| [Lowered tray](runs/lowtrayv2.0000.jsonl) | 0/9 | 0/9 | 0/18 | 18 slip, 15 seated, 15 placement |
| [Closer roll stops](runs/stopsv2.0000.jsonl) | 0/9 | 0/9 | 0/18 | 18 slip, 17 seated, 17 placement |
| [Collision methods](runs/dishcontactv2.0000.jsonl) | 8/16 | 8/16 | 16/32 | 16 slip, 14 seated, 13 placement |
| [Distributed contact](runs/platesv2.0000.jsonl) | 9/9 | 9/9 | 16/18 | — |
| [Low friction](runs/wetv2.0000.jsonl) | 16/16 | 16/16 | 24/32 | — |
| [One stop setting](runs/fixedslotv2.0000.jsonl) | 16/16 | 16/16 | 24/32 | — |
| [Overload](runs/overwetv2.0000.jsonl) | 2/8 | 2/8 | 2/16 | 12 slip, 12 collision, 12 grip |

## Contact model

All rows here use the 850 mm tray. The geometric proxy and contact option
are crossed with timestep, direction and mass. Statistics are across all
eight rows per group. Very large drift includes dropped or missed pieces.

| Disc | Contact | Pass | Median drift mm | Peak spin rad/s | Peak gap loss mm |
|---|---|---:|---:|---:|---:|
| cylinder | Default | 0/8 | 176.35 | 19.50 | 12.132 |
| cylinder | Multiple | 8/8 | 0.94 | 0.09 | 0.200 |
| mesh | Default | 0/8 | 254.25 | 14.08 | 10.589 |
| mesh | Multiple | 8/8 | 5.31 | 1.94 | 0.827 |

## One stop setting · μ = 0.15

Worst values across steps of 0.5 or 1 ms and ±3 mm source offsets.
Force reports the lowest 5th percentile of the weaker contact normal
during crossing. Duty is actuator RMS divided by assumed continuous limit.

| Direction | kg | Static ratio | Drift mm | Impact m/s | Force N | Wrist N m | Duty | Tip mm |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| load | 0.22 | 5.004 | 6.867 | 0.037 | 35.107 | 1.312 | 0.509 | 78.223 |
| load | 0.25 | 4.404 | 6.643 | 0.037 | 35.163 | 1.198 | 0.512 | 78.252 |
| load | 0.60 | 1.835 | 3.447 | 0.026 | 35.353 | 1.762 | 0.547 | 78.316 |
| load | 0.90 | 1.223 | 3.868 | 0.029 | 35.500 | 2.628 | 0.587 | 78.234 |
| unload | 0.22 | 5.004 | 6.890 | 0.058 | 35.136 | 1.180 | 0.616 | 74.568 |
| unload | 0.25 | 4.404 | 6.643 | 0.056 | 35.184 | 1.110 | 0.619 | 74.454 |
| unload | 0.60 | 1.835 | 3.497 | 0.041 | 35.321 | 1.454 | 0.656 | 75.519 |
| unload | 0.90 | 1.223 | 3.987 | 0.047 | 35.549 | 2.287 | 0.687 | 76.329 |

## Overload

| Grip ratio | Pass | Range of drift mm |
|---|---:|---:|
| 0.471 | 0/2 | 700.5–809.3 |
| 0.652 | 0/2 | 700.3–809.6 |
| 0.707 | 0/4 | 700.1–809.3 |
| 0.979 | 0/4 | 689.6–821.3 |
| 1.060 | 2/2 | 6.5–6.5 |
| 1.468 | 2/2 | 4.5–4.5 |

## Selected sources

The matched 600 g cylinder comparison at 1 ms, lower median drift among
successful fixed-stop loads, its unload condition and the 900 g / 0.12
overload at full squeeze. [Protocol](../paper/experiments.md) and
[analysis](../scripts/dish_report.py).

* `python -m robot.run replay dishcontactv2-0001-ea3c91fb`
* `python -m robot.run replay dishcontactv2-0005-9d5853df`
* `python -m robot.run replay fixedslotv2-0008-3c016a9d`
* `python -m robot.run replay fixedslotv2-0024-77f5ad59`
* `python -m robot.run replay overwetv2-0007-7e9726d5`
