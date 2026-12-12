# F5 · pressure, contact travel and object avoidance

Development trials with an initially free counter implement and an upright
free cylinder. Counts require all registered gates from acquisition to
retreat. Fractions show group minima. Last three columns are maxima.
Peak load uses 25 ms means. Duty divides RMS effort by the design limit.
Cup displacement includes any fall. A tipped vessel is a failure even if
the pad still sweeps the work area.

## Surface and approach

| Group | Pass | In band | Area | Edge | Corner | Peak N | Cup mm | Duty |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| [Fixed height](runs/counter.0000.jsonl) | 0/6 | 29.0% | 50.1% | 43.1% | 0.0% | 10.98 | 0.19 | 0.490 |
| [Wrist trim](runs/counter.0000.jsonl) | 6/6 | 97.1% | 99.8% | 98.9% | 72.2% | 12.48 | 0.19 | 0.443 |
| [220 N/m](runs/stiffpad.0000.jsonl) | 7/16 | 96.0% | 99.8% | 98.7% | 63.9% | 13.05 | 0.19 | 0.450 |
| [480 N/m](runs/stiffpad.0000.jsonl) | 8/16 | 95.3% | 99.8% | 98.7% | 66.7% | 13.22 | 0.19 | 0.452 |

## Obstructed path

| Group | Pass | In band | Area | Edge | Corner | Peak N | Cup mm | Duty |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| [Fixed, straight](runs/vessel.0000.jsonl) | 0/2 | 29.7% | 54.9% | 43.3% | 0.0% | 10.98 | 2270.33 | 0.482 |
| [Fixed, detour](runs/vessel.0000.jsonl) | 0/2 | 17.5% | 56.5% | 43.0% | 0.0% | 10.98 | 1538.49 | 0.494 |
| [Feedback, straight](runs/vessel.0000.jsonl) | 0/2 | 89.4% | 89.6% | 81.3% | 63.9% | 12.48 | 2231.15 | 0.442 |
| [Feedback, detour](runs/vessel.0000.jsonl) | 0/2 | 98.0% | 90.9% | 83.8% | 66.7% | 12.75 | 290.30 | 0.432 |

## Handle height test

A straight pass still meets the cup at every height. The gap is the
nearest of the palm, upper arm and forearm before any strike. The
pad and fingers are scored separately for contact. Use a 10 mm margin
for height selection. Peak wrist is the norm of the reaction moment.

| Grip mm | Straight | Detour | Detour gap mm | Detour peak N m |
|---|---:|---:|---:|---:|
| 93 | 0/2 | 0/2 | -0.09 | 1.39 |
| 150 | 0/2 | 2/2 | 6.34 | 1.74 |
| 165 | 0/2 | 2/2 | 20.47 | 1.85 |
| 185 | 0/2 | 2/2 | 40.25 | 1.96 |

[Source](runs/handle.0000.jsonl). Grip raised to 165 mm for the
following 660 mm deep counter runs, including ±6 mm height errors.

| Group | Pass | In band | Area | Edge | Corner | Peak N | Cup mm | Duty |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| [No obstacle](runs/raisedpad.0000.jsonl) | 32/32 | 95.2% | 99.7% | 98.4% | 66.7% | 13.31 | 0.19 | 0.448 |
| [First detour](runs/detour.0000.jsonl) | 19/32 | 96.5% | 92.0% | 85.8% | 66.7% | 13.31 | 0.63 | 0.469 |

## Obstacle detour revisions

| Group | Pass | In band | Area | Edge | Corner | Peak N | Cup mm | Duty |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| [Left only](runs/skirt.0000.jsonl) | 32/32 | 96.4% | 91.4% | 85.1% | 66.7% | 13.31 | 0.19 | 0.468 |
| [Symmetric](runs/skirt.0000.jsonl) | 32/32 | 97.4% | 96.2% | 89.8% | 66.7% | 13.31 | 0.19 | 0.468 |
| [Longer strokes](runs/skirt.0000.jsonl) | 32/32 | 97.0% | 96.2% | 91.7% | 77.8% | 13.11 | 0.19 | 0.463 |

Whole-zone coverage counts the area under the cup as missed.
The accessible-area column below removes only a 50 mm circle.
Gap refers to the pad backing. A missed corner remains a failure.

| Route | Minimum accessible | Maximum drift mm | Least backing gap mm |
|---|---:|---:|---:|
| Left only | 93.7% | 5.87 | 13.33 |
| Symmetric | 98.6% | 5.94 | 13.34 |
| Longer strokes | 98.6% | 5.98 | 13.42 |

## Recheck at 610 mm depth with the revised detour

| Group | Pass | In band | Area | Edge | Corner | Peak N | Cup mm | Duty |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| [Extended strokes](runs/nominalpad.0000.jsonl) | 12/12 | 98.1% | 96.3% | 92.1% | 88.9% | 12.65 | 0.19 | 0.433 |

The [spatial comparison](figures/counter.svg) uses the binary
coverage array stored in each eligible row. Decode the packed bits with
[the report generator](../scripts/counter_report.py). Mechanics only.
No claim of actual dirt removal or a fluid calculation.
