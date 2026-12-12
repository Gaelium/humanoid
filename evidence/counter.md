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

The [spatial comparison](figures/counter.svg) uses the binary
coverage array stored in each eligible row. Decode the packed bits with
[the report generator](../scripts/counter_report.py). Mechanics only.
No claim of actual dirt removal or a fluid calculation.
