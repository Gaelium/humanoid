# F2d and F3 · drive choice and directional repeatability

Compare the [two costed configurations](../hardware/BOM.md). Nominal drives use estimated
output limits. See [registry](../paper/experiments.md).

| Development condition | Belt | CAN |
|---|---:|---:|
| [Nominal motion screens](runs/sizing.0000.jsonl) | 9/9 | 9/9 |
| [Stress screens](runs/sizing.0000.jsonl) | 3/9 | 5/9 |
| [Prepared floor strokes](runs/floordrives.0000.jsonl) | 4/7 | 5/7 |
| [Initial reversal tests](runs/precision.0000.jsonl) | 2/4 | 2/4 |
| [Direct correction](runs/centering.0000.jsonl) | 0/4 | 1/4 |
| [Filtered correction](runs/filtered.0000.jsonl) | 4/4 | 4/4 |

## Stick force and timing · belt

Numbers are maximum RMS demand divided by assumed rating. Bold means every gate passed.

| Duration | High hand | 10 N | 15 N | 20 N |
|---|---|---|---|---|
| 10.05 s | Left | **0.690** | 1.011 | 1.264 |
| 10.05 s | Right | **0.697** | **0.964** | 1.140 |
| 13.40 s | Left | **0.663** | **0.970** | 1.224 |
| 13.40 s | Right | **0.676** | **0.932** | 1.114 |
| 16.75 s | Left | **0.639** | **0.931** | 1.192 |
| 16.75 s | Right | **0.660** | **0.905** | 1.086 |

## F3b-1 · fresh position resets

Each reset comprises 20 opposite-direction approaches with a 0.5 kg load and
alternating ±6 N. The belt controller receives delayed, noisy, quantized
relative position, with no external wrench feedforward. Interval unit is
the reset. No retries, interventions or exclusions. This does not test image
detection, dish retention, collisions during transfer or heat.

| Observation | Pass | Wilson 95% | Worst opposed mm | Worst error mm | Settling s | Drift mm |
|---|---|---|---:|---:|---:|---:|
| Nominal | 50/50 | 92.9%–100.0% | 1.368 | 1.385 | 0.230 | 0.109 |
| Stress | 50/50 | 92.9%–100.0% | 1.753 | 1.891 | 0.315 | 0.130 |
| Pooled | 100/100 | 96.3%–100.0% | 1.753 | 1.891 | 0.315 | 0.130 |

Worst final error in `holdposition-0045-3c38a178`. [Held-out rows](runs/holdposition.0000.jsonl),
[force sweep](runs/duty.0000.jsonl), [analysis](../scripts/drive_report.py).
