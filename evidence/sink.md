# F9 · wash, rinse and drain

Simulated wet discs between two sprung rails. Both sides require
modeled contact. Bristle reach and rinse are geometric estimates.
Each pass includes transfer, release and retreat. The extra 90% column
requires a pass plus at least 90% on both faces and rinse. Brush
and rinse show the worst coverage, force and slip the highest value.
Flags overlap. All screens start with one upright disc.

## Pinch and duration

| Change | Pass | ≥90% | Brush | Rinse | Rail N | Drift mm | Failure flags |
|---|---:|---:|---:|---:|---:|---:|---|
| [+19 mm · 700 N/m](runs/sinkgrid.0000.jsonl) | 2/4 | 0/4 | 79.2% | 92.1% | 14.54 | 13.47 | slip ×2 |
| [+19 mm · 450 N/m](runs/sinkgrid.0000.jsonl) | 2/4 | 0/4 | 79.2% | 92.1% | 14.54 | 13.26 | slip ×2 |
| [+24 mm · 700 N/m](runs/sinkgrid.0000.jsonl) | 3/4 | 0/4 | 77.7% | 92.1% | 14.21 | 10.87 | slip ×1 |
| [+24 mm · 450 N/m](runs/sinkgrid.0000.jsonl) | 3/4 | 0/4 | 76.6% | 92.1% | 14.21 | 10.91 | slip ×1 |
| [+24 mm · 1 down/up](runs/brushpass.0000.jsonl) | 2/2 | 0/2 | 76.6% | 92.5% | 13.02 | 9.58 | — |
| [+24 mm · 2 down/up](runs/brushpass.0000.jsonl) | 1/2 | 0/2 | 79.2% | 92.9% | 13.02 | 10.87 | slip ×1 |
| [+28 mm · 1 down/up](runs/brushpass.0000.jsonl) | 1/2 | 0/2 | 73.9% | 92.1% | 13.63 | 7.75 | wash ×1 |
| [+28 mm · 2 down/up](runs/brushpass.0000.jsonl) | 2/2 | 0/2 | 79.2% | 92.5% | 13.63 | 8.81 | — |
| [+32 mm · 1 down/up](runs/brushpass.0000.jsonl) | 1/2 | 0/2 | 73.9% | 92.1% | 13.25 | 5.67 | wash ×1 |
| [+32 mm · 2 down/up](runs/brushpass.0000.jsonl) | 2/2 | 0/2 | 79.2% | 92.1% | 13.25 | 6.88 | — |
| [+24 mm · two passes, ratio 40](runs/brushpass.0000.jsonl) | 1/2 | 0/2 | 79.2% | 92.5% | 13.13 | 10.94 | slip ×1 |

The two-pass +24 mm comparison repeats the low-friction 700 N/m
cells from the first grid. Count the repeated cells only once.
Increasing the grip height reduces the supported rim overlap. The
32 mm command leaves a nominal 20 mm before any slip.

## Lowering the clean tray

Distances are the nominal rim height above the brush axis at the
bottom of the pass. All motions in this section limit the commanded
loaded descent to 110 mm/s. The early trials start with rinse on.
The last three rows require contact with a spring-return button.

| Change | Pass | ≥90% | Brush | Rinse | Rail N | Drift mm | Failure flags |
|---|---:|---:|---:|---:|---:|---:|---|
| [Original tray · 70 mm](runs/deepbrush.0000.jsonl) | 4/4 | 0/4 | 76.6% | 92.1% | 11.47 | 7.35 | — |
| [Original tray · 50 mm](runs/deepbrush.0000.jsonl) | 4/4 | 1/4 | 86.5% | 92.1% | 10.86 | 7.45 | — |
| [Original tray · 43 mm](runs/deepbrush.0000.jsonl) | 0/4 | 0/4 | 88.7% | 92.1% | 10.61 | 7.50 | collision ×4, tip ×4 |
| [Original tray · 38 mm](runs/deepbrush.0000.jsonl) | 0/4 | 0/4 | 90.8% | 92.1% | 10.38 | 7.63 | collision ×4, tip ×4 |
| [Lower tray · 70 mm](runs/drytray.0000.jsonl) | 4/4 | 0/4 | 76.6% | 92.1% | 11.47 | 7.41 | — |
| [Lower tray · 50 mm](runs/drytray.0000.jsonl) | 4/4 | 1/4 | 86.5% | 92.1% | 10.86 | 7.52 | — |
| [Lower tray · 43 mm](runs/drytray.0000.jsonl) | 4/4 | 4/4 | 90.8% | 92.1% | 10.69 | 7.61 | — |
| [Lower tray · 38 mm](runs/drytray.0000.jsonl) | 4/4 | 4/4 | 92.9% | 92.1% | 10.47 | 7.64 | — |
| [Button, direct approach](runs/rinsevalve.0000.jsonl) | 0/4 | 0/4 | 92.9% | 92.1% | 10.35 | 7.64 | collision ×4 |
| [Button, side approach · 1 ms](runs/valvecheck.0000.jsonl) | 4/4 | 4/4 | 92.9% | 92.1% | 10.35 | 7.62 | — |
| [Button, side approach · 0.5 ms](runs/valvecheck.0000.jsonl) | 4/4 | 4/4 | 92.9% | 91.3% | 10.37 | 6.13 | — |

## Rinse control by the second hand

The direct route achieved flow but struck the basin. Valve motion is
passive. The last column is the residual travel one second or more
after the end of rinse. Sensor fidelity and leakage remain untested.

| Final ID | g | μ | Grip drift mm | Peak button N | Flow fraction | Residual mm |
|---|---:|---:|---:|---:|---:|---:|
| valvecheck-0000-31f888a5 | 250 | 0.3 | 3.42 | 10.88 | 100.0% | 0.0000 |
| valvecheck-0001-953f57c1 | 600 | 0.3 | 3.84 | 10.84 | 100.0% | 0.0000 |
| valvecheck-0002-1d11f349 | 250 | 0.15 | 6.99 | 10.88 | 100.0% | 0.0000 |
| valvecheck-0003-a13fba3c | 600 | 0.15 | 7.62 | 10.84 | 100.0% | 0.0000 |
| valvecheck-0004-c032d4d2 | 250 | 0.3 | 2.40 | 10.85 | 100.0% | 0.0000 |
| valvecheck-0005-7b409a84 | 600 | 0.3 | 3.39 | 10.81 | 100.0% | 0.0000 |
| valvecheck-0006-558ed37e | 250 | 0.15 | 5.60 | 10.85 | 100.0% | 0.0000 |
| valvecheck-0007-66ce577b | 600 | 0.15 | 6.13 | 10.81 | 100.0% | 0.0000 |

## Static diagnostic, no brushing

Same pickup and free disc, then 40 s stationary. The friction ratio
control changes the numerical impedance. Actual material friction
is the separate μ column. The last 30 s change is omitted for a
dropped item. The reported normal is the median weaker pad force.

| [Case](runs/gravity.0000.jsonl) | Step ms | Impedance | g | μ | Pad N | Max drift mm | Last 30 s mm | Result |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| 0 | 1 | 8 | 250 | 0.15 | 35.71 | 10.53 | 6.29 | fail |
| 1 | 1 | 8 | 600 | 0.15 | 35.87 | 7.86 | 5.17 | pass |
| 2 | 1 | 8 | 600 | 0.06 | 0.00 | 154.21 | — | fail |
| 3 | 1 | 40 | 250 | 0.15 | 35.75 | 10.54 | 6.93 | fail |
| 4 | 1 | 40 | 600 | 0.15 | 35.87 | 7.58 | 4.99 | pass |
| 5 | 1 | 40 | 600 | 0.06 | 0.00 | 147.46 | — | fail |
| 6 | 0.5 | 8 | 250 | 0.15 | 35.74 | 4.79 | 3.52 | pass |
| 7 | 0.5 | 8 | 600 | 0.15 | 35.87 | 3.67 | 2.64 | pass |
| 8 | 0.5 | 8 | 600 | 0.06 | 0.00 | 147.45 | — | fail |
| 9 | 0.5 | 40 | 250 | 0.15 | 35.74 | 6.32 | 4.64 | pass |
| 10 | 0.5 | 40 | 600 | 0.15 | 35.88 | 2.90 | 2.25 | pass |
| 11 | 0.5 | 40 | 600 | 0.06 | 0.00 | 154.20 | — | fail |

All four overloaded controls lost the plate. At μ = 0.15 the lighter
plate failed both 1 ms holds and passed both 0.5 ms holds. A
modeled slip flag alone cannot determine real wet friction or creep.
Compare a marked wet plastic rim in fixed pads at measured load.

[Figure](figures/sink.svg) · [Fixture and limitations](../design/sink.md) · [Analysis](../scripts/sink_report.py)
