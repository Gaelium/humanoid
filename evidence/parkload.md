# F38r and t · ease the parked grip before opening

![Paired release](figures/parkload.svg)

Keep a 24 N upper request on the supported stick for the next
test. All 192 simulated returns met the original gates, the
continuous hold test and both development limits. The largest
travel was 1.402365 mm on E 198 at 8 kHz
(`parkall-0150-85c780c3`). Peak shaft or slider speed was 29.940 mm/s,
peak spring load 35.145 N. These are repeated
development starts with a rail, heel and simulated switch.

## A change in stored load

On the final pause the upper request falls smoothly from 36 N
between 250 and 100 ms before release. The regulator ceiling is
still 31.5 N. Lower demand stays at 36 N. The drive continues to
close until the same delayed opening packet at +25 ms on E.
The control reproduces eight [F38q](release_grid.md) traces exactly
after removing the new hold observer. The next 16 trials vary
only upper demand. Reversal uses 2.5 ms samples of spring force.
The +170 ms guard precedes the first reversed force in all 24.

| Upper request (N) | Final spring (N) | Reversal (ms) | Travel at guard (mm) | Peak (mm/s) | ≤1.50 mm and ≤36 mm/s |
|---:|---:|---:|---:|---:|---:|
| 36 | 32.231–32.234 | 195.000–197.500 | 1.505–1.609 | 29.430 | 0/8 |
| 24 | 25.992–26.495 | 182.500–185.000 | 1.211–1.402 | 29.802 | 8/8 |
| 18 | 18.344–18.819 | 172.500–177.500 | 1.077–1.308 | 30.283 | 8/8 |

Both reductions qualified. The smaller change in command
was repeated on eight seeds, M reference, E execution and A
synthetic registration, two pads, two motors and two time steps.
All eight overlapping records matched the diagnostic metrics
exactly after removing the release trace. Each hold includes
1,000 or 2,000 integration steps. The smallest button travel
was 2.892 mm against a 2 mm activation proxy,
and the least reaction on either upper pad was 23.946 N.
All ended at zero travel. No retries or interventions.

| Mode | Runs | Max early (mm) | Max late (mm) | Grip slip (mm) | Wrist (N m) | Min tip margin (mm) | Max park error (mm) |
|---|---:|---:|---:|---:|---:|---:|---:|
| M | 64 | 1.245 | 0.700 | 3.426 | 4.793 | 70.366 | 2.267 |
| E | 64 | 1.306 | 1.402 | 3.456 | 4.795 | 72.066 | 2.356 |
| A | 64 | 1.385 | 1.389 | 3.459 | 4.990 | 68.902 | 3.560 |

The maximum early or late reading fell in 86 runs and
was unchanged in 105. `parkall-0068-7713b596` rose
from 1.370773 to 1.389485 mm. Changing time step
moved the worst reading by up to 0.070246 mm.
The decision agrees at both rates. Grip slip, path, end error and
peak drag were unchanged. Final parking error changed by at most
0.012382 mm and 0.005487 degrees.
Probe handle diameter, marking error, button position and stiffness
next. The household switch curve and physical jaw remain unmeasured.

## Recorded repeats

Two full returns and two 10× slow close views retain the original
8 kHz dynamics, source IDs and outcomes. On E 196 the first
guard frame at +170.000 ms uses travel at +170.125 ms.
The values are 1.609362 and 1.398456 mm.
The moving image illustrates contact. The switch coordinate
supplies the measurement. Repeats add no independent trials.

[Trace pairs](parkload.csv) · [Regression](parkall.csv) ·
[Camera index](switchfilm.json) · [Edit and replay](../video/switch.md).
Rebuild with `python -m scripts.park_report`.

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [parkload](configs/parkload.json) | [1](runs/parkload.0000.jsonl) · [2](runs/parkload.0001.jsonl) | 24 | 24 | 0 | 0 |
| [parkall](configs/parkall.json) | [1](runs/parkall.0000.jsonl) · [2](runs/parkall.0001.jsonl) · [3](runs/parkall.0002.jsonl) · [4](runs/parkall.0003.jsonl) · [5](runs/parkall.0004.jsonl) · [6](runs/parkall.0005.jsonl) · [7](runs/parkall.0006.jsonl) · [8](runs/parkall.0007.jsonl) | 192 | 192 | 0 | 24 |
| [switchfilm](configs/switchfilm.json) | [1](runs/switchfilm.0000.jsonl) | 4 | 4 | 0 | 0 |
