# F38n and q · parked switch sensitivity

![Two simulation rates](figures/release_grid.svg)

The same Early spring with a 24 mm/s opening request clears
all 192 operating checks. It misses the development reserve once.
The full M1 pad on E 196, `pressbroad-0148-67c313e0`, leaves
1.609362 mm at 8 kHz. This leaves 0.191 mm
to the 1.80 mm fast gate. All final button readings are zero.
A terminal score alone would discard the difference.

Eight starts cross three modes, two pad shapes and two motor
models on the assisted stick return. M uses reference commands.
E includes execution noise. A adds synthetic registration and
verification. All use a rail, heel and simulated trigger. The
two integration rates share every scheduled command. Twelve
prior traces in [F38m](trigger.md) and eight new ones in F38q
match exactly after dropping only the separation observer.

| Mode | kHz | Reserve | Fast before / after (mm) | Sampled before / after (mm) | Wrist (N m) | Tip min (mm) | Wheel slip (mm) | Park mm / degrees |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| M | 4 | 32/32 | 1.2450 / 0.8898 | 1.2450 / 0.8898 | 4.793 | 70.4 | 0.264 | 2.2582 / 2.0507 |
| M | 8 | 32/32 | 1.2446 / 0.9155 | 1.2446 / 0.9155 | 4.767 | 70.4 | 0.250 | 2.2621 / 2.0511 |
| E | 4 | 32/32 | 1.3055 / 1.5175 | 1.3055 / 1.5175 | 4.765 | 72.1 | 0.290 | 2.3377 / 2.1355 |
| E | 8 | 31/32 | 1.3059 / 1.6094 | 1.3059 / 1.6094 | 4.795 | 72.1 | 0.263 | 2.3441 / 2.1373 |
| A | 4 | 32/32 | 1.3786 / 1.4749 | 1.3778 / 1.4749 | 4.990 | 68.9 | 0.291 | 3.5409 / 2.5000 |
| A | 8 | 32/32 | 1.3851 / 1.4776 | 1.3850 / 1.4776 | 4.834 | 69.0 | 0.266 | 3.5498 / 2.4993 |

All travel entries show maxima. Grip drift reaches
3.459 mm, with no logged grip loss. The smallest
floor contact fraction is 0.9984 overall and 0.9917
in a single phase. Peak duty ratios are 0.640 overall
and 0.881 during the stroke. Arm speed reaches
61.45% of the assumed limit. Shaft and slide speeds reach
29.541 and 29.181 mm/s. Peak spring load is
35.145 N. [All 192](release_grid.csv) include prior IDs and
flags for 128 matched Staged and Middle controls. The remaining
64 fine E and A cases have no such prior pair.

## More speed at fixed delay

On seed 41095 every E opening request first arrives at 25 ms.
F38q keeps the original guard and asks for an extra 0.10 mm of
room before spending another full regression on faster motion.

| mm/s | At most 1.50 mm and 36 mm/s | Peak travel (mm) | Worst case | Peak speed (mm/s) |
|---|---:|---:|---|---:|
| 24 | 0/8 | 1.609362 | E 196 at 8 kHz | 29.430 |
| 25 | 5/8 | 1.578002 | E 196 at 8 kHz | 30.498 |
| 26 | 6/8 | 1.564169 | E 198 at 8 kHz | 31.268 |

### E 196 · same return, two integration clocks

| mm/s | kHz | Shaft change (mm) | Mean rack change (mm) | Guide (mm) | Spring (N) | Button (mm) | Unloaded (ms) |
|---:|---:|---:|---:|---:|---:|---:|---:|
| 24 | 4 | 2.726975 | 0.817626 | 2.026123 | -0.361450 | 1.515636 | 195.0 |
| 24 | 8 | 2.724023 | 0.817441 | 2.029986 | -0.358786 | 1.609362 | 195.0 |
| 25 | 4 | 2.773944 | 0.844863 | 2.025131 | -0.301061 | 1.568968 | 187.5 |
| 25 | 8 | 2.770081 | 0.843876 | 2.026907 | -0.303962 | 1.578002 | 190.0 |
| 26 | 4 | 2.801303 | 0.864161 | 2.019482 | -0.286265 | 1.450063 | 185.0 |
| 26 | 8 | 2.798186 | 0.861358 | 2.024237 | -0.278216 | 1.552361 | 185.0 |

States are recorded at 170 ms plus one tick. Loads are evaluated
at the beginning of the step. Unloading is the first nonnegative
spring sample on the 2.5 ms trace. At 24 mm/s the change in
rack displacement differs by under 0.001 mm between grids.
Button position differs by 0.094 mm. At 25 mm/s E 196 actually
leaves more travel at 4 kHz. A shared command clock does not
give converged switch contact. A smaller timestep and physical
switch curve would be needed to resolve the residual.

Keep the 24 mm/s command and test easing the upper grip only
after returning to the stand. Neither faster speed qualified.
This remains a development test. Household vacuum fit and the
[physical spring](cell.md) are unverified.

[All 24 traces](release_edge.csv) include the matched IDs.
Regenerate with `python -m scripts.release_grid`.

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [pressbroad](configs/pressbroad.json) | [1](runs/pressbroad.0000.jsonl) · [2](runs/pressbroad.0001.jsonl) · [3](runs/pressbroad.0002.jsonl) · [4](runs/pressbroad.0003.jsonl) · [5](runs/pressbroad.0004.jsonl) · [6](runs/pressbroad.0005.jsonl) · [7](runs/pressbroad.0006.jsonl) | 192 | 192 | 0 | 20 |
| [pressedge](configs/pressedge.json) | [1](runs/pressedge.0000.jsonl) · [2](runs/pressedge.0001.jsonl) | 24 | 24 | 0 | 0 |
