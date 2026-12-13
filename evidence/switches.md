# F38u, w and x · release on different stick handles

![Diameter, marking and integration](figures/switches.svg)

All 144 completed simulated returns meet the operating
gates, 1.60 mm travel and 36 mm/s drive checks. The
stricter 1.50 mm comparison changes under registration
and time refinement. Keep the 24 N supported hold for
further trials. Measure the real button before inferring
tool compatibility.

## Which settings exercised the mark?

These tests use one prepared station, rail and parking
heel with the same stick motion and M1 motor. Faces are
full and the prior 14 × 44 mm stepped end. All use the
[24 N schedule](parkload.md). Cross 28 or 36 mm diameter,
±0.4 mm marking error, ±20 mm button position and 1,200
or 1,700 N/m switch stiffness at 4 and 8 kHz.

M is a known-state reference and E adds execution error.
Both bypass the synthetic detector. In E all 32 pairs
differing only in the mark reproduce identical assets,
measurements and decisions. The 16 added clock and M
checks also form eight exact pairs. Count these as 40
distinct settings and their repeats.

A estimates station pose from a synthetic depth view.
Only mode and identity fields change between E and A.
Among 32 A mark pairs, 0 have identical logged estimates,
0 have identical release histories and 0 match all metrics.
These compare recorded precision. All 64 acquire and
verify with one view at each end and no retries or
interventions. Start position error ranges from
1.014 to 1.664 mm. Peak heading error is 0.195°.
The largest absolute change in guarded travel is 0.1712 mm
between mark signs and 0.1344 mm between A and E.
The second contrast changes the state estimator as a whole.

| Mode | Diameter / error (mm) | Reserve /16 | Extra /16 | Peak guarded (mm) | Min held (mm) | Min contact (N) | Peak axis (mm/s) |
|---|---:|---:|---:|---:|---:|---:|---:|
| E | 28 / -0.4 | 16 | 16 | 1.460847 | 2.895 | 25.392 | 29.864 |
| E | 28 / +0.4 | 16 | 16 | 1.460847 | 2.895 | 25.392 | 29.864 |
| E | 36 / -0.4 | 16 | 15 | 1.507560 | 2.895 | 25.250 | 29.851 |
| E | 36 / +0.4 | 16 | 15 | 1.507560 | 2.895 | 25.250 | 29.851 |
| A | 28 / -0.4 | 16 | 13 | 1.528882 | 2.895 | 25.301 | 29.884 |
| A | 28 / +0.4 | 16 | 16 | 1.450649 | 2.895 | 25.311 | 29.878 |
| A | 36 / -0.4 | 16 | 10 | 1.566713 | 2.895 | 25.213 | 29.863 |
| A | 36 / +0.4 | 16 | 16 | 1.449469 | 2.895 | 25.335 | 29.864 |

Guarded travel takes the larger of the two switch peaks
outside the intended activation interval. Extra requires
≤1.50 mm. The hold check covers every integration tick
in the last 250 ms before release, with the lower request
at 36 N. All runs activate the switch and finish at zero.
Across all 144 the peak spring is 35.515 N, maximum
wrist moment 4.850 N·m and peak slip 3.249 mm.
Worst registered return `switchauto-0026-a3613cd4` leaves
0.0333 mm to the development threshold with the step pad,
36 mm handle, -0.4 mm marking error, +20 mm offset
and 1,200 N/m switch at 4 kHz.

## A small margin depends on integration rate

Keep both signs on the 36 mm, −20 mm, 1,200 N/m start.
Below each cell gives the measured opening travel after
170 ms plus one integration tick. Each mark repeat agrees
exactly. The 16 kHz cases preserve the control clocks.

| Mode | Face | 4 kHz (mm) | 8 kHz | 16 kHz | Change 4→8 / 8→16 (mm) |
|---|---|---:|---:|---:|---:|
| M | Full | 0.728750 | 0.713494 | 0.730033 | -0.015256 / +0.016539 |
| M | Step | 0.724866 | 0.713819 | 0.726098 | -0.011047 / +0.012279 |
| E | Full | 1.490032 | 1.493087 | 1.491909 | +0.003055 / -0.001178 |
| E | Step | 1.507560 | 1.492264 | 1.499620 | -0.015296 / +0.007356 |

The stepped E route exceeds the extra comparison at
4 kHz and recovers it at both finer settings. Under M
the opening command arrives at 0 ms and the sampled
spring force first reverses at 152.5 ms. Under E the
request arrives at 25 ms with reversal at 182.5 ms.
Other execution differences coexist. This comparison
cannot isolate a pure 25 ms effect or exclude intervening
oscillations. Recheck the worst A start on the wider
finger before treating either margin as repeatable.

[144 motions](switches.csv) · [Station code](../robot/stand.py) ·
[Protocol](../paper/experiments.md). Rebuild with `python -m scripts.switch_report`.

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [switchcorners](configs/switchcorners.json) | [1](runs/switchcorners.0000.jsonl) · [2](runs/switchcorners.0001.jsonl) · [3](runs/switchcorners.0002.jsonl) · [4](runs/switchcorners.0003.jsonl) | 64 | 64 | 0 | 0 |
| [switchref](configs/switchref.json) | [1](runs/switchref.0000.jsonl) | 16 | 16 | 0 | 8 |
| [switchauto](configs/switchauto.json) | [1](runs/switchauto.0000.jsonl) · [2](runs/switchauto.0001.jsonl) · [3](runs/switchauto.0002.jsonl) · [4](runs/switchauto.0003.jsonl) | 64 | 64 | 0 | 5 |
