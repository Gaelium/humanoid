# F39y · a passive check for slide creep

![Predicted slide travel](figures/tilt.svg)

At 5° of inclination the hard law predicts zero travel.
Finite impedance gives more than 1.5 mm even on the
lighter assembly. A passive, captive carriage filmed beside
a stationary scale could distinguish those predictions.
No physical trial was performed.

## Signed travel from 0.25 to 2.25 s

Positive direction only below. Reverse the slope to test
the opposite direction. Both pinned MuJoCo versions and
both integration rates (8 and 48 kHz) give the same net
motion to the precision shown. Level controls repeat at
each orientation. The last column includes an illustrative
±1 g moving mass, ±0.1° angle and ±20 ms at each reading.
It excludes image measurement error and variation of the
friction parameters.

| Moving mass (g) | Angle | Gravity along guide (N) | Hard (mm) | Soft (mm) | Soft range (mm) |
|---:|---:|---:|---:|---:|---|
| 110.677 | 0° | 0.00000 | 0 | 0.00000 | -0.032 to 0.032 |
| 110.677 | 5° | 0.09463 | 0 | 1.54053 | 1.478 to 1.605 |
| 110.677 | 10° | 0.18854 | 0 | 3.06934 | 2.974 to 3.166 |
| 113.260 | 0° | 0.00000 | 0 | 0.00000 | -0.032 to 0.032 |
| 113.260 | 5° | 0.09684 | 0 | 1.54570 | 1.483 to 1.610 |
| 113.260 | 10° | 0.19294 | 0 | 3.07963 | 2.984 to 3.176 |

The guide is unpowered and unconstrained along one axis
apart from damping and dry friction. Use the masses inferred
from [the proposed assembly](end64.md). Under the hard law,
the static threshold exceeds the applied load. Under the
alternative law and below saturation the scalar equation is
m dv/dt = 0.1 m g sin θ − (1.8 + 0.9 m b) v, with
b = 2 / (0.95 × 0.020 s). Integrate from rest, keeping
the initial transient. Compare a second scalar update with
native positions on every step and both with the continuous
limit for the two-second displacement. Across all 48 runs
the worst native versus scalar position discrepancy is
0.000170 µm. Computed agreement cannot bound true friction.
Small angle errors, seal drag, a release impulse or
unmodeled preloading could invalidate both predictions.

[Passive protocol and private worksheet](../hardware/slide.md) ·
[48 simulations](tilt.csv) · [Why force matters](pinport.md).
Rebuild with `python -m scripts.tilt_report`.

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [tiltthree](configs/tiltthree.json) | [1](runs/tiltthree.0000.jsonl) | 24 | 24 | 0 | 0 |
| [tiltfour](configs/tiltfour.json) | [1](runs/tiltfour.0000.jsonl) | 24 | 24 | 0 | 0 |
