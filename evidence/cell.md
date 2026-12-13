# Early pickup, physical stops and calibration

![Travel reserves and the force envelope](figures/cell.svg)

The only layout to meet the original package and calibration screen
is the Middle control. An earlier pickup in the same hub would run
out of coil travel. A shorter stop and new test spacing restore four
test loads across 128 modeled corners. The denser sweep still fails
at 172 of 610 load requests. Withhold full-range qualification.

## F39g · test the hardware before changing the readings

The [27 layouts](earlyfit.csv) use the [existing cartridge](fit.md).
Only five clear every geometric corner. All five use the LCM080B 02 M
secondary spring. The earlier option shown below keeps both pin radii.
A positive stroke reserve leaves room to reach 36 N before the first
possible stop. A positive coil reserve leaves travel at the latest stop.
Both bounds include ±0.05 mm equivalent stop error. Retain at least
0.10 mm stroke reserve and the [other fit criteria](../paper/experiments.md).

| Case | Law | Stop (mm) | 36 N travel (mm) | Stroke reserve (mm) | Coil reserve (mm) | Geometry /128 | Calibrated /128 |
|---:|---|---:|---:|---:|---:|---:|---:|
| 9 | middle | 3.00 | 2.846 | 0.104 | 0.378 | 128 | 128 |
| 10 | middle | 2.80 | 2.846 | -0.096 | 0.721 | 64 | 64 |
| 11 | middle | 2.70 | 2.846 | -0.196 | 0.894 | 38 | 0 |
| 12 | gap | 3.00 | 2.494 | 0.456 | -0.245 | 0 | 0 |
| 13 | gap | 2.80 | 2.494 | 0.256 | 0.099 | 128 | 64 |
| 14 | gap | 2.70 | 2.494 | 0.156 | 0.271 | 128 | 64 |
| 15 | retune | 3.00 | 2.516 | 0.434 | -0.217 | 0 | 0 |
| 16 | retune | 2.80 | 2.516 | 0.234 | 0.123 | 128 | 64 |
| 17 | retune | 2.70 | 2.516 | 0.134 | 0.294 | 128 | 64 |

Gap keeps the matched Middle pin positions for each spring and
changes only the gap. Retune also changes the pin radii. For case 14,
the second follower moves from 2.755 to 2.134 mm clearance.
The compression at 36 N is at most 73.3% of nominal available travel.
This calculation excludes impact, assembly preload, coil tolerances and wear.
The computed peak spring reaction at the far stop is 56.92 N per jaw,
well above the 36 N operating gate. The rigid limit can transmit additional
force through the pins. It cannot serve as overload protection. Where coils
would bind the table excludes that corner from the stop force estimate.
The existing fit CAD retains Middle dimensions. A new drum and a physical
test of keeper fit and end stops are needed before using Early.

## F39h · test weights and the response between them

All five control repeats match the original metrics exactly. The original
readings at 2.7 and 3.1 N have overlapping uncertainty for Early. The wide
schedule moves the 3.1 N point to 4.4 N. Sparse drops that one point.
The assumed reference uncertainty remains ±0.10 N and ±15 µm, plus
±25 µm independently at use. Both alternative schedules restore the
ordering test. [All 15 calibration comparisons](cellscale.csv) retain
the original failures. Pass counts refer to the four specified loads.
Intermediate misses are a separate development test on the ramp.

| Case | Stop case | Schedule | Separation (µm) | Calibrated /128 | Max error (N) | Misses /610 |
|---:|---:|---|---:|---:|---:|---:|
| 0 | 0009 | original | 25.33 | 128 | 2.260 | 172 |
| 1 | 0009 | wide | 10.87 | 128 | 2.243 | 166 |
| 2 | 0009 | sparse | 25.33 | 128 | 2.510 | 168 |
| 6 | 0014 | original | -24.15 | 64 | 2.145 | 172 |
| 7 | 0014 | wide | 10.47 | 128 | 2.145 | 172 |
| 8 | 0014 | sparse | 24.31 | 128 | 2.448 | 172 |

The registered selection is cellscale-0007-bc4aa8fa, earlier engagement at
2.70 mm stop travel, wide schedule. It has 79/128
uncalibrated passes. The selected order and position gates retain all
128 with 25 µm extra error and 0 with 50 µm. The smallest
allowance is 25.78 µm at 1.07 N.
The selected spacing wins on absolute error over the sparser schedule.
Selection within this screen allows a bench comparison only.

| Request (N) | Lowest (N) | Highest (N) | Type |
|---:|---:|---:|---|
| 1.07 | 0.863 | 1.282 | Scored |
| 2.30 | 1.957 | 2.531 | Scored |
| 2.70 | 2.268 | 4.219 | Intermediate |
| 5.00 | 3.474 | 6.569 | Intermediate |
| 10.00 | 8.420 | 11.655 | Intermediate |
| 20.00 | 18.261 | 21.862 | Scored |
| 31.50 | 29.481 | 33.645 | Scored |

The missed samples span 2.60 to 11.15 N.
The largest relative error is 56.3% at 2.70 N.
A reading taken at the output can also mix in rack take-up. This table
isolates the spring and assumes travel across it can be measured directly.
The demonstrated spacing does not resolve the physical sensor placement.
Test direct force measurement at the pads, including shear, contact location
and loading direction. Require a force-limited response to loss of feedback.
Actual rising and falling force must be measured before any powered use.

The ramp checks 1.07 N and 1.10 through 31.50 N every 0.05 N.
At each request take the extrema over the 128 tolerance combinations and
both endpoints of the calibration and measurement intervals. The relative
band is 20% through 2.3 N and 10% above 20 N, with linear interpolation
between them. Each missed request is counted once. Full force envelopes
are in each cellscale record in that order. The [calculation](../robot/cell_scale.py)
checks monotonicity on the sampled ramp. No claims between samples,
about production yield, or about trajectory tracking are implied.

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [hubcell](configs/hubcell.json) | [1](runs/hubcell.0000.jsonl) | 36 | 8 | 0 | 0 |
| [hubcal](configs/hubcal.json) | [1](runs/hubcal.0000.jsonl) | 8 | 2 | 0 | 0 |
| [earlyfit](configs/earlyfit.json) | [1](runs/earlyfit.0000.jsonl) | 27 | 1 | 0 | 0 |
| [cellscale](configs/cellscale.json) | [1](runs/cellscale.0000.jsonl) | 15 | 11 | 0 | 0 |

Regenerate with `python -m scripts.cell_report`.
