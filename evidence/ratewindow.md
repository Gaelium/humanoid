# F39z · selecting each spring independently

![Rate bins and margin to the nearest limit](figures/ratewindow.svg)

All 1,152 selected stop motions pass. Of these, 432 are
exact [previous trials](pingap.md) and 720 are new.
Keep the simpler free seat for the next challenge. It
requires an accurate positive residual gap or exact fit.
The narrower fitted seat retains more worst-case margin
at each command across the combined sample. Retain it
as a control until the mechanical errors are measured.

## What a pair of acceptable springs would mean

Use a primary from nominal to +5% and a secondary
from −5% to nominal. Require the entire uncertainty
interval for each measured rate to fit. The following
maximum errors are allowed only at the bin midpoint.
At either endpoint the allowable error is zero.

| Track | Band (N/mm) | Midpoint (N/mm) | Largest symmetric error (N/mm) |
|---|---:|---:|---:|
| Primary | 2.240–2.352 | 2.2960 | ±0.0560 |
| Secondary | 17.461–18.380 | 17.9205 | ±0.4595 |

In each direction control both installed gaps after
accounting for spring length. Free allows 0 to 45 µm.
Fitted uses 25–45, 12.5–32.5 and 0–20 µm at early,
center and late pickup respectively. Never assume
unsorted parts meet these bounds. The [assembly](early_fit.md)
models a 22.5 µm allowance at nominal take-up.

Evaluate three values on each of eight inputs for 6,561
static predictions per gap rule at each command. The
dynamic selections use the lowest and highest predictions
at that command. Only three of nine rate pairs appear
among these extrema. Simulate two motors, nine offsets
and read slot A at 8 and 48 kHz and B at 48 kHz.
There are 216 reused matches per rule. The additional
two balanced schedules per rule cover all nine rate pairs
at 18 other assemblies, two motors and four commands.
Use B at 48 kHz and new offsets of ±18.75 and ±43.75 µm.
All runs here use native MuJoCo and dry pin friction 0.10.

## Comparison at the stop

Measure mean reaction in the last 200 ms of closure.
The error allowance is 20% at 1.07 and 2.30 N and 10%
at 20 and 31.5 N. The margin column reports the smallest
distance to either mean limit. The last column tracks
instantaneous internal force separately.

| Seat | Motion | Request (N) | Pass | Mean range (N) | Margin (N) | Peak spring (N) |
|---|---|---:|---:|---:|---:|---:|
| Free | Extrema | 1.07 | 108/108 | 0.9022–1.2662 | 0.01779 | 1.2838 |
| Free | Extrema | 2.30 | 108/108 | 2.1227–2.6627 | 0.09731 | 2.8848 |
| Free | Extrema | 20.00 | 108/108 | 18.1027–21.9277 | 0.07234 | 22.2841 |
| Free | Extrema | 31.50 | 108/108 | 29.0049–33.6151 | 0.65487 | 34.2613 |
| Fitted | Extrema | 1.07 | 108/108 | 0.9378–1.2224 | 0.06165 | 1.2302 |
| Fitted | Extrema | 2.30 | 108/108 | 2.1601–2.5776 | 0.18238 | 2.8423 |
| Fitted | Extrema | 20.00 | 108/108 | 18.4488–21.5400 | 0.44885 | 21.8903 |
| Fitted | Extrema | 31.50 | 108/108 | 29.3028–33.3105 | 0.95281 | 33.9416 |
| Free | New stops | 1.07 | 36/36 | 0.8949–1.1932 | 0.03890 | 1.2099 |
| Free | New stops | 2.30 | 36/36 | 2.1706–2.5072 | 0.25277 | 2.7594 |
| Free | New stops | 20.00 | 36/36 | 18.4325–21.1655 | 0.43252 | 21.4836 |
| Free | New stops | 31.50 | 36/36 | 29.2666–32.5646 | 0.91655 | 33.1407 |
| Fitted | New stops | 1.07 | 36/36 | 1.0173–1.1748 | 0.10920 | 1.1913 |
| Fitted | New stops | 2.30 | 36/36 | 2.1890–2.5072 | 0.25277 | 2.7594 |
| Fitted | New stops | 20.00 | 36/36 | 18.5530–20.9809 | 0.55297 | 21.2959 |
| Fitted | New stops | 31.50 | 36/36 | 29.6703–32.5534 | 1.32030 | 33.1407 |

The smallest fraction of the allowed mean error left
is 3.62% on `ratewindow-0138-95918e58`, M1 at
+50 µm. This uses +5% primary and nominal secondary
with both radii high, early take-up and zero seat gaps.
Static prediction is 21.595078 N. Slot A gives
21.883235 N at 8 kHz and 21.927658 N at 48 kHz.
The 48 kHz instantaneous contact peak is 22.071415 N,
above the mean gate. Slot B at the same clock gives
21.544009 N. Keep speed, clock and delay explicit.

Match each free and fitted trial at equal geometry codes,
rates, motor, shift and timing. Compare absolute mean
errors to the nearest µN after changing just the seat.

| Comparison | Fitted improves | Worsens | Ties | Largest mean change (N) |
|---|---:|---:|---:|---:|
| Extrema | 418 | 14 | 0 | 0.74202 |
| New stops | 83 | 29 | 32 | 0.51466 |

The fitted seat is useful on the selected extremes but
can worsen an individual grip. The selections do not
bound dynamic extrema inside the rectangle. Challenge
other offsets near code boundaries and compare the two
[slide models](pinport.md). No yield, loaded reversal,
wet friction, fatigue or overload claim follows.

[Extrema](ratewindow.csv) · [additional motions](ratecheck.csv) ·
[selector](../scripts/rate_window.py) · `python -m scripts.rate_report`.

Source totals include the entire earlier batches for
provenance. Count only the linked IDs above in this test.

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [pingap](configs/pingap.json) | [1](runs/pingap.0000.jsonl) · [2](runs/pingap.0001.jsonl) · [3](runs/pingap.0002.jsonl) · [4](runs/pingap.0003.jsonl) · [5](runs/pingap.0004.jsonl) · [6](runs/pingap.0005.jsonl) · [7](runs/pingap.0006.jsonl) · [8](runs/pingap.0007.jsonl) | 756 | 710 | 0 | 0 |
| [pinguide](configs/pinguide.json) | [1](runs/pinguide.0000.jsonl) · [2](runs/pinguide.0001.jsonl) · [3](runs/pinguide.0002.jsonl) · [4](runs/pinguide.0003.jsonl) · [5](runs/pinguide.0004.jsonl) · [6](runs/pinguide.0005.jsonl) · [7](runs/pinguide.0006.jsonl) · [8](runs/pinguide.0007.jsonl) | 756 | 755 | 0 | 0 |
| [ratewindow](configs/ratewindow.json) | [1](runs/ratewindow.0000.jsonl) · [2](runs/ratewindow.0001.jsonl) · [3](runs/ratewindow.0002.jsonl) · [4](runs/ratewindow.0003.jsonl) · [5](runs/ratewindow.0004.jsonl) · [6](runs/ratewindow.0005.jsonl) · [7](runs/ratewindow.0006.jsonl) · [8](runs/ratewindow.0007.jsonl) | 720 | 720 | 0 | 10 |
