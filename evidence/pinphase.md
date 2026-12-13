# F39u · force at an encoder boundary

![Every assembly at each shift](figures/pinphase.svg)

The two +5% coils with large radii, earlier shoulders and
35 µm gaps fail one 20 N request. With the stop moved
25 µm and slot B reading 250 µs later, mean force exceeds
the 22 N boundary by 0.106 N. Stop and spring peaks stay
inside the mechanical limit. Keep the failure even though
the same assembly passed the centered screen.

## A controlled change

For each motor and load choose the lowest and highest mean
force from the [256 centered fits](pinwindow.md). Move the
stop one 100 µm pitch in eight intervals. Keep the 16
extreme recipes assigned to their selecting requests.
The 16 same-clock repeats preserve every earlier asset,
metric and decision after dropping the extra trace.

| Load (N) | Pass /108 | Worst room (N) | Peak stop / spring (N) | Changed trace at new clock / slot | Changed decision at new clock / slot |
|---:|---:|---:|---:|---:|---:|
| 1.07 | 108 | 0.0528 | 1.220 / 1.215 | 0 / 0 | 0 / 0 |
| 2.3 | 108 | 0.1977 | 2.842 / 2.827 | 0 / 0 | 0 / 0 |
| 20 | 107 | -0.1061 | 22.126 / 22.325 | 2 / 0 | 0 / 1 |
| 31.5 | 108 | 0.5324 | 34.410 / 34.776 | 3 / 2 | 0 / 0 |

For each of 144 physical conditions compare slot A at
8 and 48 kHz, then slots A and B at 48 kHz. Each trace
uses 40 simulated slide positions 5 ms apart over the
last 200 ms under load, rounded to the 100 µm scale.
This observes the slide independently of the delayed
read slot. It cannot reproduce the entire bus trace. The
maximum absolute force changes are 0.222 N across clocks
and 0.373 N across slots. 2 of 432 traces change
within that interval. These traces cannot recover all
earlier changes in contact, sensing or controller state.

## Same final code at the failed position

| Trial | Timing | Code | First touch (ms) | Mean (N) | Room (N) | Decision |
|---:|---|---:|---:|---:|---:|---|
| 105 | A · 8 kHz | 23 | 790.625 | 21.927909 | 0.072091 | pass |
| 249 | A · 48 kHz | 23 | 790.604 | 21.974870 | 0.025130 | pass |
| 393 | B · 48 kHz | 23 | 790.854 | 22.106141 | -0.106141 | regulation |

Only one selected request and geometry misses. That is
enough to reject a universal claim about the earlier fit.
These development counts cannot estimate a field failure
rate. Check opposite rate pairings without modifying the
scale, force targets or gaps. Still require a real stop,
a physical slide and independent force measurement.

[All 432 motions](pinphase.csv) · [Protocol](../paper/experiments.md) ·
[Generator](../scripts/pin_phase.py). Rebuild with
`python -m scripts.stop_phase_report`.

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [pinphase](configs/pinphase.json) | [1](runs/pinphase.0000.jsonl) · [2](runs/pinphase.0001.jsonl) · [3](runs/pinphase.0002.jsonl) · [4](runs/pinphase.0003.jsonl) · [5](runs/pinphase.0004.jsonl) | 432 | 431 | 0 | 0 |
