# F39v · pair the two spring rates

![Paired and unrestricted extremes](figures/pinpair.svg)

All 864 motions using opposite rate signs meet the gates.
The stiffer primary with the softer secondary gives
0.734 N minimum room at 20 N on this subset. Both pairs
still require intermediate rates, additional geometries
and a measured assembly. Retain both for testing.

## What the counts mean

Select two centered fits per request and motor, as in
[the shifted stop test](pinphase.md). The first row uses
all 256 signed fits. Each later row uses its corresponding
64 fits among the original 256. The controller does not
know the fitted signs. Keep the original mechanical and
regulation checks, shifted stop, inverse, 0.10 friction
and 100 µm scale. Each group has 16 selected conditions,
nine offsets and three timings. Only the selected subset
moves off center. Differences can reflect a change in
the selected geometry as well as the spring rates.

| Primary / secondary | Pass /432 | Minimum room at 1.07 / 2.3 / 20 / 31.5 N (N) | Max spring (N) | Stroke (mm) | Clock / slot change (N) |
|---|---:|---|---:|---:|---|
| Both signs free | 431 | 0.0528 / 0.1977 / -0.1061 / 0.5324 | 34.776 | 2.187 | 0.2222 / 0.3725 |
| −5% / +5% | 432 | 0.0528 / 0.2341 / 0.2098 / 0.8540 | 34.376 | 2.170 | 0.3178 / 0.5218 |
| +5% / −5% | 432 | 0.0807 / 0.1977 / 0.7343 / 1.2973 | 32.551 | 2.183 | 0.3611 / 0.3102 |

The clock contrast is A at 8 versus 48 kHz. The slot
contrast is A versus B at 48 kHz. All 32 centered repeats
reproduce the prior records after dropping only the extra
observer. Another overlap is with the unrestricted subset.
108 of the 864 inputs also occur there. Asset, readings
and events are identical across those repeats.

## Return to the missed point

Keep the physical pin and gap signs from failure #393
and compare request 20 N, M1, slot B at 48 kHz, +25 µm.
Only use records with identical remaining fit digits.

| Primary / secondary | Record | Fit | Mean (N) | Margin (N) |
|---|---|---|---:|---:|
| Both signs free | `pinphase-0393-d64054cd` | `w_11110000` | 22.10614 | -0.10614 |
| −5% / +5% | `pinpair-0786-d8f94bf3` | `w_01110000` | 21.47271 | +0.52729 |
| +5% / −5% | `pinpair-0787-e9d0cd36` | `w_10110000` | 20.42559 | +1.57441 |

A ±5% endpoint model does not establish a sorting
yield, a permissible manufacturing interval or a minimum
clearance after wear. The passive rule is a hypothesis
for assembled force testing. The dry friction model and
the physical jaw mass remain separate uncertainties.

[Motions](pinpair.csv) · [Protocol](../paper/experiments.md) ·
[Generator](../scripts/pin_pair.py). Rebuild with
`python -m scripts.pair_report`.

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [pinpair](configs/pinpair.json) | [1](runs/pinpair.0000.jsonl) · [2](runs/pinpair.0001.jsonl) · [3](runs/pinpair.0002.jsonl) · [4](runs/pinpair.0003.jsonl) · [5](runs/pinpair.0004.jsonl) · [6](runs/pinpair.0005.jsonl) · [7](runs/pinpair.0006.jsonl) · [8](runs/pinpair.0007.jsonl) · [9](runs/pinpair.0008.jsonl) | 864 | 864 | 0 | 0 |
