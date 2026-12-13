# F39q · compensate the signed assembly error

![Paired sign combinations](figures/pinmatch.svg)

Reversing the fitted clearance pairing removes 45 mean force
failures on the two tested combinations. All 576 matched
motions pass, as do the 576 nominal-pin controls. The smallest
margin on the four force requests after matching is 0.091 N.
Exact end gaps, correlated rate signs and unverified friction
make this an assembly hypothesis. No parts have been sorted.

## What changed

Both coils are either 5% soft or 5% stiff. Low means soft, with
smaller pin radii and later take-up on the geometric variants.
High means stiff with larger radii and earlier take-up. The
signed changes in radius and in first and second engagement
are 50, 15 and 25 µm. Adverse clearance adds 45 µm to both
low seats and zero to the high seats. Matched exchanges
those two clearances. Nominal pins have the original geometry
and the adverse clearance assignment. No new feedback.

Each group includes M1 and M6, the same four requests and
two inverses as [F39o](pinbench.md), 100 and 25 µm slide
scales, 0 and ±50 µm stop shifts, and the three timing cases.
The mean force band is ±20% for 1.07 and 2.30 N, ±10% for
20 and 31.5 N. All inputs are known-state commands.

| Pair | Scale (µm) | Inverse | Pass /144 | Room at 1.07 / 2.30 / 20 / 31.5 N (N) | Peak stop / spring (N) | Travel (mm) |
|---|---:|---|---:|---:|---:|---:|
| Selected | 100 | Early | 144 | 0.066 / 0.238 / 0.191 / 0.689 | 34.260 / 34.624 | 2.179 |
| Selected | 100 | Center | 144 | 0.066 / 0.212 / 0.304 / 1.062 | 33.806 / 34.213 | 2.175 |
| Selected | 25 | Early | 144 | 0.103 / 0.292 / 0.183 / 0.731 | 34.205 / 34.590 | 2.188 |
| Selected | 25 | Center | 144 | 0.104 / 0.246 / 0.280 / 0.824 | 34.098 / 34.476 | 2.183 |
| Selected + geometry | 100 | Early | 131 | 0.029 / 0.193 / -0.596 / -0.074 | 34.967 / 35.355 | 2.189 |
| Selected + geometry | 100 | Center | 134 | 0.025 / 0.161 / -0.512 / 0.095 | 34.828 / 35.214 | 2.181 |
| Selected + geometry | 25 | Early | 131 | 0.066 / 0.237 / -0.581 / -0.075 | 35.007 / 35.398 | 2.192 |
| Selected + geometry | 25 | Center | 135 | 0.060 / 0.177 / -0.496 / 0.032 | 34.896 / 35.285 | 2.188 |
| Matched | 100 | Early | 144 | 0.091 / 0.256 / 0.153 / 0.618 | 34.325 / 34.691 | 2.182 |
| Matched | 100 | Center | 144 | 0.091 / 0.233 / 0.259 / 0.941 | 33.992 / 34.353 | 2.176 |
| Matched | 25 | Early | 144 | 0.130 / 0.315 / 0.133 / 0.630 | 34.284 / 34.666 | 2.188 |
| Matched | 25 | Center | 144 | 0.135 / 0.278 / 0.219 / 0.753 | 34.169 / 34.546 | 2.183 |

The adverse fit has 43 misses on the high side with M1
and two on the low side with M6. Of these, 38 occur at
20 N and seven at 31.5 N. Every motion
made contact, opened clear and met all peak checks. Those
checks cannot establish safe limits in real hardware.

## Timing sensitivity

Compare 8 and 48 kHz with slot A. Then compare A and B at
48 kHz. Each row gives maxima of absolute differences in
192 matched pairs and counts every decision change.

| Pair | Change | First / last contact (ms) | Mean reaction (N) | Decision flips |
|---|---|---:|---:|---:|
| Selected | Clock | 0.125 / 0.250 | 0.114 | 0 |
| Selected | Slot | 0.312 / 0.458 | 0.301 | 0 |
| Selected + geometry | Clock | 0.104 / 4.833 | 0.362 | 6 |
| Selected + geometry | Slot | 0.333 / 5.125 | 0.327 | 3 |
| Matched | Clock | 0.125 / 4.875 | 0.279 | 0 |
| Matched | Slot | 0.312 / 0.958 | 0.203 | 0 |

Reuse 384 [earlier A runs](pinbins.md) exactly once. Add
1,344 new starts and separately audit 66 repeated controls.
The controls reproduce every original metric and flag with
the new encoder trace removed. The two earlier borderline
B cases each retain a single code in all 40 samples, 19 at
8 kHz and 18 at 48 kHz. The full 1,410-run batch thus has
a different denominator from this 1,728-case matched study.

Next vary the two coils and pin dimensions independently.
Include nonzero errors around practical seat targets. Even
an exact match in this native model must also survive the
friction uncertainty revealed by transferring the pin law.
Do not rely on an exact zero clearance for construction.

[Paired rows](pinmatch.csv) · [66 observer checks](pin_controls.csv) ·
[Protocol](../paper/experiments.md). Build with `python -m scripts.match_report`.

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [pinmatch](configs/pinmatch.json) | [1](runs/pinmatch.0000.jsonl) · [2](runs/pinmatch.0001.jsonl) · [3](runs/pinmatch.0002.jsonl) · [4](runs/pinmatch.0003.jsonl) · [5](runs/pinmatch.0004.jsonl) · [6](runs/pinmatch.0005.jsonl) · [7](runs/pinmatch.0006.jsonl) · [8](runs/pinmatch.0007.jsonl) · [9](runs/pinmatch.0008.jsonl) · [10](runs/pinmatch.0009.jsonl) · [11](runs/pinmatch.0010.jsonl) · [12](runs/pinmatch.0011.jsonl) · [13](runs/pinmatch.0012.jsonl) · [14](runs/pinmatch.0013.jsonl) · [15](runs/pinmatch.0014.jsonl) | 1410 | 1374 | 0 | 0 |
