# F39p · the limits of sorting springs

![Signed force ranges](figures/pinbins.svg)

At nominal pin geometry, selecting coil pairs within ±5% of
the design rates reduced force misses from 49 to zero across
320 paired starts. Adding the earlier [pin and shoulder](seats.md)
errors produced 25 misses. None of the four combinations of
slide scale and command law covered the latter group.

## What moved

Both soft coils take up a 45 µm residual seat gap, both hard
coils zero. Use 0.10 sliding friction, the first read slot and
8 kHz integration. Shift the 3 mm stop ±25 and ±50 µm about
center without telling the controller. Keep the 1.07, 2.3, 20
and 31.5 N pulses on M1 and M6. Original uses ±10% rates,
Selected uses ±5%. Geometry adds 50 µm radius changes and
15 and 25 µm primary and secondary take-up changes, earlier
on larger radii. These are two signed combinations, so they do
not bound independent tolerances. Each row has 80 trials.

| Pair | Scale (µm) | Inverse | Pass | M1 / M6 misses | Worst room (N) | Peak stop / spring (N) | Max stroke (mm) |
|---|---:|---|---:|---:|---:|---:|---:|
| Original | 100 | Early | 67 | 10 / 3 | -0.6108 | 35.313 / 35.697 | 2.200 |
| Original | 100 | Center | 64 | 9 / 7 | -0.5251 | 35.140 / 35.543 | 2.193 |
| Original | 25 | Early | 70 | 10 / 0 | -0.6037 | 35.466 / 35.872 | 2.198 |
| Original | 25 | Center | 70 | 10 / 0 | -0.4832 | 35.263 / 35.671 | 2.196 |
| Selected | 100 | Early | 80 | 0 / 0 | 0.0676 | 34.260 / 34.624 | 2.181 |
| Selected | 100 | Center | 80 | 0 / 0 | 0.0390 | 33.913 / 34.294 | 2.176 |
| Selected | 25 | Early | 80 | 0 / 0 | 0.1047 | 34.205 / 34.590 | 2.188 |
| Selected | 25 | Center | 80 | 0 / 0 | 0.1049 | 34.094 / 34.479 | 2.183 |
| Selected + geometry | 100 | Early | 73 | 6 / 1 | -0.5652 | 35.060 / 35.431 | 2.189 |
| Selected + geometry | 100 | Center | 72 | 6 / 2 | -0.4755 | 34.828 / 35.214 | 2.181 |
| Selected + geometry | 25 | Early | 75 | 5 / 0 | -0.5403 | 35.007 / 35.398 | 2.192 |
| Selected + geometry | 25 | Center | 75 | 5 / 0 | -0.4509 | 34.896 / 35.285 | 2.188 |

Worst room subtracts absolute mean error from the allowed
force error in N. A negative value is a miss. Every trial
satisfied contact, reopening, stroke, speed, effort and peak
load checks. The least room below 36 N was 0.128 N.
The 32 original centered cases with 100 µm readings reproduce
all matched [F39o](pinbench.md) metrics and assets exactly.

Finer readings reduced the number of failures but left ten
in the geometry group. All ten were 20 N requests. The target
tolerances and controller were unchanged. The 100 µm diagnostic
columns in [the data](pinbins.csv) use the original coarse ruler
for both settings. The controller uses the stated slide scale.
All five shifts are integer steps on the finer ruler. They do
not sample fractional scale phase on that encoder.

Keep the existing actuator and test fitted gap as a passive
correction for first contact. Reverse the pairing on the two
adverse geometries. Include the other read slot and shorter
time step before any selection. Coil sorting cost and yield
are unknown. Rebuild with `python -m scripts.bin_report`.

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [pinbins](configs/pinbins.json) | [1](runs/pinbins.0000.jsonl) · [2](runs/pinbins.0001.jsonl) · [3](runs/pinbins.0002.jsonl) · [4](runs/pinbins.0003.jsonl) · [5](runs/pinbins.0004.jsonl) · [6](runs/pinbins.0005.jsonl) · [7](runs/pinbins.0006.jsonl) · [8](runs/pinbins.0007.jsonl) · [9](runs/pinbins.0008.jsonl) · [10](runs/pinbins.0009.jsonl) | 960 | 886 | 0 | 0 |
