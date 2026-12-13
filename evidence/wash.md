# Does the plate release converge?

[54 signed trials](wash.csv) · [86 paired differences](wash_pairs.csv) · [Contact checks](contact.md)

![Speed, slip and release times](figures/wash.svg)

## F34f, i and k · replay guard

All 38 diagnostic repeats reproduced the original model digest,
measurements, flags, event times, interventions and score after
removing the extra coordinate reading. An earlier failure keeps
its original outcome. Sixteen additional fine steps recorded signed
positions directly. Each comparison uses the Euclidean distance
between the signed center errors. Inputs match exactly except for
the declared solver settings, recorder paths and step. All tests
used the CPU in the two locked environments.

The 4.1.0 CPU trials passed 24/24
task screens in the selected four physical contexts with two
tolerances and three steps. Between successive steps, agreement
was 8/16 on 4.1.0 and 2/16 on 3.3.7.
At fixed step the newer library agreed across contact tolerances
in 8/12 comparisons. These reuse the same starts.
There is no independent reliability denominator here.

A clock change can alter the moment both pad reactions drop
below 0.05 N even with nearly equal signed final positions.
The first clear sample can precede renewed contact. Keep the 5 ms
gate. F37c records the last contiguous cleared interval separately.
Use the registered 40 mm/s instantaneous speed gate. Secants cannot
waive a brief overrun.

## Paired checks

Both pass counts attempts with no events in either motion. Agreement
also requires identical event sets, at most 2 mm/s change at slider
and shaft, 1 mm slip and signed center differences, 5 ms change
to first clear and 20% or 1 N, whichever is larger, for either
mean pad load and the peak tray reaction. Relative bounds use the
first run. Identical failures may agree. Flags can overlap.

### Change the step

| CPU and setting | Step µs | Both pass | Agree | Max center Δ mm | Max clear Δ ms | Disagreements |
|---|---:|---:|---:|---:|---:|---|
| 3.3.7 default | 500 → 250 | 0/2 | 0/2 | 3.078 | 2.75 | endpoint ×1, gates ×1, seat ×1, slide ×2 |
| 3.3.7 default | 250 → 125 | 3/4 | 0/4 | 2.971 | 15.50 | clear ×2, endpoint ×1, seat ×1, slide ×4 |
| 3.3.7 default | 125 → 62.5 | 2/4 | 1/4 | 6.030 | 14.69 | clear ×2, endpoint ×1, gates ×2, seat ×2, slide ×2 |
| 3.3.7 1 nm | 250 → 125 | 3/4 | 0/4 | 0.045 | 2.88 | gates ×1, slide ×2, slip ×2 |
| 3.3.7 1 nm | 125 → 62.5 | 1/4 | 1/4 | 0.006 | 4.62 | gates ×3 |
| 4.1.0 default | 250 → 125 | 4/4 | 2/4 | 0.025 | 11.50 | clear ×2 |
| 4.1.0 default | 125 → 62.5 | 4/4 | 4/4 | 0.016 | 2.25 | — |
| 4.1.0 1 nm | 250 → 125 | 4/4 | 1/4 | 0.004 | 10.50 | clear ×3 |
| 4.1.0 1 nm | 125 → 62.5 | 4/4 | 1/4 | 0.003 | 10.56 | clear ×3 |

### Change tolerance

| CPU and setting | Step µs | Both pass | Agree | Max center Δ mm | Max clear Δ ms | Disagreements |
|---|---:|---:|---:|---:|---:|---|
| 3.3.7 default → 3.3.7 1 nm | 250 | 3/4 | 0/4 | 3.088 | 8.25 | clear ×4, endpoint ×1, gates ×1, seat ×1, slide ×2, slip ×2 |
| 4.1.0 default → 4.1.0 1 nm | 250 | 4/4 | 3/4 | 0.002 | 16.25 | clear ×1 |
| 3.3.7 default → 3.3.7 1 nm | 125 | 2/4 | 0/4 | 6.087 | 10.88 | clear ×2, endpoint ×1, gates ×2, seat ×1, slide ×1, slip ×2 |
| 4.1.0 default → 4.1.0 1 nm | 125 | 4/4 | 3/4 | 0.025 | 10.00 | clear ×1 |
| 3.3.7 default → 3.3.7 1 nm | 62.5 | 2/4 | 0/4 | 0.878 | 8.44 | clear ×1, gates ×2, seat ×1, slide ×1, slip ×2 |
| 4.1.0 default → 4.1.0 1 nm | 62.5 | 4/4 | 2/4 | 0.025 | 11.06 | clear ×2 |
| 3.3.7 1 nm → 3.3.7 10 pm | 250 | 2/4 | 2/4 | 0.068 | 4.75 | gates ×2, slide ×2, slip ×2 |

### Change CPU stack

| CPU and setting | Step µs | Both pass | Agree | Max center Δ mm | Max clear Δ ms | Disagreements |
|---|---:|---:|---:|---:|---:|---|
| 3.3.7 default → 4.1.0 default | 250 | 3/4 | 0/4 | 2.998 | 16.50 | clear ×1, endpoint ×1, gates ×1, seat ×1, slide ×4, slip ×2 |
| 3.3.7 1 nm → 4.1.0 1 nm | 250 | 4/4 | 0/4 | 0.139 | 8.00 | clear ×2, seat ×2, slide ×2, slip ×2 |
| 3.3.7 default → 4.1.0 default | 125 | 3/4 | 0/4 | 5.937 | 9.88 | clear ×3, endpoint ×1, gates ×1, seat ×3, slide ×1, slip ×2 |
| 3.3.7 1 nm → 4.1.0 1 nm | 125 | 3/4 | 1/4 | 0.129 | 6.12 | clear ×3, gates ×1, slip ×1 |
| 3.3.7 default → 4.1.0 default | 62.5 | 3/4 | 0/4 | 0.828 | 9.69 | clear ×2, gates ×1, seat ×1, slide ×1, slip ×2 |
| 3.3.7 1 nm → 4.1.0 1 nm | 62.5 | 2/4 | 0/4 | 0.130 | 9.06 | clear ×2, gates ×2, slip ×1 |

## Complete release paths

Full and step use a 104 mm working width, with a 44 mm end
section projecting 14 mm on the stepped hand. Positive speed
opens each jaw. The slide columns are the signed values at the
largest instantaneous speed in the separation trace. Seat is peak
tray reaction. The source ID holds the
1 ms position and force trace. Its signed endpoint partner is
identified by the first column of the CSV. Time to first clear
is relative to the command. The tray was already supporting the
plate at the beginning of the observed release window.

| Source ID | Solver | Step µs | Hand | Left mm/s | Right mm/s | Slip mm | Seat N | Clear ms | Events |
|---|---|---:|---|---:|---:|---:|---:|---:|---|
| seriesface-0000-bcd26555 | 3.3.7 default | 500 | Full M1 | -63.92 | -64.38 | 2.04 | 16.40 | 87.000 | slider_speed |
| seriesface-0003-3f7f1b1e | 3.3.7 default | 500 | Step M1 | -71.57 | -71.98 | 5.00 | 18.73 | 90.000 | slider_speed |
| washrelease-0000-4540fdf5 | 3.3.7 default | 250 | Full M1 | -30.82 | -30.93 | 1.90 | 16.04 | 85.500 | pass |
| washrelease-0001-909ed213 | 3.3.7 default | 250 | Full M6 | -29.92 | -30.00 | 1.89 | 16.04 | 83.750 | pass |
| washrelease-0002-8f4fe030 | 3.3.7 default | 250 | Step M1 | -114.47 | -125.94 | 4.74 | 690.54 | 87.250 | slider_speed |
| washrelease-0003-6b0f0e18 | 3.3.7 default | 250 | Step M6 | -33.72 | -34.02 | 4.73 | 18.73 | 85.500 | pass |
| washrelease-0004-3623f621 | 3.3.7 default | 125 | Full M1 | 20.19 | 20.19 | 1.80 | 16.24 | 87.375 | pass |
| washrelease-0005-fc1e8800 | 3.3.7 default | 125 | Full M6 | 20.72 | 20.72 | 1.80 | 16.24 | 99.250 | pass |
| washrelease-0006-2226b81b | 3.3.7 default | 125 | Step M1 | 81.01 | 60.80 | 4.64 | 1223.30 | 89.750 | slider_speed |
| washrelease-0007-34fc45ae | 3.3.7 default | 125 | Step M6 | 20.71 | 20.71 | 4.61 | 18.55 | 93.875 | pass |
| washrelease-0008-eadcc2c3 | 3.3.7 default | 62.5 | Full M1 | 47.76 | 39.45 | 1.79 | 1065.18 | 95.125 | slider_speed |
| washrelease-0009-a718264e | 3.3.7 default | 62.5 | Full M6 | 20.70 | 20.70 | 1.77 | 16.09 | 84.562 | pass |
| washrelease-0010-1d853b49 | 3.3.7 default | 62.5 | Step M1 | 20.20 | 20.20 | 4.59 | 18.59 | 92.688 | pass |
| washrelease-0011-b9bf2727 | 3.3.7 default | 62.5 | Step M6 | 20.72 | 20.72 | 4.57 | 18.54 | 89.938 | pass |
| contactstep-0000-0aa32ddc | 3.3.7 1 nm | 250 | Full M1 | -29.88 | -30.39 | 2.40 | 17.02 | 93.750 | pass |
| contactstep-0001-1e7ac1be | 3.3.7 1 nm | 250 | Full M6 | -31.05 | -31.50 | 2.40 | 17.20 | 91.250 | pass |
| contactstep-0002-5720a1ba | 3.3.7 1 nm | 250 | Step M1 | 20.17 | 20.17 | 9.09 | 18.78 | 94.500 | pass |
| contactstep-0003-5d15257e | 3.3.7 1 nm | 250 | Step M6 | 20.70 | 20.70 | 9.16 | 18.60 | 91.500 | pass |
| contactstep-0004-8d9f752d | 3.3.7 1 nm | 125 | Full M1 | 20.18 | 20.18 | 2.18 | 16.09 | 94.000 | pass |
| contactstep-0005-997f66e8 | 3.3.7 1 nm | 125 | Full M6 | 20.72 | 20.72 | 2.17 | 16.10 | 88.375 | brush_peak |
| contactstep-0006-5e4aa167 | 3.3.7 1 nm | 125 | Step M1 | 20.17 | 20.17 | 3.54 | 18.61 | 94.625 | pass |
| contactstep-0007-d7977987 | 3.3.7 1 nm | 125 | Step M6 | 20.72 | 20.72 | 7.81 | 18.62 | 91.875 | pass |
| contactstep-0008-44038aec | 3.3.7 1 nm | 62.5 | Full M1 | 20.19 | 20.19 | 1.97 | 15.18 | 93.875 | brush_peak |
| contactstep-0009-ada1ba66 | 3.3.7 1 nm | 62.5 | Full M6 | 20.72 | 20.72 | 1.98 | 15.20 | 93.000 | pass |
| contactstep-0010-7e4218a5 | 3.3.7 1 nm | 62.5 | Step M1 | 20.18 | 20.18 | 2.85 | 18.28 | 92.750 | brush_peak |
| contactstep-0011-a98c70e7 | 3.3.7 1 nm | 62.5 | Step M6 | 20.72 | 20.72 | 7.86 | 18.64 | 88.000 | pass |
| contactstep-0012-b35f6bb0 | 3.3.7 10 pm | 250 | Full M1 | -30.02 | -30.53 | 2.44 | 17.39 | 89.750 | pass |
| contactstep-0013-da5b6ca8 | 3.3.7 10 pm | 250 | Full M6 | -29.21 | -29.71 | 2.44 | 17.34 | 91.750 | pass |
| contactstep-0014-dc082ecf | 3.3.7 10 pm | 250 | Step M1 | -29.39 | -29.50 | 11.42 | 18.84 | 89.750 | slip |
| contactstep-0015-cd519c35 | 3.3.7 10 pm | 250 | Step M6 | -27.02 | -26.87 | 11.39 | 18.88 | 88.000 | slip |
| contactlib-0000-3cbc2155 | 4.1.0 default | 250 | Full M1 | 20.18 | 20.18 | 1.76 | 12.96 | 85.750 | pass |
| contactlib-0001-3e37d020 | 4.1.0 default | 250 | Full M6 | 20.71 | 20.71 | 1.77 | 13.01 | 100.250 | pass |
| contactlib-0002-bc9296fb | 4.1.0 default | 250 | Step M1 | 20.17 | 20.17 | 3.28 | 16.68 | 92.250 | pass |
| contactlib-0003-bf4453b8 | 4.1.0 default | 250 | Step M6 | 20.71 | 20.71 | 3.28 | 16.70 | 90.000 | pass |
| contactlib-0004-8a260225 | 4.1.0 1 nm | 250 | Full M1 | 20.18 | 20.18 | 1.76 | 12.96 | 85.750 | pass |
| contactlib-0005-067d79a9 | 4.1.0 1 nm | 250 | Full M6 | 20.71 | 20.71 | 1.77 | 13.01 | 84.000 | pass |
| contactlib-0006-fb8006d9 | 4.1.0 1 nm | 250 | Step M1 | 20.17 | 20.17 | 3.28 | 16.70 | 92.250 | pass |
| contactlib-0007-95ed3a02 | 4.1.0 1 nm | 250 | Step M6 | 20.72 | 20.72 | 3.28 | 16.70 | 90.250 | pass |
| libstep-0000-ea4aadbe | 4.1.0 default | 125 | Full M1 | 20.59 | 20.60 | 1.75 | 12.95 | 97.250 | pass |
| libstep-0001-3575bf01 | 4.1.0 default | 125 | Full M6 | 21.01 | 21.01 | 1.76 | 12.98 | 94.125 | pass |
| libstep-0002-06e2fad4 | 4.1.0 default | 125 | Step M1 | 20.76 | 20.78 | 3.24 | 16.83 | 89.500 | pass |
| libstep-0003-f59e31c7 | 4.1.0 default | 125 | Step M6 | 21.23 | 21.24 | 3.24 | 16.84 | 87.375 | pass |
| libstep-0004-f5494cb4 | 4.1.0 default | 62.5 | Full M1 | 20.57 | 20.57 | 1.75 | 12.95 | 96.812 | pass |
| libstep-0005-82fffc1a | 4.1.0 default | 62.5 | Full M6 | 21.40 | 21.47 | 1.76 | 12.95 | 94.250 | pass |
| libstep-0006-21116490 | 4.1.0 default | 62.5 | Step M1 | 20.81 | 20.85 | 3.22 | 16.88 | 87.312 | pass |
| libstep-0007-f4dbf934 | 4.1.0 default | 62.5 | Step M6 | 20.68 | 20.68 | 3.22 | 16.90 | 89.625 | pass |
| libstep-0008-561b260c | 4.1.0 1 nm | 125 | Full M1 | 20.19 | 20.19 | 1.75 | 12.93 | 96.125 | pass |
| libstep-0009-9a546a9b | 4.1.0 1 nm | 125 | Full M6 | 20.72 | 20.72 | 1.76 | 12.97 | 94.500 | pass |
| libstep-0010-58d73848 | 4.1.0 1 nm | 125 | Step M1 | 20.18 | 20.18 | 3.23 | 16.81 | 89.375 | pass |
| libstep-0011-b46e31a8 | 4.1.0 1 nm | 125 | Step M6 | 20.72 | 20.72 | 3.23 | 16.82 | 97.375 | pass |
| libstep-0012-cf29e9cd | 4.1.0 1 nm | 62.5 | Full M1 | 20.19 | 20.19 | 1.75 | 12.96 | 85.750 | pass |
| libstep-0013-e228864c | 4.1.0 1 nm | 62.5 | Full M6 | 20.72 | 20.72 | 1.76 | 12.97 | 83.938 | pass |
| libstep-0014-0c910b11 | 4.1.0 1 nm | 62.5 | Step M1 | 20.18 | 20.18 | 3.21 | 16.84 | 91.188 | pass |
| libstep-0015-96aaa17b | 4.1.0 1 nm | 62.5 | Step M6 | 20.72 | 20.72 | 3.23 | 16.90 | 88.188 | pass |

The 3.3.7 default 0.25 ms M1 stepped release is the
[reconstructed impossible contact](contact.md). Differences
from this run are shown for completeness and cannot set
hardware loads. The full jaw speed, timing, pressure, clearance
and relative motion results are in the CSV, including 1 and 5 ms
opening and closing maxima where recorded. Original rows without
the window observer have empty secant columns.

## Record inventory

The two reused 0.5 ms results are seriesface 0 and 3.
The source table below counts the three new batches only.
For the prior runs use [series](series.md) and [contact](contact.md).
Rebuild with `python -m scripts.wash_report`.

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [endclassic](configs/endclassic.json) | [1](runs/endclassic.0000.jsonl) | 30 | 20 | 0 | 0 |
| [endlib](configs/endlib.json) | [1](runs/endlib.0000.jsonl) | 8 | 8 | 0 | 0 |
| [libstep](configs/libstep.json) | [1](runs/libstep.0000.jsonl) | 16 | 16 | 0 | 0 |
