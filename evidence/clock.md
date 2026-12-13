# F38k · the plate is sensitive to the timing of the grip

![Matched wet load and unload under four timing combinations](figures/clock.svg)

No timing change improves both motions at both rates while keeping
drift at or below 8 mm. Both individual delays clear 8 mm in these
four comparisons. Each increases drift on at least one start. Keep
the selected bus schedule and investigate contact support. This
experiment cannot validate mechanical grip or measured device latency.

Use the stepped M6 hand with its original Staged spring, 220 mm wet
disc, 28 mm target and reference commands. No delay retains the
existing sampled motor loops. Wrist delay separates reads by 250 µs
and applies after 2 ms. The shared jaw pair reads at 0 and 250 µs
and applies after 750 µs. Both is the [three-bus schedule](serial.md).
All other commands, contact settings and the carry observer stay fixed.

| Task | kHz | No delay | Wrist only | Jaw only | Both | Interaction (mm) |
|---|---:|---:|---:|---:|---:|---:|
| Load 111 | 4 | 9.845 | 5.358 | 4.583 | 8.253 | 8.156 |
| Load 111 | 8 | 10.880 | 1.668 | 2.976 | 10.904 | 17.140 |
| Unload 135 | 4 | 2.667 | 5.597 | 2.967 | 5.057 | -0.840 |
| Unload 135 | 8 | 10.978 | 2.108 | 2.110 | 1.898 | 8.658 |

Each displacement is in mm. The final column subtracts the two
single-delay changes from the change with both delays.
The 17.14 mm interaction at the finer load results from two large
reductions individually and almost no change with both delays.
Read this as a difference of differences across the four runs.
See [all four matched sets](clock_pairs.csv).

## Contact at the drift maximum

Use signed tangential displacement in plate coordinates. The normal
and saturated fraction use accumulated impulse up to peak drift.
Span measures separation within the pad support. The reported clearance
is the lower bound from the full guide sweep.

| Case | Bus | Peak (mm) | Tangent Z (mm) | Normal (N) | Span (mm) | Limit share | Guide (mm) | Flags |
|---:|---|---:|---:|---:|---:|---:|---:|---|
| 0 | No delay | 9.84 | 8.86 | 65.17 | 15.11 | 52.7% | 11.89 | Pass |
| 1 | No delay | 2.67 | 1.40 | 66.23 | 27.37 | 43.1% | 7.07 | Pass |
| 2 | Wrist | 5.36 | 4.73 | 65.78 | 19.14 | 40.7% | 11.73 | Pass |
| 3 | Wrist | 5.60 | 5.20 | 65.83 | 20.24 | 44.9% | 12.49 | Pass |
| 4 | Jaw pair | 4.58 | 3.93 | 65.93 | 19.93 | 46.2% | 11.85 | Pass |
| 5 | Jaw pair | 2.97 | 2.09 | 66.23 | 23.36 | 41.8% | 9.35 | Pass |
| 6 | Both | 8.25 | 7.40 | 65.45 | 16.54 | 48.3% | 11.86 | Pass |
| 7 | Both | 5.06 | 4.15 | 65.98 | 23.67 | 43.4% | 11.09 | Pass |
| 8 | No delay | 10.88 | 9.51 | 65.07 | 13.45 | 54.4% | 12.06 | slip |
| 9 | No delay | 10.98 | 10.31 | 65.07 | 10.73 | 51.1% | 11.54 | slip |
| 10 | Wrist | 1.67 | 0.94 | 66.24 | 23.03 | 32.2% | 12.30 | Pass |
| 11 | Wrist | 2.11 | 1.19 | 66.34 | 22.75 | 38.5% | 10.75 | Pass |
| 12 | Jaw pair | 2.98 | 2.27 | 66.14 | 21.72 | 34.3% | 11.89 | Pass |
| 13 | Jaw pair | 2.11 | 1.32 | 66.34 | 22.72 | 36.3% | 10.61 | Pass |
| 14 | Both | 10.90 | 9.51 | 65.10 | 14.59 | 54.5% | 12.07 | slip |
| 15 | Both | 1.90 | 1.41 | 66.40 | 24.25 | 36.5% | 11.84 | Pass |

The three losses occur at 8 kHz with support spans of 10.7–14.6 mm.
Support and motion evolve together. A narrow contact at peak drift can
be a consequence of slip. Verify the support earlier, test changed heel
geometry and retain matched timing and step controls before inferring cause.

[All rows](clock.csv) include jaw and wrist data and control IDs.
Eight comparisons match the available earlier records in all common
measurements, flags and assets. They cover the two original immediate
commands at 4 kHz, both rates for the immediate unload with the
observer and both three-bus runs at both rates. The 16 new records
include 13 passes. Keep the six interrupted attempts in the source.
These are assisted contacts. The only changed inputs are the numerical
step and timing. No reference is a new household or a physical test.

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [rimclocks](configs/rimclocks.json) | [1](runs/rimclocks.0000.jsonl) · [2](runs/rimclocks.0001.jsonl) | 16 | 13 | 0 | 6 |

Regenerate with `python -m scripts.clock_report`.
