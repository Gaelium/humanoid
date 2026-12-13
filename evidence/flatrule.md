# Force variation from pressure sampling alone

![Static pressure sensitivity](figures/flatrule.svg)

Order two loses all contact on 448 of 12,288 tested offsets.
A single 1.07 N test varies from zero to 2.875 N with no
change in indentation. Order four retains contact at every
offset but over the full matrix its largest vertical error is
40.9%. Order twelve reduces that to 2.95%. It is the cheapest
complete pass by site count. Timing still needs measurement.

## Geometry and force reference

A horizontal cylinder has an 8 mm radius and a flat end at each
side. The contact layer has a 1.5 mm offset. For the same
linear pressure law as the GPU grips we integrate the vertical
component across the cylindrical face and around both circular
edges. [Derivation and registered tests](../paper/experiments.md).
The six target forces agree with an [independent nested integral](../tests/test_flat_pressure.py)
within 0.00000001 N. This checks integration of a specified law.
The law still needs material measurements.

| Width (mm) | Force (N) | Indent (mm) | Transverse contact width (mm) |
|---:|---:|---:|---:|
| 44 | 1.07 | 0.1903 | 3.784 |
| 44 | 2.30 | 0.3177 | 4.873 |
| 44 | 4.50 | 0.4994 | 6.079 |
| 104 | 1.07 | 0.1078 | 2.855 |
| 104 | 2.30 | 0.1799 | 3.680 |
| 104 | 4.50 | 0.2823 | 4.597 |

The thinnest band can fall between samples 5 mm apart.
The two pitches are 10 and 5 mm. Each order is the number
of subdivisions along each element edge. Shared nodes include
corners. Centroids use one site per subtriangle. Each orbit
uses three sites with a changing starting angle and exact
second moments on the element. Counts per rectangular cell
exclude the common outer edge for shared nodes.

## All rules at both pitches

| Rule | Order | Sites | Pass 10 mm /48 | Pass 5 mm /48 | Failed offsets /12,288 | Lost | Worst Z | Side | Center (mm) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| Shared nodes | 1 | 1 | 0 | 0 | 11992 | 2408 | 471.05% | 36.44% | 27.279 |
| Shared nodes | 2 | 4 | 0 | 10 | 8748 | 448 | 168.73% | 15.94% | 4.804 |
| Shared nodes | 3 | 9 | 0 | 14 | 6200 | 32 | 100.00% | 10.42% | 3.481 |
| Shared nodes | 4 | 16 | 12 | 34 | 3652 | 0 | 40.86% | 0.55% | 0.504 |
| Shared nodes | 6 | 36 | 18 | 48 | 988 | 0 | 15.55% | 2.21% | 0.408 |
| Shared nodes | 8 | 64 | 40 | 48 | 356 | 0 | 6.18% | 0.14% | 0.137 |
| Shared nodes | 12 | 144 | 48 | 48 | 0 | 0 | 2.95% | 0.06% | 0.058 |
| Centroids | 1 | 2 | 0 | 0 | 11464 | 896 | 303.09% | 23.01% | 17.647 |
| Centroids | 2 | 8 | 0 | 12 | 7232 | 64 | 100.00% | 10.89% | 7.333 |
| Centroids | 3 | 18 | 6 | 38 | 3132 | 0 | 50.66% | 6.67% | 2.885 |
| Centroids | 4 | 32 | 26 | 48 | 1208 | 0 | 20.82% | 1.14% | 0.910 |
| Centroids | 6 | 72 | 42 | 48 | 196 | 0 | 10.93% | 1.34% | 0.383 |
| Three-point orbit | 1 | 6 | 0 | 2 | 9046 | 15 | 155.20% | 16.05% | 45.683 |
| Three-point orbit | 2 | 24 | 3 | 46 | 3037 | 0 | 38.89% | 6.26% | 11.125 |
| Three-point orbit | 3 | 54 | 20 | 48 | 709 | 0 | 11.14% | 2.34% | 2.851 |
| Three-point orbit | 4 | 96 | 39 | 48 | 81 | 0 | 5.80% | 0.85% | 0.667 |
| Three-point orbit | 6 | 216 | 48 | 48 | 0 | 0 | 3.10% | 0.58% | 0.285 |

In total 842/1,632 envelopes pass all 128 offsets. Require
vertical force within 5% of target, lateral reaction below
or equal to 2% of target and centroid error ≤1 mm. A loss of
support fails independently. An undefined center contributes
no value to the center bound. Each envelope uses one width,
load, mesh pitch, diagonal pattern, yaw and rule. The offsets
cover two mesh pitches in both directions. Reported maxima
are sampled extrema. No assumption of statistical independence.

## Next contact comparison

Only the shared order 12 and orbit order 6 cover the full set.
The best rule under 24 sites per cell remains shared order four
by worst normalized error. It misses the target. The denser
check uses 10 mm order twelve and 5 mm order six to match the
0.833 mm material spacing. Check actual pressure under motion,
clock, shear history, loaded sites and crossings before interpreting
a changed grip. This test fixes the undeformed sheet in place.
It does not demonstrate lifting or wrinkle formation.

[1,632 envelopes](flatrule.csv) include the location and force at
the worst normalized error. [Rule summary](flatrule_summary.csv)
lists all worst IDs. Panel B uses cases 108, 300 and 588 from
the stored sweep at zero longitudinal offset.

```sh
python -m robot.run replay flatrule-0108-bc0a4509
python -m robot.run replay flatrule-0588-bbfb1bb1
python -m scripts.flat_report
```

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [flatrule](configs/flatrule.json) | [1](runs/flatrule.0000.jsonl) · [2](runs/flatrule.0001.jsonl) · [3](runs/flatrule.0002.jsonl) · [4](runs/flatrule.0003.jsonl) · [5](runs/flatrule.0004.jsonl) · [6](runs/flatrule.0005.jsonl) · [7](runs/flatrule.0006.jsonl) · [8](runs/flatrule.0007.jsonl) · [9](runs/flatrule.0008.jsonl) · [10](runs/flatrule.0009.jsonl) · [11](runs/flatrule.0010.jsonl) · [12](runs/flatrule.0011.jsonl) · [13](runs/flatrule.0012.jsonl) · [14](runs/flatrule.0013.jsonl) · [15](runs/flatrule.0014.jsonl) · [16](runs/flatrule.0015.jsonl) · [17](runs/flatrule.0016.jsonl) | 1632 | 842 | 0 | 0 |
