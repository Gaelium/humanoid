# F26d · release of a measured cloth shape

![Free marker acceleration](figures/marker_load.svg)

In nine of nine fitted shapes the limiting free node is
one of the ten observations released at the first step.
Each fitted shape also places one end of the most strained
edge at such a marker. In all nine interpolations a different
free node limits the first step. These are estimates at rest.

On the 65 × 97 fit the fastest released node has
3.858 mg of cloth carrying 1.681 N,
with 435,687 m/s² acceleration. A first
explicit step from rest gives 4.538 m/s there and at most
0.006 m/s elsewhere on the free cloth. The dynamic run
reaches 12.927 m/s on zero-based step 2. The newly freed
locations were excluded from the original optimizer residual.
They are included in every dynamic test.

## Force and motion at identical starting geometry

Each [prior motion](startup.md) has an identical frame-zero asset
hash and all common checks match. Compare the bilinear start
followed by the fit. Nodal estimates use the same mass fractions
and initial elastic energy plus gravity. The two driven locations
stay constrained. Their reactions are reported separately. Net
elastic force and moment are below 1 µN and 1 µN m. Dynamic
peaks include all proposals in the first 50 ms through a stop.
The final column counts from step zero.

| Grid | Setting | Marker (m/s) | Other (m/s) | Peak strain (%) | Simulated peak (m/s) | Stop step |
|---|---:|---:|---:|---:|---:|---:|
| 17 × 25 | 3 | 1.740 / 1.571 | 2.916 / 0.001 | 6.319 / 7.265 | 9.204 / 6.049 | — / — |
| 17 × 25 | 7 | 1.740 / 1.578 | 2.916 / 0.000 | 6.319 / 7.212 | 9.204 / 6.129 | — / — |
| 17 × 25 | 11 | 1.740 / 1.615 | 2.916 / 0.000 | 6.319 / 7.107 | 10.360 / 6.094 | 393 / — |
| 17 × 25 | 15 | 2.539 / 1.789 | 4.346 / 0.004 | 6.319 / 6.373 | 14.938 / 6.371 | 5 / — |
| 33 × 49 | 3 | 1.753 / 2.604 | 3.037 / 0.003 | 6.319 / 11.351 | 14.587 / 9.869 | 233 / — |
| 33 × 49 | 7 | 1.753 / 2.651 | 3.037 / 0.004 | 6.319 / 11.404 | 14.444 / 9.932 | 234 / — |
| 33 × 49 | 11 | 1.753 / 2.755 | 3.037 / 0.004 | 6.319 / 11.447 | 9.566 / 12.153 | — / 5 |
| 33 × 49 | 15 | 2.553 / 3.005 | 4.529 / 0.011 | 6.319 / 9.677 | 22.066 / 12.018 | 3 / 4 |
| 65 × 97 | 3 | 1.760 / 4.538 | 3.097 / 0.006 | 6.319 / 18.642 | 9.370 / 12.927 | — / 2 |

## What a smaller step changes

All 18 first-step estimates are under 10 m/s. 8/18 dynamic
comparisons stop. On the middle grid another 5/8 stop at
twice the integration rate. Halving the timestep halves the
estimated kick. For the setting 3 fit the first step falls
from 2.604 to 1.302 m/s. The peak changes from
9.869 to 9.890 m/s. No step here establishes
convergence, actual material accuracy or causality of later stops.
The fit used 1,500 iterations. Its residual on the unconstrained
nodes does not bound the ten release reactions. Test distributed
and uncertain observations before changing material parameters.

[18 diagnostics](marker_load.csv) include IDs for 26 earlier motions,
three node groups, masses, first-step estimates and strain locations.
Source is the same [cotton training prefix and license](cotton.md).
Coordinates remain local. Run `python -m scripts.marker_load_report`.

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [markerload](configs/markerload.json) | [1](runs/markerload.0000.jsonl) | 18 | 18 | 0 | 0 |
