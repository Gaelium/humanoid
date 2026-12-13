# F35g · cloth motion as the finger releases the edge

![Contact storage, local motion and signed work](figures/region.svg)

Both GPU runs match their [F35f parents](edge.md) in every earlier
measurement, event and asset. Both stop on the attempted velocity
update at vertex 195. The last accepted states are used below.
We did not advance either run past the guard. No part of this test
establishes a successful spread, physical speed or safe release.

| kHz | End point energy (µJ) | End local kinetic (µJ) | Peak stretch term | Peak shear term | Peak hinge angle (rad) |
|---:|---:|---:|---:|---:|---:|
| 96 | 125.74 | 140.54 | 0.0783 | 0.0530 | 1.396 |
| 192 | 125.75 | 139.33 | 0.0791 | 0.0542 | 1.411 |

[Local energy and GPU timings](region.csv). The plotted kinetic energy
includes neighboring vertices. The elastic trace covers incident triangles
and hinges. The contact trace sums normal potential and a quadratic
estimate of storage in tangential displacement. These overlapping sets
exchange work with the rest of the sheet. Their sum has no conservation
guarantee. Extrema extend beyond the five milliseconds shown.

## Which contact

Reconstruct four incident material samples against all four moving tips
from positions, relative velocities and prior shear states. Omit the first
reading without an incoming history. The reconstructed load at the point
agrees to better than the 1 mN criterion. The largest recorded differences
round to zero at six decimal places in newtons. Distances are signed from
sample centers to the rigid geometry. Overlap includes 1.5 mm cloth radius.

| kHz | Extremum | Tip | Region | Sample | Lead (ms) | Distance (mm) | Overlap (mm) | Sample load (N) |
|---:|---|---:|---|---:|---:|---:|---:|---:|
| 96 | Closest | 3 | round | 9250 | 18.948 | 0.266 | 1.234 | 0.168 |
| 96 | Largest force | 3 | round | 3360 | 29.500 | 0.952 | 0.548 | 0.225 |
| 96 | Most stored | 3 | round | 9250 | 18.958 | 0.267 | 1.233 | 0.169 |
| 192 | Closest | 3 | round | 9250 | 6.005 | 0.239 | 1.261 | 0.165 |
| 192 | Largest force | 3 | round | 3360 | 33.953 | 0.921 | 0.579 | 0.238 |
| 192 | Most stored | 3 | round | 9250 | 20.068 | 0.259 | 1.241 | 0.171 |

See [all positions and weights](region_hits.csv). The nearest sample
center remains outside the solid in this neighborhood. Overlap is large
relative to the imposed thickness. The interpolation sample with the
highest load differs from the closest vertex. Other regions can still
intersect the solid. Contact samples cannot rule out face intrusion.

## Work up to the last accepted state

Values are µJ. Sample work uses the sum of forces dotted with material
displacements. Tip work uses translation of the matching tip. The last
column is sample work minus tip work plus the change in contact storage.
Point work includes the weighted sample forces applied at vertex 195 only.
Use [the table](region_work.csv) for step counts and all starting energies.

| kHz | Last ms | Point | Samples | Tip | Storage change | Relative + change |
|---:|---:|---:|---:|---:|---:|---:|
| 96 | 0.1 | 0.00 | 0.00 | 0.00 | -0.02 | -0.02 |
| 96 | 0.5 | 28.18 | 26.21 | 0.37 | -89.68 | -63.84 |
| 96 | 1 | 70.10 | 66.39 | 1.52 | -170.84 | -105.97 |
| 96 | 5 | 122.63 | 115.73 | 14.05 | -216.12 | -114.45 |
| 96 | 20 | -22.25 | -32.09 | 70.10 | -75.10 | -177.28 |
| 192 | 0.1 | 0.00 | 0.00 | 0.00 | -0.15 | -0.15 |
| 192 | 0.5 | 31.82 | 29.51 | 0.39 | -101.04 | -71.91 |
| 192 | 1 | 74.71 | 70.57 | 1.53 | -180.93 | -111.89 |
| 192 | 5 | 132.52 | 124.65 | 13.78 | -231.16 | -120.29 |
| 192 | 20 | 190.88 | 178.28 | 70.94 | -237.35 | -130.00 |

During the last 5 ms contact storage falls by 216–231 µJ. Sample work
is positive and tip motion supplies only about 14 µJ. The relative
balance is negative for every interval on both grids. These observations
are consistent with release of stored energy. They do not show an
unexplained energy source in the observed neighborhood. Over 20 ms
the sign of sample work itself changes with timestep. Peak point
speed at a guard threshold cannot serve as a convergence test.

Next separate hand withdrawal from local unloading. Reproduce the
pre-release state, shorten the interval of assumed elastic friction or
change its stiffness while checking steady drag, and test an independent
tip indentation curve. Record edge velocity and deformation below the
guard on more than one spatial mesh. Keep all stopped attempts.
The physical test needs a measured normal and shear loading and unloading
loop on the actual fabric and a view of the free edge.

## Device measurements

2 CUDA trials on NVIDIA GeForce RTX 4070 Laptop GPU, each with device-resident
states, nonzero compute-process allocation and CUDA event timing.
Across 5,291 readings the device averaged 98.4% utilization.
Maxima were 100%, 67 °C, 43.8 W and 654 MiB for the process.
The whole device used up to 1420 MiB. Host worker peak was
1923.9 MiB. The driver reported
8 software and 0 hardware thermal samples.
Recorded guard waits totaled 1.3 s.
Process and board peaks are sampled. Utilization includes other clients.
Timing excludes setup and includes synchronization and pacing.
CPU evaluations ran concurrently on this laptop. Rates are
indicative of this workload. [Environment and limits](../accelerated/README.md).


## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [edgework](configs/edgework.json) | [1](runs/edgework.0000.jsonl) | 2 | 0 | 2 | 0 |
| [edgeseats](configs/edgeseats.json) | [1](runs/edgeseats.0000.jsonl) | 2 | 0 | 2 | 0 |

Regenerate with `python -m scripts.region_report`.
