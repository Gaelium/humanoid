# The spread hit a speed limit at the cloth edge

![Speeds, kinetic energies and hand work](figures/edge.svg)

## F35d · distinguish a guard from nonfinite arithmetic

Case 12 of [F35b](intrusion.md) stopped during the observation
block ending at 5.36 s. Its historic `nonfinite` flag merged
two different conditions. Here both replays found a finite
velocity at or above 10 m/s first. The read-only 96 kHz
repeat retained all original position hashes, metrics and
events after removing that ambiguous field. At 192 kHz
the state history differs but the material index and stop
block match. No gate changed. All four additional attempts
are diagnostic repeats of this one failed trial.

| Rate | Step | Time (s) | Point | Proposed m/s | Last hand load before stop (µs) |
|---|---:|---:|---:|---:|---:|
| 96 kHz | 514033 | 5.354510 | 195 | 10.040643 | 145 |
| 192 kHz | 1028920 | 5.358958 | 195 | 10.046411 | 130 |

The 5 mm grid represents a 240 × 320 mm loose rectangular
drop under two guided grippers on an uninterrupted table.
Point 195 lies on a boundary and carries 2.538 mg. The
first 5 and 8 m/s proposals occur about 135 and 52 µs
before rejection at both rates. Measurements stop at the
first rejected update. Its velocity and energy are values
the solver proposed, without applying them to that point.
Slip and final release cannot be scored on this trial.

## F35f · work changes with the interval

Sample each force increment on the GPU, multiply by the
mean of incoming and proposed velocity and integrate over
the step. The four terms sum to the change of kinetic
energy. The full interval residual is below 0.00001 µJ at
each rate. All first-stop metrics and trajectory hashes
exactly match F35d. Buffers cover 4.80 s to 5.36 s and
use at most 21.08 MB. See the [attempt table](edge.csv)
and [work, forces and geometric checks](edge_bins.csv).

| kHz | Final ms | Material + drag (µJ) | Plane + gravity | Self | Hand | Point at stop (µJ) |
|---:|---:|---:|---:|---:|---:|---:|
| 96 | 0.1 | 81.608 | 0.013 | -4.405 | 0.000 | 127.950 |
| 96 | 0.5 | 102.871 | 0.030 | -4.405 | 27.068 | 127.950 |
| 96 | 1 | 62.543 | 0.034 | -4.405 | 69.434 | 127.950 |
| 96 | 5 | 9.759 | 0.038 | -4.405 | 122.555 | 127.950 |
| 96 | 20 | 153.442 | 0.042 | -4.405 | -21.505 | 127.950 |
| 96 | 100 | 152.831 | 0.081 | -4.405 | -20.556 | 127.950 |
| 96 | 500 | 164.259 | -0.309 | -4.405 | -31.595 | 127.950 |
| 192 | 0.1 | 81.905 | 0.012 | -1.962 | 0.000 | 128.097 |
| 192 | 0.5 | 96.464 | 0.028 | -1.962 | 31.236 | 128.097 |
| 192 | 1 | 55.337 | 0.033 | -1.962 | 74.392 | 128.097 |
| 192 | 5 | -2.479 | 0.036 | -1.962 | 132.502 | 128.097 |
| 192 | 20 | -61.220 | 0.039 | -1.962 | 190.109 | 128.097 |
| 192 | 100 | 150.592 | 0.079 | -1.962 | -20.611 | 128.097 |
| 192 | 500 | 162.901 | -0.310 | -1.962 | -32.532 | 128.097 |

In the final 5 ms the hand contributes 123–133 µJ of work
on this point. In the final 0.1 ms its contribution is
zero. Material and drag then add about 82 µJ. Over half a
second hand work is negative. Self-contact absorbs energy
on the watched point in each tabulated window. None of
these terms establishes the energy balance of the complete
sheet. The six-point neighborhood contains about 142–144 µJ
at the proposed stop, of which this point has about 128 µJ.
The minimum area ratio over its incident triangles exceeds
0.93 throughout both buffers. This rules out local collapse
in the observed samples. Check the loaded fingertip region,
released contact energy and stretch on those triangles
before attributing the guard to a real material effect.

Replay with `bash scripts/gpu-run.sh replay ID` using the
IDs below or in the attempt table. Regenerate with
`python -m scripts.edge_report`. No intervention, continued
trajectory or physical validation is inferred.

## Device measurements

4 CUDA trials on NVIDIA GeForce RTX 4070 Laptop GPU, each with device-resident
states, nonzero compute-process allocation and CUDA event timing.
Across 10,558 readings the device averaged 98.1% utilization.
Maxima were 100%, 69 °C, 44.9 W and 652 MiB for the process.
The whole device used up to 1293 MiB. Host worker peak was
1924.0 MiB. The driver reported
11 software and 0 hardware thermal samples.
Recorded guard waits totaled 1.4 s.
Process and board peaks are sampled. Utilization includes other clients.
Timing excludes setup and includes synchronization and pacing.
CPU evaluations ran concurrently on this laptop. Rates are
indicative of this workload. [Environment and limits](../accelerated/README.md).

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [faceaudit](configs/faceaudit.json) | [1](runs/faceaudit.0000.jsonl) | 16 | 0 | 8 | 0 |
| [rejectstep](configs/rejectstep.json) | [1](runs/rejectstep.0000.jsonl) | 2 | 0 | 2 | 0 |
| [edgework](configs/edgework.json) | [1](runs/edgework.0000.jsonl) | 2 | 0 | 2 | 0 |
