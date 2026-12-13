# Opposed rack on a bench stop

[Measurements](shaft.csv) · [36 device and step comparisons](shaft_checks.csv) · [Drive design](../design/transmission.md)

![Shaft results](figures/shaft.svg)

## F36a · can we use the sampled drive on cloth?

The 109 g slide, rotor, sampled command and staged coupling
pass the registered comparison for both M1 and M6. Native
MuJoCo and Warp agree in 12/12 settings on each device.
Every run touched and then left the 3 mm elastic stop.
All speed, stroke, torque-speed, spring and duty checks passed.
The largest per-side difference across all integration samples was 0.1012 mm.
A 20 N request on M6 still has appreciable RMS torque error.
Use the larger of both estimates for initial thermal screening.
The simulation has no physical calibration for that current.
At a nominal 2.3 N request even the mean seated load exceeds
3 N. Do not substitute commanded force for contact force.

Both columns in each metric are native CPU / Warp CUDA.
Last contact is relative to the 1.30 s opening request.
Touch uses the absolute trial clock. Seat is the mean from
1.10 to 1.30 s. All positions refer to one slide.

| Rate kHz | Plant | Request N | Touch ms | Last ms | Seat N | Slide mm/s | Shaft mm/s | RMS N m |
|---:|---|---:|---:|---:|---:|---:|---:|---:|
| 4 | M1 | 2.3 | 802.50 / 802.50 | 90.50 / 93.75 | 3.17 / 3.47 | 24.60 / 24.50 | 28.33 / 28.32 | 0.388 / 0.388 |
| 4 | M6 | 2.3 | 801.50 / 801.50 | 83.00 / 86.25 | 3.09 / 3.37 | 21.49 / 21.51 | 27.62 / 27.63 | 0.332 / 0.334 |
| 4 | M1 | 20 | 802.50 / 802.50 | 134.50 / 138.75 | 20.27 / 20.10 | 21.51 / 21.50 | 26.67 / 26.68 | 0.425 / 0.436 |
| 4 | M6 | 20 | 801.50 / 801.50 | 133.50 / 134.00 | 19.63 / 19.43 | 21.39 / 21.39 | 26.30 / 26.23 | 0.422 / 0.340 |
| 8 | M1 | 2.3 | 802.50 / 802.50 | 90.50 / 94.00 | 3.17 / 3.46 | 24.61 / 24.54 | 28.36 / 28.33 | 0.388 / 0.389 |
| 8 | M6 | 2.3 | 801.50 / 801.50 | 83.12 / 86.38 | 3.09 / 3.36 | 21.50 / 21.50 | 27.64 / 27.67 | 0.332 / 0.332 |
| 8 | M1 | 20 | 802.50 / 802.50 | 134.50 / 138.75 | 20.27 / 20.11 | 21.52 / 21.52 | 26.69 / 26.72 | 0.425 / 0.436 |
| 8 | M6 | 20 | 801.50 / 801.50 | 133.50 / 134.00 | 19.63 / 19.43 | 21.39 / 21.40 | 26.33 / 26.27 | 0.422 / 0.340 |
| 48 | M1 | 2.3 | 802.42 / 802.42 | 90.60 / 94.06 | 3.15 / 3.46 | 24.60 / 24.57 | 28.36 / 28.35 | 0.388 / 0.389 |
| 48 | M6 | 2.3 | 801.48 / 801.48 | 83.17 / 86.46 | 3.09 / 3.36 | 21.50 / 21.50 | 27.66 / 27.70 | 0.332 / 0.332 |
| 48 | M1 | 20 | 802.42 / 802.42 | 134.48 / 138.81 | 20.27 / 20.11 | 21.51 / 21.52 | 26.71 / 26.73 | 0.425 / 0.437 |
| 48 | M6 | 20 | 801.48 / 801.48 | 133.60 / 134.02 | 19.63 / 19.44 | 21.38 / 21.41 | 26.34 / 26.29 | 0.421 / 0.340 |

## Independent step and device checks

The CPU and GPU batches repeat exactly the same native
history at recorded precision. Use native once for time-step
comparisons. Test each Warp device separately. Each of the
three solvers agrees on all four cases at each refinement.
All 12 Warp device comparisons meet the same limits.

For cross-run differences we retained 100 Hz positions and
the last pre-step position. The maximum recorded speed bounds
motion between samples on these scalar slide axes. Every
shared time through the last common sample lies within 5 ms
of a recorded endpoint. Inflate each absolute position
difference by 5 ms times the sum of the two speed maxima,
plus 0.000001 mm for position rounding. Include speed rounding
and allow a full 0.25 ms for the staggered last pre-step times.
This bounds the difference between the two linearly interpolated
integration histories. It makes no assumption of smooth contact.

| Comparison | Pairs | Sampled max mm | Upper bound mm | Max speed Δ mm/s | Max release Δ ms |
|---|---:|---:|---:|---:|---:|
| Warp devices | 12 | 0.0000010 | 0.252 | 0.0000 | 0.0000 |
| Native step | 8 | 0.0111700 | 0.257 | 0.0271 | 0.1250 |
| Warp CPU step | 8 | 0.0016210 | 0.254 | 0.0419 | 0.2500 |
| Warp CUDA step | 8 | 0.0016210 | 0.254 | 0.0419 | 0.2500 |

## Throughput on this workload

Warp's single serial trajectory is substantially faster on
the CPU. GPU work becomes useful on parallel cloth elements.
Warp timing follows an untimed warm-up launch and excludes
setup and trace download. Native time includes model setup,
Python stepping and the drive observer. The rates below are
medians. Do not use them to infer a general engine speedup.

| Rate kHz | Native steps/s | Warp CPU steps/s | Warp CUDA steps/s |
|---:|---:|---:|---:|
| 4 | 45,654 | 15,589,033 | 188,316 |
| 8 | 46,263 | 17,759,668 | 251,180 |
| 48 | 50,574 | 9,765,233 | 305,048 |

## Device measurements

12 CUDA trials on NVIDIA GeForce RTX 4070 Laptop GPU, each with device-resident
states, nonzero compute-process allocation and CUDA event timing.
Across 34 readings the device averaged 55.4% utilization.
Maxima were 100%, 57 °C, 19.3 W and 160 MiB for the process.
The whole device used up to 804 MiB. Host worker peak was
492.8 MiB. The driver reported
12 software and 0 hardware thermal samples.
Recorded guard waits totaled 0.0 s.
Process and board peaks are sampled. Utilization includes other clients.
Timing excludes setup and includes synchronization and pacing.
CPU evaluations ran concurrently on this laptop. Rates are
indicative of this workload. [Environment and limits](../accelerated/README.md).


Brief kernels have few utilization samples. Rebuild with
`python -m scripts.shaft_report`. Compare the drive with an
unconstrained article separately.

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [rackcpu](configs/rackcpu.json) | [1](runs/rackcpu.0000.jsonl) | 12 | 12 | 0 | 0 |
| [rackcuda](configs/rackcuda.json) | [1](runs/rackcuda.0000.jsonl) | 12 | 12 | 0 | 0 |
