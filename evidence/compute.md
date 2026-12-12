# F18 · when the GPU helps

Simulation only. Two boards, a free towel, one 133-velocity
machine with fixed setpoints. The grip has yet to move. Euler
uses identical XML across versions. The discrete integrator
requires v4. Dense implicitfast stays in v3. The GPU uses v4
single precision. Each row contains three runs of 200 steps at
2.5 ms. Replicas increase computational load, never sample size.

![Throughput and sag](figures/compute.svg)

## Physics and throughput

The ordinary Warp path orders contacts and constraints. The
ordered control also orders atomics. CPU steps use one thread.
Steady rates exclude compilation, model setup and final transfer.
GPU timings include in-graph diagnostics, periodic synchronization
and pacing. CPU uses timed direct integration with a separate
monitored copy checked for exactly the same final coordinates.
Concurrent CPU experiments and power sharing affect rates.

The delta column compares every final vertex with the corresponding
CPU 4.1 run in millimeters. Coordinates at the last dynamics evaluation
are rounded to 0.0001 mm. Spread is the larger of worst variation
between repeats on world zero and deviation from world zero within
a batch. Each rest check requires at most 3 mm displacement and
25% strain, finite states, all steps and no overflow or warnings.

### Open finger slots

| Engine | Integrator | Median world steps/s [range] | One world steps/s¹ | Pass | Motion mm | Peak strain % | Δ mm | Spread mm |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| CPU 3.3.7 | implicitfast | 622 [408, 934] | 622 | 3/3 | 0.814 | 0.0015 | — | 0.000000 |
| CPU 3.3.7 | Euler | 1473 [406, 1489] | 1473 | 3/3 | 0.814 | 0.0015 | 16.6033 | 0.000000 |
| CPU 4.1 | Euler | 1051 [630, 1161] | 1051 | 0/3 | 17.400 | 0.2079 | 0.0000 | 0.000000 |
| Warp ×1 | Euler | 1118 [752, 1121] | 1118 | 0/3 | 17.604 | 0.2067 | 0.1859 | 0.000100 |
| Warp ×32 | Euler | 26826 [18836, 27138] | 838 | 0/3 | 17.604 | 0.2067 | 0.1859 | 0.000100 |
| Warp ×128 | Euler | 65151 [59125, 71984] | 509 | 0/3 | 17.604 | 0.2067 | 0.1859 | 0.000123 |
| Warp ×1 ordered | Euler | 20 [20, 20] | 20 | 0/3 | 17.604 | 0.2067 | 0.1859 | 0.000000 |
| CPU 4.1 | discrete | 1069 [432, 1550] | 1069 | 0/3 | 16.942 | 0.1992 | 0.0000 | 0.000000 |
| Warp ×1 | discrete | 481 [479, 482] | 481 | 0/3 | 17.128 | 0.1975 | 0.1889 | 0.000100 |
| Warp ×32 | discrete | 12396 [12392, 12425] | 387 | 0/3 | 17.128 | 0.1975 | 0.1889 | 0.000100 |
| Warp ×128 | discrete | 33550 [33142, 36267] | 262 | 0/3 | 17.128 | 0.1975 | 0.1889 | 0.000100 |

### Solid control

| Engine | Integrator | Median world steps/s [range] | One world steps/s¹ | Pass | Motion mm | Peak strain % | Δ mm | Spread mm |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| CPU 3.3.7 | implicitfast | 876 [324, 1184] | 876 | 3/3 | 0.814 | 0.0015 | — | 0.000000 |
| CPU 3.3.7 | Euler | 1530 [472, 1713] | 1530 | 3/3 | 0.814 | 0.0015 | 0.0661 | 0.000000 |
| CPU 4.1 | Euler | 3612 [3611, 3628] | 3612 | 3/3 | 0.634 | 0.0018 | 0.0000 | 0.000000 |
| Warp ×1 | Euler | 1255 [1217, 1260] | 1255 | 3/3 | 0.634 | 0.0012 | 0.0197 | 0.000000 |
| Warp ×32 | Euler | 22503 [22019, 28730] | 703 | 3/3 | 0.634 | 0.0012 | 0.0197 | 0.000100 |
| Warp ×128 | Euler | 62679 [62591, 62697] | 490 | 3/3 | 0.634 | 0.0012 | 0.0197 | 0.000060 |
| CPU 4.1 | discrete | 2004 [1987, 2004] | 2004 | 3/3 | 0.752 | 0.0064 | 0.0000 | 0.000000 |
| Warp ×1 | discrete | 509 [508, 509] | 509 | 3/3 | 0.752 | 0.0045 | 0.0197 | 0.000000 |
| Warp ×32 | discrete | 13018 [11478, 13045] | 407 | 3/3 | 0.752 | 0.0045 | 0.0197 | 0.000060 |
| Warp ×128 | discrete | 37339 [35163, 37647] | 292 | 3/3 | 0.752 | 0.0045 | 0.0197 | 0.000060 |

¹ Aggregate rate divided by world count. This measures progress
per world in a batch. Closed-loop latency was not tested here.

The median ×128 slotted Euler batch ran at 62.0 times
the aggregate rate of the v4 CPU thread. Single-world discrete
was slower on the GPU. Both v4 backends failed every slotted
start. They agreed to 0.189 mm across both integrators
and both supports. Agreement on endpoint position does not imply
the contact solver implements the same contact manifold. On the
slotted Euler case the host and GPU reported different contact
counts. Only v3 predicted the old pickup height within tolerance.

## Cost of a batch

Each row pools six runs including both supports, except ordered
Euler with three. Mean utilization uses all 10 Hz device samples.
The device also runs the display. Short intervals can inherit an
earlier sample. CUDA timing spans the measured stream interval.
Memory and temperature are sampled peaks. Host RSS is the worker
process high-water mark. Device memory is specific to this PID.

| Engine | Method | RSS MiB | VRAM MiB | GPU mean / peak % | Samples | Peak °C | Peak W | CUDA median ms | Wait s | Max setup s |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| CPU 3.3.7 | implicitfast | 83.3 | — | — | — | — | — | — | — | — |
| CPU 3.3.7 | Euler | 83.3 | — | — | — | — | — | — | — | — |
| CPU 4.1 | Euler | 86.1 | — | — | — | — | — | — | — | — |
| CPU 4.1 | discrete | 86.1 | — | — | — | — | — | — | — | — |
| Warp ×1 | Euler | 617.7 | 364 | 24.4 / 99 | 19 | 55 | 24.1 | 171.2 | 0.02 | 3.56 |
| Warp ×1 | discrete | 619.2 | 364 | 58.2 / 99 | 33 | 55 | 24.4 | 404.2 | 0.00 | 0.79 |
| Warp ×32 | Euler | 602.3 | 654 | 42.9 / 100 | 25 | 56 | 30.4 | 261.4 | 0.12 | 2.50 |
| Warp ×32 | discrete | 603.8 | 654 | 61.9 / 100 | 40 | 56 | 30.4 | 515.6 | 0.07 | 0.48 |
| Warp ×128 | Euler | 716.8 | 1518 | 48.5 / 100 | 34 | 59 | 41.7 | 408.2 | 0.28 | 2.84 |
| Warp ×128 | discrete | 716.8 | 1518 | 62.9 / 100 | 51 | 58 | 42.5 | 716.9 | 0.10 | 1.70 |
| Warp ×1 ordered | Euler | 558.9 | 1294 | 97.1 / 100 | 300 | 62 | 55.3 | 9993.4 | 0.00 | 2.49 |

Minimum free VRAM 6025 MiB. Software thermal
flags on 45 samples, hardware thermal flags
on 0. JIT cache was populated. A development
cold discrete launch took 521 s to compile and step. The first
128-candidate test overflowed. Published runs use 1,024 candidates
and 1,024 constraint rows per world. With ordered atomics 32
copies requested a 13.1 GB temporary buffer and failed int32 indexing.
The interactive GPU script serializes device work.

## Exact replay audit

| Original | Replay | Equal physics fields | Max Δ mm | Differing metrics |
|---|---|---|---:|---|
| flexgpu1-0000-de5a9df1 | replay-eabde428-0000-7a829586 | No | 0.000100 | endpoint_mm, lead_drop_mm |
| flexgpu128-0000-e5c55de1 | replay-888ad78e-0000-43b57025 | No | 0.000100 | endpoint_mm, lead_xy_mm, spread_mm |
| flexorder-0000-b6d00f03 | replay-ad5e0e67-0000-23d51cb1 | Yes | 0.000000 | — |

The faster GPU setting can fail strict replay. The original
state summaries remain authoritative. Timing and telemetry are
excluded from equality checks. Small differences at rest cannot
bound how much real grasps or sharp folds may diverge.

[Setup](../accelerated/README.md) · [Replay measurements](compute-replay.json) · [Analysis](../scripts/compute_report.py) · [Solver](../robot/compute.py)

- [CPU 3.3.7](runs/flexlegacy.0000.jsonl) and [inputs](configs/flexlegacy.json)
- [CPU 4.1](runs/flexhost.0000.jsonl) and [inputs](configs/flexhost.json)
- [Warp ×1](runs/flexgpu1.0000.jsonl) and [inputs](configs/flexgpu1.json)
- [Warp ×32](runs/flexgpu32.0000.jsonl) and [inputs](configs/flexgpu32.json)
- [Warp ×128](runs/flexgpu128.0000.jsonl) and [inputs](configs/flexgpu128.json)
- [Warp ×1 ordered](runs/flexorder.0000.jsonl) and [inputs](configs/flexorder.json)
