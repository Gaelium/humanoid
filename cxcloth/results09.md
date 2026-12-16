# cxcloth09 · Full-stack pile pickup

## CPU controls and the radius artifact

**The original contact sites can make different end radii appear
identical.** The [CPU kernel controls](results/cxcloth09_kernel.json)
placed a barrel above the fifth longitudinal vertex row of the
nominal cuff. Both radii give the same integrated load with original
sites. The native kernel and an independent per-site force evaluation
agree within tolerance for each stencil. The discrepancy arises when
choosing where to sample.

| Rule | R2 normal sum, N | R8 normal sum, N | Largest scalar discrepancy with production kernel, µN |
|---|---:|---:|---:|
| Original | 0.632933 | 0.632933 | 8.47 |
| Stagger12 | 0.376102 | 0.599015 | 11.02 |

The table uses double precision per-site evaluations. The barrel
travels along its axis, so the relative normal velocity is zero on
the loaded arc. Take distances in mm, effective radius r = R + 2,
indentation d = 0.1, and distance x across the axis. The pointwise
penalty is proportional to

    max(0, r − √((r−d)² + x²)).

At x = 0 it equals d for either end. Everywhere else inside the band
it strictly increases with r because the radial derivative is
1 − (r−d)/√((r−d)² + x²) > 0. The available half-width
√(2rd−d²) rises from 0.889 to 1.411 mm. Both values fall below the
1.988 mm spacing of consecutive original sample rows. Only the
central row receives any load. The active patch remains within the
constant-width cuff and the barrel span. The continuum normal sum
must therefore be higher on R8. This geometric deduction is a
post-analysis check. The result supplies no preferred physical radius.

All four [synthetic cases](kernel_control.py) passed two successive
shear updates and complete separation. Across those observations
the largest vertex component error was 0.732 µN and maximum force
balance residual norm was 0.017 µN, rounding up. The normal tolerance
includes both absolute and relative terms. The CPU controls used
native MuJoCo 4.1.0 for machine setup and Warp CPU for the production
hand kernels with CUDA hidden.

The [setup checks](results/cxcloth09_setup.json) verified all ten
prescribed paths with no reference refusals. All retain 172.47 mm
minimum reference reach margin and 0.736 peak speed ratio. Original
and staggered rules use 41,883 and 48,153 sites respectively, with
4,429 and 10,699 on the top. Their fixed accumulation bounds are
4,532,436 and 4,570,056, both below 2²³. The 56 mm hand focus adds
6,270 sites while preserving all 10,644 vertices, original robot
assets, shape-function areas and lower-layer sites.

## First supervised GPU profile

The [protocol](protocol09.md) and [worker](coupled_study.py) were
registered at `a6c252bcae003f52e130a5f53edf540d1354ad5f`.
[Two R2 blocks](results/cxcloth09_nodes2_profile.json) ran at
`8d9b6704d011e6a3a38c56d5d3a6454b9cc4efe2` on the RTX 4070
Laptop GPU. All 282 exchanges matched the archived reaction bytes.
The 16,920 shell substeps covered 70.5 ms of settling after the
rigid approach, ending before finger contact. This checks the
clock, graph, persistence and unloaded control. It cannot validate
the loaded response or establish a transfer rate for a full attempt.

The outer supervisor recorded 54.70 s elapsed, 15.04 s rest,
97% peak GPU activity, 192 MiB peak process allocation, 7,043 MiB
minimum free, 53.84 W peak device power and peak temperatures of
56 °C GPU and 90 °C CPU package. Inside the worker, shell setup
including compilation took 24.25 s and the instrumented interval
took 26.76 s, including 4.04 s of device guard waits. These times
overlap the supervisor rests. No hardware thermal flags occurred.
The inner meter observed 90 software thermal samples and paced 144
groups. The first two local blocks occupied about 2.3 MiB, including
the pre-contact camera geometry.

Follow the [registered commands](protocol09.md#execution-and-resumption)
with the existing host journals. Keep all full state, continuous
render geometry, input records and thermal logs local. The CPU
setup and kernel invocations took 7.39 and 13.48 s under the outer
guard. The original pile pickups still fail. Setup and profiling
do not count as new attempts.

## First resumption and CPU thermal stop

The first continuation began at 02:41 UTC on the same revision. It
replayed the 282 active controls and produced thirteen more linked
blocks. The supervisor aborted on a 95 °C CPU package sample after
114.75 s elapsed, including 47.35 s of rests. Peak GPU temperature
was 59 °C with 98% peak activity, 192 MiB peak worker allocation and
7,043 MiB minimum free. The failed invocation has its own retained
start and telemetry. Files 0000 through 0014 cover the planned
prefix through tick 40,400 at 10.10 s. A subsequent resumption
must authenticate them and reconstruct the rigid state. No loaded
result or pickup score follows from these early blocks.
