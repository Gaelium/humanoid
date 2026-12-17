# cxbox01 · Ordered box clearance on one plate trajectory

Use the compiled CPU screen for the next two-arm planner
verification. Queueing and batching both saved time on the
device. The CPU approach is simpler inside the sequential
planner and had a lower measured cost at this scale.

## Native CPU and GPU

[Short trial](results/cxbox01_short.json) · [24 passes](results/cxbox01_control.json)
· [Stop](results/cxbox01_stop.json) · [Recompile](results/cxbox01_warm.json)
· [CUDA workload](results/cxbox01_device.json) · [Native recheck](results/cxbox01_recheck.json)

The longer comparison took 222.35 s. Original to radius filter
581.67 to 538.55 µs CPU (1.08×). Original to compiled sphere
and face filter 581.14 to 370.59 µs CPU (1.57×). This includes
the unchanged exact box routine for retained indices. The
geometry and ordered table hashes matched on every pass. Peak
worker 68 °C, package peak 82 °C and p95 63 °C. The public
worker had 10.78% duty, +0.17 points over the preceding window.
Keep the initial 16.47 s observation and its −2.37 point
failure separate.

All methods used 64 public plate states, 111,360 candidate
pairs in aggregate and 2,046 original near pairs. Radius
retained 24,294 pairs. The compiled and Warp methods each
retained 2,077. Warp CPU and GPU produced identical masks,
including the 28 synthetic margin tests. The actual CUDA
result passed a native 3.3.7 recheck with zero pair, order
or signed distance changes. No new trajectories.

| Dispatch | Repeated states | States/s | Mean GPU | Host CPU µs/state | Elapsed µs/state | Projected ratio |
|---|---:|---:|---:|---:|---:|---:|
| Synchronous 1 | 27,136 | 1,116 | 9.48% | 88.84 | 895.83 | 0.48× |
| Queued 1 | 40,448 | 1,674 | 10.64% | 67.83 | 597.25 | 0.64× |
| Queued 8 | 112,320 | 4,109 | 9.08% | 21.56 | 243.39 | 1.03× |
| Queued 64 | 155,456 | 6,462 | 8.86% | 17.34 | 154.76 | 1.22× |

The projection divides 589.07 µs native CPU by the sum of the
measured guarded device time including transfers and 329.58 µs
of native CPU rechecking per state. It mixes elapsed and CPU
time. It is a screen for additional investigation, **not
measured planner speed**. Even the passing 64-state estimate
requires roughly 484 µs. It also assumes 64 geometries are
available before the original planner can reject an early
collision. Batch 8 differed between visits (5,178 vs 3,255/s).
The separate CPU Warp kernel used 24.83 µs/state without
native rechecking. Don't generalize from one motion or assume
this CPU/GPU ordering applies to large cloth calculations.

The timed invocation (127.29 s) averaged 9.95% device activity,
11.09 W, 9.93% of one feeder CPU, 160 MiB peak device worker
allocation, ≥7,319 MiB free. Peak GPU 45 °C, package 82 °C,
worker 57 °C. Baseline duty went from 10.39% to 9.17%.
Only 13.38 s were unsuspended. This small kernel is limited by
dispatch, transfers and the CPU allowance. The GPU had spare
capacity even with 64-state batches. The whole board includes
desktop activity. Including the 43.43 s interrupted startup
and 31.75 s slower precompile gives 335,360 repeated states
over 202.47 s of device work (1,656/s), 11.84% device activity.
CPU controls, readback and between-run cooling are separate.
Do not count repeated states as additional household work.

## Thermal context and reproducibility

[20-minute observer](results/cxbox01_thermal.json) used 0.708%
of one CPU and saw no additional hardware throttling. Of the
matched native intervals, 45/111 editor bursts versus 6/2,441
other intervals contained ≥76 °C. The 84 °C observation had 54
editor ticks. The separate 88 °C device stop is right-censored
by termination, so the strict matcher leaves it unlinked. The
surrounding counter interval in [the warmup record](BOX_WARM.md)
is descriptive only. Preserve all package stops even when
worker readings are low. No firmware or system changes.

Use the native reader in the project environment with the
directory IDs in each receipt.

```bash
python -B -s -m cx.box_read control boxes-6083606bb6db421ca28bace181667f96
python -B -s -m cx.stopped boxes-6a77aaa280a449e29a3dc7f3a1b293aa
python -B -s -m cx.box_warm_read warmboxes-7479ca568c1b427b9493867362d43db0
python -B -s -m cx.box_read report boxes-420abc4a6d7c42cfad09a883e2051bb6
python -B -s -m cx.box_read recheck recheck-2f946a78d2554bf889d66fc766f3bb9f
```

[Original protocol](BOX.md) · [longer CPU panel](BOX_STABLE.md)
· [isolated compilation](BOX_WARM.md). The frozen controller,
development scores and primary benchmark are unchanged.
