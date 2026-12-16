# cxdepth01 · Identical optical decisions with lower latency on CUDA

**Retain both operations for integration.** The direct two-frame check
took 0.4201 ms median on the RTX 4070 Laptop GPU versus 11.2129 ms on
one CPU thread. Cleaning a single depth image took 0.3097 versus
1.3663 ms. Both comparisons include upload, synchronization and
CPU-visible results. The direct check uses raw images. The cleaning
time is a separate measurement.

| Operation | CPU median / p95, ms | CUDA median / p95, ms | Ratio of medians | CUDA faster |
|---|---:|---:|---:|---:|
| Direct check D | 11.2129 / 19.7372 | 0.4201 / 0.6362 | 26.69× | 320/320 |
| 3 × 3 cleaning | 1.3663 / 1.5043 | 0.3097 / 0.5550 | 4.41× | 317/320 |

The mean saving in within-task medians was 10.789 ms for D (conditional
task-mix 95% interval 10.716–10.875 ms) and 1.031 ms for cleaning
(0.996–1.064 ms). These speedups apply to individual operations.
Physical capture, USB transfer, stereo correspondence, pose estimation,
raycasting, planning and execution were outside the timed calls.

## Agreement and retained failures

Both operations matched all 320 archived image pairs (descriptive
Wilson 95% 98.81–100%). The 40 repeated CUDA checks were identical.
No pixel differed across 62,914,560 cleaning outputs. All 22,208,062
missing depths stayed missing. The filter kept 40,459,018 measured
returns. Counts, decisions and reasons for D matched exactly. The
largest absolute difference of a window score was 4.62 × 10⁻¹⁴.
All 320 host D decisions also matched the earlier CPU environment.

The same [limitations](cxrefresh01.md) remain. D paused all 40
unchanged scenes under each of dusk, glare and calibration drift.
Changing the scene after the last image remains unobservable. The
two late-event aliases were excluded from timing and sample counts.
This experiment earns no motion or safety credit. The [registered
gate](depth_protocol.md) advances both operations to integration.

## Thermal timing and compute

All delays remained in the paired measurements. D's largest CPU call
was 480.646 ms on mug/nominal/dusk. Two more exceeded 70 ms.
Its largest CUDA call was 1.544 ms on mug/item/repeat. Cleaning peaked
at 2.764 ms CPU and 3.727 ms CUDA. CUDA cleaning was slower on
mug/room/lateral, spoon/room/glare and palmbrush/room/repeat.
The host log shows one 471 ms thermal rest plus three short rests.
Per-call records have elapsed times only. A suspension cannot be
assigned to an individual call with certainty. No outlier was removed
or adjusted.

Warp 1.20.1 used 11,403,288 bytes in persistent device arrays. The
supervisor observed 160 MiB peak worker allocation, 7,075 MiB minimum
free VRAM, 45 °C peak GPU and 76 °C peak CPU. Board activity reached
16% during the measurement section with the worker resident, including
other graphics activity. The higher 49% startup reading preceded
worker allocation. Supervisor elapsed time was 6.474 s including
0.628 s of thermal rests. Setup with cached kernels took 0.741 s.
The earlier synthetic smoke check compiled the module and took 7.291 s
including 5.037 s suspended. The scored rows took 5.130 wall seconds
and 4.501 CPU seconds, peaking at 394,752 KiB host RSS.

Source `4a74473d09e4e10eb366a87b422269a526dc346c`, 2026-12-16 UTC.
The [per-pair table](cxdepth01.csv) and [summary](cxdepth01.json)
link to [cxrefresh01](cxrefresh01.json) through the original row
digest. Both timed backends used Python 3.12.16, NumPy 2.2.6 and
SciPy 1.15.3. The fixed frames came from MuJoCo 3.3.7. The GPU
environment had MuJoCo 4.1.0 but loaded the archived images directly.
The supervisor's local log is `depth-634afc687ae74eaa95e9cea443a5b000.csv`.
