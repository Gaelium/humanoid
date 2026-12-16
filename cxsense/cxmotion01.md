# cxmotion01 · Robot masking helps during reach and fails during travel

**Neither moving-camera candidate passed.** During Reach, masking
the robot cut unnecessary pauses from 13/16 to 1/16. During Approach,
all three methods stopped on 13/16 ordinary frame pairs. Adding
wheel compensation cost time and raised a new class of false alarms.
Keep stationary reobservation and investigate near-arm blind spots.

## Paired optical results

The [registered replay](motion_protocol.md) used 32 adjacent frame
pairs sampled from the original S/native [plate/room](cxplate01.md)
transfer. The new optical stream is MuJoCo 4.1.0 with CUDA and
common noise per pixel. It keeps the original 3.3.7 trajectory and
is separate from the historical camera benchmark.

| Phase | Check | Ordinary pauses | Frozen pauses | Insertion changed / unknown / passed | Attributable detection |
|---|---|---:|---:|---:|---:|
| Approach | D, direct depth | 13/16 | 0/16 | 16 / 0 / 0 | 3/16 |
| Approach | M, mask robot | 13/16 | 0/16 | 16 / 0 / 0 | 3/16 |
| Approach | P, mask and wheel correction | 13/16 | 13/16 | 16 / 0 / 0 | 3/16 |
| Reach | D | 13/16 | 0/16 | 14 / 2 / 0 | 2/12 |
| Reach | M | 1/16 | 0/16 | 14 / 0 / 2 | 11/12 |
| Reach | P | 1/16 | 0/16 | 14 / 0 / 2 | 11/12 |

A credited detection requires a visible canister, no overlap with
the recorded mechanism, a pass on the matched ordinary pair and an
explicit change with the canister. Each insertion column includes
all 16 cases. Four Reach insertions already overlapped the mechanism.
All 28 nonintersecting insertions had a qualifying visible patch.
In Reach, each candidate gained nine attributable detections over D
with zero eligible losses. Both failed to earn credit at frame 110,
where the ordinary pair already triggered a change. All three checks
returned unknown on every outage.

**Retained losses.** M and P passed the inserted scenes at frames
229 and 240. D reported a change on both. These images retained
300 and 304 pixels at least 5 mm nearer respectively. Canister
penetration of 53.046 and 53.690 mm makes each intervention physically
inconsistent. They still expose what the mask can erase. D also
paused on the ordinary image at 229, and passed it at 240. At frames
88 and 110 M and P reported explicit changes where D gave unknown
due to missing coverage. The total number of explicit changes alone
hides these exchanges.

**Motion and delay.** The median chassis displacement in 50 ms was
7.94 mm in Approach and below 0.001 mm in Reach. M uses one-frame-old
encoder readings. P additionally projects the earlier point cloud
using delayed wheel travel. P failed on 13/16 frozen Approach pairs,
which have a repeated pose but retain previous encoder motion. The
remaining disagreement during actual travel has several possible
sources, including stale odometry, occlusion edges and discretization.
No experiment here isolates their contributions. For hypothetical
changes after the last image, M and P left 15 Reach cases unflagged
versus D's three. All were intrinsically unobserved.

## Processing time

| Check | Wall median, ms | Wall p95, ms | Wall max, ms | Mask kernel median, ms | D kernels median, ms |
|---|---:|---:|---:|---:|---:|
| D | 0.511 | 0.832 | 1.487 | — | 0.198 |
| M | 9.600 | 11.499 | 14.908 | 1.048 | 0.199 |
| P | 22.977 | 76.519 | 82.261 | 1.046 | 0.189 |

Each method had 128 timed calls. Host timing includes preparation
and readback. CUDA events cover the two self-intersections and three
D reduction kernels individually. Median preprocessing took 9.111 ms
on M and 22.290 ms on P. Only P exceeded the 40 ms wall p95 goal.
Timing includes scheduling and thermal delays. Simulator scene casts
took 3.273 ms median separately. All 12 CPU check casts and 48
independent CPU veto checks agreed.

Source `ab177718fb1fe0ccc72c6b379489df0892ed8799`, 2026-12-16 UTC.
[Per-pair evidence](cxmotion01.csv) and [summary](cxmotion01.json).
The GPU supervisor recorded 17.161 s elapsed, 3.618 s suspended,
peak GPU 45 °C, CPU 81 °C, worker 160 MiB and minimum 7,075 MiB free.
The rows used 12.142 CPU seconds and 485,776 KiB peak host RSS.
No action changed, no new scene was executed, and no avoidance or
stopping distance was demonstrated. These repeated points on one
trajectory cannot support an independent household interval.
