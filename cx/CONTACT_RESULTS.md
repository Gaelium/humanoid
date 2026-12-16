# cxdual01 · Loaded contact results, 16 December UTC

[Protocol](CO_CONTACT.md) · [Readback](results/cxdual01_contact.json)

| Implementation | Run to rest | Packets | Packets/s | Mean GPU | Mean GPU power | CPU time/wall | Package p95 |
|---|---:|---:|---:|---:|---:|---:|---:|
| Synchronous | 1:7 | 312 | 20.17 | 12.40% | 11.50 W | 1.94% | 63 °C |
| Queued | 1:7 | 792 | 51.36 | 20.53% | 13.06 W | 0.47% | 61 °C |
| Queued | 1:5 | 1,032 | 68.63 | 24.74% | 13.47 W | 0.64% | 61 °C |
| Queued | 1:3 | 1,512 | 100.14 | 32.73% | 14.38 W | 0.95% | 64 °C |
| Queued | 1:2 | 4,032 | 267.17 | 50.18% | 32.35 W | 2.39% | 64 °C |
| Queued | 1:1 | 5,472 | 362.46 | 65.64% | 38.69 W | 3.22% | 64 °C |
| Queued | 1:0.5 | 6,768 | 450.50 | 80.54% | 43.78 W | 4.11% | **66 °C** |

The ordered graph gained 2.55× at matched 1:7. Reducing wall
rests to 1:1 while keeping measured CPU bounded gained another
7.06×. Use 1:1 for a **trial** on the coupled solver. The last
step exceeded the 65 °C promotion criterion. The remaining two
rates and the closing controls were never started. The ascending
order, short phases and changing power exclude an estimate of
long-run performance or a causal split between pacing and
automatic device clock changes. The job averaged 28.42% GPU busy
(including desktop) and 17.42 W across 196.05 s including setup,
holds and final checks. Peak GPU 54 °C, package 79 °C on the
companion and 82 °C on the original monitor, worker 60 °C.
Minimum free 7,241 MiB. Worker allocation peaked at 238 MiB.
Observed process CPU averaged 5.89% of one core.

All 24 distinct responses, final vertex forces and friction memory
matched original CUDA exactly in the opening and closing checks.
All 19,920 timed packets matched the CUDA responses. Maximum
force difference to CPU was 3.12e−7 N, vertex force 1.14e−7 N and
friction displacement 5.76e−9 m or less. The CPU implementation
remains an independent control. The graph can be used for
independent contact comparisons. All poses are fixed. It does
not solve the evolving pile, predict pickup or measure new tasks.

Native unsuspended time was 10.90% before and 10.78% during
the observation. One delayed UTC log write at 23:13:21 deviated
by 69 ms and the next write returned to alignment. The reader
aligns the guard's recorded monotonic elapsed and accumulated
rest to UTC with a common median offset, checks positive ordering
and rejects offsets above 250 ms. This affects cross-log timing
only. The CPU benchmark, the supervisor, the raw CSVs and the
earlier plate calculation are unchanged. Run from this checkout
with local evidence using

```bash
python -B -s -m cx.feed_report contact-55e8101b2948478081e6c777ec43509e
python -B -s -m unittest tests.test_cx_co_run tests.test_cx_feed
```
