# cxdual02 · First interruption, short0 Grip

The first attempt on 16 December 2026 started at 23:35:37 UTC.
It ended at the **additional package cutoff** at 23:41:42.473.
All times below come from the actual guards and are retained
even on subsequent completion. No new task result.

| Observation | Result |
|---|---|
| Device guard | 6,845 samples over 365.58 s, largest gap 79.91 ms |
| Whole mean GPU activity | 20.90% including the desktop |
| First 482 timed fresh exchanges | 13.91/s, 27.01% GPU activity |
| GPU temperature at stop / peak | 46 / 53 °C |
| Device worker core at stop | 50 °C |
| Allocation peak / free minimum | 166 / 7,313 MiB |
| Native duty before / during | 8.70 / 6.78% |
| Verified persisted progress | 11 blocks, 2,082 exchanges, next tick 39,601 |

At 23:39:23.898 UTC, package samples of 55, **83**, 57 °C were
about 52 ms apart. The worker read 50 °C throughout. The minute
p95 was 63 °C. The 83 °C rule reduced the wall window from
1:1 to 1:7. Two successive cool windows completed before the
85 °C cutoff. The native monitor also saw 85 and 87 °C at
23:39:08.581 and 23:40:09.522. It had suspended its own worker
0.406 and 0.355 s earlier. Its mandatory quiet periods limited
native throughput. The offset device samples inside ±120 ms
reached only 79 and 74 °C respectively. A sample from one
observer cannot overrule a higher measurement by another.

The device feeder was granted one poll of work just before its
own 85 °C sample. These data cannot rule out workload heating
or assign a causal process. The preceding interval included
a separate [88 °C spike](TWIN_RESULTS.md) after other work ended.
The original native supervisor has continued checking hardware
throttling across the interruption, with no observed increment.
Additional bounded scheduler accounting began after the stop.
Use local records for process attribution. Do not publish raw
task identifiers or infer a culprit from timing alone.

The Warp process was killed by its guard as designed. Its final
CPU clock was unavailable. Treat it as missing. The first 11
blocks passed the original numerical digest, chain, interval and
finite journal checks from the setup identity. Resume only from
this verified prefix with a new guard record after both monitors
are clear and five complete cool minutes have passed. Recompute
the original rigid trajectory and require its matching state prior
to restoring the shell. The first attempt and all replay time
remain in the gross rate. Preserve the original temperature,
hardware and GPU limits. Full readback commands are in
[EXPOSURES.md](EXPOSURES.md).
