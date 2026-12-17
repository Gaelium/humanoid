# cxdual02 · Scheduled processes during the short0 retry

The second launch retained 5,000 further exchanges before the
companion could no longer verify the original CPU lease, at
00:03:39 UTC, 17 December. The guard killed the companion at
54 °C CPU, 45 °C GPU. Its terminal CPU clock is unavailable.
The original supervisor continued logging. The host subsequently
showed the original process, accumulated CPU time, same lease,
and exclusive write lock on its own descriptor. This does not
prove precisely what was visible at the instant of the stop.
The guard now discovers the owner in the global lock list at
admission, pins PID, process birth, descriptor and device/inode,
then requires a live matching exclusive full-file lock using
the owner's descriptor information on every check. A missing
or changed record still terminates the companion. Thirty host
reads succeeded. There is no new lock on the production file.
No controller, score, affinity, temperature or throttle check
changed. A separate audit confirmed the first 36 linked blocks,
7,082 exchanges, including the original eleven. Subsequent
continuation begins at tick 44,601.

The actual device schedule went 1:1 → 1:7 in window 4 after
one 83 °C spike, recovered to 1:5 in window 9 and 1:3 in
window 14. No hardware throttle increment. Whole-job GPU
mean 19.73%, peak 53 °C, 7,287 MiB minimum free. Over the
first 4,400 timed new exchanges, 6.11/s and 19.14% mean GPU.
The agent's supplementary 83 °C rule is expensive. Reevaluate
the duration of the extra fallback separately. Retain both
attempts and their setup, working, idle and replay intervals.

## Passive observation

[Local readback summary](results/cxdual02_thermal.json) from
`python -B -s -m cx.peer_report`. The 1,200 s observation used
0.72% of one logical processor. It began after the first stop.
Apply the existing editor classification, which selects the
busiest editor process by total ticks over the observation.
A burst means ≥200 ms of that process's CPU time across all
cores during an approximately 201 ms sample interval. Preserve
the existing boundary exclusions. The 83 °C linkage threshold
is an exploratory analysis of the added schedule. No changes
to a running monitor or the original 85 °C analysis.

| Guard and activity | Matched intervals | ≥76 °C | ≥80 °C | ≥83 °C |
|---|---:|---:|---:|---:|
| Native, editor burst | 116 | 62 | 14 | 1 |
| Native, ordinary | 2,444 | 1 | 0 | 0 |
| Device, editor burst | 136 | 64 | 9 | 1 |
| Device, ordinary | 4,380 | 1 | 1 | 0 |

At 23:51:31.168 UTC the device monitor recorded 83 °C while
its feeder had been suspended. The worker core was at 51 °C
and the GPU at 50 °C. The corresponding 51 editor ticks were
about 510 ms of CPU time. Its largest sampled contributors
last ran on logical CPUs 8, 4 and 19 (physical cores 16, 8
and 35). The original simulation also ran for about 50 ms on
CPU 28. These are last-CPU observations. Thread migration,
unobserved processes and thermal delay prevent assigning a
specific hot die location or a fraction of heat to each job.
The native guard logs transitions and highs, the device guard
logs every poll and their periods overlap. Do not pool them.
This correlation supports background heating and does not
identify a particular editor feature. The observer was absent
at the original 85 °C stop. No applications, session settings,
clocks or services were changed.
