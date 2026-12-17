# cxwork01 · Cost of preserving the reference during parallel experiments

## Before opening new comparisons

[Snapshot at 118 of 300 public room rows](results/cxwork01_118.json)
at 00:59:33 UTC on 17 December. The initial 50 belong to earlier
runs. The 68 completed requests in this invocation took 2,315.7
CPU s over 18,614.6 row seconds (12.44% of one logical CPU,
13.15 requests/h). The latest 20 took 868.6 CPU s over 9,075.6 s
(9.57%, 7.93 requests/h). Durations exclude abandoned work and
inter-row gaps. The task mix also changed. Do not extrapolate a
paired effect of scheduling from these two rates. No changes to
the live control.

The 12 companion GPU invocations through that point, including
five stops, used 3,734.0 s of sampled wall time. Board utilization
averaged 20.19%, 14.61 W. CPU feeder permitted to run 15.69% of
that time. Peak GPU 54 °C, minimum free 7,091 MiB. The four Grip
invocations, including restarts, saved 16,764 exchanges over
2,656.1 s (6.31/s), averaging 20.76% whole-device utilization.
The desktop shares these counters. The feeder's allowed interval
is neither its actual CPU usage nor the time when CUDA is active.
GPU work can continue while the host waits. The device also
waits for CPU-dependent rigid feedback in the cloth solver.
The [queued geometry benchmark](BOX_RESULTS.md) improved GPU
batch throughput, but preserved the faster CPU control for
the sequential planner. Never count GPU memory use as useful
computation.

Use `python -B -s -m cx.work_rates` only with the companion idle.
It reads the current ledger and all prior device attempts. The
immutable early table includes source digests and exact intervals.
Compute later snapshots separately. Never add overlapping wall
time or merge simulated-time and observed-time rates.

## Background and simulation load

The first [six-hour follow-up](results/cxthermal16_follow1.json)
after the [closure comparison](THERMAL_CHANGE.md) covers
19:00–01:00 UTC. Zero of 12 original predicted windows reached
85 °C, one reached 76 °C, and none of the 24 adjacent controls
reached 85 °C. All 12 target windows were resting. The original
guard still saw 20 episodes outside those windows, 3.357/h of
covered time. The simultaneous device guard captured three target
windows with no ≥85 °C observation, and four episodes outside,
3.869/h. Do not pool these samples. Browser closure coincided
with loss of the half-hour pattern. Other high readings persisted.

For the later [long1 interruption](results/cxdual02_long1_stop.json)
both guards recorded 85 °C at 01:13:45.113 UTC. The GPU job
stopped and left 482 verified exchanges. In a [20-minute
observation](results/cxdual02_preceding.json), all eight ≥85 °C
native samples occurred during requested rest, seven after the
GPU stopped. The 88 °C sample came 23.15 s into uninterrupted
native rest. In the last fully measured interval before each
high, processes named `code` used a combined 17–43 ticks,
versus 0–1 among selected Python processes (10 ms per tick).
The two last ≥85 °C samples came over 50 s into native rest.
Across measured bursts of the busiest editor process, the
largest runtime totals by last observed CPU were logical
8, 10 and 14. Threads migrate. Last CPU is not residency.
Observation cost 0.727% of one CPU, no counter increment.

The absence of simulation work at several peaks rules out
continuous simulation as a necessary condition. It does not
identify a unique heat source, rule out residual heat, establish
cause from scheduler samples or explain every startup spike.
The sparse primary log favors busy or hot intervals. Do not
interpret the event-conditioned ratio as a general risk.
Keep all stop rules, including the extra package stop for
simultaneous work. Do not change host or editor settings.
Reproduce this bounded readback with `python -B -s -m
cx.preceding` from the private observer records.
