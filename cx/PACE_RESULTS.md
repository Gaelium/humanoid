# cxpace01 · Guarded pacing measurements

[Protocol, promotion and thermal controls](PACING.md).
The independent units for each step are two work types in reversed
time order. These are local timings, not independent estimates of
household success or a population confidence interval.

## Device, 1:7 → 1:5

**Pass at 1:5.** The [first four matched observations](results/cxpace01_cloth_04.json)
took 381.02 s at 1:7 and 279.70 s at 1:5 during the measured work.
Throughput increased 36.2%. This is a 26.6% reduction in elapsed
time. It includes rigid replay, all thermal rests during the
solve, contact computation and verification. It excludes setup,
private copies, deliberate idle controls and process startup.

| Load | Work/rest | Work s | Idle median °C | Package p95 / max °C | Worker max °C | GPU max °C | Peak activity |
|---|---:|---:|---:|---:|---:|---:|---:|
| deep8 | 1:7 | 197.47 | 51 | 58 / 82 | 59 | 44 | 66% |
| deep8 | 1:5 | 141.35 | 51 | 58 / 80 | 61 | 44 | 56% |
| both8 | 1:5 | 138.35 | 51 | 59 / 77 | 60 | 45 | 53% |
| both8 | 1:7 | 183.55 | 51 | 58 / 83 | 61 | 44 | 54% |

Each run matched 9,482 restored exchanges and the recomputed
200-exchange loaded block through Grip, including its exact
checkpoint chain. Each used 192 MiB peak device allocation.
At least 7,206 MiB remained free. The mean increase in package
p95 relative to idle was 0.5 °C greater in the faster runs.
Mean off-lane load changed by −0.016 CPU. No temperature or
throttling termination. Peak utilization covers the whole GPU.
No full-carry throughput or new garment score follows.

The first CPU control includes an independently anticipated
pulse at 15:51:56 UTC. Retain all pauses in the primary score.
Report a secondary sensitivity subtracting the known 60 s
hold and the eight-second lead from this control alone.
This intentionally overcorrects if some of the time was
already owed to other rests. Never use that calculation to
reverse a failed promotion.
