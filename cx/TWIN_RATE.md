# cxtwin02 · Useful CPU throughput beside the original room benchmark

The GPU must wait for the CPU after every loaded cloth exchange.
On the other hand, most checked transfers are still dominated by
the original MuJoCo stepping and branch-dependent planning. The
secondary processor currently runs at about 10% of one logical
CPU for those tasks. Can it safely use more of a cool interval?

## Local gate

Leave the current native job and all past timing studies
untouched. Test **only** CPU 26 while CPU 28 is running. Never
share this secondary slot with GPU work. Use the original
[cxtwin01](TWIN.md) lock, storage, thermal, system load, CPU
counter and host lease checks. Use five complete cool windows
before every invocation. Preserve the one-second maximum sample
gap, lower service holds, temperature waits and positive pacing
debt, including across any fallback. Stop on any incremental
hardware throttling, package ≥85 °C or worker/guard ≥76 °C.
Keep all attempts. No restart of an interrupted step in this
series and no change to the original control or machine settings.

Each tier tests one adjacent pair already passed under
[cxpace02](PACE_RESULTS.md) on CPU 28 alone. Within a tier use
the identical `cx.pace_work.native` loads and require exact controller,
state tape, frame count, credit and result identity for every
run. The two independent motion choices are drawer and cup.
Use consecutive order for each tier, from slower to faster
for drawer, reversed for cup. Avoid two timings of a different
computation. Stop the ladder at the first failed step and leave
the failed result public. No optional 1:1 tier.

| Index | Tier | Motion and ratio |
|---|---|---|
| 0–3 | 1 | drawer 1:7, drawer 1:5, cup 1:5, cup 1:7 |
| 4–7 | 2 | drawer 1:5, drawer 1:3, cup 1:3, cup 1:5 |
| 8–11 | 3 | drawer 1:3, drawer 1:2, cup 1:2, cup 1:3 |

A sample of package ≥83 °C or local core ≥70 °C returns
that job to 1:7 immediately and permanently and vetoes further
promotion. Require package p95 ≤65 °C, secondary worker peak
≤68 °C, both package monitors below 85 °C and no native duty
loss >2 points on any invocation. A slower control can also
veto the test. Each work time must beat its matched control,
and both pooled processing throughput and complete invocations
per wall hour must increase by ≥10%. Count setup, pauses and
shutdown in the latter. Compare CPU time separately. This is
a local gate for a subsequent monitored controller test only.
Original baseline measurements, including both directions of
historical failures, retain their recorded settings.

Invoke `bash cx/twin_rate.sh 0`, read `python -B -s -m
cx.twin_rate report`, then proceed in order after admission.
No additional task credit. Other host activity and frequency
scaling can influence these timings. Two action pairs cannot
support claims of sustained speed or machine reliability.
