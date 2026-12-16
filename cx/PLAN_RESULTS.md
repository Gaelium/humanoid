# Planning decisions and latency · 16 December 2026 UTC

## Advance V for a dynamic check

The [registered comparison](PLAN.md) used seven paired single-arm
requests with historical completions and seven historical refusals.
The seven corresponding plans and seven refusals matched between
the frozen B and optimized V. All compared fields including the
logical check counts, command hashes, rejection summaries, model
assets and random states agreed across each pair. No dynamic task
or autonomous execution is credited here.

| Requests | B CPU s | V CPU s | B wall s | V wall s |
|---|---:|---:|---:|---:|
| Seven with plans | 13.213 | 6.707 | 13.412 | 7.749 |
| Seven refusals | 375.948 | 160.932 | 461.039 | 190.664 |
| Full matched set | 389.160 | 167.640 | 474.451 | 198.412 |

B is the ordinary Fable search at
`9824e719022a6a34198d291a9e92998af14a4aaa` on the original
machine. V is Codex vectorization and exact reuse within one
static scene. Each charged 319,134 logical checks. V performed
142,738 geometry evaluations. Time ratios were 2.32×
CPU [1.87, 3.24] and 2.39× wall [1.98, 3.36]. Intervals describe
family-mix sensitivity conditional on this selected panel. The
median CPU change on the seven historical completions was −33.7 ms.
V used less CPU in 14/14 comparisons. The 1.5× and 100 ms
[admission tests](PLAN.md) both passed.

**Regressions and scope.** Wall time rose from 0.402 to 0.420 s
for rack and 0.324 to 0.699 s for spoon. Most savings on accepted
plans came from the shelf request. The slowest rejection was a
mug, 150.498 to 78.232 s wall. This remains too slow for an
unobserved changing room. One timing per case cannot partition
the effects of scheduling, cache state and thermal rests. The
second portion of the experiment ran for 490.21 s, including
75.35 s of thermal rests, peaking at 87 °C package. The two
historical strata are deliberately balanced. Do not extrapolate
the aggregate latency ratio to normal household use.

Recompute the [public result](results/cxplan01_full.json) via
`cx.evaluate cxplan01 --full` using the original launch record at
`e1ed2c0e1716de1c3fe29a9c1bcb7c9da544f81a` and the single-worker
[native guard](GPU.md). The full panel includes all nine earlier
pairs. It adds five and does not count the pilot twice.

## Keep the supplementary N screen experimental

The [five remaining refusals](REACH02.md) passed the independent
program, counter and witness checks in all five attempts. The
[full records](results/cxreach02.json) confirm the CPU grouped
reach filter N used 120.240 CPU seconds versus 124.551 for V,
a 3.46% reduction. The gate required at least 5%. Wall time rose
to 163.847 from 143.862 seconds with slower cup, sink and mug
cases. The family-mix ratios V/N were 1.036 [1.006, 1.120] CPU
and 0.878 [0.777, 1.057] wall. Grouped reach used 43.21 s of
guarded rests over 164.77 s including setup, peaking at 89 °C.
N did improve on B's 287.403 CPU and 344.911 wall seconds here,
but most of that improvement was already present in V. Despite
the [earlier pilot](reach_results.md), both follow-up timing
gates failed. Preserve B, V, N and the GPU diagnostics.

Use `cx.reach_follow report` with the fixed local sources at
`407abf0fc3fe34864f8f31c8af1ade8ecb6c9ad3`. A new integrated
candidate should use V only in its registered single-arm scope,
verify the complete dynamic state and include a check that the
planned scene remains current before simulated motion.
