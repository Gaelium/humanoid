# cxdual01 · Complementary native and GPU workloads on one laptop

## Scope and decision before the first launch

At 22:58 UTC on 16 December the owner requested measured concurrency,
batching and asynchronous work while preserving the original CPU
benchmark. This expands the scheduling investigation beyond
[cxpace04](ADAPTIVE.md). Leave the active single CPU job intact.
There is no intervention on its process, code, lock, fixtures,
thresholds or controls. No second native action. A separate **one**
GPU worker can test overlap on other cores. A concurrent exposure
changes the environment. Preserve its exact start and stop, match
it to the native logs and flag exposed actions for timing analysis.
Do not credit repeated GPU predictions as extra household tasks.
Do not pool exposed and native-only timings without disclosing the
difference. Retain the original forward temperature test on its
entire interval and disclose all overlap separately.

The earlier deep8 continuation spent 87–90% of its wall time
suspended, including times when its CUDA worker could have been
waiting for results. Active GPU time must be distinguished from
allocation, desktop activity and theoretical work/idle fractions.
The earlier MuJoCo Warp plate model disagreed with native physics
during release. It provides a computational control with a fixed
per-world output reference. The deployment decision is unchanged.

## Guard and admission

Run only beside a live CPU 28 public cxrooms02 process with its
verified exclusive CPU lease and existing fixed 1:7 fallback.
Wait for five complete minutes with package p95 ≤65 °C,
peak <85 °C, worker peak ≤68 °C and mean other load ≤1.25 cores.
The independent CPU watchdog and thermal limits are untouched.
The companion uses the **same shared accelerator lock**, checks
independent checkout lock inodes and foreign compute, and takes
a dedicated companion lease. It cannot run standalone. Check
the original CPU lease every second. Use CPU 24 for the original
device guard and CPU 26 at nice 15 for the new GPU feeder. No new
native simulation process, clock setting, driver, host service
or affinity change to an existing process.

The device retains all original light-mode protection including
CPU package and every visible CPU throttle counter, lane identity,
GPU ≥85 °C termination, ≥1,332 MiB free, independent polling,
background/service holds and 60 s rests after highs. Stop **only
the companion** earlier on package ≥85 °C, feeder ≥76 °C,
GPU ≥74 °C, hardware thermal slowdown or free VRAM <2,304 MiB.
Start only at ≤60 °C GPU and ≥5,376 MiB free. Impose an additional
1:7 measured CPU-time budget on the GPU worker, in series with
wall-time pacing. Charge the whole child process CPU clock plus
1 ms for each runnable poll. Include late work after suspension.
No banked idle credit. Keep at most one poll of ordinary overshoot
and measure the realized CPU fraction independently.

## Plate pilot

Use `bash cx/co_run.sh plate` only after the resource preflight.
Use the original GPU environment and blocking CUDA scheduling,
existing MuJoCo Warp graph and the 64 authenticated states from
cxrigid01. Compare 64 and 128 worlds. The larger batch duplicates
each of the same 64 states once. Repeat counts are computational
loads. Use 64, 128, 128, 64 in that order, with one warmup and
24 timed solves per group. Each world advances twenty solver steps,
5 ms total. Retain all state arrays locally and check the 25 terminal
features of every world against the prior GPU result under the
original tolerances. Check finite values, contacts and overflow
inside each step. The nominal wall ratio is 1:7 for both.
Maximum job time is 240 seconds including warmup and verification.

Report total wall and suspension, measured process CPU,
time-weighted mean NVML GPU activity and power, peak CPU and GPU,
minimum free memory, peak worker allocation, wall-time worlds/s
and aggregate CUDA-event intervals. CUDA events can enclose
host submission gaps. NVML also observes the desktop. Place the
observed CPU duty beside that of a preceding interval of the same
duration. That comparison is descriptive. Require no dropped
protection, full numerical agreement, feeder ≤12.5% CPU, no new
throttle counts and no >2 percentage point reduction in native
duty before a larger overlapping run. Advance a larger world
count only if throughput rises by at least 10%. Review any stop.
Retain failures and source hashes. No automatic escalation.

## First observation · 16 December 2026 UTC

The [plate record](results/cxdual01_plate.json) covered 91.71 s
starting about 23:05:48 UTC. The native job continued throughout.
The 91 °C package veto in the earlier thermal series occurred
at 22:57:16 UTC, before any companion was started. The new
pilot ran after cool admission. No existing CPU, device or
abort policy was changed in either process.

| Worlds per batch | Timed predictions | Predictions/s | GPU activity | Host CPU time / wall |
|---|---:|---:|---:|---:|
| 64 | 3,072 | 195.25 | 17.50% | 4.15% |
| 128 | 6,144 | 397.14 | 17.57% | 3.83% |

Larger batches gave **2.03×** the throughput even under 1:7.
Every timed result passed the GPU-to-GPU comparison. The full
job, including imports, compilation checks, geometry readback and
all 81.58 s of suspension, averaged 12.61% GPU activity and
10.65 W. Peak device temperature 45 °C, package 80 °C and
worker 65 °C. Peak worker allocation 388 MiB. Free memory
never fell below 7,091 MiB. The last observed process clock
accounted for 8.34% of one CPU over the invocation. Native
unsuspended time was 10.65% vs 10.04% immediately before.
The differences do not isolate processor contention, as the
underlying native task and background activity vary.

Reproduce from the local receipts with
`python -B -m cx.co_report DIRECTORY_BASENAME` using the
printed companion name. The CSV monitor is sampled, and the
native log only records transitions, high readings and every
five seconds. Readbacks can miss short transients between polls.
The original rigid disagreement with native release prevents
substitution. A separate loaded cloth comparison is warranted.
