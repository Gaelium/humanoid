# GPU operation and measured limits · 16 December 2026 UTC

The RTX 4070 Laptop GPU can execute the frozen Warp simulations without
system modifications. Use it for the active coupled pile study and for
validated image operations. Keep the original native CPU branch as a
separate scoring control. Both the full-robot solver and the camera
renderer failed at least one cross-version check.

## One worker across both lines

Use the original Codex root. Inspect process names, CPU load, project
locks, both project storage footprints and the physical device before
bulk work. The execution sandbox lacked NVIDIA device nodes. The
authorized host command below sees them. A missing device, absent NVML,
unavailable monitor, competition or failed preflight blocks the GPU job.
Do not switch to another solver or change drivers. The wrapper uses
the existing `.local/gpu` interpreter and project caches.

```bash
ps -eo pid,comm,pcpu,psr --sort=-pcpu | head -20
lslocks --noheadings --output PID,PATH
nvidia-smi
source scripts/env.sh
python -m robot.storage
bash cx/gpu.sh probe
```

[The external monitor](device.py) holds the Codex root's
`.local/accelerator.lock` and `.local/cxjobs/cpu.lock` with nonblocking
exclusive flock for the lifetime of the simulation. The worker inherits
the descriptors. A cooperating external scheduler should acquire this
same accelerator inode before starting a GPU job, for example
`flock --nonblock "$CODEX_ROOT/.local/accelerator.lock" COMMAND` with
the absolute root above. Do not wrap `cx/gpu.sh` a second time.
Codex never writes a lock in the independent checkout. It checks for
legacy lock owners there via inode metadata and reads the physical GPU's
compute-process list before and throughout each run. This cannot stop
another program from bypassing the advisory lock. If another compute
worker appears the supervisor terminates its own group.

- The monitor runs on CPU 24 and the worker on CPU 28 at low priority,
  with one math thread. A CPU-only comparison uses `cx.cool` on 28.
  A first attempt sharing one CPU for monitor and worker had a 1.093 s
  telemetry gap. It was terminated and preserved. Its completed repeat
  with separate lanes had a maximum interval of 82.44 ms.
- Check NVML and the package sensor approximately every 50 ms, including
  setup, compilation, pauses and exit. Start at ≤70 °C GPU and ≥3,328 MiB
  free, ≥5,376 MiB for large dynamics. Pause submissions at 81 °C until
  ≤74 °C. **Terminate at 85 °C**, below 1,332 MiB free, on a gap over
  one second, or on telemetry or lease failure. A pause cannot interrupt
  a kernel already in flight. Keep submissions bounded.
- The CPU policy starts at ≤65 °C, inserts short rests starting at
  70 °C and longer cooldowns from 76 °C. Running work stops at 94 °C
  package temperature. This is a conservative project setting. Even an idle
  project recorded 97 °C in a 100 s passive log. Package peaks include
  other applications. Report all interruptions, including scheduler
  pauses inside timed regions. Never adjust OS power or thermal settings.
- Preserve `.local/cxjobs/device` CSVs and `.local/cx01/jobs` transcripts
  locally. The probe verified 4,194,304 values on CUDA and NVIDIA EGL.
  The host reported 8,188 MiB, driver 560.35.05, CUDA driver API 12.6.
  The existing Python 3.12.16 environment includes MuJoCo Core and
  MuJoCo Warp 4.1.0, Warp 1.20.1+cu12, CUDA toolkit 12.9 and Newton 1.9.0.
  The existing Python 3.10 environment retains MuJoCo 3.3.7.

### Suspended workers · 03:13 UTC onward

Some GPU runs ended on a single hot CPU package sample while the
simulator was already stopped. Monitor [both assigned cores](core_watch.py)
and their hardware throttle counters. A missing sensor, local throttle
increment or local reading of 94 °C or higher ends the trial. The kernel
can cache a core reading. Treat it as corroboration only and keep reading
the package independently. The original CPU-only control keeps its
unconditional 94 °C stop.

Only for a GPU worker **already suspended by the CPU supervisor**, allow
one 94–96 °C package sample to prolong that suspension. Verify every thread
in the worker tree is stopped, the pinned cores report at most 70 °C,
the interval is at most 150 ms and no previous exception occurred within
60 s. A failed check terminates the trial. Require at least 12 s more
rest and 2 s continuously at or below 65 °C before resuming. Terminate
after 120 s without cooling. Keep sampling the GPU during the hold.
The GPU's own **85 °C stop** and memory and competition limits always
take precedence.

In the first staggered R2 run a 94 °C package sample arrived at
93.1819 s while stopped. The monitor and worker cores reported 55
and 56 °C, neither throttle counter changed and the GPU was at 50 °C.
This does not identify the cause. Report elapsed time including the hold.

## Replays of archived cloth, 200 steps per world

Each parent used source `daddbd5b5ac8662d02eb9396eabce3d9480ad36e`
verified by the original replay loader. Every world started with the same
towel. All three reproduced the historical **shift failure**. Peak GPU
activity includes all graphics and background use during supervision.
Reported CUDA intervals, worker allocation and completed simulated steps
provide separate evidence that the worker executed on the device.

| Parent | Worlds | Measured wall s | Aggregate steps/s | Mean GPU % in solver | Peak worker MiB | Peak GPU °C | Strict match |
|---|---:|---:|---:|---:|---:|---:|---|
| flexhost-0000-0860e7ca | 1 | 0.123146 | 1,624.08 | — | — | — | yes |
| flexorder-0000-b6d00f03 | 1 | 10.461816 | 19.12 | 92.35 | 1,294 | 53 | yes |
| flexgpu128-0000-e5c55de1 | 128 | 0.460401 | 55,603.69 | 68.50 | 1,512 | 51 | **no** |

The throughput batch ran 25,600 steps in a 460.38 ms CUDA interval.
Pooled speed was 34.24× the single CPU lane. One world took longer
and the ordered single-world CUDA path was much slower. Solver precision,
ordering and batch size differ. The strict 128-copy repeat failed on
a 0.0001 mm endpoint coordinate change and 0.000120 vs 0.000084 mm
spread. Its maximum endpoint distance from the new CPU reference was
0.18595 mm. All displacement values exceeded 17 mm against the archived
3 mm limit. These repeated copies yield one configuration and no new
independent task trials.

```bash
source scripts/gpu-env.sh
python -m robot.storage --gb .5 taskset -c 28 nice -n 15 "$GPU_PYTHON" -B -s -m cx.cool robot.run replay flexhost-0000-0860e7ca
bash cx/gpu.sh ordered
bash cx/gpu.sh parallel
```

The last command retained its original nonzero replay result. No
tolerance has been changed. See the [machine record](results/cxdevice01.json)
for raw hashes, exit status, process allocation and exact measurements.

## Full two-arm dynamics across distinct states

[Protocol and rerun commands](RIGID.md) were frozen at
`488bded33773573e225c531f6c179e1b5316e9a6`. Five repeats after warmup,
64 independent initializations from a single recorded plate trajectory,
20 simulator steps per state. The medians include preparation of each
batch, resets and readback. Integration excludes reset and readback.
Setup includes a discarded warm run. CPU times are process seconds.

| Backend | Setup s | Batch ms | Integration ms | CPU ms | World steps/s | Bitwise repeats |
|---|---:|---:|---:|---:|---:|---|
| Original CPU 3.3.7 | 0.270 | 189.47 | 187.40 | 138.27 | 6,756 | yes |
| CPU 4.1.0 | 0.119 | 71.33 | 68.96 | 71.06 | 17,944 | yes |
| CUDA 4.1.0 | 119.333 | 38.27 | 32.64 | 37.63 | 33,445 | no |

**1.86×** throughput over the same-version CPU under the active thermal
guards clears the 1.5× speed target. The batch still exceeds the 5 ms
prediction horizon. Setup was dominated by cold compilation and pauses.
At these medians, setup amortizes only after about 3,607 batches versus
the same-version CPU. No real-time control claim. The 4.95× comparison
with the original includes a large CPU version effect. Peak board
activity 69%, worker 290 MiB, GPU 49 °C, CPU package 92 °C and minimum
free 6,945 MiB. The supervisor recorded 27.59 s of rest in 121.46 s.

| Prediction vs reference | Within all limits in every repeat | Plate mm | Pads mm | Angle ° | Linear m/s | Angular rad/s | Failing lanes |
|---|---:|---:|---:|---:|---:|---:|---|
| 4.1 CPU vs 3.3.7 CPU | 62/64 | 0.07844 | 0.01568 | 0.05122 | 0.01899 | 0.23099 | 49, 50 |
| CUDA vs 3.3.7 CPU | 63/64 | 0.09315 | 0.02455 | 0.03519 | 0.02347 | 0.13220 | 49 |
| CUDA vs 4.1 CPU | 63/64 | 0.03483 | 0.01206 | 0.03714 | 0.00774 | 0.16687 | 50 |

Only **62/64** CUDA predictions clear both controls. The failure is
plate angular rate at release, beyond the predeclared 0.10 rad/s gate
on tape frames 469 and 472. Every measured repeat identifies the same
lanes. CUDA repeat differences themselves stay within the gates, with a
maximum of 0.00208 rad/s relative to its first repeat. Treat CUDA rigid
results as diagnostics until these contact differences are resolved.
No force, clearance, intervention or execution credit follows from
these short, held-command predictions. Correlated states do not estimate
household success. Next separate input rounding from contact selection
and integration, and measure an independent native fallback cost.

## Depth, rendering and flexible contact

- [Paired image operations](../cxsense/cxdepth01.md) matched all 320
  frozen inputs with 4.41× and 26.69× median speed on cleaning and
  direct comparison respectively. Keep the original CPU implementations.
- [Ray casting](../cxsense/cxray01.md) reproduced all 320 contemporary
  CPU images, but zero historical images on either backend. Investigate
  the version transition before changing a camera or sensor benchmark.
- [Full pile dynamics](../cxcloth/protocol09.md) uses the production
  shell and monitored native robot with CUDA contact. The initial 282
  exchanges matched the archive before material contact. Require
  loaded contact agreement separately.

With the original local logs present, `python -m cx.device_report`
regenerates the compact record. This is a fixed audit of the listed
executions. Independent reruns receive new identifiers. Preserve both
sets, including misses and the interrupted first attempt.

## CPU synchronization trial

The [fixed comparison](WAIT.md) used the 64-world plate workload
in four fresh processes. The original treatment failed its flag
check before timing. Warp can briefly acquire and release a context
while reading free memory. cxwait02 held one reference through
startup, verified handle and scheduling flags, and released that one
reference. This affects only the current process. All four checks
then passed, with 48 of 48 batches inside the prior CUDA envelope.
The original release failures remain.

| Process | Setup s | CPU median ms | Wall median ms | Wall maximum ms | Peak CPU / GPU °C |
|---|---:|---:|---:|---:|---:|
| Default 1 | 3.43 | 25.762 | 25.762 | 40.858 | 74 / 47 |
| Blocking 1 | 3.33 | 13.173 | 34.380 | 45.871 | 78 / 47 |
| Blocking 2 | 8.79 | 12.052 | 32.238 | 48.220 | 85 / 48 |
| Default 2 | 3.77 | 30.304 | 30.310 | 40.611 | 78 / 48 |

Pooled medians 27.71 to 12.62 ms CPU (−54.45%) and 27.71 to
33.40 ms wall (+20.54%) meet both thresholds. The first pair
alone exceeds the elapsed penalty limit. Blocking 2 included a long
thermal pause. These few correlated runs do not establish lower
package temperatures. See the [measurements](results/cxwait02.json),
verified by `python -m cx.wait_report` against the private sensors and
arrays. Source `eeb1d7a72c8e6f5dfec67865fe7e33c9dd7e09a3`.

Test this wait policy on the coupled pile with
`bash cx/gpu.sh cloth-block-nodes2-grip-resume`. A fresh cell uses
`cloth-block-CELL-grip`. The wrapper changes synchronization only
and invokes the original study, same numerical checks, source and
input identity. Keep both method logs and report wall and CPU costs
for the complete attempt including all earlier interruptions. Compare
reaction bytes once under load. A verified grip recording is available
via `bash cx/gpu.sh cloth-view-nodes2-grip` after completion. This
uses a [tighter aligned inspection camera](../cxcloth/recordings.md)
and accounts for the renderer's own graphics allocation without
adding its compute allocation twice.

## Inverse kinematics for approach screening · cxik01

[The public requests](IK.md) generate 135,152 arm and branch samples in
7,168 lines. The pinned Fable inverse accepts 4,994 complete lines by joint
and reach limits. All 360 timed computations agreed in sign and repeated
bitwise within each method. The largest dense coordinate error was
2.04 × 10⁻¹⁴ and the largest minimum-margin difference was 8.89 × 10⁻¹⁶
or less. No obstacle clearance, dynamics or task success is implied.

| Whole panel | Median wall ms | CUDA event ms | Speed over CPU |
|---|---:|---:|---:|
| Fable vector CPU | 23.335 | — | 1.00× |
| Dense CUDA answers | 2.359 | 0.340 | 9.89× |
| CUDA line minima | 0.851 | 0.371 | 27.43× |

The 14 smaller requests give 6.92–7.78× individually for compact output,
7.40× by sums of medians. These repeated timings describe a fixed input
panel. The kernel sees an existing array of poses. Transfer is included
and building poses from scene observations is excluded. Aggregate setup
and warm-up took 485 ms. The first invocation stopped on the CPU package
at 94 °C before observed allocation. Its replacement took 2.495 s in
the supervisor with 53 ms of rests, 160 MiB attributed to the worker,
7,073 MiB minimum free and 47% peak board activity. GPU and CPU peaked at
46 and 71 °C respectively.

The [verified summary](results/cxik01.json) binds the panel, raw timings,
numeric outputs and telemetry to digests. Repeat the [registered
protocol](IK.md) in a fresh evaluation directory. For the original logs
use `taskset -c 28 nice -n 15 python -m cx.cool cx.ik_report`. This
recomputes the frozen CPU inverse, partitions the saved arrays, verifies
all 360 output hashes and decisions and checks the two supervisor results.
Next test early rejection inside ordinary planning with fixed commands,
full scene construction and the original collision engine.

## Planner, body interference and pile pickup · 16 December 2026 UTC

The [integrated planner test](reach_results.md) agreed on all nine
matched requests for the three methods, with 62,216 predictions
per grouped method. CUDA was 0.890 s slower summed across those
requests than native grouping. Retain the native implementation for
small groups. Use the original native 3.3.7 scene and collision
queries. Keep the separate CUDA path reproducible via
[the registered service](REACH.md) and `bash cx/gpu.sh reach`.

For higher throughput, [cxcase01](CASE.md) instead batches upright
geometry over poses, walls and placements, with separate CPU and
CUDA evaluations and validation at the safety thresholds. Its two
registered labels are `case-witnesses` and `case-full`.
[The tilt screen](../cxcloth/protocol13.md) uses label `edge`.
A computed contact opportunity never overrides a measured collision.

[The five coupled prefixes](../cxcloth/results09.md) use the original
rigid clock and the Warp shell, including gravity, self contact and
two-way coupling. Each includes 580,920 new shell steps over its full
chain. Use the [per-cell launch rules](../cxcloth/protocol09.md).
The films require a separate supervised invocation, for example
`bash cx/gpu.sh cloth-view-nodes2-grip`. Verify the exact local
folder with `cx.cool cx.film_audit FOLDER` under the modern host
environment. The original Grip replay gave 296 H.264 frames at
1280 × 720, 25 Hz. Keep the measured samples, videos and all
intermediate files local. The two GPU camera checks are
[foreground changes](../cxsense/cxmotion02.md) and
[hidden handles](../cxsense/cxblind01.md). Neither qualifies an
autonomous clearance veto or a camera purchase.

## Periodic host package excursions · cxthermal01

**Keep disk accounting on logical CPU 22 on this laptop.** The old GPU
launcher pinned the supervisor and simulation after starting the
storage guard. Its own children could still use any host CPU. The
unmodified [accounting code](../robot/storage.py) runs two `du`
walks, one per checkout, at reservation, 30 seconds after the last
check and on exit. The [new launcher](gpu.sh) sets process affinity
before starting accounting and still assigns 24 and 28 to the
supervisor and simulation. There is no driver, power, kernel, fan,
frequency or persistent affinity change. Keep the original storage
limits, leases, both checkouts, cadence and thermal controls.

In a [600 s passive trace](results/cxthermal01.json) the first
seven excursions to ≥85 °C occurred at intervals of 30.27–30.57 s.
The busiest logical CPUs at the peaks were 8 and 10, mapped through
sysfs to physical cores 16 and 20. All seven peaks occurred while
the device worker was suspended. This describes the observed
package sensor and scheduler counters. It does not assign the
package reading to a particular core sensor. None of the
24 physical core throttle counters advanced.

The first low-rate process list missed these short-lived tasks.
A separate check sampled only the accounting process's direct
children every 27 ms. It verified the executable name `du`, CPU
and progress of both walks for the sixth and seventh cycles
and the exit cycle. [The observed samples](storage_observations.csv)
are ordered by cycle and checkout. Near the first scan the scheduled
CPUs changed from 12 to 10. At the next, the leading walk ran on
0 and 8. The exit walks ran on 10, peaking at 94 °C during
the direct check and 95 °C in the separate package monitor after
the worker exited. Ordinary scheduling and sensor skew limit
attribution. The repeated pattern, direct witnesses and separate
intervention support disk accounting as a contributor. They do
not identify every spike. In particular the 97 °C and 94 °C
earlier aborts lack contemporaneous process witnesses.

### Intervention and overhead

With no simulation, four recurring pairs on CPU 22 (physical 38)
had sampled package maxima of 65, 75, 63 and 63 °C. The full
131.12 s guard log peaked at 82 °C. The scan costs rose from
roughly 37–39 ticks to 73–76 per cycle at 100 ticks/s. Last
observed ticks omit the ends of the processes. Background load
and simulation duty differed. Treat the idle change as a check
of scheduling and feasibility, not a controlled estimate of
cooling. Two subsequent NVIDIA film runs peaked at 83 and 85 °C
on the package. Other excursions remain possible.

For native runs use the following nesting with the project's existing
environment. Keep all host records in the Codex checkout. The
demonstration command runs an idle observer for four budget checks.

```bash
taskset -c 22 python -B -s -m robot.storage --gb .03 \
  taskset -c 28 nice -n 19 python -B -s -m cx.cool cx.storage_lane
taskset -c 20 nice -n 19 python -B -s -m cx.heat_probe 600
taskset -c 20 nice -n 19 python -B -s -m cx.heat_event 180
python -B -s -m cx.heat_report TRACE.jsonl --guard DEVICE.csv --compact
```

Run the observers only for bounded intervals when investigating heat.
Use the host PID namespace. No special tracing permissions are needed.
The first broad prototype stopped above 3% of one lane. After bounding
the number of open task handles and lowering scan frequency, the
observer used 1.382% of a single lane over 7,949 samples. The additional
short-lived task check cost 0.629% of a lane over 180 s. Its first
version used task-group rather than per-thread accounting for some
new threads. Direct children were confirmed separately. The current
version reads thread-specific statistics. The summary rejects
migration or an ambiguous busiest CPU for individual attribution.
Group labels are limited, and no command lines or environments are
read. Keep IDs and trace files private. The monitors observe only.
They cannot authorize GPU or CPU work. On repeated thermal stops
use lower-load checks and investigate before continuing simulations.

### Check under sustained work

In the next [original R2 continuation](results/cxthermal02.json),
a ten-minute observer used 0.586% of a lane. All 40 observed
accounting children (20 pairs, including reservation) stayed on
logical 22. The shutdown scan fell outside the observation window.
The guard recorded ≥85 °C during three of the 19 recurring pairs.
Eleven additional hot samples fell outside their observed bounds.
The highest observed package reading was 92 °C. The guard and
worker core channels peaked at 59 and 66 °C. Short-lived threads,
background scheduling, the thermal lag of other components and
sampling skew remain possible contributors. There was no CPU
abort. The worker rested 104.352 of 601.860 s, or 17.34%.
Keep the accounting binding. Avoid attributing the full change
in duty cycle to it because the path, contact rule and restart
load also differed. Keep monitoring and retain all temperature
limits and the separate GPU check.

### Which host processes coincide with the remaining spikes?

The [bounded probe](heat_probe.py) now has an optional `--groups`
mode. It also reads the cumulative user and system counters of up
to eight processes already identified in the occasional discovery
sweep. It checks start ticks and labels on every update. These totals
retain work on migrating and untracked threads within those processes.
They overlap the watched thread counters. Never sum the two series.

[Pairing](heat_delta.py) takes one peak per ≥85 °C episode. It
matches the worker lane to within one tick, observation interval to
within 12 ms and starting guard state exactly. Prefer the closest
worker activity and then closest time. Cooler reference samples must
be <76 °C, within 30 s, over one second clear of hot readings and
unused by earlier matches. In process mode require identical observed
process sets, including zero deltas. Report unmatched peaks. A native
guard only records transitions and 5 s heartbeats. The device guard
records every sample. Each has a separate timestamp tolerance. State
is the most recent reading at the boundary, subject to logging delay.
Neither run duration nor observation cadence is a task count.

- [Native motion](results/cxthermal03_pairs.json) included five peaks
  at 85–91 °C in 180 s. The observer used 1.085% of one CPU lane.
  The worker on logical 28 (physical 44) was often the busiest during
  both hot and cool periods. Against five local matched samples,
  watched Python threads had a median change of zero 10 ms ticks.
  Watched `code` threads rose on four pairs, median +8 ticks across
  their threads. A concurrent 87 °C package reading included core
  12 at 88 °C and core 44 at 71 °C. Core 12 is logical CPUs 6–7.
  Logical 12, which had a stationary editor thread, is **physical
  24**. There is no demonstrated source for the physical 12 reading.
  This initial trace had thread coverage only.
- [Staggered R2](results/cxthermal04_pairs.json) used the additional
  process counters for 180 s, costing 1.324% of one lane. Just one
  85 °C peak, transitioning from run to rest, paired with 68 °C
  3.77 s earlier. Core 44 read 57 °C. The package sample included
  32 active ticks on all lanes versus 13. Of those, `code` registered
  23 versus 6, Python 8 versus 11, and Codex 2 versus 2. Process
  and scheduler reads are asynchronous and rounded separately.

These are opportunistic associations. Surface temperatures, scheduler
activity, moving threads and reported core sensors have different
time resolution. CPU tick counts do not measure power. A process
label can pool multiple processes. All monitored core throttle
counters stayed unchanged. Do not suspend unrelated processes or
change system controls on this evidence. Keep the original cooling
limits, exclusive worker leases and accounting affinity. The thermal
abort in any subsequent job still requires independent review.

Reproduce in the Codex root using the [existing observer procedure](#periodic-host-package-excursions--cxthermal01).
Use a fresh private basename from the probe and a fully closed guard
covering the trace. Omit `--groups` for thread-only samples. Keep all
raw telemetry, process and thread identifiers local.

```bash
taskset -c 20 nice -n 19 .venv/bin/python -B -s -m cx.heat_probe 180 --groups
taskset -c 20 nice -n 19 .venv/bin/python -B -s -m cx.heat_delta "$probe" "$device_guard"
taskset -c 20 nice -n 19 .venv/bin/python -B -s -m cx.heat_delta "$probe" "$cpu_guard" --native
```

### Quiet window and background rate

The next two probes observed the same guarded aim-only run. The
[first window](results/cxthermal05_active.json) overlapped analysis.
In the [quiet window](results/cxthermal05_quiet.json) Codex issued
no further commands or edits for 180 seconds, while the existing
simulation, probe and supervisors continued. All three quiet peaks
(85–87 °C) coincided with bursts from one `code` process. Its main
and foreground-pool threads changed lanes. The busiest logical
lanes included 11, then 10 and 19, then 0, 12 and 14. The simulation
lane 28 on core 44 read 57–58 °C. These readings do not isolate the
physical source of each package maximum.

The [cohort check](results/cxthermal06.json) chose the tracked
process consuming the most ticks across all three process-mode
windows, irrespective of temperature. It was the same `code`
process. There were 4,840 covered intervals out of 5,083. When
it used at least two CPU lanes on average within a sample, 4/96
intervals reached ≥85 °C. Another 73/96 stayed below 76 °C.
Among the other 4,744 covered intervals just one reached 85 °C,
with the process at 1.95 lane equivalents. Thus multi-threaded
bursts coincided with peaks but often occurred without heat.
The threshold and inspection were retrospective. Durations and
scheduling vary, samples are autocorrelated and many processes are
unobserved. The exercise gives no causal fraction or safe thermal
exemption. A quiet command channel alone did not remove the peaks.

Use `python -B -m cx.heat_cohort "$first" "$second" "$quiet"`
on the observer lane. Supply only completed chronological basenames
from the same system, checking process continuity in private logs.
Each local ID stays private. The published summary keeps tick deltas,
group labels and lane numbers. Leave the editor and all other users'
work unchanged. Give priority to longer supervised batches and avoid
high-rate extra temperature polls or repeated directory walks.

### Native optical control · 16 December UTC

The three new [full pressure runs](../cxcloth/results14.md) completed
without an abort. The highest package sample was 93 °C on the dense
run at 06:02:54.820 UTC. The worker was paused, with its own core at
60 °C, the supervisor's at 58 °C and GPU at 59 °C. Two samples
reached 90 °C or higher. Neither watched throttle counter increased.
There was no per-process probe at that instant, so the earlier editor
association cannot identify the source of this particular event.

A [new 180 s trace](results/cxthermal07.json) during the subsequent
native [camera study](../cxsense/cxview03.md) collected 2,385 samples.
The observer consumed 1.354% of one lane. The package peaked at
79 °C, with no observed throttle increments across the cores.
No qualifying burst occurred for process attribution. The full
619.990 s camera run peaked at 88 °C and spent 283.870 s resting
under the original limits. These pauses are part of measured
throughput. The camera run and the high-load cloth run are different
workloads. Maintain the fixed limits and the accounting placement.

A separate three-minute trace spanning CPU planning, evaluation
and a subsequent search began at 06:46 UTC. It peaked at 83 °C
over 2,385 samples, with 1.139% observer CPU and zero changes in
the sampled throttle counters. The trace crosses guard boundaries.
Do not assign its samples to a single simulation job. No concurrent
simulation, core binding change or system-level thermal change
was made.

## Recurrent background pulses and reduced work · 16 December UTC

During [cxview05](../cxsense/still_protocol.md), the
[supervisor stopped the first attempt](results/cxthermal08_stop.json)
at 07:00:48.826 UTC. The last two package readings, 51.6 ms apart,
were 66 and 94 °C. Both assigned cores read 51 °C, GPU 48 °C,
with no watched throttle count changes. The package reached at least
85 °C at elapsed 130.159, 135.886, 147.606, 153.491 and 159.173 s.
Gaps were approximately 5.73, 11.72, 5.89 and 5.68 s. No concurrent
process-level trace exists for these exact peaks. Preserve 525
complete rows and their digest. No outcome-dependent restart.

With all simulations stopped, a [600 s passive window](results/cxthermal08_idle.json)
saw 97 bursts from the same tracked `code` group as in the earlier
cohort. Of 96 gaps, 93 lasted 5.5–6.6 s, median 6.040 s. All 17
samples at or above 67 °C coincided with bursts. Package maximum
was 77 °C, no throttle increments. The busiest lanes at the two
maxima included 12 and 10 on physical cores 24 and 20, then several
tied lanes. Its main thread last ran on logical 12 and 7. Processor
affinity, scheduler activity, core sensor readings and package heat
are different observations. Even a similar rhythm cannot establish
the source of the unsampled abort. Other users' processes remain
unchanged.

To reproduce the descriptive check, run the bounded passive probe
with `600 --groups` as above on an otherwise quiet host. Then on
lane 20 run `python -B -m cx.heat_bursts "$probe"` with the completed
private basename. The observer used 1.154% of one logical CPU for
4,143 samples. Select the most active tracked editor by total ticks.
A burst here requires ≥0.20 CPU seconds from that process in a
single interval. Merge hits up to 460 ms apart. Interval duration
can adapt to probe cost. This definition, temperature cutoff and
gap range were selected retrospectively. The comparison is not a
predictor of the next spike.

### Optional additional work limit

`bash cx/gpu.sh still-resume --paced` uses the same registered study,
device and locks. The host equivalent uses `-m cx.cool --paced`
before the module name. After each measured interval of child work,
require at least three times as much suspension before allowing
another interval. Longer thermal rests earn no advance credit.
Signals target only the child group. The temperature and memory
checks continue at their usual cadence. Paced operation also stops
at a 94 °C CPU package sample even during suspension. It does not
use the former isolated suspended-sample exception. Retain the
85 °C GPU abort, lock and free memory checks. A one-second gap
aborts pacing. Include pauses in elapsed cost and keep throughput
claims separate across schedules.

Twenty-four targeted guard, observer and interlock tests passed
before a reduced-load smoke test. It required 8.349 s including
6.306 s of pauses. CPU peaked at 70 °C, GPU at 43 °C and minimum
free memory was 7,304 MiB. Recheck process activity on the resumed
window. Stop bulk work again if interruptions recur.

### Reduced-load continuation

The [overlapping 180 s trace](results/cxthermal08_paced.json)
used 1.645% of one lane. It recorded 28 bursts from the same
editor group. Of 27 gaps, 26 lasted 5.5–6.6 s, median 6.187 s.
All six observed package samples ≥76 °C coincided with at least
0.20 CPU seconds of group activity in the same sample. At 81 °C
the busiest logical lanes included 10 and 8 on physical cores 20
and 16. The main thread migrated. No observed throttle counter
increased. The package maximum in the separate, faster supervisor
log was 82 °C. Different observer intervals affect burst counts.
The overlap is consistent with an external contribution. It cannot
assign a heat fraction to any process.

The [resumed motion check](../cxsense/cxview05.md) completed with
264.472 s of suspension in 346.752 s. Worker activity was permitted
for 23.7% of elapsed time. Keep this option for lower-load checks
and consider thermal state alongside throughput. The interrupted and
resumed portions have different workloads.

### Link supervisor peaks to lower-rate process samples

A 30-job paced cxrooms02 extension completed in 3,224.40 s,
2,495.59 suspended. Its historical native CSV first reflected
a 93 °C maximum at 08:08:19.860 UTC, in a row reporting 51 °C.
The logger had recorded only transitions and heartbeats. This is
an interval observation of heat, with **no** process measurement
for that peak. The new native logger also retains every reading at
or above 76 °C, including while already suspended. The GPU guard
already retains every temperature. Limits and actions are unchanged.

For extended measurements, append `--groups --sparse` to the
[host probe](heat_probe.py). Select a bounded 600, 1,200, 1,800
or 3,600 s window. Its measurement period starts at 200 ms and
may increase to 250 ms. It exits above 1.2% of one lane after
30 s. The sampling schedule does not affect the separate, faster
supervisors. Record the probe basename privately.

Use `python -B -m cx.heat_link "$probe" "$guard"` with closed
local logs and add `--native` for CPU supervision. Retain the
previous burst threshold of 0.20 CPU seconds per observer interval.
The new interval is longer, so compare rates only within this
study. Select the previously implicated editor by cumulative work,
without consulting temperatures. Within each fully covered time
interval, record the largest supervisor sample ≥85 °C, count all
such samples and retain the immediately preceding guard state.
Report uncovered hot samples separately. The recorded UTC values
follow guard decisions. Samples can straddle boundaries. Logical
lanes indicate where a thread last ran, and tied busiest lanes
reflect all activity. No process or causal fraction is inferred
from temperature alone. Use a single ordinary passive observer.
Keep raw records and process IDs local.

A 30 s compatibility check with no simulation running reached a
**92 °C package sample**. The observer used 0.727% of one logical
CPU. In that 250 ms interval logical CPU 10 on physical core 20
was busiest with 18 ticks, yet the previously identified editor
group accumulated only five. Its main thread last ran on logical
CPU 8 and had migrated. This contradicts attributing every event
to the editor. Eight groups are a subset. To help distinguish
unobserved userspace, worker and kernel contributions, the new
sparse trace also splits scheduler counts into user, nice, system
and interrupt ticks using the same read. Lane activity alone cannot establish its temperature.

### Check both sides of a timestamp boundary · cxthermal09

The [10-minute sparse camera observer](results/cxthermal09_span.json)
used 0.572% of one lane at 2,400 samples. No supervisor readings
reached 85 °C CPU. The subsequent 20-minute observer used 0.596%
at 4,788 samples. Observed core throttle counters were unchanged.
A targeted inventory of the same active editor identified 41
threads, including 31 foreground pool threads. Its allowed CPU
list covered 0–31. Do not change their scheduling.

The [linked camera replay](results/cxthermal09_rolling.json)
reached 86 °C CPU once. The fast supervisor sampled 55, 86 and
61 °C over 103 ms. Worker and supervisor cores read 51 and
49 °C at the high sample. One assignment to the slower process
counters puts it in an interval with 36 editor ticks, one worker
lane tick and a busiest-lane tie among 2, 8, 14 and 18. In that
interval 15 of the 16 ticks on the tied lanes were user time.

The [bracketing check](results/cxthermal09_edges.json) also
shows an independent package sample of 86 °C only **0.3 ms**
before the recorded supervisor timestamp. That reading belongs
to the preceding interval, with 23 editor ticks. CPU 28 on core
44 was busiest with nine nice ticks. All displayed core sensors
were at most 51 °C. Both intervals pass the existing editor burst
criterion. The difference is smaller than the supervisor's UTC
timestamp resolution. Do not claim one hottest core, assume
every tick belongs to a specific process, or assign the spike
solely to the editor or worker. Of 125 burst intervals and 2,737
others with editor counters in the first alignment, only one
burst interval contained a high supervisor reading.

Run `python -B -m cx.heat_edges "$probe" "$guard"` alongside
`cx.heat_link` for independent high observer samples. The former
includes all valid process intervals in guard coverage, without
requiring an editor counter on each one. The latter counts high
supervisor samples only within intervals containing that process.
Both check unchanged throttle readings. A time boundary or brief
pulse can give different peak observations even at similar
cadences. These tools are for offline analysis only.

An [independent 86 °C reading](results/cxthermal09_nodes8.json)
during the original R8 pickup fell between 62 and 55 °C
supervisor samples 52 ms apart. The preceding 250.4 ms contained
58 ticks from the editor group. CPU 2 on core 4 was busiest with
six user ticks and one system tick. The supervisor maximum was
83 °C over the complete job. Include both observations. Neither
probe provides a continuous upper bound. Keep the reduced-load
work schedule and all original stops.

### Hour of lower-load observations

[Three successive cloth jobs](results/cxthermal10_r8.json)
overlapped a single 3,600 s host observer with 14,340 samples.
Its measured cost was 0.646% of one logical CPU, peak 80 °C.
Supervisors reached 83, 82 and 84 °C. In 14,259 intervals
covered by the tracked editor process there were 596 bursts under
the fixed 0.20 CPU second rule and zero readings ≥85 °C in the
supervisors. This corroborates a periodic process without making
it a reliable predictor of hot events. Throttle counters did not
increase. Use the same fixed sampling cadence only for bounded
windows. The worker guards continue throughout each run.

### Native replay and scheduler timing · cxthermal10 and cxthermal11

The [half-hour observation](results/cxthermal10_native.json)
overlapped the 18 remaining cxwheel03 replays. Observer cost
0.678% of one CPU, 8,953 readings, peak 83 °C. Guard peak 84 °C.
The editor had 286 bursts among 8,255 covered intervals. No
reading ≥85 °C in this guard record.

The clock tick counters can miss many short threads or omit
their contributions to a burst. For a separate bounded measurement
run a single `taskset -c 20 nice -n 19 .venv/bin/python -B -s -m cx.heat_runtime 1800`
beside an existing supervised job. This observer reads the
per-thread runtime field of Linux schedstat and the previous
group counters. It retains up to 64 threads from eight active
groups. A complete scan of the running editor may exceed the
remaining capacity. Report untracked CPU time separately.
No command lines, environment values or document titles are
collected. Keep the raw identifiers, output and logs local.
The same 0.8% slowdown and 1.2% cost stop apply after warmup.
Do not run both observers together.

After both finish, run `python -B -m cx.heat_runtime_report "$trace" "$guard"`
under the native guard, adding `--native` only for a native
comparison log. Report CPU time aggregated across the selected
editor's threads and the elapsed intervals with at least 200 ms
of group CPU time. Pulses within 0.5 s are one episode. Link
only supervisor times between counter sweeps, excluding 1 ms
adjacent to either boundary. Preserve unassigned high samples.
The last logical CPU of a thread may differ from the one on
which it consumed most of its time. Hardware counters, scheduler
samples and package readings have different update periods.
A burst does not identify a heat source without further evidence.

### Strict recovery after the 12:08 stop · cxthermal12

A new `--light` option on `cx.cool` and `cx/gpu.sh` caps work to
one unit per seven units of rest using actual measured intervals.
Both `--paced` and `--light` also add a 60 s pause from any
CPU sample ≥85 °C or 5 ms of measured PackageKit service CPU
activity in a monitoring interval. The latter counter is read at
most four times per second when present. This supplementary rule
came from an observed coincident maintenance window. It cannot
identify a specific culprit. Any existing stop still applies
during that pause, including CPU 94 °C, GPU 85 °C, low memory
and another worker. GPU jobs retain the independent core checks.

On this laptop both paced variants also read the thermal throttle
counters of all 32 logical CPUs once per second and at normal exit.
A changed count aborts the job. This covers both logical siblings
of each performance core. A device sample might precede an external
activity spike, so never infer an earlier process identity solely
from the last CPU in a subsequent process list. No changes to the
host or other applications are part of this experiment.

The [30-minute runtime measurement](results/cxthermal11_runtime.json)
cost 0.788% of one logical CPU. The leading editor process ran
for 139.13 CPU seconds in the burst intervals. Observed foreground
pool threads accounted for 110.36 s and the leader for 24.67 s.
The unassigned balance after including the compositor and other
identified threads was approximately zero within scheduler
rounding. During ordinary intervals 534.73 s of group time
included 534.60 s of measured threads. These totals can differ
slightly in either direction because the clocks are read
sequentially at different precision.

The median gap between 274 burst episodes was 6.437 s.
In the secondary comparison at the existing CPU rest threshold,
36/300 burst intervals and 4/8,585 others contained a sample
≥76 °C. The foreground editor process most often accumulated
warm-interval time with last CPU 10 on core 20 and CPU 8 on
core 16. At ≥80 °C the counts were 6 and 3. No sample reached
85 °C during the overlapping half hour. These correlated
intervals are descriptive. They cannot establish a causal
effect of the editor on the later trip.

[The interruption analysis](results/cxthermal12_stop.json)
counts 15 recorded CPU package shutdowns from 01:46 to
12:08:32.989 UTC. Ten followed a recorded rest decision.
All six with per-core monitoring had worker readings at most
57 °C and guard readings at most 59 °C on the shutdown sample.
A rest decision means the supervisor requested suspension.
Thread state was not independently confirmed in every case.

The R8 original-site continuation stopped at 170 saved blocks
after 2,947.581 s with 2,280.231 s of rest. Of 55,809 guard
samples, 43 reached 85 °C CPU, 42 following a rest decision.
The final sequence rose from 57 through 83, 90 and 93 to 94 °C
in 207 ms. The GPU reached 49 °C over the run, with at least
7,329 MiB free. During the last cluster the new quiet period
would have withheld every one of the 1.3514 s of requested
work after the first 85 °C sample. Replaying unchanged
temperatures still gives an abort. No prevention claim.

A local system service timing review found a failed PackageKit
cache refresh lasting 17.747 s to 12:08:32.763 UTC, overlapping
the first high cluster sample at 12:08:15.214. The first
recorded transaction completion was 226 ms before the shutdown.
The subsequent update query completed at 12:08:35.555. The
service log had no other entries from 01:40 through 12:10 UTC.
This is one coincident maintenance window among 15 interruptions.
No message bodies or local service records are published.

During the 499.139 s separating the runtime and post-event
observations, the counters sampled on logical CPUs 6 and 10
increased by 1 and 7 respectively. The former shares physical
core 12 with CPU 7, the latter core 20 with CPU 11. Earlier
probes used only one sibling on each of 24 physical cores.
The samples bracket the shutdown. They cannot place all
increments at that instant or show which tasks were running.

With simulations off for a further 600 s, the observer used
0.666% of a CPU and reached 85 °C once in 2,400 readings.
CPU 8 on core 16 was busiest with 19 nice ticks and one
system tick. The leading editor accounted for four group ticks.
The simultaneous core sensor maximum was 82 °C on core 20.
The busiest lane and hottest reported core need separate
interpretation. No throttle changes during the idle observation.
Use the guarded `cx.heat_incident RUNTIME.jsonl IDLE.jsonl`
to reproduce the incident analysis from the original local
traces and supervisor logs. Preserve the failed attempt alongside
any continuation.

[The R8 light recovery window](results/cxthermal12_recovery.json)
provided 1,790 matched intervals. All nine ≥76 °C interval
readings occurred in the 72 editor burst intervals. The other
1,718 had none. Peak package 82 °C, GPU 46 °C, no throttle
changes, observer CPU 0.763% of one lane for 600 s. This
repeats an association at the lower rest threshold with no
direct evidence for a specific process at 94 °C.

### System load and core 20 · cxthermal13

The first test of the additional throttle guard [ended on core 20](results/cxthermal13_service.json).
Both sibling counters on logical CPUs 10 and 11 increased by two.
Treat these as correlated observations. The guard assigned to CPU 28
stopped the native process group. Of 799.35 seconds of wall time,
705.28 were suspended. Six complete cxwheel04 rows remained in the
journal including the original two. Keep the immutable readback
protocol for every continuation.

The last run interval ended at 12:46:24.588 UTC. System logs
timestamped automatic APT maintenance 19 ms later. All 86 subsequent
guard readings through 12:46:29.748 still requested suspension.
63 reached 85 °C and nine reached 90 °C, with peak 93 °C. The
counter check terminated the run before the 94 °C trip point
appeared in the log.

System accounting for the upgrade unit reported 117.48664 CPU
seconds from 12:46:24.607 to 12:48:30.067, a 125.46 s interval.
The process snapshot at 12:46:52 found the unattended upgrade on
CPU 11 and a lower-priority update check on CPU 10. They had
started around 12:46:25 and 12:46:41 respectively. The second
process cannot explain the earlier trip. After the stop, the
service had used 33.35 CPU seconds by 12:47:05. The standing
PackageKit service had negligible CPU at that time.

| Recorded interval | Scheduler coverage, s | Low-priority time on core 20, s | Same category on CPU 28, s |
|---|---:|---:|---:|
| Before maintenance | 124.82 | 0.00 | 16.14 |
| Maintenance | 124.80 | 23.06 | 2.42 |
| After maintenance | 124.82 | 1.80 | 0.17 |
| Initial overlap with the guard, a subset of maintenance | 5.03 | 3.09 | 0.02 |

The overlap includes 1.98 s on CPU 10 and 1.11 s on CPU 11.
The scheduler time for a logical CPU includes other processes.
Whole-service CPU time includes every priority and processor.
Temporal evidence supports a connection to system maintenance.
The selected thread counters missed the short-lived process mix
at onset. They cannot prove which thread heated the core.
The observer continued across this interruption. The paired
file binds the exact prefix through the post-service window.

A later **offline analysis** was stopped at 12:51:54 after
0.10 s of active time in 2.02 s. Both siblings on physical cores
12 and 20 changed by one and three respectively. Peak 93 °C.
A browser and content processes started around that time. No
browser content was examined. Simulations remained stopped.
An 85 °C observation without a simulation and an earlier editor
association already showed there was more than one kind of spike.
Do not equate a correlated application with proof of the cause.

### Additional scheduling checks

The paced guards now defer launch for active daily package units.
During execution they request 60 s of additional rest after
maintenance activity. `--light` also observes host CPU time at
most five times per second. It requires three seconds of quiet
on startup. A single lane at 60% low-priority CPU, two intervals
of total work at 1.75 logical CPUs, or one at 3.5 request three
seconds of additional rest. The counters include project work.
These are conservative scheduling choices for this laptop.
No threshold can suppress a temperature or throttle shutdown.
Only project workers receive signals.

A [retrospective check](results/cxthermal13_background.json)
on existing traces with different sampling times would have
withheld all 2.00 s of the short analysis window, 50.77% of the
service interval and 3.02% of a separate 1,789.22 s baseline.
These are estimates of extra hold eligibility, overlapping other
pauses. They cannot predict reduced heat or actual job latency.
The service check complements the scheduler check because a
new maintenance task may ramp up before crossing an activity
threshold. Leave independent services and applications alone.

Run `cx.heat_service RUNTIME.jsonl GUARD.csv` and
`cx.heat_contention PRIOR.jsonl RUNTIME.jsonl` under
`cx.cool --light`. The first reads one local supervisor log
and a bounded prefix from the per-thread observer. Service
start, finish and aggregate CPU nanoseconds are fixed local
observations in the analysis. The second tests the scheduler
decision on pre-existing inputs. No device is needed.

The hour-long passive observer spanning the maintenance
interruption and later analysis ended with the expected
counter-change warning. Over 17,906 readings, cost 0.761% of
one CPU. Observed increments on the first logical sibling of
cores 4, 12, 16 and 20 were 7, 1, 6 and 12 for the entire
hour. The two stops and a period without simulation are
included. Do not classify the full trace as a stable baseline.
The final fourteen digital readbacks used the updated supervisor
for 3,023.92 s including 2,699.96 s suspended. All throttle
counters remained stable during that job. Three 92 °C readings
at 13:21:54 UTC occurred during requested rest. The busiest
logical CPU was 10 and measured editor activity was small.
Attribution for that short interval remains open.

An additional incident on 16 December provided an independent
check. At 14:32:40.878 UTC, daily package maintenance began while
robot simulations were off. The new preflight declined to start
a comparison command. After the service finished at 14:33:09.330
its recorded CPU time was 24.673444 s over 28.452 s elapsed.
The host reported unattended upgrade activity on CPU 8 and an
85 °C package reading near the end. The counter on CPU 10 had been
109,599 during the earlier observer at 14:24:22. At 14:33:11
CPUs 10 and 11 read 109,704, a change of 105 on the shared core
20 counters. CPU 28 remained at zero. The code running until
14:30:22 had checked all counters without change. This brackets
substantial throttling without an active simulation. The counter
gap is wider than the maintenance interval. It cannot isolate the
contribution of the updater. The comparison ran after the service
exited, with a 59 °C peak.

A separate [prospective timing check](THERMAL_PERIOD.md)
investigates a possible second source of heat while simulation
is idle. It leaves all machine configuration and thermal
thresholds unchanged.

### Native runtime correction · 16 December 2026

A launch audit found that the earlier description of the added
scheduler check overstated native coverage from `a88705e`
through `c8b375b`. The CPU launcher used the host load reader
at startup only. The supervisor could accept a reader but the
call omitted it. During those runs the CPU temperature, throttle,
maintenance and work/rest checks still ran. The GPU launcher
already passed the same reader to both stages. Keep those
measurements, including the original wall times, as collected.
Do not classify the earlier native intervals as guarded by a
continuous load reader.

The new CLI integration test failed on the omission with
`load=None`. The native launch now passes the same reader through
startup and supervision. All 24 focused tests passed, including
the separate temperature stop with the reader holding a worker.
Peak during the fixed suite was 73 °C, elapsed 6.10 s with
5.35 s of rest. No threshold changed. Reproduce with the
light guard and `unittest tests.test_cx_quiet tests.test_cx_fast_rooms tests.test_cx_cool tests.test_cx_thermal tests.test_cx_heat_period`.
The [planner timing amendment](FAST_ROOMS.md#thermal-amendment-before-launch--16-december-2026)
preserves all clock gates.

[The idle prediction succeeded](THERMAL_PERIOD.md#fourth-pulse-result).
The observed package peak was 89 °C on an otherwise quiet
project. A temporary, additive [rest window](THERMAL_PERIOD.md#temporary-additional-rest)
now covers both light guards. Join guard logs to observations
before inferring what a worker was doing during any peak.

[Matched timing controls](PACING.md) now separate native and
device evidence for easing the 1:7 pacing restriction. The
[fifth pulse](THERMAL_PERIOD.md#fifth-pulse-result) occurred
during a long requested rest. No change in process priority,
system configuration, shutdown limits or counter coverage.
`--light` still selects the 1:7 schedule.

The [complete native replication](PACE_RESULTS.md) qualifies
1:2 only for the guarded cxrooms02 extension. The GPU ladder
independently qualified 1:5 for R8 continuations. Track each
[long workload](SUSTAINED.md) with the production minutes and
thermal log already emitted. The observer does not change
the limits. A host change is under [separate review](THERMAL_CHANGE.md).

## cxthermal17 · Interrupted R8 continuation, 16 December 2026 UTC

The [guard and bounded processor traces](results/cxthermal17.json)
agree on a hardware throttle increment on **one physical core,
20**, exposed by logical CPUs 10 and 11. The first deep8 launch
ended at 18:19:52.462 with exit −9. Its worker was pinned to
CPU 28 (physical 44), with no change on that lane. All 90,407
samples reconcile with the device receipt. Longest gap 82.13 ms,
RTX 4070 peak 49 °C and 66% device activity, 166 MiB allocated
to the worker, minimum free 7,329 MiB. Device activity includes
the desktop. Of 4,792.224 s supervised, 4,176.417 s were spent
suspended. There were 143 saved blocks and no terminal outcome.
Verify the exact boundary by replay. Count the failed launch
in elapsed throughput.

| Prior requested worker state | Samples | Package p95 °C | Package peak °C | Samples ≥85 °C |
|---|---:|---:|---:|---:|
| Runnable | 11,602 | 58 | 82 | 0 |
| Suspended under 2 s | 73,145 | 55 | 85 | 1 |
| Suspended at least 2 s | 5,660 | 56 | 89 | 3 |

The first two hot episodes were 17:41:09 and 17:41:27, after
2.004 and 19.856 s of requested rest. The third was 17:56:34
after only 156 ms. The worker core read 48 °C at all four high
samples. Keep the third as possibly work-related. It triggered
a mandatory return to 1:7. The supervisor logged 56 complete
minutes at 1:5, one ambiguous minute and 22 at 1:7. The
hardware event was identified over 23 minutes after rollback.
The package reading at that poll was 54 °C, with peak 74 °C
in the preceding 1.2 s. A short excursion can fall between
temperature samples. Counter polling remains necessary.

The first 30-minute observer consumed 0.718% of one CPU and had
no counter change. The second used 0.798%, ended with the
same +1 and failed its unchanged-counter check. Preserve this
as a failed observation. In observed bins inside the guard the
entire CPU 28 lane was busy 2.984% and 1.618%, respectively.
Neither interval covers the 17:41 readings.

### Just before the stop

Use the complete observer bins in the preceding 1.2 s. The
five bins covered 1.0049 s at 100 ticks/s per logical CPU.
Core 20 had 29 busy ticks, CPU 28 had three. Across the
tracked processes VS Code used 145 ticks over all CPUs, Codex
12, the desktop shell six and Python five. Multiple editor
threads changed CPU. Last-CPU labels cannot apportion the
time of a migrating thread to one core.

As an exploratory control, compare with adjacent earlier
nonoverlapping groups of five bins, stopping at a gap, change
of tracked groups or 60 s. Among 35 controls the median editor
rate was 44.76 ticks/s, compared with 144.30 immediately before
the stop. Core 20 had 15.91 vs 28.86 ticks/s. For each, one
other interval equalled or exceeded its rate. The Python rate
was below its median. Before the earlier 85 °C rollback, six
of 19 comparable intervals equalled or exceeded core 20's rate.
This supports background contributions without proving a single
process caused throttling. Do not act on host applications.

Reproduce with the guarded `cx.heat_work report GUARD FIRST SECOND`
using local basenames. Raw thread and process identities stay
private. Review [fixed recovery](SUSTAINED.md) before pacing
experiments. Two idle-only probes exceeded a separate 0.3% CPU
budget and stopped after about ten seconds at 10 and 4 Hz.
[Last version](heat_idle.py) retained for review only. They
cannot fill the 18:21 forecast.

### cxthermal19 · Native control after the stop

The 1:7 cxbrake04 run took 1,715.70 s, including 1,512.46 s
suspended. Peak 84 °C with no counter change. The separate
[20-minute observer](results/cxthermal19.json) took 0.609% of
one CPU, 4,788 samples. Of the intervals linked to a guard
reading, 16/79 editor bursts and 2/3,249 other intervals had
a reading ≥76 °C. Native logs preferentially retain warm
readings, and bins share a continuous desktop session. These
counts are descriptive. None reached 85 °C. Reproduce with
`cx.heat_runtime_report TRACE GUARD --native` under the light
guard. The browser comparison has its own [fixed horizon](THERMAL_CHANGE.md).

### cxthermal20 · One bounded follow-up during the long-cuff repeat

[Twenty-minute observer](results/cxthermal20.json) from 02:41 UTC,
17 December. Command `taskset -c 20 nice -n 19 .venv/bin/python
-B -s -m cx.heat_runtime 1200`. The private 200 ms thread census
used 0.715% of one logical CPU, with unchanged hardware counters.
`python -B -s -m cx.heat_sock` reads the two supervisor traces
separately. A burst uses the existing definition of at least
200 ms aggregate process CPU over a sample interval for the
most active Code process. Select 83 °C here because it shifts
the GPU feeder to 1:7. No threshold was changed on either worker.

| Sensor log | Burst intervals reaching 76 °C | Other intervals reaching 76 °C | Peak |
|---|---:|---:|---:|
| Primary, sampled transitions | 51/102 | 2/2,312 | 80 °C |
| Device job, fixed polling | 18/59 | 2/2,090 | 83 °C |

The only 83 °C warning during the fourth invocation occurred
while the GPU feeder was paused. The corresponding 201 ms
interval contained about 620 ms of editor CPU on multiple
cores, including 97.5 ms on the main thread last observed on
CPU 10 (core 20). The busiest logical CPU across all processes
was 28 (core 44), with six ticks including 58.4 ms on the native
Python thread. Most observed editor threads migrated. These
samples cannot identify a unique heat source or the hottest
physical core. Many warm readings coincided with desktop work.
Do not label the earlier 85 °C stop from this later sample.
Both guards observe the same host and exposure differs. Do not
pool their denominators or change settings. Preserve real stops
and concentrate on complete actions and throughput per guard
interval.

### A four-hour recovery replay and a stopped reference · 17 December UTC

At 450 full native minutes, the [forward replay](results/cxpace04_forward.json)
contains the original 240 reserved minutes. 206 were cool.
Fourteen contained high readings. A prior 91 °C veto precluded
every upward step. The peak within the interval was 88 °C and
the worker peak 68 °C. Leave this live run alone. There is no
evidence from that replay about heating at a different pace.

The [first companion timing series](results/cxtwin02.json)
compared delayed actions with the original camera-free dynamic
controller. All three completed records matched their control
and 20 Hz tape hashes. The 1:7 cup control [stopped](results/cxtwin02_stop.json)
after 68.016 s on the fourth invocation. CPU package 86 °C,
secondary CPU and supervisor core 60 °C each, during suspension.
The placement remains unobserved. Count the stopped invocation
in system exposure and do not advance cxtwin02. Keep the
unmodified 1:7 launchers as controls.

| Case | Rest per work interval | Action wall s | Process s | Package peak °C | Completed |
|---|---:|---:|---:|---:|---|
| Drawer | 7 | 127.23 | 13.07 | 81 | Yes |
| Drawer | 5 | 102.94 | 12.95 | 82 | Yes |
| Cup | 5 | 110.06 | 14.71 | 76 | Yes |
| Cup | 7 | — | — | 86 | No |

The drawer gained 23.6% throughput. An isolated improvement
cannot fill in the missing paired control. The five-window
hold, hardware counters and original thresholds remain in
force. Use `python -B -s -m cx.twin_rate report` and
`python -B -s -m cx.adaptive_replay forward` on the retained
logs. No new household credit.
