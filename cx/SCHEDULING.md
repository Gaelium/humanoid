# Where integrated testing spends time

**Keep the 4.5 GHz P-core cap, five idle minutes per admission and
1:7 CPU pacing.** A shorter interval would change a protection.
The owner has requested a proposal. No scheduling change has been
approved or applied. There is no parallel work, new CPU qualification
or resumption of the room queue.

## First read · 41 isolated actions

[The clock audit](results/cxschedule_first.json) covers the 33
isolated G8 actions, one new GPU-gated placement's native execution
and seven G9 late-cup actions in 11 continuous sessions. The original
three G8 table controls used a different clock. They are excluded
from these cost estimates and retained in the task comparison.

| Observed interval | Seconds | Share of observed session time |
|---|---:|---:|
| Admission before each group's first action | 3,300.57 | 18.7% |
| Admission between actions in a group | 9,002.46 | 50.9% |
| Worker suspended or outside an active sample | 4,733.62 | 26.8% |
| Unsuspended intervals, including launch and exit | 650.18 | 3.7% |
| Closing the eleven sessions | 0.07 | <0.1% |
| All measured time | 17,686.90 | 100% |

Measured process CPU was 641.61 s. Unsuspended time was 12.08% of
5,383.80 s in the worker windows, close to the 12.5% ceiling.
There is no unused 87.92% CPU allowance. These stops are the cost
of the present duty budget plus cooling, maintenance and host holds.
The longest difference from an ideal eight seconds per unsuspended
second was about 98 s on the bench transfer with a service hold.
The sessions exclude checks before lock acquisition, separate
independent readers, time between groups and GPU stages. Costs of
those stages remain in [the task results](INTEGRATED_RESULTS.md).

## Evaluate admission first

The [reader](schedule_audit.py) verifies each clock seal, prefix,
request hash and admission, then uses actual elapsed intervals,
including rest. For every noninitial action it examines the first
sample at least 60 s after the prior exit. It requires five full
minutes on the same uninterrupted clock. Up to four minutes in
that retrospective window include the prior load. The last minute
must be entirely idle. All five use the original minute gates.
The final three temperatures must each permit a start.

**30 of 30** such windows passed the observable tests. The highest
minute p95 was 58 °C, highest package 73 °C, highest of both local
lanes 65 °C and highest mean other load 0.811 cores. No transition
crossed a session boundary. Removing the remaining wait on these
clocks would have saved at most 7,200.75 s, **40.7%** of total
measured time. No clock demonstrates the next load starting earlier.
This is a local estimate with all preceding history unchanged.
Repeated earlier starts would change that history. The stored clock
also cannot reconstruct every live service and admission signal.
It cannot authorize work.

**Proposal for separate owner approval.** In one future, bounded
series of already necessary, independent actions, keep the very
first and every post-stop admission at the full required interval.
On just one subsequent transition, require that a prior action
completed normally, its record was sealed, the same owner, lanes,
cap, boot and exclusive locks stayed valid and the clock remained
complete. Check the same five consecutive minutes described above.
Retain all live maintenance and load holds, all instantaneous and
rolling gates, stable start samples, pause and storage checks,
unchanged counters, per-request timeouts and independent readers.
Any uncertainty requires the original idle interval or a stop, as
appropriate. Retain 1:7 pacing. Report the complete succeeding
temperature trace, CPU time, wall time, outcomes and whether later
cooling consumed the nominal saving. Require review before testing
several short intervals in succession. Never give a partial recovery
or an interrupted comparison another start under a shorter gate.

## Evaluate pacing separately

With the same 641.61 CPU seconds, an ideal 1:5 budget would remove
about 1,283 s (7.3% of total). At 1:3 the figure would be 2,566 s
(14.5%). The calculation multiplies process time by the difference
in rest ratios. In practice the governor charges unsuspended time
and hardware, service and scheduling variation affect it. Neither
estimate is a measured improvement. Neither should be added to the
admission estimate or used to predict a new thermal ceiling.

The bounded CPU qualification peaked at 71 °C. The 41 measured
actions reached 73 °C package, 65 °C on the monitored lanes and
64 °C for the highest request-wide p95. The [separate garment
worker](../cxcloth/results/cxcloth17_reachlong_grip_stop.json)
stopped at 85 °C while resting. Its local lanes both read 51 °C.
This shows why a cooler worker alone cannot authorize greater
duty. The source of the package spike remains unresolved. Retain
1:7. Reconsider only after the admission question is settled, with
explicit approval and a separate capped, isolated test of **one**
intermediate ratio at the full five-minute interval. No increase
during the recovery or wrist comparisons.

## Improvements within the current limits

* Increase useful comparisons per GPU call with independent worlds,
  bounded graph reuse and on-device rejection of invalid forecasts.
  Preserve both independent CPU references and every numerical veto.
  The [695-state comparison](MUG_PREDICTION.md) measured 3.10× on
  median batch time and exposed a genuine native solver disagreement.
* Use a single GPU submission for related proposals when permitted by
  their registration. Retain the full controller and physical checks.
  Charge proposal creation, data movement, startup and readback. Use
  a native fallback for disagreements. Treat a planning speedup as a
  task improvement only after an independent full motion passes.
* Prepare drawings, controller code and measurement requests between
  checks. Never run a second simulation, compiler, CAD or validation
  job alongside an isolated worker. Apply no savings from a shorter
  registration to an existing trial.

### Interrupted admission

The first attempt to admit the second G9 group stopped with shell
status 143. There was no child start. Keep the 64.099 s observed
on that clock separate from estimates for completed groups. The
317 samples all show idle, package at most 61 °C, both lanes at most
55 °C, largest gap 0.208 s. The source of the termination is unknown.
The operator checked the vanished process, lock and counter status,
recorded both hashes privately and required a fresh full admission.
There is no additional task observation.

The second watch1 clock completed 300.107 s entirely idle, peak
71 °C. Its fourth minute failed the 65 °C requirement at 67 °C
p95. A slow local text search overlapped this interval. Attribution
is uncertain. Peak lane reading was 55 °C. No controller started.
The supervisor correctly refused admission. Avoid unbounded text
searches and use CPU 22 at nice 19 for small file inspections.
Both stopped admission clocks are excluded from the opportunity
estimate and add 364.206 s of observed cost.

A third clock ended with shell status 143 after four sealed G9
actions. Its 256.37 s final passive segment buys no admission credit.
The package stayed at or below 70 °C throughout and the two CPU
lanes at or below 60 °C. The cause is unknown. Each completed
observation passed the independent per-action clock and hash reader.
The next group starts with the first missing action after a fresh
five-minute window. Keep the two clocks separate in the schedule
audit. Never treat the interrupted group as a complete session.

## A stopped child after loss of supervision

A separate static planner supervisor ended with status 143 after
60.21 s, peak 68 °C. Its child was still stopped in an intended rest
interval. The supervisor was gone and the child retained the CPU
lock. The cause of termination remains unknown. We identified the
stopped worker by process identity and birth, checked the command,
affinity and lock, and ended that worker via its PID descriptor
without resuming it. There were no observations to credit. The
replacement check ran only after lock release and fresh preflight.

New supervised CPU, integrated, garment, audit and Warp workers arm
[the Linux parent-death signal](https://man7.org/linux/man-pages/man2/PR_SET_PDEATHSIG.2const.html)
before entering the assigned program and verify the parent after
arming. A lost supervisor ends its worker even in a suspended
interval. This is an extra containment measure. It leaves the
outer lock checks, supervision, admission, pacing and all numerical
and thermal limits intact. Focused tests include the initially
missing parent, loss during execution and loss while suspended.
Review every incomplete record separately, even with this extra
protection.

### Package spike during an entirely passive GPU admission

At 16:54:14 UTC an attempted spoon forecast stopped 33.811 s into
passive admission. The 168-row sealed clock contains no active
sample, start record, device worker or computation. The package
rose from 53 °C to 88 °C in about 0.8 s. Both monitored lanes read
51 °C on exit and never exceeded 55 °C. The last other-load reading
was 5.63 cores. The owner reported opening Firefox around this time.
The samples cannot attribute the spike to a particular application.
Boot identity, frequency limits and physical throttle counters were
unchanged. No signal or setting change was applied to any outside
process.

This event is separate from completed workload timings. Even a
completely idle admission cannot predict a later desktop launch.
Retain instantaneous gates during all pauses and admissions, and
the full recovery procedure after a cutoff. Do not treat an idle
local lane or a previous rolling average as a package safeguard.

### Interrupted second admission on the long-cuff grip

At 18:40:44 UTC the second attempt to admit the longer-reach
Long grip ended before launch with shell status 143. Only an
unsealed 625-sample passive clock remains. The recorded interval
spans 126.378 s, maximum gap 0.208 s, peaks 65 °C package and
57 °C on both lanes. No start, worker, block, warm-up, step or
admission credit. There was no observed thermal violation. The
cause of the termination is unknown. The independently accepted
eight-block grip prefix comes entirely from the previous attempt.
Keep the clock digest and inspection record separately. Confirm
idle locks, continued boot, cap, counters and device availability
before a new full idle admission.

### Correcting the supervisor identity check

A subsequent garment admission passed. The launcher then reused
the local command variable captured by the supervisor identity
check for a newly protected worker command. The parent correctly
terminated the worker when its own command no longer matched the
expected one. [The independent inspection](../cxcloth/results/cxcloth17_reachlong_grip_launch_stop.json)
binds both clocks, all 14 device polls, the worker record, source
archive and initial eight-block checkpoint. The supervised interval
was 0.710 s, CPU peak 70 °C, GPU 41 °C. There was no observed worker
allocation, simulation header, fresh tick or new block. Keep the
300.070 s admission cost. No numerical or qualification credit.

Use a separate variable for the worker. Also revalidate the live
worker's own start against the active parent and its command,
locks, clock and input hashes during the journal check. A worker
must find exactly its own live record. Other unfinished starts
still fail. The single stop before journal entry is checked by
its exact recorded digests independently of the one-to-one list
of garment runs and headers. A new stop cannot use this exception.
The numerical reader checks every saved block again. Tests cover
a rejected command, another active owner, an unrelated unfinished
start, terminal marks and the command captured after child creation.
All 29 targeted guard tests passed before restarting the full
idle interval.

### Side cup · 19 December UTC

The first watch10 entry stopped with status 143 before the
first action after 247.667 s and 1,222 passive samples. Package
peak 66 °C, both lanes 56 °C, largest gap 0.210 s. The process
was gone, no child record and no qualification credit.

A fresh group stopped on package temperature at 02:48:19.890.
Its clock covers 459.718 s from binding with 159.696 s after entry
into the checkpoint action. At cutoff the package was 88 °C, the
worker and guard 52 °C, the last active sample 1.478 s earlier.
Other load measured 4.87 core equivalents. Physical core 12 on
logical CPUs 6 and 7 advanced once, 48 to 49. The exact instant
and cause remain unknown. No result, observation or tape existed.
Keep both interrupted sessions outside rate comparisons.

The first replacement baseline ended unsealed after 410.949 s.
A fresh 600.229 s independent screen with 2,400 samples passed
at 69 °C peak and 50 °C p95 in each final minute. CUDA and EGL
were verified afresh. Isolated softshort grip sustained 42 loaded
minutes. The separately authorized 15-request native qualification
ran once, 190 to 205, with 46 complete minutes, zero failed
windows, 57 °C p95, 78 °C peak and 60 °C worker. The native
reference needed 333.17 CPU seconds over 2,764.61 s of exposure.
This restored access to the integrated comparisons under the same
limits. Keep 95 requests paused, no overlap and no pacing changes.

### Completed clock audit

[All 105 actions](results/cxschedule_all.json) across 33 clocks
took 48,081 s supervised. The five-minute entries consumed 31,510 s
(65.5%). Those totals exclude the earlier overlap attempts, separate
readers, hot stops and incomplete admissions. Include another
1,960 s of recorded G9 and wrist interruptions separately, including
a 300.160 s admission denied for a 70 °C first-minute p95 before
the undisturbed nominal wrist pair. That clock earned no admission.

All 72 same-clock transitions met the retrospective screen,
an opportunity of 17,283 s under the earlier proposal. A 1:5
work/rest model would save 4,002 s under identical work and no
additional holds. These are untested estimates. Neither the
counter incident nor failed admissions are evidence for reducing
protection. The original five minutes, 1:7 CPU schedule, live
limits and independent readbacks remain in force.
