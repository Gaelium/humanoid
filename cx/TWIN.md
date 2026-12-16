# cxtwin01 · One additional CPU beside the active public control

The active cxrooms02 supervisor cannot change its 1:7 post-spike
pacing during a run. It spends roughly 89% of the wall suspended.
Can a second E-core perform independent real work without starving
the benchmark, changing its code, weakening thermal protections or
altering the numerical result? Use the owner's 22:58 UTC request
to supersede the original restriction on simultaneous CPU work
only for these separately recorded experiments. Leave cxpace04's
data, interval, scoring and veto unchanged.

Run only while the exact CPU 28 production lease is active. Use
the same five-minute cool gate as [cxdual01](DUAL.md) and take its
exclusive companion lock so no GPU feeder or other CPU companion
overlaps. Keep the native 1:7 light guard, preflight, thermal
holds and global throttle protections. Check worker and supervisor
cores separately and the CPU lease each second. End this pilot
early for package ≥85 °C or worker ≥76 °C. Use CPU 24 for the
guard and CPU 26 at nice 15 for one single-thread CPU-only job.
Do not signal, pause, reconfigure or modify the native control.

## First trial

Use `bash cx/twin.sh drawer` after preflight. Repeat just the
authenticated delayed B drawer case in cxpace02 for at most
480 s. Use original native MuJoCo 3.3.7. The exact taped
361 frames, official result, credit and control identity must
match the archived observation, including the original Fable
planner. Separate CPU time, wall time and historical single-worker
timing. Count the repeat as a computational control. Measure the
primary native duty over matched wall intervals and sum CPU
activity only as a scheduling diagnostic. Keep time of day, task
mix and unrelated background load as confounds.

To try additional useful work on this pair of cores, require
at least 9% CPU time during the second worker's trial, no more
than two percentage points reduction in the primary native duty,
second wall duration ≤1.35 times the 117.72 s reference, package
p95 ≤65 °C and peak <85 °C, worker peak ≤68 °C and complete
thermal and numerical checks. No restart on failure without
review. No use of this pilot to change the active control,
credit additional tasks or demonstrate safe hardware operation.
The logical processor labels and supervisor are local details.
