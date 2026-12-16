# cxdual02 · Sustained throughput on the cxcloth15 motion panel

The [numerical protocol](../cxcloth/protocol15.md), authenticated
setup, robot, timing, feedback, scoring, films, stage order and
controls remain fixed. This document registers the new schedule
and measurement instrumentation before any of the four garments
run. Use public development inputs. Keep the original single-device
and native reference commands intact for independent reproduction.
This is one four-cell experiment, with no second copy to choose from.

## Admission and safety

Require the [serial feedback comparison](COUPLED_LOAD.md) to
pass, including ≥10% higher fresh throughput and exact results.
Require [cxtwin01](TWIN.md) to pass before independent CPU audits.
Use the exclusive GPU and companion leases and the still-active
native lease as in [cxdual01](DUAL.md). Require five complete
cool minutes before admission. Run one device job or one audit
at a time in addition to the original CPU benchmark.

The device guard retains the independent 1:7 measured CPU limit,
all temperature, service, load, hardware throttling and memory
checks, including extra overlap stops at 85 °C CPU, 76 °C worker,
74 °C GPU and below 2,304 MiB free. Any abort ends this attempt.
No automatic restarts. Retain interrupted work and review the
actual cause, native status and all counters before resuming a
complete block. Do not overwrite a registration, score, telemetry
file or terminal result. Time bounds are 6,000 s for Grip,
12,000 s for the remainder and 1,200 s for each CPU audit.

## Device recovery rule

Start at the fastest qualified coupled setting, 1:1 wall pacing.
The other wall rests, in order, are 1:2, 1:3, 1:5 and 1:7.
Always settle existing pacing and CPU debt. A sampled package
≥83 °C, worker ≥72 °C, GPU ≥70 °C or <2,700 MiB free immediately
selects 1:7. Apply the same fallback if a complete 60 s window
has <1,000 polls or package p95 >70 °C. Two successive windows
with package p95 >65 °C, worker >68 °C, GPU >67 °C or free
<3,072 MiB each reduce speed by one step.

Restore at most one step per five **consecutive** windows with
package median ≤55 °C, p95 ≤65 °C, peak ≤82 °C, worker ≤68 °C,
GPU ≤67 °C, free ≥3,072 MiB and ≥3 s unsuspended per window.
Two direct drops to 1:7 within 30 windows add 30 blocked
windows before recovery. This trial uses a separate wall
schedule for device waits. It cannot change the native worker
or validate the frozen native recovery study. Use every record,
including the last partial window, for whole-job thermal peaks.

## Measurement

Preserve the original order short0, short1, long1, long0. Run
all Grip stages before any full continuations. Each completion
requires a separate original CPU frame and score audit. Use
`bash cx/garment_load.sh run grip short0`, then
`bash cx/garment_load.sh audit grip short0`. Continue only after
verifying receipts, changing the cell as specified. For full
motions use `run full CELL resume` then `audit full CELL`.
Use `resume` explicitly for a reviewed interrupted Grip attempt.

Use the original coupled worker. Time the first and last new
exchange and each 2,000-exchange boundary without ever deferring
a force. Count a persistently stored exchange only once. Include
all interrupted time in the gross rate. Report whole-job mean
and loaded interval mean GPU activity and power, minimum free
memory, worker peak allocation, feeder CPU fraction, observed
native duty, thermal peaks, wall pacing history and guard
identities. Report any >2 point reduction of original native
duty and investigate before increasing load. Desktop graphics
contribute to device-wide NVML. A firmware or power setting
change and use of either held-out set are outside this study.
