# cxdual01 · Can we accelerate serial feedback?

The [contact test](CONTACT_RESULTS.md) passed through 1:1 under
the measured CPU budget. Future poses depend on the current
reaction. This trial **does not** queue future motion, interpolate
forces or replace a native integration step. Measure whether
the unchanged coupled solver benefits from shorter wall rests.

Use `bash cx/coupled_load.sh shell` at 1:7 first. Only after
checking this result, use `bash cx/coupled_load.sh weave` at 1:1.
Both launches retain the [companion guard](DUAL.md), including
its independent measured 1:7 CPU budget and supplemental stops.
Each is bounded at 600 s. Require five newly checked complete
cool minutes immediately preceding each admission. Preserve
every interruption. No automatic retry.

Use a fresh process each time and the same 48 immutable blocks
from deep8. Invoke `cx.pace_work.cloth` unchanged and instrument
the original `Watch.step` entry for ticks 47001 through 47200,
the 200 new 60-substep exchanges of cxpace01. Time from the
first fresh call through return of the last, including intervening
feedback, observations, rests and CPU operations. Report the
entire process, setup and rigid replay separately. Do not credit
prefix replay as new work. Keep local checkpoints. Require
the exact archived result, contact chain, probe, monitoring,
clock and terminal rigid state on each attempt. No new task
observation, tuning of the motion or repeated selection.

For a follow-on longer device study, require a valid full guard
record, no throttle increments, package p95 ≤65 °C over the
invocation and <85 °C peak, worker ≤68 °C, GPU ≤67 °C,
free memory ≥3,072 MiB, feeder CPU ≤12.5%, no more than a
two-point loss of native unsuspended duty, and ≥10% growth
in fresh exchanges/s. Compare the same valid checks on the
control before testing the faster treatment. A single ordered
pair cannot demonstrate long-term thermal reliability. Check
again under prolonged load with the intended motions.
