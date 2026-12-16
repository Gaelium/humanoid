# cxpace02 · Native replication with a measured idle interval

## Reason and conditions before collecting new evidence

cxpace01 failed the CPU comparison. The 1:7 cup replay reached
85 °C only 0.256 s into a requested rest. On the 1:5 drawer run,
the package hit 93 °C while the worker core was 49 °C, outside
the original scored windows. Preserve both observations and the
failed original gate. Neither trial authorizes CPU production at
a higher rate.

The intended 15 s idle operation lasted **135.16, 352.09, 100.84
and 125.08 s** between the worker's two time readings. These
can include long mandatory rests. The 100.84 s interval had
no ≥85 °C package reading. A relative sleep in a frequently
suspended Python 3.10 worker is a poor control for fixed elapsed
time on this host. It also makes host activity outside the
central 10 s easy to overlook. Measure this defect separately
from timing of the actual simulation.

Run a single independent repetition in a fresh cxpace02
directory, starting again at 1:7 vs 1:5. The previous failure
remains. Keep [all original gates](PACING.md) and numerical
controls. Extend the same 1:5 → 1:3 → 1:2 → 1:1 comparisons
only after each pass. Use the same ABBA order. Do not issue
more repetitions on an unfavorable result. Never skip an
interrupted index. No change to GPU evidence.

Use a monotonic deadline with short sleeps in the supervised
worker during its idle control. Sleep for at least 15 elapsed
seconds. Never request an early wake from a supervisor rest.
Record actual delay including overshoot. Preserve the central
10 s gate. Additionally veto promotion for **any** reading
≥90 °C from launch to exit, including setup and the entire
idle interval. Check both original and additional gates before
using the new setting. Log all job time independently of
the registered solve metric. The comparison is operational
and descriptive. Do not pool the two series or select the
faster replicate.

Use the fixed CPU launcher `cx.native_repeat run` with the same
outer storage check, nice value 15 and CPU 28. It reuses
`cool.supervise` directly with all the light checks, the same
worker preparation and numerical comparison, and a separate
ledger. No high temperature exception. After a complete block,
run `cx.native_repeat report` under the guard. Production is
restricted to the public cxrooms02 panel and accepted settings.
If this replication fails the first step too, retain 1:7 on
that panel. Continue independently evaluating the GPU.
