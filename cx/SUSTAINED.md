# Sustained workload audit

Record operational throughput separately from the controlled
[pairs](PACING.md). Keep both qualifying trials and any rejected
steps. No changes to the existing guard, firmware, software
configuration or criteria during production. A safety shutdown
requires review before more work. New garment geometries retain
the original 1:7 cap.

## Measurements fixed before qualified production

Use the existing supervisor output. Run one worker at a time.
Include loading, settled periods, mandatory extra rests, replay
and writing the result. For the CPU panel use **new completed
action rows** divided by elapsed hours. For cloth use **new
saved exchanges** per elapsed hour, with replay counted in the
time denominator only. If a stopped continuation is later
recovered, retain every launch and its time. Report full-job
wall time, suspended fraction, observed package peak and any
return to 1:7. A runnable process can be blocked on CUDA, I/O or
the scheduler. Runnable fraction is an upper bound on actual
CPU consumption. Count useful simulation progress independently.

The supervisor emits summaries of nonoverlapping intervals of at
least 60 s, with no partial tail. Tabulate the number completed
at each setting, highest package p95, hottest worker core sample,
mean other-core load, and count of high samples while the worker
was suspended ≥2 s versus possibly work-related readings. Include
GPU memory and activity in device summaries. A return to 1:7
can occur during a minute, or immediately after printing a full
minute whose p95 exceeded the allowed value. Mark a mixed interval
separately. Do not assign the entire tail to either setting.
Use the complete guard report to include the tail in the total
time, suspended time and recorded peaks. Do not turn a count of
hot samples into a count of independent incidents.

Use the supervisor opening line and any return marker to describe
the requested cap. Report observed useful rate over all time,
including any intervals at the fallback cap. The timing trials
estimate a matched short-run effect. Different room/task mixtures,
mesh rules, replay lengths, background loads and temperatures
preclude attributing a sustained speedup solely to pacing. An
improved mean does not qualify a new cap. Another controlled
comparison would be needed.
