# cxtwin01 · Native drawer control with a second CPU

[Registration](TWIN.md) · [Measurement](results/cxtwin01_drawer.json)

The CPU 26 worker matched the archived result, credit and tape
of all 361 states. It needed 12.835 CPU s in 126.586 elapsed s
(10.14% of a logical CPU) versus 13.302 and 117.718 s earlier
on CPU 28 alone. Wall time increased 7.5%. The CPU 28 public
worker continued throughout. Its own guard granted 10.35%
unsuspended time vs 10.19% over the preceding 131.27 s.
The secondary guard granted 10.22% unsuspended time over the
full invocation including load and shutdown. Together this
is about 20.57% of one core of *scheduled* work. Time granted
does not establish CPU time consumed, production-task speedup
or a doubling of completed household tasks.

Package p95 60 °C, peak 79 °C. Secondary worker peak 61 °C.
All original throttle checks passed. Accept bounded CPU-only
audits with this same guard, companion exclusion and five-minute
admission gate. No evidence here supports unbounded concurrency,
more than two simultaneous workers or a faster CPU ratio.
Different logical CPU, task mix and background load limit the
historical comparison. Examine longer trials and actual useful
work per wall hour separately. Leave the original room series
and its thermal veto intact.

```bash
python -B -s -m unittest tests.test_cx_twin
python -B -s -m cx.twin_read drawer-8491dda28b0b4a4585f823cb3b784139
```

At 23:30:20.623 UTC a separate CPU 28 reading reached 88 °C
after 2.300 s of continuous suspension by the original guard.
The drawer job had ended about 22 s earlier. No GPU job was
running. The original minute included one suspended high and
zero possible-work highs, package p95 60 °C and worker peak
63 °C. The current counts did not change. Neither these readings
nor a time coincidence identify a particular outside process.
The spike prevented the next device admission until another
five cool minutes had been measured.
