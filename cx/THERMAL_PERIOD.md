# cxthermal14 · A second possible source of intermittent heat

## Observation

After a desktop application started around 12:51:51 UTC on
16 December 2026, the CPU guard reached 92 °C at 13:21:54.742
and 85 °C at 13:51:55.071. The project worker was already
suspended. The hottest-interval logical CPUs by activity were
10 and 8. Time spent on the editor alone could not explain
the concentrated CPU work. A possible second pattern was a
30-minute pulse. The next guard crossing at 14:21:55.422
reached 86 °C. A separate observer sampled 84 °C on the same
pulse. These readings concern package temperature.

A short, read-only [process census](heat_period.py) captured
the third pulse. Its 30 s pilot used 1.026% of one CPU. A
longer attempt stopped on the 1.2% observation cost limit.
Reducing the interval frequency to one process sweep every
three or four seconds gave 896 temperature samples in 180 s
at 0.598% cost. The Firefox parent used 38 ticks in the
corresponding interval versus a median of seven across 45
intervals. The next highest was 17. The leading editor
process used 108 ticks versus its median of 113. Attaching
a cause to either process from a four-second interval
would be premature.

## Prediction before the fourth window

The three first high readings are 1,800.329 and 1,800.351 s
apart. Test **14:51:55.762 UTC ± 2 s**, without overlap with
a project simulation. Start one bounded 90 s [observer](heat_focus.py)
in time to include this interval. The pilot used 0.528% of
one logical CPU for 30 s. Stop the check if there is no single
unambiguous group, the observation budget is exceeded, or
the package reaches the existing shutdown temperature.
Do not invoke, control or query the browser beyond read-only
CPU accounting. Collect no pages, arguments, titles, history,
environment, input or user content.

Report package peak and rise above the median of all outside
samples. Check for a reading ≥85 °C inside the window and
report any equal or higher readings outside it. Separately
look for at least 0.15 CPU seconds from the selected group
in the one-second interval around the prediction. Compare
against all other disjoint one-second bins. Use the end time
of each measurement to place its deltas. Show the largest
thread contributions, their last CPU and observed migration
in the predicted bin. Compare those lanes with all-activity
CPU counts. The timer hypothesis gains support only if the
group total is at least 0.15 s and exceeds the other bins.
This does not require a temperature crossing. The distinct
heat hypothesis requires a coincident high reading.
A missed reading or an exited thread is possible. Neither
test proves sole causation or authorizes host changes.

## Fourth pulse result

Both registered checks passed in the [public aggregate](results/cxthermal14_period.json).
The separate 90.193 s trace included 367 readings at a cost of
0.518% of a single logical CPU, with no simulation running.
No throttle counter increased. The package reached **89 °C**
49.2 ms before the prediction. All outside readings were ≤63 °C
with median 49 °C. This timing error is below the sample interval.
No claim of accuracy at the millisecond scale is justified.

The Firefox parent process accumulated 30 ticks (300 ms)
in the central one-second bin, above a maximum of 23 and median
of two for the 90 other bins including the partial endpoints.
Logical CPU 10 on physical core 20 led total activity with 35
ticks, followed by CPUs 6 and 2 with 10 and eight. This is the
busiest lane across processes. **Only 44.6 ms** was accounted
for by scheduling deltas from the 96 threads open throughout.
None of the five leading persistent threads was last observed
on CPU 10 in that bin. Whole-process work and the lane total
overlap in time, but attributing all of that lane's activity
to Firefox would be unjustified. A new or short-lived thread
is a testable explanation.

The [summary](heat_focus_report.py) checks the input timing,
cost and counters and exports only coarse identities and hashes.
Keep both private inputs local. Run `cx.heat_focus_report`
with the census and focus basenames, in that order.

### Temporary additional rest

On this host the lightweight supervisors read the observed
reference time `1797432715.762` from the optional local file
`.local/cxjobs/heat/period.utc`. For the next 48 cycles at
1,800.34 s they also hold project workers from eight seconds
before to six seconds after each predicted peak. At most
14 s per cycle plus polling latency, before overlap with
other rests. This only acts inside a running project guard.
The phase is a short-term estimate. It has no authority over
the temperature, throttle, load, memory or maintenance checks.
The original sensor polling continues throughout. No host
settings or other applications are touched.

## Fifth window protocol · cxthermal15

Target 15:21:56.102 UTC on 16 December, predicted from the same
interval and origin. Test a single 30 s [observer](heat_birth.py)
beginning 8 to 22 s before the prediction. It follows only new
threads in the same uniquely selected process. Use no arguments,
document content or thread labels. Keep the private raw trace
and the matching cxbrake03 supervisor log on the host.
The pilot cost 0.626% of one CPU for 30.182 s, 209 readings,
two new threads, no missed reads and no counter changes.

Read group CPU ticks, scheduler runtime, migration count, last
processor and package temperature. Use the nearest endpoints
to ±0.5 s around the prediction, plus the ±2 s thermal window.
Check that the project guard was already in rest through the
whole temperature window. Retain the additional 60 s rest for
high temperatures and all earlier hard stops. Trigger no new
work from the measurement. Classify the following separately.

- Group CPU time at least 150 ms.
- At least 100 ms of observed new-thread CPU time in total.
- One new thread contributes ≥100 ms in at least two intervals
  on the uniquely busiest logical CPU, with unchanged migration
  counts and CPU at both ends of each contributing interval.
  On first sighting only use lifetime CPU if no migration was
  recorded. Reject attribution with a missed thread read or
  if measured new time exceeds the group by over two ticks.
- Package temperature ≥85 °C at least once in the ±2 s window.

Use `cx.heat_birth_report` with local basenames after both finish.
A thread can exit before the next sweep and exact time on its last
lane can be missed. Short sampling intervals and a migration
counter improve attribution. Neither measures power. The observer
and guard are independent of the program under study. Do not
act on host processes.

### Fifth pulse result

All four tests passed. The [linked record](results/cxthermal15_birth.json)
has 202 samples in 30.225 s at 0.991% of one CPU with no missed
reads or throttle increments. The guard requested suspension
8.001 s before the prediction. Both readings reached 92 °C.
The observer maximum was 1.5 ms before the prediction, inside
the temporal resolution of the test. Median outside was 51 °C.
It remained possible to hit the CPU shutdown threshold even with
the project suspended.

The parent process accounted for 320 ms in the 1.0114 s window.
Four new threads accounted for 277.7 ms. One accumulated
275.508 ms, with 12 migrations. Within nine intervals with
unchanged migration counters, **202.629 ms ran on logical CPU
10, physical core 20**. Total activity on that CPU was 32 ticks.
This resolves much of the fourth observation's missing-thread
problem in a new window. It supports a recurring background
contribution. It does not measure thread power, establish a
browser feature as the cause or exclude other sources.

The [separate desktop interval](results/cxthermal15_desktop.json)
in the same run lasted 90.061 s. It cost 0.751% of a lane and
had no counter changes. Four of seven guard readings ≥85 °C came
at least two seconds into a requested rest. Of the 29 census
intervals, the editor was the largest measured process in all
29, including 11 with a guard reading ≥76 °C. Its leading
process changed CPU in nine of those 11. The busiest logical
CPU across all processes in those intervals was 9 four times,
8 and 10 three times each, and 22 once. CPU 28 never led in
those 11 intervals. The census missed processes born and gone
between sweeps, and the desktop was busy in cooler windows too.
Do not infer a single causal process from rank.

The eligible controls for these observations are different.
Future pacing depends on the [matched timing study](PACING.md),
which measures idle and workload effects separately. Recreate
the second summary with `cx.heat_desktop` and the two local
basenames for that census and the completed guard log.
