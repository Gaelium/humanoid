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
