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
