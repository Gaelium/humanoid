# cxthermal16 · Operator change at approximately 10:00 Chicago time

The operator closed Firefox at approximately 16:00 UTC on
16 December 2026. An aggregate host check at 16:29 UTC found
zero processes with that executable name. Do not restart any
application, query browser content or modify the host. The
operator provided this information after the predicted 16:21
window had already been recorded. It contained no ≥76 °C
guard sample. That observation is retrospective.

## Prospective comparisons from 16:30 UTC

Keep the exact [forecast](THERMAL_PERIOD.md) and ±2 s window,
1,800.34 s period, 85 °C crossing and identical temperature
safeguards. No re-alignment on new observations. Use the six
pre-closure opportunities from 13:21 to 15:51 UTC and six
post-closure opportunities from 16:21 to 18:51. The first three
pre-closure observations informed the forecast. Keep the next
three separate from those. The last five post-closure windows
are future tests at registration. Include misses and incomplete
coverage. Never replace a missed opportunity with a nearby peak.

Use the native and GPU guard logs that were already required
for the work. Use the existing direct package probe only for the
14:51 window, when no simulation was running. A native log records
every reading ≥76 °C, all state changes and periodic heartbeats.
Report an upper bound of <76 °C when no such reading exists,
even if lower readings were logged. A GPU log contains each
sample. Never infer a precise low peak from a sparse trace.
Require bracketing readings with no gap >5.6 s for a native
guard, 1 s for a GPU guard and 0.55 s for the direct observation.
Include the prior supervisor state and two 4 s comparison
windows centered 20 s before and after each target.

Separately count ≥85 °C episodes outside these ±2 s intervals.
Merge high samples no more than one second apart in each
continuous recording. Normalize by covered time, excluding
monitoring gaps, the five minutes either side of the approximate
shutdown, and time outside 13:00–19:00 UTC. Report CPU and
device records separately as well as the combined total.
Compare equal observation windows at completion. Interim rates
have different exposure. Project work, desktop activity, ambient
conditions and the mix of workloads vary. These repeated
measurements on one machine are dependent. Do not infer
population confidence or exclusive causation.

The temporary extra hold was enabled before the 15:21
prediction. A before/after comparison should identify those
held windows separately. The matched pacing study already
straddles the shutdown. Preserve every original gate and
time. Report CPU replications after the shutdown independently
of earlier runs and compare ratios within the same environment.
Never use the change to discount a hot sample or a throttle
increment, or to remove a required quiet period.

## First readout

The [initial report](results/cxthermal16_initial.json) uses
exactly the registered clock. All six earlier prediction windows
reached 85 °C, with peaks 92, 86, 86, 89, 92 and 88 °C. The first
three established the forecast. The last three occurred entirely
during a requested hold or while simulation was idle. None of
the 12 four-second comparison windows was hot.

The first post-change window was below 76 °C. Its preceding
control was also below the primary threshold. The trailing
control lacks coverage and is omitted. Outside the forecast
windows, 14 high episodes in 9,014.53 guard seconds preceded
the approximate shutdown and two in the next 930.61 covered
seconds followed it, one CPU and one device interval.
This does not show a reduction in background heating in general.
The short post-change exposure is particularly uncertain.

Use the guarded CPU launcher `cx.heat_change report FOCUS_BASENAME N`
where the original local direct trace must match its public hash.
N counts post-change windows through the current readout,
including any with missing data. Keep all private input logs local.

## Second readout

The [first prospective window](results/cxthermal16_two.json)
centered on 16:51:57.122 UTC was below 76 °C, during a full
requested rest. Both side windows stayed below 85 °C. An
87 °C event at 16:51:45.711 was **11.411 s early** and stays
outside this forecast. The next 85 °C reading was at 16:52:59.849,
beyond this interim cutoff. Both affected the failed final
[native comparison](PACE_RESULTS.md). Before the cutoff there
were three outside-window episodes in 2,419.92 s of covered
post-change time. Wait for the full exposure before comparing
rates.

## Overnight follow-up · registered before 19:00 UTC

Keep the twelve original windows and the 19:00 cutoff fixed.
Independently score the next 36 opportunities on the same clock,
in three six-hour blocks ending 01:00, 07:00 and 13:00 UTC on
17 December. This uses only normal supervisor records generated
while running the scheduled work. No extra pulse holds, additional
sensors, shifted targets or replacements. Preserve missing data
and interrupted jobs. Keep the same two side controls, limits
and off-window exposure accounting, excluding the prediction
windows in each block. Include native and device results.
Require nonoverlap when adding exposure and inspect all guards
spanning a boundary only after closure.

Report covered and high counts, completely resting windows,
side-control counts, and episodes per covered hour elsewhere.
Keep the groups separate from the first six post-change tests.
The clock might drift, other processes may change, or Firefox
might return. Check process presence by executable name only
during normal preflight and label any known change. The observed
period need not persist, and a process check cannot prove
continuous absence. No forecast analysis changes the active
thermal limits or the pre-existing expiry of the extra rest.

Read the supplemental blocks with `cx.heat_change report overnight N`
under the light guard. N is the block number from 1 through 3.
For all reports distinguish a censored native value below 76 °C
from a known device peak below 76 °C. The exact peak remains
available in the latter case. Before recording the last two
primary opportunities the reader was corrected to count both
as below 76 °C. The earlier 85 °C test and times are unchanged.

## Primary result · through 19:00 UTC on 16 December

**The previous half-hour spike was absent at every covered
opportunity following the shutdown.** The [closed result](results/cxthermal16_final.json)
includes the missed 18:21 window. One direct process check at
18:59 UTC again found zero Firefox processes. This is compatible
with an effect of the operator's intervention. The physical
core 20 [counter change](GPU.md#cxthermal17--interrupted-r8-continuation-16-december-2026-utc)
still occurred elsewhere. Never remove a throttle check or
explain away a shutdown based on these observations.

| Chicago time, 16 December | Peaks in the ±2 s windows, °C | ≥85 / covered | Fully resting | Hot side controls |
|---|---|---:|---:|---:|
| 07:21 through 08:21, calibration | 92, 86, 86 | 3/3 | 0/3 | 0/6 |
| 08:51 through 09:51, confirmation | 89, 92, 88 | 3/3 | 3/3 | 0/6 |
| 10:21, retrospective | <76 | 0/1 | 1/1 | 0/1 |
| 10:51 through 12:51, prospective | <76, 55, 79, missing, <76 | 0/4 | 4/4 | 0/8 |

The post-change 12:21:58.142 opportunity was uncovered after
the device shutdown. No imputation from a single cool reading
or the failed idle probes. The last native hold started at
18:51:50.514 UTC. Rest heartbeats at 18:51:55.563 and
18:52:00.565 bracket the target interval with no ≥76 °C
entry. The worker resumed at 18:52:04.488. The six earlier
peaks had median 88.5 °C. The median of the five measured
post-change windows is below 76 °C, with no exact estimate.

### Outside the predictions

| Supervisor | Before, events / seconds | After, events / seconds | Before per hour | After per hour |
|---|---:|---:|---:|---:|
| Native | 13 / 7,701.611 | 3 / 3,936.772 | 6.077 | 2.743 |
| Device | 1 / 1,312.918 | 4 / 5,402.550 | 2.742 | 2.665 |
| All | 14 / 9,014.529 | 7 / 9,339.322 | 5.591 | 2.698 |

The aggregate rate fell 51.7%. The post-change sample includes
much more device time. As a sensitivity calculation only,
averaging the two within-supervisor rates with equal weights
gives 4.409 vs 2.704 episodes/h, a 38.7% reduction. The
earlier device exposure contains a single event. Simulation
load, desktop activity, time of day and the extra holds also
vary. These clustered observations cannot establish a causal
percentage or independent household generalization. Preserve
the 1:7 recovery and trial criteria, including all nonperiodic
spikes, whether or not the clock pattern returns.

## Supplementary readback while the native lease is busy

Use `bash cx/heat_follow.sh N` under the 1:7 cxtwin01 CPU
companion after each six-hour block has closed and the usual
cool admission has passed. This reads the same observations
with the original follow-up function. To keep the hash stable
while a file is growing, stop each input at the first complete
row crossing the block's upper boundary. Do not add any
measurements across simultaneous guards. Report the primary
series as registered, and the new companion GPU series as a
separate observation of the same host. It may reveal short
events between the primary readings, and may lack coverage
of many targets. Only the guard reader changes.
