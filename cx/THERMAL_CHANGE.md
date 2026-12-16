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
