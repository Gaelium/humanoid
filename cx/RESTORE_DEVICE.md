# cxdual03 · Separate transient warnings from accumulated heat

The second long1 invocation is running unchanged. Through minute
22 it saw two 83 °C readings, each during a low package median,
with the GPU and feeder below 60 °C. The original schedule went
from 1:2 to 1:7 at minute 5, back to 1:5 at 10, then to 1:7 at 11.
The second return to 1:7 imposed a 30-minute restriction. The
first 2,000 fresh exchanges took 8.22/s. Over 4,000 the average
fell to 3.94/s. This motivates a test of that penalty. It does
not show what temperature a different schedule would produce.

## Preserve all instantaneous safeguards

Do not change the live workers or raise the [1:2
ceiling](GARMENT_LIVE.md). The complete dual guard, native
check, no-idle-credit **measured 1:7 CPU budget**, lock, thermal
and service holds, 1 s sample gap limit, hardware throttle
counters, GPU slowdowns, entry and extra overlap stops still
apply. This changes only the supplemental GPU wall-time waits.
Always select 1:7 on any warning under the existing rule.
At 85 °C CPU, 76 °C worker, 74 °C GPU or less than 2,304 MiB
free, terminate. Never promote a 1:1 or faster trial here.

Count a *single* warning when exactly one package sample of
83 °C occurs in an entire 60 s interval, there is no second
warning of any kind, and the rest of that interval meets the
median, p95, worker, GPU, free memory and coverage gates below.
All other warning windows require 1:7 for the next 30 complete
minutes. This includes 84 °C, a local temperature or memory
warning, an incomplete poll count and even a second 83 °C
sample in the same window. Preserve one-step reductions for
a median over 55 °C or p95 over 63 °C.

Require two **complete consecutive** qualifying minutes for
each of 1:7 to 1:5 and 1:5 to 1:3, three for 1:3 to 1:2.
A qualifying minute has ≥1,000 samples, ≥3 s granted work,
median ≤55 °C, p95 ≤63 °C, peak ≤82 °C, worker ≤65 °C,
GPU ≤60 °C and ≥3,072 MiB free. Clear the streak on any
failed minute and after each step. Never accumulate idle
credit. Over the trailing 30 windows one single warning permits
recovery up to 1:2, two only to 1:3, three or more only to
1:5. The fastest available step changes only with the observed
history. No signal, lease or write to the active experiment.

## Forward replay and live gate

Use long1 continuation glong1gripr-b8c4922d884749128534b04e836fa7f2,
minutes 1–22 as design data. Carry the rule through 23–29.
Freeze before minute 30 starts. Score minutes **30 through 41**
inclusive. Bind every original recorded sample and window to
the prefix. Verify sampled extrema, count, percentile, memory,
time and original configuration. Do not splice or replace an
incomplete record. Preserve rising and hot windows. Compute
projected wall allowance as the average 1/(1+opening ratio)
across these fixed 12 minutes. It ignores actual holds, existing
debt and work-dependent heating. No speed credit from replay.

Allow a subsequent monitored test only if the entire forward
interval has valid samples, ≤82 °C package peak, ≤63 °C p95 in
each minute, ≤65 °C worker, ≤60 °C GPU, ≥3,072 MiB free, no
overlapping ≥85 °C native sample or hardware alarm, no rerouting
of any true stop or failed recovery rule, and **≥25% more**
projected allowance. If the control stops before this interval
is measured there is no promotion.

Only after the result is available and the preceding cell
is independently audited, use long0 Grip for the live trial.
Maintain the original motion controls and stage order. Require
at least 5 new exchanges/s in the loaded intervals, no stop,
successful numerical review, CPU consumption ≤12.5%, primary
duty loss ≤2 points and the [previous complete thermal
criteria](GARMENT_LIVE.md) before any further use. Compare
the measured long0 and long1 rates as separate conditions.
Declare differences in material, motion, interruption and
thermal history. Do not infer a controlled speedup from
different trajectories.
