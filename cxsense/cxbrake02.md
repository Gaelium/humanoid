# cxbrake02 · A timely remote alarm did not guarantee a successful stop

**Reject Freeze and Settle under the registered rule.** The
[drive alarm](cxwheel04.md) was reproduced at exactly 5.860 s
on the plate and 6.630 s on the bin. All four interventions first
changed a delivered packet 45 ms later. Both original collisions
remained, and no stopped task received credit.

## Matched physical outcomes in simulation

Contact metrics cover the second beginning at the alarm. Support
and wheel slip cover the entire original action. Each row is one
trajectory. A tip flag means the support margin went below 30 mm.
It does not establish that the machine fell over.

| Scene and request | Peak N | Impulse N·s | Contact ms | Min support mm | Wheel slip mm | Tip flag s | New faults |
|---|---:|---:|---:|---:|---:|---:|---|
| Plate, original | 349.0 | 81.06 | 500 | 0.00 | 121.33 | 6.060 | — |
| Plate, Freeze | 149.1 | 128.78 | 985 | 0.00 | 7.44 | 5.985 | none |
| Plate, Settle | 149.1 | 6.41 | 45 | 60.02 | 0.14 | — | four wrist flags |
| Bin, original | 298.1 | 168.07 | 905 | 0.00 | 162.41 | 6.685 | — |
| Bin, Freeze | 193.0 | 146.27 | 1,000 | 12.39 | 21.62 | 6.685 | none |
| Bin, Settle | 193.0 | 18.39 | 735 | 22.76 | 11.76 | 6.680 | four wrist flags |

Both holds removed the traction flag in both cases. Freezing the
latest position request retained the plate contact almost twice
as long and **added 47.72 N·s** despite a lower peak. Settle
reduced the impulses by 74.65 and 149.69 N·s. Both Settle runs
tripped the voltage, clamp and two audit flags on a wrist 2 ms
after the new word reached the drive. These correlated flags do
not establish four independent mechanical failures. On the bin,
Settle reached the support threshold 5 ms earlier than the
uninterrupted motion. A lead calculated against the old trajectory
is insufficient to certify a changed one.

The frozen side-aware planner already accounted for the side
return that the upper arm hit in both trials. Its two paired S
controls had no alarm, no intervention and no failure. Minimum
support margins were 82.32 and 79.87 mm. Both completed. Prioritize
sensing the obstruction before motion. The A challenge trials
test the residual failure mode when perception misses it.

## Scope and checks

The [fixed protocol](response_protocol.md) ran at
`b206a9fa493d5f852d402603acaf8f855f33d8b6`, retaining the
original Fable executor from `9824e719022a6a34198d291a9e92998af14a4aaa`.
The first [reader failure](response_protocol.md#execution-reader-correction--cxbrake02)
is preserved separately. Codex changed only submitted requests,
rechecked the delayed digital words, and separately measured
disallowed normal forces at 200 Hz. The original 20 ms outgoing
link and simulated losses remained. The 25 ms observation and
return allowance is idealized. Force samples miss intersample
peaks. No physical force measurements or person-safety tests
are involved. No emergency response has been qualified.

Across 41,262 observations, the new trials retained 4,129 continuous
20 Hz frames. All 2,647 frames due through unchanged prefixes and
full non-intervention trials matched archived states. All 200 Hz
applied commands, digital words, selected position counts, sampled
contact flags and measured normal forces matched their appropriate
repeated controls before the first changed packet. All packet loss
sequences matched. [Public results](cxbrake02.json) contain the
per-trial outcomes, trace hashes, numerical metrics and events.
Rebuild with `cxsense.response_study run` then `report` in the
native light guard after both digital studies. Use
`python -m unittest tests.test_cxsense_response_result` for the
public checks. The eight actions used 217.04 CPU seconds.
Elapsed 1,927.13 s with 1,707.14 s suspended, peak CPU 86 °C.

Next isolate two possible improvements. Keep the distal wrist
target fixed while relieving proximal drive error. Test the
earlier low-speed condition against a first-contact criterion
separately. Its bin alarm failed the original sustained-contact
timing rule and still does. Report changes on a common elapsed
window and preserve the original policies as controls.
