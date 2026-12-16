# cxplate01 · Closing speed, plate impact and acquisition time

**Retain 9 mm/s per side for a wider simulation.** On one changed-room
plate transfer this recovered R's support-load loss and preserved S.
The primary proposal, delayed two-stage closure, failed acquisition
on both plans. Leave the general controller unchanged. S and R are
two estimates of one physical request, so this cannot establish a
household success rate.

The [registered study](plate_protocol.md) used a 30 mm opening, 6 N
per-jaw command, 1.70 s dwell and unchanged 20 ms delay. The only
intervention in the controller was the maximum motor setpoint slew
during closure. S uses the checkpoint side-aware estimate. R changes
the optical filter and floor correction. Both use the frozen Fable
planner. Each native run reproduced its [cxview02](cxview02.csv)
path, initial and terminal state, 200 Hz peak, credit and replay digest.
All speeds within a plan share the physical XML, motion, lost packet
count (160), pre-closure signals and wrist landing configuration.

## Results

The support columns give peak normal load **above plate weight**,
in newtons. The pad column gives the largest normal load on any one
pad over the whole transfer. Acquisition requires at least 108 of
the last 120 ms before lift with both grips in contact.

| Plan | Per-side rate, mm/s | 200 Hz support | 4 kHz support | 4 kHz pad | Acquired ms | G8 |
|---|---|---:|---:|---:|---:|---|
| S | 15 native | 1.251 | 8.996 | 10.721 | 120 | Pass |
| S | 9 | 4.570 | 4.768 | 10.795 | 120 | Pass |
| S | 6 | 2.624 | 2.863 | 10.737 | 90 | Acquire |
| S | 15 → 4.5 | 1.858 | 4.413 | 10.750 | 25 | Acquire |
| R | 15 native | 10.684 | 10.684 | 11.338 | 120 | Load |
| R | 9 | 1.282 | 6.019 | 11.271 | 120 | Pass |
| R | 6 | 0.911 | 4.792 | 11.221 | 70 | Acquire |
| R | 15 → 4.5 | 0.760 | 3.155 | 11.508 | 0 | Acquire |

At 9 mm/s both high-rate peaks fell by more than 40%. The S monitor
peak rose despite the smaller high-rate peak. Worst-pad load rose by
0.073 N on S and fell by 0.066 N on R. Both remain within the
predeclared 10% change allowance. Drift stayed below 0.38 mm on
both 9 mm/s executions. Duration remained 28.02 s for S and 28.00 s
for R.

## What happened during grip

- **Sampling matters.** R/native crossed 10 N for three solver samples
  totaling 0.75 ms. Excess beyond the limit integrated to 0.000321 N·s.
  Only three of the 20 possible sampling offsets at 200 Hz detected a
  violation. The official offset did. S/native's largest reaction came
  during grip at 13.836 s, which the aligned monitor missed.
- **The command does not measure contact.** At R/native's peak
  (13.795 s), both grips requested 6 N per side. The spring-force
  magnitudes were 1.42 and 0.55 N and only the left pad of hand A
  carried positive plate contact, 3.30 N. The support reaction was
  14.85 N including weight. These channels describe different forces.
  The rigid model cannot establish fracture safety.
- **First touch came early.** In staged closure hand A slowed on
  delayed contact at 26.0 mm (S) or 26.9 mm (R). Hand B switched at
  17.2 mm on the aperture rule. First simultaneous positive four-pad
  load occurred 27.25 ms before the planned S lift and 104.75 ms
  after R lift began. The 9 mm/s policy established it 598.5 and
  591 ms before lift respectively. Test the simpler rate across
  different plate sizes and inclinations before adding another sensor
  trigger or lengthening the dwell.

## Reproduction and cost

Source `93fe29aebb3a0e43397500a82c044256aa4360be`. Follow the
[protocol commands](plate_protocol.md). The [case table](cxplate01.csv)
and [peak observations and sampling phases](cxplate01.json) retain
all eight executions. Every aligned sample agreed with the original
scorer. The report checked the local trace and 20 Hz tape hashes.

Completed cases used 231.673 CPU seconds, 313.198 summed wall seconds
and peak RSS 247,184 KiB. No GPU or manual task interventions. The
processor log recorded a 100°C package reading and an abort during
one attempt. A later supervised segment peaked at 93°C. The run
resumed on identical source, with additional planning after restart.
Time totals exclude incomplete attempts and downtime.
