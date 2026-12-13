# Delayed commands across the seven assisted motions

![Weakest margins under step refinement](figures/serial.svg)

## F38h · every original gate retained

With the earlier valve and three buses, 240/240 assisted
motions pass at 4 kHz. At 8 kHz the same 80 known-state
commands pass 79/80. All 320 pass the modeled drive limits.
The motion failure is wet grip drift during plate loading.
Hold qualification. Neither the support nor actuator screens
substitute for the retention test.

| Motion | M | E | A | Finer M | Finer drift (mm) | Min wrist reserve (N m) |
|---|---:|---:|---:|---:|---:|---:|
| Stick | 32/32 | 32/32 | 32/32 | 32/32 | 3.416 | 0.0594 |
| Level | 8/8 | 8/8 | 8/8 | 8/8 | 6.674 | 1.0076 |
| Bevel | 8/8 | 8/8 | 8/8 | 8/8 | 6.660 | 1.0752 |
| Counter | 8/8 | 8/8 | 8/8 | 8/8 | 3.627 | 1.9303 |
| Load | 8/8 | 8/8 | 8/8 | 7/8 | 10.904 | 2.3934 |
| Unload | 8/8 | 8/8 | 8/8 | 8/8 | 2.152 | 2.3910 |
| Sink | 8/8 | 8/8 | 8/8 | 8/8 | 5.600 | 2.5695 |

M has known state. E includes sensing and execution errors.
A uses the existing synthetic observations. The trial set
reuses starts, two pad shapes and two drive estimates.
The floors and tools use surveyed stations or stands.
Rack handling uses handle aids and a receiving tray.
Sink tests use fixed brush rails, two trays and the v4.1.0
solver. All other paths use MuJoCo 3.3.7. These are paired
development results on synthetic inputs. No home, wet-pad
property or packet schedule has been qualified.

## Timing and margins

Two wrist links each read six motors in 250 µs slots,
then apply at 2 ms within the 5 ms cycle. The shared jaw
link reads at 0 and 250 µs, applying both commands 750 µs
into the 1 ms cycle. The [320 paired measurements](serial.csv)
include actual simulated reads, writes, skew and per-side
duty. Every original control evaluated at the standard
step has an identical asset digest to its delayed match.

The 240 controls use [F38e](transfer.md) with the 24 sinks
replaced by [F38f](valve.md) at 250 ms advance. Their only
changed flag is unload 143. Drift falls from 10.037 to
4.348 mm. This improvement does not recur uniformly. At
the finer step load 111 changes from 8.253 to 10.904 mm
even though the lower clearance bound is 12.069 mm.
See the [unload diagnostic](creep.md) for the distinction
between projection and contact motion.

| Screen | Delayed 4 kHz | Delayed M, 8 kHz |
|---|---:|---:|
| Peak shaft speed (mm/s) | 25.9835 | 26.0021 |
| Peak jaw speed (mm/s) | 33.2146 | 32.9070 |
| Peak spring load (N per side) | 35.8808 | 35.7309 |
| Largest spring travel (mm) | 2.2860 | 2.2810 |
| Wrist torque reserve (N m) | 0.0594 | 0.0638 |
| Wrist duty command | 0.7270 | 0.7200 |
| Sustained duty ratio | 0.6397 | 0.6399 |
| Guide clearance (mm) | 5.0943 | 6.9454 |
| Lowest fifth percentile grip ratio | 2.6314 | 2.6347 |
| Brush load (N) | 5.7581 | 4.5336 |
| Renewed sink contact (N) | 5.7664 | 5.5999 |
| Last return contact (ms) | 173.5000 | 139.3750 |
| Max change in peak shaft speed (mm/s) | 0.3815 | 0.0569 |
| Max change in peak slide speed (mm/s) | 1.6409 | 1.4579 |
| Max change in peak drift (mm) | 5.6886 | 3.5212 |

Extrema use applicable rows only. The change columns
compare the original and delayed at 4 kHz, then the two
delayed grid settings. Peak spring force approaches 36 N.
The tightest wrist reserve occurs on a stick trial.
Measure turnarounds, update cadence and loaded motor response
before treating these delays or efforts as hardware evidence.

## Replay

`python -m scripts.wire_transfer` prepares wiretools,
wirerack, wirewash, wirefine and washfine. The 14 reused
three-bus [F38g](wire.md) commands appear once. Use
`python -m scripts.serial_report` after the batches.
Every table row has a case ID, clock, original ID and
control flags. The input listing includes all earlier
schedules needed to check selection. It is not a pooled
trial count.

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [wristpwm](configs/wristpwm.json) | [1](runs/wristpwm.0000.jsonl) · [2](runs/wristpwm.0001.jsonl) | 48 | 48 | 0 | 0 |
| [wristtime](configs/wristtime.json) | [1](runs/wristtime.0000.jsonl) | 24 | 24 | 0 | 0 |
| [pwmsense](configs/pwmsense.json) | [1](runs/pwmsense.0000.jsonl) · [2](runs/pwmsense.0001.jsonl) | 36 | 36 | 0 | 0 |
| [drivetools](configs/drivetools.json) | [1](runs/drivetools.0000.jsonl) · [2](runs/drivetools.0001.jsonl) · [3](runs/drivetools.0002.jsonl) · [4](runs/drivetools.0003.jsonl) · [5](runs/drivetools.0004.jsonl) | 132 | 132 | 0 | 0 |
| [driverack](configs/driverack.json) | [1](runs/driverack.0000.jsonl) · [2](runs/driverack.0001.jsonl) · [3](runs/driverack.0002.jsonl) · [4](runs/driverack.0003.jsonl) · [5](runs/driverack.0004.jsonl) | 48 | 47 | 0 | 12 |
| [drivesink](configs/drivesink.json) | [1](runs/drivesink.0000.jsonl) · [2](runs/drivesink.0001.jsonl) | 24 | 18 | 0 | 0 |
| [wiretime](configs/wiretime.json) | [1](runs/wiretime.0000.jsonl) · [2](runs/wiretime.0001.jsonl) · [3](runs/wiretime.0002.jsonl) | 88 | 88 | 0 | 0 |
| [valvelead](configs/valvelead.json) | [1](runs/valvelead.0000.jsonl) | 16 | 16 | 0 | 0 |
| [tapcheck](configs/tapcheck.json) | [1](runs/tapcheck.0000.jsonl) · [2](runs/tapcheck.0001.jsonl) | 24 | 24 | 0 | 0 |
| [wiretools](configs/wiretools.json) | [1](runs/wiretools.0000.jsonl) · [2](runs/wiretools.0001.jsonl) · [3](runs/wiretools.0002.jsonl) · [4](runs/wiretools.0003.jsonl) · [5](runs/wiretools.0004.jsonl) · [6](runs/wiretools.0005.jsonl) | 154 | 154 | 0 | 0 |
| [wirerack](configs/wirerack.json) | [1](runs/wirerack.0000.jsonl) · [2](runs/wirerack.0001.jsonl) · [3](runs/wirerack.0002.jsonl) · [4](runs/wirerack.0003.jsonl) · [5](runs/wirerack.0004.jsonl) | 48 | 48 | 0 | 0 |
| [wirewash](configs/wirewash.json) | [1](runs/wirewash.0000.jsonl) · [2](runs/wirewash.0001.jsonl) | 24 | 24 | 0 | 13 |
| [wirefine](configs/wirefine.json) | [1](runs/wirefine.0000.jsonl) · [2](runs/wirefine.0001.jsonl) · [3](runs/wirefine.0002.jsonl) · [4](runs/wirefine.0003.jsonl) | 72 | 71 | 0 | 0 |
| [washfine](configs/washfine.json) | [1](runs/washfine.0000.jsonl) | 8 | 8 | 0 | 4 |
