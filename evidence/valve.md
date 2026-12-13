# Rotation before the rinse

![Valve lead comparison](figures/valve.svg)

On the assisted wash, changing the free arm's departure by
**250 ms** moved the full result from 18/24 to
24/24. The valve press and loaded arm timeline
are unchanged. The 8 kHz mechanical checks passed 8/8.

## F38f · the limiting movement

Six failures used M1, the first 220 mm disc and both faces.
They include two each in M, E and A. All retained the original
motion criteria. A pitch requested as much as 79.8%
of the bus during approach against a 79% cap. Total time at
excess request reached 30.0 ms. The
torque and voltage constraints are separate. The control
applied only the capped voltage.

On known-state case 158 the free wrist turns from 1.36 rad
to horizontal. Originally this took 2.05 s.
Now the robot starts moving the free arm earlier, extending
the turn to 2.30 s. The peak command
fell from 79.8% at 31.455 s to
72.0% at 31.275 s. The other
hand carried the disc continuously. The rinse is scheduled
at 33.97 s in both cases.

The two earlier departures both passed their eight known-state
tests at 4 kHz. The 100 ms version peaked at 76.6%,
above the 75% design target. The 250 ms option reached
72.0%. The chosen schedule passed its
eight control and eight autonomy repeats at 4 kHz. The
declared 5 ms command hold remains unchanged. The bus wire
time needs an independent check.

| Mode · advance ms · kHz | Pass | PWM % | Clip ms | Speed rad/s | Shaft N m | Peak A | RMS A | Reserve N m |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| M · 0 · 4 | 6/8 | 79.8 | 30.00 | 2.764 | 0.644 | 0.615 | 0.417 | 2.575 |
| E · 0 · 4 | 6/8 | 79.8 | 25.00 | 2.766 | 0.669 | 0.640 | 0.418 | 2.573 |
| A · 0 · 4 | 6/8 | 79.8 | 25.00 | 2.766 | 0.669 | 0.640 | 0.418 | 2.581 |
| M · 100 · 4 | 8/8 | 76.6 | 0.00 | 2.629 | 0.627 | 0.599 | 0.417 | 2.582 |
| M · 250 · 4 | 8/8 | 72.0 | 0.00 | 2.465 | 0.623 | 0.595 | 0.417 | 2.575 |
| E · 250 · 4 | 8/8 | 72.0 | 0.00 | 2.462 | 0.647 | 0.618 | 0.418 | 2.565 |
| A · 250 · 4 | 8/8 | 72.0 | 0.00 | 2.462 | 0.647 | 0.618 | 0.418 | 2.564 |
| M · 250 · 8 | 8/8 | 72.0 | 0.00 | 2.470 | 0.621 | 0.593 | 0.417 | 2.565 |

Speed, shaft effort, peak current and clip duration refer to
the higher-load motor estimate or pair voltage on A pitch.
PWM, greatest RMS and least joint reserve include both arms.
The speed limit reflects back EMF. Current is a torque proxy.
The clocks do not include packet timing. M uses privileged
reference commands. E adds execution disturbances and A
estimates the disc before the motion. The same two seeds,
motors and faces are reused throughout.

## Contact and placement

| Mode · advance ms · kHz | Slip mm | Support | Button N | Rail N | Wash % | Rinse % | Return N | Clear ms |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| M · 0 · 4 | 5.602 | 2.661 | 10.83 | 4.569 | 92.49 | 91.50 | 5.645 | 129.500 |
| E · 0 · 4 | 5.670 | 2.661 | 11.09 | 5.702 | 92.49 | 91.50 | 5.549 | 172.750 |
| A · 0 · 4 | 5.648 | 2.661 | 11.10 | 5.631 | 92.49 | 91.56 | 5.550 | 168.500 |
| M · 100 · 4 | 5.602 | 2.661 | 10.85 | 4.569 | 92.49 | 91.50 | 5.645 | 129.500 |
| M · 250 · 4 | 5.602 | 2.661 | 10.83 | 4.569 | 92.49 | 91.50 | 5.645 | 135.000 |
| E · 250 · 4 | 5.671 | 2.661 | 11.08 | 5.702 | 92.49 | 91.50 | 5.725 | 176.500 |
| A · 250 · 4 | 5.650 | 2.661 | 11.07 | 5.631 | 92.49 | 91.56 | 5.558 | 174.250 |
| M · 250 · 8 | 5.596 | 2.661 | 10.84 | 4.530 | 92.49 | 91.50 | 5.747 | 133.500 |

Each column reports its own worst case. Support is the lowest run's
fifth percentile during carry. Wash is the lesser of the
two area proxies. Rinse also measures geometric exposure.
Peak return force and time clear concern contact after
opening at the drain tray. Maximal change in grip drift
on the 24 pairs was 0.005454 mm, in
final center 0.057525 mm. The
new schedule retained flow during at least
100.00% of rinse samples. No change in
the duration of any complete pair.

Halving the integration step on the eight selected M starts
changed peak joint efforts by up to 0.0210 N m,
slip by 0.0384 mm, peak rail force by
0.0390 N and signed placement by
0.0324 mm in Euclidean distance.
A passing grip alone cannot establish converged wet contact.
Keep the [release study](withdraw.md) beside these values.

The same spring rails, guided trays, unbreakable disc model
and valve button are present throughout. Handheld sponges,
real water, cleaning effectiveness and arbitrary sinks are
outside this study. Both versions use the isolated native
CPU MuJoCo 4.1.0 runtime. [All 64 starts](valve.csv) include
matched source IDs. Each finer start uses the selected 4 kHz
M result as its source. Other new starts use drivesink.

```sh
python -m scripts.valve_timing
python -m scripts.valve_timing select
python -m scripts.valve_report
```

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [drivesink](configs/drivesink.json) | [1](runs/drivesink.0000.jsonl) · [2](runs/drivesink.0001.jsonl) | 24 | 18 | 0 | 0 |
| [valvelead](configs/valvelead.json) | [1](runs/valvelead.0000.jsonl) | 16 | 16 | 0 | 0 |
| [tapcheck](configs/tapcheck.json) | [1](runs/tapcheck.0000.jsonl) · [2](runs/tapcheck.0001.jsonl) | 24 | 24 | 0 | 0 |
