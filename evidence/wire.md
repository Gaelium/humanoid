# Contact under a delayed drive command

![Clock comparison](figures/wire.svg)

**88/88** assisted development simulations passed.
Each delayed schedule used the full and stepped
pads on the three floor motions and the stepped face on the
counter. The four zero-delay controls reproduced every original
metric, flag and asset hash after removing only the bus fields.
Among the complete schedules, use **three buses** in the transfer
study. Keep two wrist buses independent. The two jaws can
share their own third bus under these assumptions.

## F38g · measured in simulation

| Schedule | Wrist delay µs | A jaw age µs | B jaw age µs | Pass | Wrist % | Reserve N m | Sum A | Skew |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Zero | 0 | 0 | 0 | 4/4 | 69.8 | 0.0653 | 9.377 | 0 |
| Wrist | 2000 | 0 | 0 | 14/14 | 69.8 | 0.0637 | 9.372 | 1 |
| Jaw | 0 | 500 | 500 | 14/14 | 69.8 | 0.0632 | 9.374 | 0 |
| Four | 2000 | 500 | 500 | 14/14 | 69.8 | 0.0612 | 9.379 | 1 |
| Three | 2000 | 750 | 500 | 14/14 | 69.8 | 0.0629 | 9.379 | 1 |
| Yaw last | 2000 | 500 | 500 | 14/14 | 69.8 | 0.0634 | 9.372 | 1 |
| Stress | 3500 | 750 | 750 | 14/14 | 69.8 | 0.0642 | 9.380 | 1 |

The wrist delay starts at the common 200 Hz target. Read two
shafts per axis in six successive slots. Use the average of
quantized readings with their own timestamps. Apply all duties
together. For yaw last swap the outer two axis slots. Skew is
the largest difference in paired position counts due to timing.
The pair still shares one simulated joint. Sum is the peak sum
of absolute wrist armature currents. The closest selected
approach to an effort limit is wiretime-0048-0843eef2, ayaw
at 24.7070 s in Turn, with
0.0629 N m estimated reserve. The
wrist peak stayed below the 79% voltage cap. The jaw regulator
reached its own software limit of
79.0% on A and
79.0% on B. This is saturated
operation. Inspect current, limits and heat on real hardware.

| Schedule | Shaft mm/s | Slide mm/s | Spring N | Slip mm | Δ slip | Δ shaft | Δ slide |
|---|---:|---:|---:|---:|---:|---:|---:|
| Zero | 25.70 | 28.78 | 34.914 | 6.559 | 0.0000 | 0.000 | 0.000 |
| Wrist | 25.70 | 28.99 | 34.914 | 6.623 | 0.0107 | 0.001 | 0.029 |
| Jaw | 25.90 | 29.09 | 35.003 | 6.635 | 0.0038 | 0.247 | 0.117 |
| Four | 25.90 | 29.14 | 35.003 | 6.627 | 0.0090 | 0.247 | 0.165 |
| Three | 25.97 | 29.12 | 35.017 | 6.627 | 0.0087 | 0.344 | 0.160 |
| Yaw last | 25.90 | 29.11 | 35.002 | 6.627 | 0.0073 | 0.241 | 0.145 |
| Stress | 25.98 | 29.20 | 35.025 | 6.615 | 0.0179 | 0.372 | 0.236 |

Maximum by column, shaft expressed at the rack. Deltas are
the largest absolute paired changes against each zero-delay
original in the same units. The stress schedule used 500 µs
read slots and slower dedicated jaw links. It changed maximum
drift by up to 0.0179 mm. Every
[measurement](wire.csv) includes original ID and observed
read and write counts. Verify these against the solve duration
including partial final frames. Stand, contact, pressure and
task flags are included in the decision. The floor tools use stands.
None of these motions exercises cloth handling.

## Transmission hypothesis

Assume 8N1 at 1 Mbit/s. A read request takes eight bytes,
a reply takes six plus feedback and a grouped duty write
uses eight plus three per unit. A possible synchronized
read request uses eight plus one per unit. These are raw
wire times in microseconds per frame, excluding turnaround,
firmware, sensor update delays and electrical retries.
[Protocol](https://docs.waveshare.com/Servo_Communication_Protocol)
and [register map](https://docs.waveshare.com/Memory_Map_Explanation/ST_Servo_Memory_Map_Explanation).
Support for the optional read and actual update rate need
verification. The simulation uses separate read requests.

| Bus | Motors | Feedback bytes per unit | Reads | Write | Total | With sync read |
|---|---:|---:|---:|---:|---:|---:|
| One wrist | 6 | 4 | 1080 | 260 | 1340 | 1000 |
| Both wrists | 12 | 4 | 2160 | 440 | 2600 | 1840 |
| One jaw | 1 | 2 | 160 | 110 | 270 | 280 |
| Both jaws | 2 | 2 | 320 | 140 | 460 | 400 |

With three buses the wrist read slots each have 70 µs beyond
the packet time. A final 500 µs interval includes a 260 µs
write. Jaw A reads at zero, B at 250 µs, followed by a shared
write in the next 250 µs interval ending at 750 µs. Each read
has 90 µs extra and the write has 110 µs. The simulation assumes
the clock at each read reflects a fresh sensor value. Measure
this, worst response time, dropouts, end-to-end age and current
under reversal before relying on the timing. Include local stop
handling, position scales, compute and telemetry in that test.
The schedule has no allowance for an unbounded retry.

Regenerate with `python -m scripts.wire_trials` and
`python -m scripts.wire_report`. Transfer to the
[revised wash](valve.md), dishwasher and other tools is
independent. The held duty and small skew here do not
qualify the proposed gear train or prove physical timing.

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [wiretime](configs/wiretime.json) | [1](runs/wiretime.0000.jsonl) · [2](runs/wiretime.0001.jsonl) · [3](runs/wiretime.0002.jsonl) | 88 | 88 | 0 | 0 |
| [wristpwm](configs/wristpwm.json) | [1](runs/wristpwm.0000.jsonl) · [2](runs/wristpwm.0001.jsonl) | 48 | 48 | 0 | 0 |
| [drivetools](configs/drivetools.json) | [1](runs/drivetools.0000.jsonl) · [2](runs/drivetools.0001.jsonl) · [3](runs/drivetools.0002.jsonl) · [4](runs/drivetools.0003.jsonl) · [5](runs/drivetools.0004.jsonl) | 132 | 132 | 0 | 0 |
