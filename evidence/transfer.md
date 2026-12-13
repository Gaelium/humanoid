# Transfer of the wrist and jaw drive

![Assisted transfer across tasks](figures/transfer.svg)

**233/240** complete assisted simulations versus
240/240 with the previous wrist model
and reference speeds. Six new voltage flags during a valve
approach and one unload drift flag. Keep the [revised valve
results](valve.md) separate from this comparison.

## F38e · all registered starts

| Task | Starts | Task pass | Wrist pass | Both | Reserve N m | Request % | RMS A | Duty | Slip mm | Max Δ mm |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| Stick | 96 | 96 | 96 | 96 | 0.0597 | 69.8 | 0.501 | 0.640 | 3.455 | 0.408 |
| Level | 24 | 24 | 24 | 24 | 1.0073 | 66.3 | 0.339 | 0.524 | 6.727 | 0.698 |
| Bevel | 24 | 24 | 24 | 24 | 1.0698 | 68.9 | 0.331 | 0.530 | 7.302 | 0.541 |
| Counter | 24 | 24 | 24 | 24 | 1.9676 | 38.9 | 0.253 | 0.537 | 4.513 | 0.149 |
| Load | 24 | 24 | 24 | 24 | 2.3940 | 53.0 | 0.299 | 0.542 | 9.845 | 7.638 |
| Unload | 24 | 23 | 24 | 23 | 2.3437 | 58.2 | 0.281 | 0.558 | 10.037 | 4.384 |
| Sink | 24 | 24 | 18 | 18 | 2.5732 | 79.8 | 0.418 | 0.632 | 5.670 | 0.383 |

Each column reports its own worst case. Task pass includes
the earlier jaw, stability and contact criteria. Wrist pass
covers the new force, travel, command and current checks.
Max Δ is the greatest absolute paired change in grip drift.
Duty is the original sustained joint demand ratio. RMS current
is per wrist motor and ignores losses outside the model.
The limiting wrist is ayaw in
pwmsense-0004-ece5714c at 23.8700 s during
Turn. The lowest estimated joint reserve was
0.0597 N m. Across all 240 runs,
absolute wrist currents sum to as much as 9.378 A
simultaneously and reach 1.805 A on one motor.
Neither is a battery current estimate.

| Face | Motor | Mode | Task | Wrist | Both / 20 | Shaft N m | Rack mm/s | Slide mm/s | Spring N | Slip mm |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Full | M1 | M | 20 | 19 | 19 | 1.905 | 25.70 | 32.65 | 35.61 | 6.556 |
| Full | M1 | E | 20 | 19 | 19 | 1.908 | 25.71 | 32.68 | 35.77 | 6.690 |
| Full | M1 | A | 20 | 19 | 19 | 1.905 | 25.70 | 32.82 | 35.77 | 7.024 |
| Full | M6 | M | 20 | 20 | 20 | 1.849 | 25.63 | 32.76 | 34.56 | 6.641 |
| Full | M6 | E | 20 | 20 | 20 | 1.848 | 25.62 | 33.01 | 34.67 | 6.740 |
| Full | M6 | A | 20 | 20 | 20 | 1.849 | 25.63 | 32.94 | 34.67 | 7.072 |
| Step | M1 | M | 20 | 19 | 19 | 1.905 | 25.70 | 32.65 | 35.63 | 7.946 |
| Step | M1 | E | 20 | 19 | 19 | 1.947 | 25.71 | 33.06 | 35.77 | 6.679 |
| Step | M1 | A | 20 | 19 | 19 | 1.906 | 25.70 | 32.69 | 35.77 | 8.092 |
| Step | M6 | M | 20 | 20 | 20 | 1.848 | 25.63 | 32.75 | 34.59 | 9.845 |
| Step | M6 | E | 20 | 20 | 20 | 1.849 | 25.62 | 32.88 | 34.67 | 9.017 |
| Step | M6 | A | 19 | 20 | 19 | 1.848 | 25.62 | 32.84 | 34.67 | 10.037 |

Shaft is the larger estimated torque of a wrist pair. Rack
speed uses the jaw shaft times pinion radius. Spring load is
per side. M knows the starting state, E adds real-time control
disturbances and A uses estimates. Each row uses the same
20 starts. The two drive models and finger alternatives are
matched. No confidence bound for unseen homes follows.

## Failures and transfer

Case 143 (driverack-0035-185124e6, A, stepped M6, 220 mm) crosses
10 mm drift at 68.280 s. At 68.350 s
the maximum is 10.036905 mm including a vertical
component of 9.620103 mm in plate coordinates.
It previously reached 5.653 mm. This
run still reached the V tray. Its new M and E counterparts
driverack-0027-9f34f49d and driverack-0031-c2653abd reach 2.667 and
9.017 mm. E uses a known center and A has
0.563 mm center error. These are
different pickup histories. Separate plate contact motion,
orientation and numerical creep before attributing this
difference to perception. Minimum guide clearance over all
48 complete cycles is 4.520 mm in
driverack-0044-9dfa9d8b. Lowest fifth-percentile grip support is
2.633 times static weight. The dishwasher
still needs an upright disc, sleeve, saddle and prescribed
geometry.

The assisted sink has 24 task passes. The six 79% voltage
cap failures involve M1 on one disc during an unloaded wrist
turn. The counter trials reach at least
96.38% geometric coverage with
peak force 12.51 N. The 144 floor
trials retain the prepared stand and 1.40 active stroke
duration multiplier. They reach at most 0.291 mm
wheel slip, at least 58.471 mm support margin
and at least 99.26% head contact.
Both timing and wrist model differ from the earlier floor
benchmark. Repeat with measured handles, suction and surfaces
before making compatibility or cleaning claims.

## Reproduction

[240 joins by original ordinal](transfer.csv). Use 36 exact
4 kHz results from [F38d](pwm.md), plus 132 new tool motions,
48 rack cycles and 24 washes. Keep 3.3.7 for floor, scrub and
rack, and 4.1.0 for the isolated wash. Retain predecessor
configurations including rim change for the second unload.
The sources table shows full batches. Totals in this report
use only matching original cases. Interruptions remain in the
ledger. Rebuild with `python -m scripts.drive_transfer`
and `python -m scripts.transfer_report`.

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [reachtools](configs/reachtools.json) | [1](runs/reachtools.0000.jsonl) · [2](runs/reachtools.0001.jsonl) · [3](runs/reachtools.0002.jsonl) · [4](runs/reachtools.0003.jsonl) | 168 | 168 | 0 | 14 |
| [reachsink](configs/reachsink.json) | [1](runs/reachsink.0000.jsonl) | 24 | 24 | 0 | 5 |
| [rimcheck](configs/rimcheck.json) | [1](runs/rimcheck.0000.jsonl) · [2](runs/rimcheck.0001.jsonl) · [3](runs/rimcheck.0002.jsonl) | 36 | 36 | 0 | 0 |
| [rimtarget](configs/rimtarget.json) | [1](runs/rimtarget.0000.jsonl) · [2](runs/rimtarget.0001.jsonl) · [3](runs/rimtarget.0002.jsonl) | 36 | 36 | 0 | 5 |
| [wristpwm](configs/wristpwm.json) | [1](runs/wristpwm.0000.jsonl) · [2](runs/wristpwm.0001.jsonl) | 48 | 48 | 0 | 0 |
| [wristtime](configs/wristtime.json) | [1](runs/wristtime.0000.jsonl) | 24 | 24 | 0 | 0 |
| [pwmsense](configs/pwmsense.json) | [1](runs/pwmsense.0000.jsonl) · [2](runs/pwmsense.0001.jsonl) | 36 | 36 | 0 | 0 |
| [drivetools](configs/drivetools.json) | [1](runs/drivetools.0000.jsonl) · [2](runs/drivetools.0001.jsonl) · [3](runs/drivetools.0002.jsonl) · [4](runs/drivetools.0003.jsonl) · [5](runs/drivetools.0004.jsonl) | 132 | 132 | 0 | 0 |
| [driverack](configs/driverack.json) | [1](runs/driverack.0000.jsonl) · [2](runs/driverack.0001.jsonl) · [3](runs/driverack.0002.jsonl) · [4](runs/driverack.0003.jsonl) · [5](runs/driverack.0004.jsonl) | 48 | 47 | 0 | 12 |
| [drivesink](configs/drivesink.json) | [1](runs/drivesink.0000.jsonl) · [2](runs/drivesink.0001.jsonl) | 24 | 18 | 0 | 0 |
