# cxwheel03 · Sampling faster triggered the static overload rule during ordinary motion

**Reject every tested rate.** On all 18 recordings without a
sustained collision, the original static heuristic at 200 Hz
triggered at least once. At 20 Hz these recordings had no alarms
but changing the observation offset delayed one plate alarm to
730 ms. The bin signal was late relative to the first tip flag at
every 20 Hz offset.

## Paired timing

| Hz | Offsets | Timely / contact trials | Early | Late | False / other trials | Delay range, ms |
|---:|---:|---:|---:|---:|---:|---:|
| 20 | 10 | 19/20 | 0 | 1 | 0/180 | 50 to 730 |
| 40 | 5 | 5/10 | 5 | 0 | 0/90 | −380 to 45 |
| 50 | 4 | 3/8 | 5 | 0 | 45/72 | −1,360 to 35 |
| 100 | 2 | 0/4 | 4 | 0 | 36/36 | −1,410 to −695 |
| 200 | 1 | 0/2 | 2 | 0 | 18/18 | −1,405 to −705 |

Each offset reuses the **same two contact and 18 other actions**.
No missing contact alarm. The timing criterion allowed 0–250 ms
after the reported collision flag and separately required time
remaining before both support and traction flags. Even at 20 Hz
only 9/20 contact offsets left time for the next local action.
Claims of a fixed detection lag based on the original phase-zero
result would be misleading. Early alerts use the scorer's definitions.
They need not precede every instantaneous object contact.

## Observation boundary

Two encoder counts over 5 ms allow 0.614 rad/s at the shoulder,
versus 0.0614 rad/s over 50 ms. Static demand can exceed the limit
while moving because position drives include velocity feedforward
and damping. The criterion checked the difference between
post-step encoder position and a MuJoCo setpoint that already
includes a simulated correction for inner-loop quantization.
That difference lacks the semantics of a physical load measurement.
Test the actual held command and time-based changes in speed under
the [separately registered digital protocol](drive_protocol.md).

## Evidence

The [study](clock_protocol.md) began on
`19e6717102773ca8e3fad40c5caa53d89bca3da3` and completed at
`204e202259ae5223a5d2f8aa10a83536624a6a00` with an unchanged
study fingerprint. The original contact pair ran first. The
digital observer was frozen before generating the other 18 high-rate
records. All 85,254 high-rate samples and 8,534 historical 20 Hz
frames were checked. All initial images, plans, controls, event
times and terminal states matched. The 20 Hz phase-zero alarm
times matched [cxwheel02](cxwheel02.md) on all 20 actions.

The two native executions took 285.40 and 1,669.70 s including
224.25 and 1,259.99 s of rest. Worker CPU time across the actions
was 466.323 s. CPU package peaks 80 and 84 °C. An overlapping
[half-hour trace](../cx/results/cxthermal10_native.json) used
0.678% of one CPU lane. No GPU was used for these original physics
comparisons. No hardware controls or baseline credits changed.
[All decisions and event times](cxwheel03.json) include the
recording hashes and per-phase timing budgets.
