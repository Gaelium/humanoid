# Sampled voltage through the turn

![Wrist drive resolution](figures/pwm.svg)

## F38d · paired wrist control

The 5 ms drive cleared 12/12 reference starts, 12/12 execution
starts and 12/12 autonomy starts at 4 kHz. The added 12 known
state repeats at 8 kHz also passed. These are selected assisted
stand motions with the [revised gearing and clock](plant.md).
A pass concerns this model of the drive only.

The earlier controller set wrist effort implicitly from position
at every integration step. The revised loop holds the supplied
voltage constant between samples while back EMF changes at each
solve. The command combines a position and velocity correction
with measured speed compensation. The simulated wrist represents
the two motors as one equivalent drive limited by the 60% member.
We assume 90% transmission efficiency. The production draw scales
both the peak effort and the stall gain. The full commanded and
pre-clip shaft checks are retained. All cases use a 200 Hz outer
command and the same sensed delay model in E and A.

At the integration clock the new exact feedback reproduced
the old event sets 12/12. Maximum absolute change across
six joint peaks 0.003931 N m, grip drift 0.000992 mm.
These changes are below the registered 0.05 N m and 0.5 mm
limits on this control. Different implicit damping in the
integrator still prevents assuming bit-identical dynamics.

## From exact feedback to counts

The 250 µs and first 1 ms groups have exact feedback. The
next two quantize both position and target at 4096 shaft counts
and shaft velocity to 0.732 rpm. They round PWM to 0.001 and
limit magnitude to 0.79. Angle zero error is introduced once
at the inner shaft sensor for E and A. Both use the 5 ms model.
The final row halves integration step only. See the [12 V motor
listing](https://docs.waveshare.com/ST3215_Servo) and [memory map](https://docs.waveshare.com/Memory_Map_Explanation/ST_Servo_Memory_Map_Explanation).
This is a proposed controller. Serial bus timing, drive firmware
and two independent motor channels need separate verification.

| Group | Task | Drive | Both | PWM | Volt clip ms | Joint clip ms | Least reserve N m | Slip mm |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| 250 µs | 12/12 | 12/12 | 12/12 | 0.7018 | 0.00 | 0.00 | 0.1639 | 6.606 |
| 1 ms | 12/12 | 12/12 | 12/12 | 0.6899 | 0.00 | 0.00 | 0.1716 | 6.610 |
| 1 ms counts | 12/12 | 12/12 | 12/12 | 0.7240 | 0.00 | 0.00 | 0.0590 | 6.613 |
| 5 ms counts | 12/12 | 12/12 | 12/12 | 0.6980 | 0.00 | 0.00 | 0.0646 | 6.633 |
| 5 ms E | 12/12 | 12/12 | 12/12 | 0.6980 | 0.00 | 0.00 | 0.0597 | 6.740 |
| 5 ms A | 12/12 | 12/12 | 12/12 | 0.6980 | 0.00 | 0.00 | 0.0634 | 7.302 |
| 5 ms at 8 kHz | 12/12 | 12/12 | 12/12 | 0.6980 | 0.00 | 0.00 | 0.0640 | 6.666 |

Clip times are the longest total per run for voltage across
any axes and the longest single-axis total for effort. Each
reserve uses the installed joint limit and the absolute peak
request on that same joint. Slip is the largest grip change.
The narrowest 4 kHz margin with the selected controller is 0.0597 N m
on ayaw in pwmsense-0004-ece5714c at 23.8700 s.
Command room reaches a minimum 0.1862 rad at the motor.
The twelve 8 kHz repeats retain 12/12 event sets, with up to
0.0355 mm change in slip and 0.0702 N m change in joint peaks.
These are per-axis differences. The largest change need not
occur on the axis with the lowest margin. A two-point check
does not establish convergence of peak loads.

## Estimated motor current

Scale torque at the larger motor by the equivalent stall
current of 2.7 A. Take the smaller motor as two thirds of the
larger. Sum absolute currents at the same instant. Report
maxima over the twelve starts in each row. Integrating the
armature current magnitudes is a duty diagnostic. The supply,
battery and converter see different currents under PWM and braking.
These estimates omit electronics, quiescent current, real load
imbalance, winding temperature and protection timing.

| Group | One peak A | One RMS A | Above 0.9 A, s | Coincident A | Average sum A |
|---|---:|---:|---:|---:|---:|
| 250 µs | 1.751 | 0.498 | 5.561 | 9.156 | 2.154 |
| 1 ms | 1.747 | 0.498 | 5.561 | 9.147 | 2.155 |
| 1 ms counts | 1.805 | 0.498 | 5.577 | 9.404 | 2.139 |
| 5 ms counts | 1.802 | 0.499 | 5.575 | 9.378 | 2.145 |
| 5 ms E | 1.805 | 0.499 | 5.584 | 9.374 | 2.172 |
| 5 ms A | 1.803 | 0.501 | 5.568 | 9.329 | 2.195 |
| 5 ms at 8 kHz | 1.802 | 0.499 | 5.570 | 9.379 | 2.145 |

Measure loaded motion and current simultaneously in both
directions before committing to the wrist. Sustained current
above 0.9 A, cutbacks in the controller and gear travel
under load all need independent checks. Retain the 5 ms
clock for the next matched kitchen and floor replays.

[All 84 paired results](pwm.csv) · regenerate with
`python -m scripts.pwm_report`. The source table includes the
twelve additional 1.20 known-state references from F38c.

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [wristtime](configs/wristtime.json) | [1](runs/wristtime.0000.jsonl) | 24 | 24 | 0 | 0 |
| [wristslow](configs/wristslow.json) | [1](runs/wristslow.0000.jsonl) | 24 | 24 | 0 | 18 |
| [wristpwm](configs/wristpwm.json) | [1](runs/wristpwm.0000.jsonl) · [2](runs/wristpwm.0001.jsonl) | 48 | 48 | 0 | 0 |
| [pwmsense](configs/pwmsense.json) | [1](runs/pwmsense.0000.jsonl) · [2](runs/pwmsense.0001.jsonl) | 36 | 36 | 0 | 0 |
