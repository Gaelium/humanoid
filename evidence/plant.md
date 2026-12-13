# What limits the tool turn?

![Torque, voltage, clip, slip, travel and contact](figures/plant.svg)

## F38b and F38c · assisted tool stands

Repeat the [wrist diagnostic](wrist.md) on the same rail and heel
stand motions with two motor fits and two jaw shapes. Each
group contains a stick vacuum, a level mop and a bevel mop,
four starts each. These are development examples with assumed
tools and known state. The mode tables separate execution and
autonomy checks. No new household or friction distribution.

The first two changes replace wrist inertia and then passive
losses. Two motor estimates from [the pendulum](../design/pendulum.md)
give 2 J r² at ratio r. Viscous and dry friction refer through
r² and r, respectively. They are hypotheses about a different
motor sample. The M6 drag is a lower bound. The 24 compiled
changes keep all controls, clips, random draws and joint limits.
The tests check the full XML after removing the modified passive
fields on each pair of arms.

Stock adds a 60% motor share clip and a one-turn bound at the
prior ratios. The next four rows use 44/20 pitch, 44/34 roll
and the listed yaw teeth. Use 0.90 efficiency, 2 N m pulses,
the manufacturing draw and an ideal internal position loop.
The last two rows use 44/36 with longer working strokes.
Approach and parking times stay fixed.

| Wrist | Task | Drive | Both | Clip ms | Motor N m | Voltage | Slip mm | Active duty |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Prior | 12/12 | 0/12 | 0/12 | 492.250 | 2.238 | 0.765 | 7.054 | 0.876 |
| Inertia | 12/12 | 0/12 | 0/12 | 547.250 | 2.213 | 0.773 | 6.996 | 0.877 |
| Losses | 12/12 | 0/12 | 0/12 | 1173.000 | 2.267 | 0.853 | 6.853 | 0.900 |
| Stock | 12/12 | 0/12 | 0/12 | 2372.250 | 5.792 | 1.985 | 6.853 | 0.912 |
| 40/40 | 8/12 | 4/12 | 4/12 | 1973.500 | 4.984 | 1.713 | 6.787 | 0.914 |
| 42/38 | 12/12 | 4/12 | 4/12 | 1164.250 | 2.753 | 0.974 | 6.787 | 0.907 |
| 43/37 | 12/12 | 6/12 | 6/12 | 415.000 | 2.105 | 0.880 | 6.787 | 0.922 |
| 44/36 | 12/12 | 6/12 | 6/12 | 0.000 | 1.920 | 0.891 | 6.788 | 0.935 |
| 44/36 ×1.20 | 12/12 | 12/12 | 12/12 | 0.000 | 1.883 | 0.772 | 6.680 | 0.909 |
| 44/36 ×1.40 | 12/12 | 12/12 | 12/12 | 0.000 | 1.851 | 0.687 | 6.606 | 0.885 |

Task includes all existing motion and gripper checks. Drive
checks wrist clipping, electrical envelope for requested and
applied effort at both load splits, and available travel where
modeled. Clip is the worst single-axis total above its joint
limit. The last four columns give worst requested shaft torque,
simultaneous voltage fraction, hand slip and active RMS ratio.
One can fail the drive check while completing a motion. Torque
beyond the modeled clip is requested by the loop. The motor
does not deliver that effort.

## Retain pressure, change timing

![Upper and lower hand yaw by gear ratio and timing](figures/turnload.svg)

With the replacement losses, pitch needs as much as 5.647 N m.
The added pitch reduction clears the pitch clip. At stock yaw,
the lower hand reaches its limit on each vacuum turn. The
higher reduction avoids that failure but worsens upper yaw
voltage on the mop. In the original 44/36 bevel test at
19.05 s the motor needs about 0.891 of the supply. The gate
is 0.79. Pressure reduction alone cannot correct this turn.

| Yaw | Vacuum | Level | Bevel | Mops at 3 mm | Ground failures at 3 mm |
|---|---:|---:|---:|---:|---:|
| Stock | 0/4 | 0/4 | 0/4 | 2/8 | 2 |
| 40/40 | 0/4 | 4/4 | 0/4 | 1/8 | 5 |
| 42/38 | 0/4 | 4/4 | 0/4 | — | — |
| 43/37 | 2/4 | 4/4 | 0/4 | — | — |
| 44/36 | 4/4 | 2/4 | 0/4 | 0/8 | 6 |

All mop starts in the first three outcome columns retain
the 6 mm return bias. Only the final two columns use the
reduced 3 mm command. Pressure changes were tested only on
the original three alternatives. The added ratios followed
partial results. The subsequent timing tests were chosen
after inspecting all yaw comparisons.

## Selected factor 1.20 · full 36-start check

| Wrist | Task | Drive | Both | Clip ms | Motor N m | Voltage | Slip mm | Active duty |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Stick M | 4/4 | 4/4 | 4/4 | 0.000 | 1.883 | 0.678 | 2.849 | 0.909 |
| Stick E | 4/4 | 2/4 | 2/4 | 5.750 | 1.959 | 0.703 | 2.863 | 0.915 |
| Stick A | 4/4 | 2/4 | 2/4 | 5.250 | 1.963 | 0.703 | 2.920 | 0.913 |
| Level M | 4/4 | 4/4 | 4/4 | 0.000 | 1.658 | 0.699 | 6.664 | 0.563 |
| Level E | 4/4 | 4/4 | 4/4 | 0.000 | 1.681 | 0.707 | 6.541 | 0.571 |
| Level A | 4/4 | 4/4 | 4/4 | 0.000 | 1.674 | 0.708 | 6.626 | 0.571 |
| Bevel M | 4/4 | 4/4 | 4/4 | 0.000 | 1.606 | 0.772 | 6.680 | 0.555 |
| Bevel E | 4/4 | 4/4 | 4/4 | 0.000 | 1.624 | 0.787 | 6.774 | 0.554 |
| Bevel A | 4/4 | 4/4 | 4/4 | 0.000 | 1.623 | 0.788 | 7.337 | 0.554 |

M is the known-state reference. E adds sensed execution.
A uses the simulated observation path. Every trial uses the
same provisional plant. Nominal vacuum time grows by 2.68 s
and mop time by 3.35 s. The unchanged approach and return
can still fail. These timings exclude any retries.

Overall 32/36 cleared all checks. Minimum remaining
shaft angle 0.191 rad on motion and
0.185 rad on command. Peak shaft RMS
0.524 N m. Minimum tipping margin 57.520 mm.
Minimum floor contact 0.993, peak return error
4.440 mm, peak contact loss 0.000 ms.
Interventions 0, retries 0.

* wristother-0000-f1fb6fc8 · Stick E · wrist_clamp
* wristother-0001-4cc1312d · Stick A · wrist_clamp
* wristother-0004-5c47c17c · Stick E · wrist_clamp
* wristother-0005-6b129309 · Stick A · wrist_clamp

## Longer stroke on the same sensed starts

| Wrist | Task | Drive | Both | Clip ms | Motor N m | Voltage | Slip mm | Active duty |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Stick M | 4/4 | 4/4 | 4/4 | 0.000 | 1.851 | 0.661 | 3.110 | 0.885 |
| Stick E | 4/4 | 4/4 | 4/4 | 0.000 | 1.930 | 0.687 | 3.125 | 0.889 |
| Stick A | 4/4 | 4/4 | 4/4 | 0.000 | 1.926 | 0.686 | 3.176 | 0.888 |
| Level M | 4/4 | 4/4 | 4/4 | 0.000 | 1.642 | 0.687 | 6.583 | 0.548 |
| Level E | 4/4 | 4/4 | 4/4 | 0.000 | 1.664 | 0.709 | 6.466 | 0.551 |
| Level A | 4/4 | 4/4 | 4/4 | 0.000 | 1.660 | 0.711 | 6.550 | 0.552 |
| Bevel M | 4/4 | 4/4 | 4/4 | 0.000 | 1.589 | 0.687 | 6.606 | 0.554 |
| Bevel E | 4/4 | 4/4 | 4/4 | 0.000 | 1.604 | 0.731 | 6.693 | 0.554 |
| Bevel A | 4/4 | 4/4 | 4/4 | 0.000 | 1.605 | 0.737 | 7.275 | 0.553 |

The lower yaw clip appeared only after adding the control
and observation errors to the 1.20 stroke, on M1 vacuums.
The subsequent 1.40 repeats are a follow-up on these starts.
The vacuum stroke now lasts 18.76 s and the mop 23.45 s.
Compare the worst request with the actual joint bound.
The duration columns count integration solves above the clip.

| Start | Limit N m | 1.20 N m | 1.20 ms | 1.40 N m | 1.40 ms |
|---|---:|---:|---:|---:|---:|
| 28 E | 3.5572 | 3.5819 | 5.00 | 3.5326 | 0.00 |
| 30 E | 3.5572 | 3.5920 | 5.75 | 3.5379 | 0.00 |
| 32 A | 3.5572 | 3.5965 | 5.25 | 3.5314 | 0.00 |
| 34 A | 3.5572 | 3.5980 | 4.50 | 3.5300 | 0.00 |

At 1.40, 36/36 met every gate. The worst requested motor
needed 1.930 N m. The worst voltage fraction was 0.737.
Minimum shaft angle room was 0.191 rad in motion and
0.185 rad on command. Peak active duty ratio 0.889.
Interventions 0, retries 0.

The original response assumes a continuous internal drive.
Next constrain actual voltage with sampled position and speed,
quantize shaft readings and compare clocks. Fit, paired-motor
share, backlash, thermal rejection, current and arm clearances
remain open. No purchase or hardware qualification follows.

[All 216 motions](plant.csv) include both yaw axes at the
simultaneous voltage peaks, reference and measured margins,
trigger and parking data, and all 36 prior controls. Rebuild
with `python -m scripts.plant_report`.

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [wristlimit](configs/wristlimit.json) | [1](runs/wristlimit.0000.jsonl) | 24 | 0 | 0 | 0 |
| [wristbevel](configs/wristbevel.json) | [1](runs/wristbevel.0000.jsonl) | 12 | 0 | 0 | 0 |
| [wristmass](configs/wristmass.json) | [1](runs/wristmass.0000.jsonl) | 24 | 0 | 0 | 0 |
| [wristgear](configs/wristgear.json) | [1](runs/wristgear.0000.jsonl) · [2](runs/wristgear.0001.jsonl) | 60 | 13 | 0 | 10 |
| [wristmid](configs/wristmid.json) | [1](runs/wristmid.0000.jsonl) | 24 | 10 | 0 | 0 |
| [wristtime](configs/wristtime.json) | [1](runs/wristtime.0000.jsonl) | 24 | 24 | 0 | 0 |
| [wristother](configs/wristother.json) | [1](runs/wristother.0000.jsonl) | 24 | 20 | 0 | 0 |
| [wristslow](configs/wristslow.json) | [1](runs/wristslow.0000.jsonl) | 24 | 24 | 0 | 18 |
