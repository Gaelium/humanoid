# Reconstructing the baseline

Read 2026-12-12. Cui, Yuan, Zheng & Hao, [AhaRobot](https://aha-robot.github.io/),
[paper](https://aha-robot.github.io/static/videos/AhaRobot__IROS_2025_20250301_.pdf),
especially Fig. 1, Tables II–V and §§III–VII. The comparison is with an
engineering reconstruction, never a claim about performance of their machine
on our chores.

| Published | Interpretation for comparison |
|---|---|
| 51 kg, 550 × 500 × 1550 mm, 500 mm swept radius | Include rear mass and triangular contact polygon. Removing the computer changes ballast. |
| Two front powered wheels, rear caster, aluminum structure | Differential drive, wheel Hall counts 64/rev. Track width and tire friction need assumptions. |
| 1250 mm Z range, belt slides with low reference switch, horizontal SCARA-like arms, 750 mm XY, 120 mm jaw | Separate Z from planar reach. Do not extend 750 mm and add a free hand length. |
| STS3215 pairs with counter torque, 4096 counts/rev, dithering, 66 Hz loop | Backlash and stiction reduced in their single-joint plots. Residuals, loaded droop, heat and stopping distance remain unknown. |
| 1.5 kg arm payload, maximum motor torque 35 kgf cm (3.43 N m) | No continuous torque curve or reach/duty guarantee. Subtract preload and account for transmission efficiency in design estimates. |
| E-stop, three cameras, heavy and no collision sensing reported | Add contact sensing and independent stops to candidate cost. Test packet loss, impacts and runaway separately. |

The site prices 26 servos and three servo boards, while the paper describes
five ESP32s across subsystems. A published parts subtotal is not a US delivered
BOM. The battery description mixes 24 V, 20 Ah and 294 Wh. Size from a
verified pack instead. Their plate-to-rack teleoperation trial in Table V
and handle tracker test in Table III do not quantify loaded robot endpoint
repeatability, wet transfer or an autonomous dishwasher cycle.

## Provisional model inputs

Split horizontal reach into 315 + 315 + 120 mm (including wrist to grasp),
shoulders 360 mm apart, drive axis 160 mm forward, caster 210 mm aft, track
430 mm. Assume two independently commandable lifts and wrist yaw, pitch,
roll. Model residual deadband and stiction as estimates even with their
compensation. Use multiple stiffness, duty, grip and tire assumptions. Replace
these dimensions with checked drawings or measurements when available.
