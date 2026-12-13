# How much can the end move after the rack stops?

F40l–m · No fabric, plate, arm, motor or gravity in this isolated test.
Lengths use the linear projection of the rigid shoe. Free motion uses
MuJoCo with the full shoe mass and inertia, two hinges and a slide.

The central 36 N load predicts 0.244 mm with a fixed land and
0.810 mm with the screw masks. Each number applies to one jaw.
A drive-only measurement can miss a larger, offset-dependent change
at the contact. Include this in an arm comparison before freezing
the design. Do not count the simulated decay as measured damping.

![Compliance, transient and decay](figures/decay.svg)

## Directional compliance

A positive Y force on one face gives the conjugate load vector
`[1, (X−130)/25, Z/25]` times force, in local millimeter coordinates.
The directional projection is the quadratic form on the symmetric
3 × 3 matrix. Opposed shoes rotate 180° about their X axis. Both
matrices are positive definite. The largest entry change is
6.63% and the largest relative Frobenius change
is 0.83%. All three independent fields reproduce the
specified resultants. The reconstructed original fields agree
within 0.000001 mm. The nominal screening cases follow.

| Support | Location | 36 N directions | Above 1 mm | Max travel mm | Max Δ mm | Max Δ relative |
|---|---|---:|---:|---:|---:|---:|
| land | On span | 18 | 1 | 1.0951 | 0.00627 | 0.99% |
| land | Beyond nose | 2 | 1 | 1.2509 | 0.00698 | 0.87% |
| holes | On span | 18 | 11 | 2.5394 | 0.01723 | 0.94% |
| holes | Beyond nose | 2 | 2 | 3.0142 | 0.02032 | 0.95% |

Only X = 176 mm and |Z| = 52 mm lie beyond the projecting nose.
The heel check uses X = 169 mm. The 1 mm flag is a sensitivity
warning. None of these measurements is a plate clearance.

Scale the fitted 2 GPa matrix uniformly using two [printed PETG coupon
means](https://wiki.polymaker.com/polymaker-products/more-about-our-products/documents/technical-data-sheets/petg-pet/polylite-tm-petg).
This ignores anisotropy. The printed bracket has no calibrated properties.

| Assumed MPa | Peak over on-span 36 N checks, mm | Both mesh gates at 10 and 36 N |
|---:|---:|---:|
| 2000.0 | 2.5394 | 80 / 80 |
| 2116.8 | 2.3993 | 80 / 80 |
| 1898.7 | 2.6749 | 80 / 80 |

## Release after a 20 ms rise and a 20 ms hold

Fixed tendons implement independent modes using a work-preserving
coordinate transform. Damping is an assumed fraction of critical.
Worst compiled mass, stiffness or damping error 0.000000 ppm
at log precision. 48/48 mirrored traces match at recorded precision.
Worst final hold error 0.003323 mm. Largest angular excursion
1.208°. All 96 longer runs reproduce their complete short
sampled histories, peaks, matrix checks and original short decisions.

Count a short miss if any sample in the last 5 ms exceeds 0.01 mm.
Only the generalized length test was scored in the original runs.
The shoe includes eight corners of the projected support. Settling
is the first tick after the last violation with at least 5 ms to
observe. These times exclude that observation delay.

| Support | Damping | Slow Hz | Short misses, lengths / point / shoe per 24 | Last settling ms, same order |
|---|---:|---:|---|---|
| land | 5% | 228.42 | 0 / 0 / 8 | 37.75 / 44.25 / 55.25 |
| land | 20% | 228.42 | 0 / 0 / 0 | 9.75 / 11.75 / 14.25 |
| holes | 5% | 128.72 | 24 / 24 / 24 | 98.00 / 109.50 / 125.25 |
| holes | 20% | 128.72 | 0 / 0 / 0 | 25.00 / 25.50 / 32.50 |

At 200 ms the largest residual over any shoe is 0.000623 mm.
No extra dwell was added to any task controller. Check the difference
between exact linear motion at 128 kHz and the recorded motion
at 4 kHz across the 39–46 ms interval. Panels B and C show one
36 N local-restraint release with 5% damping. Timing scores use
every integration tick. Panel C is sampled and can omit peaks.

| Integrator kHz | Worst point error mm | Worst component mm | Worst shoe time error ms | Within a slow period |
|---:|---:|---:|---:|---:|
| 4 | 0.071188 | 0.051812 | 4.0078 | 24 / 24 |
| 8 | 0.035640 | 0.023985 | 3.6328 | 24 / 24 |
| 16 | 0.017968 | 0.011833 | 3.5078 | 24 / 24 |
| 32 | 0.009172 | 0.005955 | 3.3516 | 24 / 24 |

72/72 adjacent clock pairs meet 5% and 0.025 mm for peak
point and generalized motion. 24/24 final pairs meet the slow-period
settling comparison. The largest difference is 0.1562 ms.
The result does not establish a suitable contact integration step.
The patch assumes tension transfer. Backlash and flex of the skin,
rail, bearing or mount are outside this isolated test.

[Static grid](seat_static.csv) · [Release histories and errors](seat_release.csv) ·
[Clock comparison](seat_rate.csv) · [Bracket](elastic.md) · [Methods](../hardware/fea/README.md)

```bash
python -m robot.run replay seatload-0031-695b7779
python -m robot.run replay seatdecay-0031-5383e8f8
python -m scripts.decay_report
```

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [seatload](configs/seatload.json) | [1](runs/seatload.0000.jsonl) | 96 | 72 | 0 | 0 |
| [seatdecay](configs/seatdecay.json) | [1](runs/seatdecay.0000.jsonl) · [2](runs/seatdecay.0001.jsonl) | 96 | 96 | 0 | 0 |
