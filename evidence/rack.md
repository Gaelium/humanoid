# Timing changes both pickup and carry

These are **model diagnostics**. The assumed drive inertia was much
too small to reproduce the [pendulum tests](pendulum.md). The
hand's modeled low inertia and back-EMF compensation can conceal
problems with continued grip and impact. Keep all numerical failures
and censored transfers.

![Integration and motor clock effects](figures/rack.svg)

## F30d · geometric follow-up

The original force source moves too quickly. Use its two stepped
pads to locate collisions only. The 10 mm lip passed 58/60 simulated
attempts. Unloads 34 and 35 touched the plate with the guide behind
the palm. The 14 mm lip passed 60/60 on the same inputs. The
[full-width face](package.md) also cleared 60/60.

## F32b · free motion

The split command applies damping separately at each linked
slider. A common tendon puts the damping on their mean. Each
group includes three integration rates.

| Drive | Request N | Pass | Peak mm/s | Steady min–max mm/s | Worst steady error mm/s |
|---|---:|---:|---:|---:|---:|
| pair | 1.07 | 3/3 | 36.896 | 36.896–36.896 | 0.0000 |
| pair | 12 | 3/3 | 36.896 | 36.896–36.896 | 0.0000 |
| pair | 36 | 3/3 | 36.896 | 36.896–36.896 | 0.0000 |
| tendon | 1.07 | 3/3 | 36.932 | 36.896–36.896 | 0.0000 |
| tendon | 12 | 3/3 | 39.541 | 36.896–36.896 | 0.0000 |
| tendon | 36 | 1/3 | 46.418 | 36.896–36.896 | 0.0000 |

## F32b–c · change only time at rest

With voltage limits only 2/10 completed on the old schedule.
Adding 0.65 s at each opening and at each non-probe closure
gave 5/10. Use the five corrected planner runs in place of
jawtime 3–7. Those five inputs did not propagate the requested
timing to the active kitchen reference. Their attempt rows
remain marked in the CSV and in the original counts.

| Route | Seed | Mode | Original clock | Extra dwell | Corrected source |
|---|---:|---|---|---|---|
| Stick | 31000 | M | switch_margin | switch_margin | jawtime-0000-a6a17e13 |
| Mop level | 20000 | M | pass | pass | jawtime-0001-80f2e128 |
| Mop bevel | 21000 | M | acquire | pass | jawtime-0002-f72d9240 |
| Scrub | 29000 | M | pass | pass | jawplan-0000-d60afd48 |
| Load | 23000 | M | transfer_grip | slip | jawplan-0001-f2419754 |
| Unload | 24000 | M | transfer_grip | pass | jawplan-0002-e2576656 |
| Wash | 42000 | M | grip | pass | jawplan-0003-9b31a83d |
| Load | 23001 | E | grip_abort | grip_abort | jawplan-0004-544f460b |
| Stick | 41066 | A | switch_margin | switch_margin | jawtime-0008-d71906a1 |
| Stick | 41095 | A | switch_margin | switch_margin | jawtime-0009-13624117 |

The table shows the first recorded flag. See the CSV for all
flags including those prior to a tactile stop. On E 23001,
jawplan 4, held slip and grip loss preceded a safe abort.

## F32c–g · avoid a premature press

The first comparison changes the upper voltage limit only,
at a 1 ms step. Early travel must stay below 1.8 mm.

| Approach ceiling | Passed | Max early mm | Max onset speed mm/s | Min compression mm |
|---:|---:|---:|---:|---:|
| 79% | 0/6 | 2.240 | 36.82 | 2.00 |
| 55% | 4/6 | 1.968 | 25.60 | 2.24 |
| 35% | 6/6 | 1.777 | 16.24 | 1.99 |
| 22% | 6/6 | 1.652 | 10.16 | 2.00 |

With the chosen 22% limit and longer release the three full stick
commands completed. Compare 1, 0.50 and 0.25 ms integration below.
For the first two rows the feedback clock follows the integrator.
Others hold the motor clock fixed. Test all three steps for each
start. Require the same flags, ranges ≤0.1 mm early travel,
≤0.25 mm aperture change and ≤2 mm/s onset velocity. Report
maxima of ranges on complete triplets only. Missing values block
agreement. Agreement alone can include repeated failures.

| Ceiling | Period ms | Feedback | Passes | Within tolerance | Δ early mm | Δ compression mm | Δ onset mm/s |
|---:|---:|---|---:|---:|---:|---:|---:|
| 79% | step | exact | 11/18 | 0/6 | 0.801 | 0.400 | 0.081 |
| 22% | step | exact | 18/18 | 0/6 | 0.276 | 0.450 | 0.004 |
| 22% | 1 | exact | 9/9 | 1/3 | 0.170 | 0.450 | 0.001 |
| 22% | 5 | exact | 0/9 | 0/3 | 0.110 | 0.317 | 0.008 |
| 22% | 5 | fine | 0/9 | 1/3 | 0.121 | 0.157 | 0.003 |
| 22% | 5 | coarse | 0/9 | 0/3 | 0.023 | — | — |
| 22% | 5 | difference | 0/9 | 0/3 | 0.149 | 0.200 | 0.772 |
| 15% | 5 | fine | 6/9 | 0/3 | 0.128 | 0.247 | 0.006 |
| 15% | 5 | difference | 8/9 | 1/3 | 0.171 | 0.400 | 0.521 |
| 11% | 5 | fine | 9/9 | 0/3 | 0.141 | 0.132 | 0.003 |
| 11% | 5 | difference | 6/9 | 1/3 | 0.473 | 0.056 | 0.043 |
| 8% | 5 | fine | 9/9 | 0/3 | 0.139 | 0.247 | 0.002 |
| 8% | 5 | difference | 9/9 | 2/3 | 0.233 | 0.134 | 0.216 |

At 22% and a fixed 5 ms period no attempt passed. With more
time and less voltage, 47/54 passed but repeatability across
integration rates remained unresolved. The coarse register can
leave the output below a velocity count and stall pickup.
The current sensing, speed register and control bandwidth of
a real motor remain to be measured.

## F32f–i · keep the plate in view

The 1 ms motor period stays fixed as integration steps change.
The heavy 23001 M transfer on the full face lost the plate at
1 ms. Its displacement decreased from 13.09 mm at 0.50 ms
to 0.66 mm at 0.25 ms. E stopped early at 1 ms. Its
incomplete transfer has no final slip score.

| Run | Seed | Mode | Lip mm | Step ms | First flag | Drift mm | Guide mm | Backing N s | Strip N s | Nose N s |
|---|---:|---|---:|---:|---|---:|---:|---:|---:|---:|
| rimlight 0 | 23000 | M | 0 | 1 | slip | 20.152 | 5.992 | 710.518 | 0.000 | 503.758 |
| rimlight 1 | 23000 | E | 0 | 1 | slip | 11.343 | 5.733 | 572.608 | 0.000 | 651.633 |
| rimlight 2 | 23000 | M | 10 | 1 | pass | 7.814 | 6.418 | 1253.708 | 0.000 | 0.000 |
| rimlight 3 | 23000 | E | 10 | 1 | pass | 7.520 | 6.700 | 1254.865 | 0.000 | 0.000 |
| rimlight 4 | 23000 | M | 14 | 1 | pass | 8.049 | 5.923 | 1254.691 | 0.000 | 0.000 |
| rimlight 5 | 23000 | E | 14 | 1 | pass | 7.879 | 5.085 | 1255.486 | 0.000 | 0.000 |
| rimrate 0 | 23001 | M | 0 | 1 | slip | 965.123 | 6.453 | 337.839 | 0.000 | 242.166 |
| rimrate 1 | 23001 | E | 0 | 1 | grip_abort | — | 6.784 | 310.877 | 0.000 | 225.787 |
| rimrate 2 | 24000 | M | 0 | 1 | pass | 4.633 | 7.214 | 596.592 | 0.000 | 487.068 |
| rimrate 3 | 24000 | E | 0 | 1 | pass | 2.929 | 6.454 | 598.609 | 0.000 | 486.608 |
| rimrate 4 | 23001 | M | 10 | 1 | slip | 1078.196 | 6.451 | 472.543 | 0.000 | 0.000 |
| rimrate 5 | 23001 | E | 10 | 1 | grip_abort | — | 6.786 | 470.247 | 0.000 | 0.000 |
| rimrate 6 | 24000 | M | 10 | 1 | pass | 8.791 | 4.474 | 1089.008 | 0.000 | 0.000 |
| rimrate 7 | 24000 | E | 10 | 1 | pass | 8.192 | 7.256 | 1088.530 | 0.000 | 0.000 |
| rimrate 8 | 23001 | M | 14 | 1 | slip | 933.315 | 6.451 | 472.071 | 0.000 | 0.000 |
| rimrate 9 | 23001 | E | 14 | 1 | grip_abort | — | 6.770 | 458.240 | 0.000 | 0.000 |
| rimrate 10 | 24000 | M | 14 | 1 | pass | 8.794 | 7.325 | 1088.814 | 0.000 | 0.000 |
| rimrate 11 | 24000 | E | 14 | 1 | pass | 9.835 | 4.138 | 1088.572 | 0.000 | 0.000 |
| rimrate 12 | 23001 | M | 0 | 0.5 | slip | 13.092 | 4.818 | 666.662 | 0.000 | 546.830 |
| rimrate 13 | 23001 | E | 0 | 0.5 | pass | 8.726 | 5.237 | 661.659 | 0.000 | 558.591 |
| rimrate 14 | 23001 | M | 0 | 0.25 | pass | 0.661 | 6.001 | 651.890 | 0.000 | 571.963 |
| rimrate 15 | 23001 | E | 0 | 0.25 | pass | 0.649 | 5.997 | 641.600 | 0.000 | 582.086 |
| rimstep 0 | 23001 | M | 0 | 0.125 | pass | 0.662 | 6.013 | 651.909 | 0.000 | 571.931 |
| rimstep 1 | 23001 | E | 0 | 0.125 | pass | 0.655 | 6.349 | 641.180 | 0.000 | 582.425 |
| rimstep 2 | 23001 | M | 10 | 0.125 | pass | 1.275 | 5.094 | 1223.829 | 0.000 | 0.000 |
| rimstep 3 | 23001 | E | 10 | 0.125 | pass | 1.305 | 5.110 | 1223.608 | 0.000 | 0.000 |
| rimstep 4 | 23000 | M | 0 | 0.125 | pass | 2.269 | 5.382 | 706.135 | 0.000 | 548.514 |
| rimstep 5 | 24000 | E | 0 | 0.125 | pass | 2.332 | 7.383 | 604.761 | 0.000 | 483.107 |
| rimstep 6 | 23001 | M | 10 | 0.25 | pass | 1.250 | 5.126 | 1223.818 | 0.000 | 0.000 |
| rimstep 7 | 23001 | E | 10 | 0.25 | pass | 1.285 | 5.126 | 1223.692 | 0.000 | 0.000 |
| rimstep 8 | 23000 | M | 0 | 0.25 | pass | 0.541 | 6.193 | 688.506 | 0.000 | 566.185 |
| rimstep 9 | 24000 | E | 0 | 0.25 | pass | 1.537 | 5.259 | 591.388 | 0.000 | 496.771 |

Zero lip denotes a full-width face. The impulses sum both jaws
over the sampled carry. During a loss, a large displacement
measures separation after release as well as initial slip.

### Compare 0.25 ms against 0.125 ms

Apply 1 mm to drift and guide gap, 2 mm/s to speed. For force
use the larger of 1 N and 20% of each fine value. Compare
per-side RMS on the saved 10 Hz hold samples and per-side,
per-surface peaks from the 200 Hz sampler. Report the largest
absolute change in each family. None of these summaries
bounds a faster impulse between samples.

| Coarser run | Finer rimstep | Drift mm | Gap mm | RMS N | Peak N | Speed mm/s | Disagreement |
|---|---:|---:|---:|---:|---:|---:|---|
| rimrate 14 | 0 | 0.001 | 0.013 | 0.002 | 2.993 | 0.059 | none |
| rimrate 15 | 1 | 0.006 | 0.352 | 0.003 | 0.072 | 0.027 | none |
| rimstep 6 | 2 | 0.025 | 0.032 | 0.005 | 0.059 | 0.043 | none |
| rimstep 7 | 3 | 0.020 | 0.016 | 0.001 | 0.070 | 0.040 | none |
| rimstep 8 | 4 | 1.728 | 0.811 | 0.007 | 3.725 | 0.105 | slip |
| rimstep 9 | 5 | 0.795 | 2.124 | 0.042 | 1.614 | 0.009 | gap |

### Contact versus unreliable penetration depth

Case rimrate-0016-ad4e8c75 uses the unbounded velocity law
for diagnosis. rimbound-0000-378ec012 logged the same
8.470 mm drift, identical MJCF digest and flags.
The geometry query reported -79.97 mm once at
59.325 s. Analytic projections instead reached
-0.0400 mm at 59.245 s. The deepest solver
contact was -0.0399 mm at 59.244 s,
with 354 ms accumulated loaded contact and
18.48 N peak. Reject the depth estimate and retain
the collision. Check every step for loaded contact and require
positive support clearance at 200 Hz on the new transmission.

[CSV and run IDs](rack.csv) · [Protocol](../paper/experiments.md).
Run `python -m scripts.rack_report`. Timings and censored
histories are stored in the individual JSON lines.

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [packten](configs/packten.json) | [1](runs/packten.0000.jsonl) | 60 | 58 | 0 | 0 |
| [packfourteen](configs/packfourteen.json) | [1](runs/packfourteen.0000.jsonl) | 60 | 60 | 0 | 0 |
| [jawfree](configs/jawfree.json) | [1](runs/jawfree.0000.jsonl) | 18 | 16 | 0 | 0 |
| [jawcurrent](configs/jawcurrent.json) | [1](runs/jawcurrent.0000.jsonl) | 10 | 2 | 0 | 0 |
| [jawtime](configs/jawtime.json) | [1](runs/jawtime.0000.jsonl) | 10 | 3 | 0 | 0 |
| [jawplan](configs/jawplan.json) | [1](runs/jawplan.0000.jsonl) | 5 | 3 | 0 | 0 |
| [jawtouch](configs/jawtouch.json) | [1](runs/jawtouch.0000.jsonl) | 24 | 16 | 0 | 0 |
| [jawrefine](configs/jawrefine.json) | [1](runs/jawrefine.0000.jsonl) | 24 | 23 | 0 | 0 |
| [jawclock](configs/jawclock.json) | [1](runs/jawclock.0000.jsonl) | 45 | 9 | 0 | 0 |
| [jawslow](configs/jawslow.json) | [1](runs/jawslow.0000.jsonl) | 54 | 47 | 0 | 0 |
| [jawwork](configs/jawwork.json) | [1](runs/jawwork.0000.jsonl) | 3 | 3 | 0 | 0 |
| [rimrate](configs/rimrate.json) | [1](runs/rimrate.0000.jsonl) | 17 | 9 | 0 | 0 |
| [rimlight](configs/rimlight.json) | [1](runs/rimlight.0000.jsonl) | 6 | 4 | 0 | 0 |
| [rimstep](configs/rimstep.json) | [1](runs/rimstep.0000.jsonl) | 10 | 10 | 0 | 0 |
| [rimbound](configs/rimbound.json) | [1](runs/rimbound.0000.jsonl) | 1 | 0 | 0 | 0 |
