# A support pulse can disappear at the monitor clock

The [registered test](step_protocol.md) reproduced the earlier
plate grip. At 15 mm/s all solver grids saw support load more than
10 N above article weight. At 9 mm/s none did. **Neither rate met
the numerical stability criteria.** The 200 Hz check missed all
crossings on both finer closed-loop grids. Retain this observation
as a numerical warning and preserve the earlier task scores.

## Closed-loop grip from 13.50 s up to 15.20 s

These are solver-step samples of positive support load above
weight. The monitor column samples the inherited phase only.
The integral includes all positive excess, in mN·s. The final
column counts monitor offsets that would see a value above 10 N.

| Rate mm/s | Step µs | Peak N | Monitor N | Above 10 N ms | Largest 1 ms mean N | Integral | Offsets |
|---|---:|---:|---:|---:|---:|---:|---:|
| 15 | 250 | 10.684 | 10.684 | 0.750 | 2.671 | 19.587 | 3/20 |
| 15 | 125 | 10.442 | 0.005 | 0.250 | 7.249 | 17.639 | 2/40 |
| 15 | 62.5 | 10.124 | 0.005 | 0.125 | 5.261 | 10.096 | 2/80 |
| 9 | 250 | 6.019 | 0.005 | 0 | 1.505 | 5.866 | 0/20 |
| 9 | 125 | 6.803 | 6.553 | 0 | 6.379 | 47.110 | 0/40 |
| 9 | 62.5 | 5.603 | 0.005 | 0 | 2.256 | 10.653 | 0/80 |

At 15 mm/s the longest contiguous crossing in each closed-loop
simulation was one timestep wide. On the two fine grids the area
above 10 N fell from 0.058 to 0.012 mN·s. Comparing 125 against
62.5 µs, the 15 mm/s peak differed by 3.14%, within the 5% gate,
but the positive excess integral differed by 74.7%. At 9 mm/s
the differences were 21.4% and 342.2%. The prescribed area limit
was 10%. A lower peak did not imply smaller total impulse.

## Fixed native inputs during grip

| Rate mm/s | Step µs | Peak N | Monitor phase N | Above 10 N ms | Integral mN·s |
|---|---:|---:|---:|---:|---:|
| 15 | 250 | 10.684 | 10.684 | 0.750 | 19.587 |
| 15 | 125 | 10.712 | 8.510 | 0.375 | 21.073 |
| 15 | 62.5 | 10.521 | 8.869 | 0.375 | 25.256 |
| 9 | 250 | 6.019 | 0.005 | 0 | 5.866 |
| 9 | 125 | 6.890 | 4.390 | 0 | 36.793 |
| 9 | 62.5 | 6.692 | 5.414 | 0 | 21.939 |

The exact 250 µs input replays reproduced all five force channels
and each full terminal integration state, including the warm start.
At the two finer steps the corresponding area changes were 16.6%
and 67.7% even with the same recorded inputs and jaw friction.
Changing the plant integration alone can change the result.
The new trajectories under forced inputs represent neither feedback
performance nor a safe actuation strategy. Inspect pad engagement,
contact-switch order and the simulated support compliance before
using any pointwise peak for hardware selection.

## Checks and scope

The same program used the reviewed Fable executor on the public
plate/room request, right image, R estimate, 0.424577 kg article,
30 mm initial aperture and 6 N command per side. Each closed-loop
prefix delivered the full 120 ms acquisition observation against
the 108 ms gate. Simulated four-pad contact preceded lift by at
least 957.75 ms fast and 588.50 ms slow. All six saw the same
80 lost packets in 3,040 command intervals, 20 ms delay, close
onset at 13.52 s and the same bus timing. Both arms kept their
original controller frequencies at every resolution. There were no
numerical warnings or prefix monitor events. No pad touched
during startup. Initial settling peaks of 7.44–7.50 N are retained
separately from the inherited 300 ms exclusion.

Source `407abf0fc3fe34864f8f31c8af1ade8ecb6c9ad3` used native
MuJoCo 3.3.7. [Readback](cxstep01.json) contains solver steps,
phase counts, pad loads and timing, with full local traces and
20 Hz continuous prefix tapes excluded from Git. The experiment
ran 851,200 feedback and 95,200 replay steps in 240.12 s wall,
including 56.90 s of thermal rests, with CPU package peak 88 °C.
Use the [protocol](step_protocol.md) and
`unittest tests.test_cxsense_step_report` under the native guard.
This is one linked deterministic plate grip. No release, carry,
physical fracture or household reliability conclusion follows.
