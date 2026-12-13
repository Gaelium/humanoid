# F39r–s · light grip and dry friction

![Two implementations of static friction](figures/pinport.svg)

## What failed on the stop

At 1.07 N, a dry force supported by a slide at rest can
use much of the intended pinch. The original reduced jaw
misses the 20% mean force band on 40/40 light requests
on both CPU and GPU. This includes all eight ideal drives.
Native MuJoCo clears all 40. Keep both slide assumptions
for cloth contact. A fit to one solver cannot determine
physical breakaway or creep.

121/162 joint decisions pass on each device. Sixteen of
the forty light misses also exceed the allowed difference
between solvers. The remaining miss is the original native
high-load case [413](pinbench.md) at 48 kHz. The native mean
is 34.8003 N against the 34.65 N upper limit.
The reduced result is 34.5325 N. At 8 kHz these means
are 34.4208 and 34.5130 N. This remains a failure
even where the reduced drive passes. Neither solver trips
the 36 N peak spring or contact gate or the 2.65 mm limit.

From native to CPU Warp, peak trajectory error is 0.1031 mm.
First and last touch differ by up to 0.125 and 7.375 ms.
146/162 cases reproduce earlier native assets, motion,
loads and transmission errors exactly. The other sixteen
are the matched pin extremes in slot B at 8 kHz, which
were absent from that comparison. All 162 paired native
checks agree across device jobs. Passive transmission
and Warp peak checks both clear 0.00001 N.

## Separate the two sources of friction

For slot A use identical pulses and stops on 80 paired
settings (five transmissions × two motors × two clocks ×
four forces). The first row reuses the CPU controls. Repeat
16 of them with new observers. Every original metric and
event matches. The other 240 runs change only the selected
friction equation. The controller reads no contact forces.
All error columns use maximum absolute difference from
native. Position is the worst discrepancy at any step.

| Coordinate with finite impedance | Pass /80 | Mean force error (N) | First touch (ms) | Last touch (ms) | Position (mm) |
|---|---:|---:|---:|---:|---:|
| Neither | 60 | 0.331585 | 0.125000 | 3.625000 | 0.023110 |
| Slide | 80 | 0.068358 | 0.125000 | 0.375000 | 0.008194 |
| Rotor | 60 | 0.316805 | 0.083333 | 3.625000 | 0.023038 |
| Both | 80 | 0.014551 | 0.125000 | 0.250000 | 0.008262 |

The original slot A reduced forces range from 0.7019 to
0.8162 N at the 1.07 N request. The original slide rule
can cancel velocity in one step subject to the dry limit.
The alternate slide relaxes velocity with finite impedance.
On this symmetric three-coordinate test the signed
prediction is −0.9 (F + m b v), clipped to the configured
limit, with smooth generalized force F including damping,
inertia m and b equal to 2 divided by 0.95 times the
reciprocal time constant (20 ms slides, 2 ms rotor).
Across 17,113,600 steps on 256 stops the largest error over
all three coordinates is 161.870 nN equivalent per jaw.
This check is specific to the diagonal free-axis model.
A wrist, asymmetric contact or closed chain requires another check.

## Where the light load goes

CPU case 33, center pins, M1, 8 kHz, 100 µm slide scale.
Signed forces in N on one slide over the last 200 ms before
opening. Positive means opening. Sum is mean inertial force.
Display precision hides some nonzero motion. The fixed fraction
counts exact zero velocity at integration samples.

| Law | Pin | Stop | Dry | Damping | Sum | Fixed (%) |
|---|---:|---:|---:|---:|---:|---:|
| Native | -1.004134 | +1.004141 | -0.000006 | -0.000001 | -0.000000 | 0.00 |
| Hard | -1.023920 | +0.749735 | +0.274185 | -0.000000 | +0.000000 | 100.00 |
| Slide | -1.004786 | +1.004786 | +0.000000 | +0.000000 | -0.000000 | 0.00 |
| Rotor | -1.022290 | +0.748804 | +0.273486 | -0.000000 | +0.000000 | 100.00 |
| Both | -1.003126 | +1.003134 | -0.000006 | -0.000001 | -0.000000 | 0.00 |

Both read only count 30 while the hard slide carries
0.2742 N in friction. Rotor changes alone leave this shortfall.
Measure the unloaded slide force during a slow reversal, then
hold a known small force and record displacement and stop force
through opening. A single final encoder reading cannot separate
these cases. Keep the two slide laws for [the 64 mm hand](../design/gripper.md).

## A serial recurrence on two devices

No outcome changes on transfer. Across all 162 pairs the
largest absolute changes between rounded records are 0.000001 N
in mean force, 0.000000 N in peak spring force, 0.000000 ms
in final touch and 0.000000 mm in maximum position error.
The native simulation is timed separately. Aggregate rates
divide all steps by total measured time for each implementation.

| Host for the paired job | Native (steps/s) | Warp (steps/s) | Warp elapsed (s) | CUDA events (s) |
|---|---:|---:|---:|---:|
| CPU | 22,223 | 9,673,069 | 1.117 | — |
| GPU | 20,902 | 219,475 | 49.245 | 49.235 |

One thread advances each entire trace. Keep these scalar
audits on CPU. Parallel cloth workloads have different
scaling. Native includes model and observer work. Warp uses
a prepared state and excludes compilation and host readback.
None of the rates measures physical robot control latency.

[Paired devices](pinport.csv) · [Friction interventions](dryaxis.csv) ·
[Protocol](../paper/experiments.md). Run `python -m scripts.port_report`.

## Device measurements

162 CUDA trials on NVIDIA GeForce RTX 4070 Laptop GPU, each with device-resident
states, nonzero compute-process allocation and CUDA event timing.
Across 722 readings the device averaged 79.5% utilization.
Maxima were 100%, 58 °C, 24.4 W and 160 MiB for the process.
The whole device used up to 801 MiB. Host worker peak was
500.3 MiB. The driver reported
119 software and 0 hardware thermal samples.
Recorded guard waits totaled 0.0 s.
Process and board peaks are sampled. Utilization includes other clients.
Timing excludes setup and includes synchronization and pacing.
CPU evaluations ran concurrently on this laptop. Rates are
indicative of this workload. [Environment and limits](../accelerated/README.md).

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [pincpu](configs/pincpu.json) | [1](runs/pincpu.0000.jsonl) · [2](runs/pincpu.0001.jsonl) | 162 | 121 | 0 | 0 |
| [pincuda](configs/pincuda.json) | [1](runs/pincuda.0000.jsonl) · [2](runs/pincuda.0001.jsonl) | 162 | 121 | 0 | 0 |
| [dryaxis](configs/dryaxis.json) | [1](runs/dryaxis.0000.jsonl) · [2](runs/dryaxis.0001.jsonl) · [3](runs/dryaxis.0002.jsonl) | 256 | 232 | 0 | 0 |
