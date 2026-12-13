# Wrist limits during tool return and steering

![Requested and clipped wrist torque and motor share](figures/wrist.svg)

## F38a · check the counter against the actual model

All 240 [historical motions](wrist_bounds.csv) reported zero sampled
saturation. Their 200 Hz counter compared the magnitudes on both
arms to nominal limits even though each actuator could lose up
to 5% in the manufacturing model. Original scores stay intact.
Future position-loop counters use 99.9% of the installed limit per
axis and count each sample once if any of the twelve drives reaches
that threshold. The audit below uses actual clipping independently.

Rebuilt every MJCF with its original input and checked its
SHA-256 before reading the symmetric actuator limits. The
4.1.0 sink XML was read using the 3.3.7 compiler as well.
This is an inspection of the explicit bounds, with no replay of
contacts across versions. At six decimal places the historical
peak could equal a limit in 24 motions. In
12 the other arm could not have supplied the reported effort.
The other matches need the full-rate arm identification.
A lower sampled peak leaves unobserved intervals.

## Matched replays

All 36 motions reproduced their asset hash, task measurements,
interventions, flags and event times exactly when the observer
was removed and the old count was restored. The observer read
38,923,200 axis samples at 4 kHz. The outer loop ran at 200 Hz.
At each solve the actuator length, speed and control reconstruct
the request. Clipping that value reproduced measured torque
within 1e−8 N m before serialization. The audit counts any
demand above the installed range by more than that tolerance.
It tests feasibility of the command on the assumed drive.
The task gates still check the actual motion with finite effort.

| Motion | Task pass | No clipping | Equal share OK | 60% share OK | All gates | Worst clip ms | Longest ms |
|---|---:|---:|---:|---:|---:|---:|---:|
| Mop 6.57 N | 12/12 | 0/12 | 12/12 | 0/12 | 0/12 | 496.25 | 429.75 |
| Stick 13.45 N | 12/12 | 12/12 | 12/12 | 0/12 | 0/12 | 0.00 | 0.00 |
| Mop 4.58 N with bevel | 12/12 | 0/12 | 12/12 | 0/12 | 0/12 | 339.00 | 264.75 |

The first clip at 34.75500 s in wristlimit-0002-c28a7ead was on
bpitch during park. The highest request relative to its limit
was 5.335 N m against 4.927 N m on
bpitch at 35.05500 s in wristlimit-0010-4c4e9a73.
On the floor routes B holds the upper part of the handle.
The corrected 200 Hz counter reached 1.269% of samples.
The dense observations also resolve the ambiguous bevel peaks.
The selected replays cannot estimate reliability in new homes.

## Can two geared motors supply the demand?

Yaw and roll use direct timing ratios. Pitch uses 5/3.
The model assumes 90% transmission efficiency on all three
axes. One motor supplies 50% or 60% of the effort. Its torque
is the joint torque times its share divided by the reduction
and efficiency, including during braking as an upper estimate.
Signed shaft speed equals joint speed times reduction. The
voltage fraction is the absolute value of the sum of signed
torque over stall and signed speed over free speed. Compare
this proxy with 0.79 and 1. Check a 2 N m pulse allowance,
0.981 N m RMS and 4.72 rad/s separately. An equal-share pass
alone does not establish load sharing. See the
[source assumptions](../design/drives.md).

| Motion | Effort | Share | Peak N m | RMS N m | Speed rad/s | Voltage fraction | Worst excess ms | Beyond 100% ms |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| Mop 6.57 N | Applied | 50% | 1.642 | 0.420 | 1.919 | 0.620 | 0.000 | 0.000 |
| Mop 6.57 N | Applied | 60% | 1.971 | 0.504 | 1.919 | 0.732 | 0.000 | 0.000 |
| Mop 6.57 N | Demand | 50% | 1.778 | 0.422 | 1.919 | 0.656 | 0.000 | 0.000 |
| Mop 6.57 N | Demand | 60% | 2.134 | 0.507 | 1.919 | 0.776 | 420.750 | 0.000 |
| Stick 13.45 N | Applied | 50% | 1.917 | 0.472 | 0.572 | 0.650 | 0.000 | 0.000 |
| Stick 13.45 N | Applied | 60% | 2.301 | 0.566 | 0.572 | 0.780 | 1426.500 | 0.000 |
| Stick 13.45 N | Demand | 50% | 1.917 | 0.472 | 0.572 | 0.650 | 0.000 | 0.000 |
| Stick 13.45 N | Demand | 60% | 2.301 | 0.566 | 0.572 | 0.780 | 1426.500 | 0.000 |
| Mop 4.58 N with bevel | Applied | 50% | 1.611 | 0.408 | 1.930 | 0.776 | 0.000 | 0.000 |
| Mop 4.58 N with bevel | Applied | 60% | 1.933 | 0.490 | 1.930 | 0.864 | 1.250 | 0.000 |
| Mop 4.58 N with bevel | Demand | 50% | 1.688 | 0.408 | 1.930 | 0.776 | 0.000 | 0.000 |
| Mop 4.58 N with bevel | Demand | 60% | 2.025 | 0.490 | 1.930 | 0.864 | 37.500 | 0.000 |

Each maximum is across both arms and all wrist axes in that
group. Excess is the longest total time on any one axis in any
one trial above one or more of the voltage allowance, pulse
torque or speed bounds. RMS covers the whole motion.
Applied values use measured effort after clipping. Demand
uses the unclipped position-loop request at the same speed.
The [axis table](wrist.csv) distinguishes motoring, braking,
positive and negative work, peak timing and all individual
violations. The compact record retains ±5 ms around the first
crossing and worst fractional request including signed values.

On wristlimit-0017-253c3767, broll needs 2.301 N m
on the larger share during turn. In this model the motor must
take at most 52.16% of this peak to keep within 2 N m.
That tight tolerance motivates a physical coupling or a ratio
change. No measured current, temperature or load fraction is
available for the actual part. The pole and floor loads are
hypotheses. Check paired inertia and losses before selecting
wrist gearing and revisit the return pressure on the mop.

### Where did the position loop clip?

| ID | Original | Mode | Axis | First s | Phase | Peak s | Requested N m | Limit N m | Clipped ms |
|---|---|---|---|---:|---|---:|---:|---:|---:|
| wristlimit-0000-6b28b29e | reachtools-0048-bac17608 | M | bpitch | 34.7600 | Park | 35.01500 | 5.2364 | 4.9267 | 484.75 |
| wristlimit-0001-ed53b2f4 | reachtools-0049-6833ea07 | M | bpitch | 34.7600 | Park | 35.01500 | 5.2292 | 4.9267 | 477.25 |
| wristlimit-0002-c28a7ead | reachtools-0050-69a59a40 | M | bpitch | 34.7550 | Park | 35.01500 | 5.2432 | 4.9267 | 492.25 |
| wristlimit-0003-9a317207 | reachtools-0051-6131190f | M | bpitch | 34.7600 | Park | 35.01500 | 5.2362 | 4.9267 | 485.25 |
| wristlimit-0004-e2382b11 | reachtools-0052-3460b9fd | E | bpitch | 34.8250 | Park | 35.08000 | 5.2925 | 4.9267 | 459.75 |
| wristlimit-0005-f8ecd4cf | reachtools-0053-0ab4cc4b | E | bpitch | 34.8050 | Park | 35.06000 | 5.2832 | 4.9267 | 445.75 |
| wristlimit-0006-8a30a503 | reachtools-0054-98075aa6 | E | bpitch | 34.8250 | Park | 35.03500 | 5.3117 | 4.9267 | 462.75 |
| wristlimit-0007-b5430835 | reachtools-0055-2967f1e9 | E | bpitch | 34.8050 | Park | 35.03500 | 5.3068 | 4.9267 | 455.50 |
| wristlimit-0008-07422d7e | reachtools-0056-3a2d5f85 | A | bpitch | 34.8050 | Park | 35.01500 | 5.2781 | 4.9267 | 447.75 |
| wristlimit-0009-b80e522d | reachtools-0057-5f6410f8 | A | bpitch | 34.8050 | Park | 35.01500 | 5.2790 | 4.9267 | 440.75 |
| wristlimit-0010-4c4e9a73 | reachtools-0058-5e9ecde6 | A | bpitch | 34.8050 | Park | 35.05500 | 5.3346 | 4.9267 | 496.25 |
| wristlimit-0011-17c2fc72 | reachtools-0059-4f35fb09 | A | bpitch | 34.8050 | Park | 35.01000 | 5.3144 | 4.9267 | 482.25 |
| wristbevel-0000-4a656185 | reachtools-0072-e51d5f85 | M | bpitch | 34.8250 | Park | 35.01500 | 5.0345 | 4.8328 | 331.00 |
| wristbevel-0001-50d21d6b | reachtools-0073-553e68e8 | M | bpitch | 34.8300 | Park | 35.01500 | 5.0295 | 4.8328 | 324.25 |
| wristbevel-0002-fc1fc3d3 | reachtools-0074-f2565c53 | M | bpitch | 34.8250 | Park | 35.02000 | 5.0411 | 4.8328 | 339.00 |
| wristbevel-0003-7e682699 | reachtools-0075-e26e5724 | M | bpitch | 34.8250 | Park | 35.01500 | 5.0361 | 4.8328 | 333.00 |
| wristbevel-0004-7618953b | reachtools-0076-01a47a8a | E | bpitch | 34.8450 | Park | 35.07500 | 5.0617 | 4.8328 | 262.25 |
| wristbevel-0005-0d97e6da | reachtools-0077-c041bc13 | E | bpitch | 34.8450 | Park | 35.07500 | 5.0616 | 4.8328 | 236.50 |
| wristbevel-0006-68623a60 | reachtools-0078-a974361f | E | bpitch | 34.8450 | Park | 35.07500 | 5.0625 | 4.8328 | 271.75 |
| wristbevel-0007-21a3efb1 | reachtools-0079-f14fe37f | E | bpitch | 34.8450 | Park | 35.07500 | 5.0630 | 4.8328 | 252.25 |
| wristbevel-0008-7a31a1f7 | reachtools-0080-3c76b135 | A | bpitch | 34.9000 | Park | 35.13500 | 5.0214 | 4.8328 | 187.75 |
| wristbevel-0009-e942226a | reachtools-0081-882d9501 | A | bpitch | 34.9000 | Park | 35.13500 | 5.0195 | 4.8328 | 188.25 |
| wristbevel-0010-6260f1aa | reachtools-0082-1eee364d | A | bpitch | 34.9000 | Park | 35.13500 | 5.0253 | 4.8328 | 197.50 |
| wristbevel-0011-ed87c773 | reachtools-0083-bd9236a4 | A | bpitch | 34.9000 | Park | 35.13500 | 5.0246 | 4.8328 | 192.75 |

Rebuild with `python -m scripts.wrist_report`. Use
[F37g](reach.md) for all original results.

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [wristlimit](configs/wristlimit.json) | [1](runs/wristlimit.0000.jsonl) | 24 | 0 | 0 | 0 |
| [wristbevel](configs/wristbevel.json) | [1](runs/wristbevel.0000.jsonl) | 12 | 0 | 0 | 0 |
