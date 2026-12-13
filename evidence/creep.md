# Where the disc moves

![Contact displacement and grip span](figures/creep.svg)

## F38i · twenty-two centimetre assisted unload

The stepped M6 combination loses a different grip when
the step is halved. Case 143, synthetic camera mode A,
slips 10.037 mm at 4 kHz but only 1.806 mm at 8 kHz.
On the same start, known-state case 135 changes from
2.667 to 10.978 mm. Both failures reach placement.
A final position alone would conceal substantial motion
between pad and disc. These are original F38e commands
before the wire schedule. Compare the [separate timing
study](serial.md) on the complete development matrix.

| Test | Pass | Also ≤8 mm | Worst full M6 | Worst stepped M1 | Worst stepped M6 | Min clearance |
|---|---:|---:|---:|---:|---:|---:|
| Control | 8/9 | 7/9 | 1.331 | 5.119 | 10.037 | 5.387 |
| Half step | 8/9 | 8/9 | 0.925 | 2.588 | 10.978 | 8.737 |
| Ratio 4 | 9/9 | 7/9 | 1.269 | 4.905 | 9.475 | 5.468 |
| Ratio 16 | 9/9 | 7/9 | 1.375 | 5.367 | 9.548 | 5.274 |
| 26 mm | 9/9 | 7/9 | 1.351 | 5.435 | 9.718 | 3.474 |

All distances in millimetres. Only one setting changes per
row. Default ratio 8, offset 28 mm and 4 kHz. The control
repeats exactly match all nine assets, events and earlier
metrics. At the carry onset, position, speed and command
digests match across all three impedance settings. Changing
impedance during carry changes all contacts. Use these
rows as a numerical sensitivity test. Lowering the wrist
by 2 mm costs clearance and misses the 8 mm target twice.
Retain 28 mm for now.

## At the two failed grips

| Case | Time (s) | World Z | Orientation | Tangential Z | Absolute path | Span | Near limit |
|---|---:|---:|---:|---:|---:|---:|---:|
| 143 | 68.350 | 9.317 | 0.303 | 9.549 | 10.128 | 15.658 | 53.0% |
| 135 | 68.340 | 9.934 | 0.471 | 10.313 | 10.980 | 10.725 | 51.1% |

All displacements refer to the original peak of the
relative wrist vector, in mm. World Z measures the change
in vertical wrist-to-disc separation. Orientation is the
remaining projection onto the disc's local vertical axis.
Tangential Z integrates relative pad motion at the contacts,
weighted by normal force after dropping the normal velocity.
It is an independent comparison to the sum of world and
orientation terms. The largest difference is 0.221 mm
over all 45 trials. Neither failed grip loses every
contact. About half the normal impulse at the peak occurred
at 99% or more of the modeled friction limit including
torsion. Both pads together carried about 65 N on average.
The absolute path integrates speed without cancellation.
Span is the shorter of the two contact spans along the
disc's vertical axis. The minimum span column in the
[table](creep.csv) uses the retained 100 ms samples and
the peak, so it can miss a shorter instant between them.

## What to change

All fifteen full-width M6 results stay below 1.38 mm on
this one assisted motion. Test a larger bearing surface
while keeping the narrow rolled edge for cloth. Compare
both dish sizes, arm clearances, hand mass and acquisition.
The relation between span and slip can also run in reverse
as the plate moves. Measure the span at initial grasp.
Reserve conclusions about real wet friction for a restrained
force and slip test on unbreakable pieces.

Run `python -m scripts.rim_drift`, then the rimdrift
batch and `python -m scripts.creep_report`. See the
[protocol](../paper/experiments.md) for the contact
formulation. Rerun IDs in the table. Each record has
a signed time series through the last pre-release sample.

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [driverack](configs/driverack.json) | [1](runs/driverack.0000.jsonl) · [2](runs/driverack.0001.jsonl) · [3](runs/driverack.0002.jsonl) · [4](runs/driverack.0003.jsonl) · [5](runs/driverack.0004.jsonl) | 48 | 47 | 0 | 12 |
| [rimdrift](configs/rimdrift.json) | [1](runs/rimdrift.0000.jsonl) · [2](runs/rimdrift.0001.jsonl) · [3](runs/rimdrift.0002.jsonl) · [4](runs/rimdrift.0003.jsonl) · [5](runs/rimdrift.0004.jsonl) | 45 | 43 | 0 | 0 |
