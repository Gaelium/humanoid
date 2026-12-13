# Extend the heel while keeping a narrow tip

![Paired retention and time step comparison](figures/heelspan.svg)

The 10 mm projection stays under the 8 mm drift target on
all 16 transfers. Two matched starts still disagree by more
than 1 mm between the clocks. The 12 mm projection loses
a plate grip on a load and on an unload. Retain the full
face as the control and test a wider nose separately.

## What the shorter tips change

| Pad (mm) | Operating /16 | Target /16 | Pairs /8 | Worst drift (mm) | Max clock change (mm) | Min guide gap (mm) | Min end share at peak |
|---|---:|---:|---:|---:|---:|---:|---:|
| Full | 16 | 16 | 8 | 0.979 | 0.067 | 7.095 | 34.5% |
| 14 × 44 | 15 | 14 | 5 | 10.919 | 4.276 | 7.132 | 0.0% |
| 12 × 44 | 14 | 14 | 5 | 10.815 | 8.087 | 7.085 | 0.0% |
| 10 × 44 | 16 | 16 | 6 | 3.124 | 1.439 | 9.053 | 0.0% |

Sizes are projection ahead of the heel × central nose width.
The full face is 104 mm wide. All are modeled at 65 g per
finger pad. The operating test preserves the 10 mm drift limit.
Target adds ≤8 mm and the original 2 mm clearance requirement.
A pair needs both targets and ≤1 mm change. The end share is
normal force on the strip and curved nose combined, divided by
total grip force at peak drift. Every stepped nose remains
above the contact band for these peaks. The full face shares
the load with its distal cylinder.

| Missed pair | 4 kHz record | 8 kHz record | 4 kHz (mm) | 8 kHz (mm) | Change (mm) |
|---|---|---|---:|---:|---:|
| 14 × 44 | earlyrack-0002-b60cc23e | earlyrack-0050-ff15782b | 8.708 | 10.919 | +2.210 |
| 14 × 44 | earlyrack-0003-7ed69f9c | earlyrack-0051-ed11c4d5 | 6.576 | 2.405 | -4.170 |
| 14 × 44 | earlyrack-0026-fb07ee7e | earlyrack-0058-775d08d4 | 6.569 | 2.292 | -4.276 |
| 12 × 44 | heelspan-0000-d4684db4 | heelspan-0016-a27f87e0 | 6.819 | 10.815 | +3.996 |
| 12 × 44 | heelspan-0002-34b551f3 | heelspan-0018-195d9dcd | 4.430 | 1.603 | -2.827 |
| 12 × 44 | heelspan-0010-2d2fa510 | heelspan-0026-405df6e7 | 2.532 | 10.619 | +8.087 |
| 10 × 44 | heelspan-0001-cdeffa2d | heelspan-0017-50ac3a9d | 2.819 | 1.580 | -1.239 |
| 10 × 44 | heelspan-0011-4c7fbb76 | heelspan-0027-0a75671e | 3.124 | 1.684 | -1.439 |

The last two panels show the 8 kHz reference on M1, load 110.
The final sample can understate peak motion when the plate
returns to support. The first span uses the first recorded
sample. The early drift uses the last sample in the first 0.5 s.
The intervals differ and the colors indicate pad geometry.

The controls reuse the exact M starts from [F38o](early.md).
F38p adds 32 scored trials. An interruption before completion
is retained as a separate record. These are aided transfers
of modeled flat discs with a manual door grip and a V tray.
Actual grip on wet dishes and any loss of access when lifting
cloth remain unmeasured.

[All motions](heelspan.csv) include start, peak and last
forces and spans, both integration clocks, displacement at
the contact and in the wrist frame, drive and clearance checks.

```sh
python -m robot.run replay heelspan-0016-a27f87e0
python -m robot.run replay heelspan-0026-405df6e7
python -m scripts.heel_report
```

## Sampling note

The time-grid assertion allows 0.1 ns for subtraction of
rounded seconds. Case 24 ends at 69.2 s and the last sample
is at 69.1 s. No mechanical tolerance has changed.

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [earlyrack](configs/earlyrack.json) | [1](runs/earlyrack.0000.jsonl) · [2](runs/earlyrack.0001.jsonl) · [3](runs/earlyrack.0002.jsonl) · [4](runs/earlyrack.0003.jsonl) · [5](runs/earlyrack.0004.jsonl) · [6](runs/earlyrack.0005.jsonl) · [7](runs/earlyrack.0006.jsonl) | 64 | 63 | 0 | 0 |
| [heelspan](configs/heelspan.json) | [1](runs/heelspan.0000.jsonl) · [2](runs/heelspan.0001.jsonl) · [3](runs/heelspan.0002.jsonl) · [4](runs/heelspan.0003.jsonl) | 32 | 30 | 0 | 18 |
