# F38z · what reaches the plate first

![Plate clearance and internal load reserve](figures/loadprofile.svg)

All 80 new M transfers clear the retained checks.
Expanding the housing alone reduces minimum clearance
by 4.17 to 5.25 mm on the 16 paired starts. The
plate paths and drive readings do not change in that
comparison. With the extra mass allowance the least
remaining clearance is 2.8345 mm, only
**0.8345 mm** above the 2 mm criterion.
Keep the expanded geometry for subsequent checks.

## Common assisted motion

M means a known scene and a reference path on the two
arms and base. Use the same registered start, gains,
24 cm or 22 cm plate, rack, object fixture, end shape
and timing within each comparison. The linked slide
uses the ideal Early spring and the 64 mm strip with
a 104 mm heel. None of these tests identifies a real
drive, actual plate, housing tolerance or wet grasp.

The 16 estimates are the [original controls](common.md).
Solid and Wrap replace only the pad moments with the
[modeled components](end64.md) including fasteners.
Assembly uses the unequal complete slides and the
original carrier tensors. Guard replaces the guide box
at X = 88–106 mm with one at 87.2–121.4 mm and extends
its half-width from 75 to 82 mm. Allowance adds 75 g
per carrier and 10 g per slide. Keep the [new cartridge](early_fit.md)
mass difference separate. Unknown masses are hypothetical.
The assembly uses a static mass approximation for internal
motion except for the explicit rotor.

| Change | Pass | Minimum gap (mm) | Peak slip (mm) | Largest 4–8 kHz slip change (mm) | Peak spring (N) | Peak wrist (N m) | Tip margin (mm) |
|---|---:|---:|---:|---:|---:|---:|---:|
| Estimate | 16/16 | 8.9339 | 0.6685 | 0.0428 | 35.8536 | 2.626 | 83.15 |
| Solid | 16/16 | 6.7968 | 0.9173 | 0.3373 | 35.8524 | 2.627 | 83.15 |
| Wrap | 16/16 | 7.0520 | 0.9349 | 0.1459 | 35.8411 | 2.625 | 83.14 |
| Assembly | 16/16 | 8.8094 | 0.6822 | 0.0914 | 35.7130 | 2.674 | 83.03 |
| Guard | 16/16 | 4.6369 | 0.6822 | 0.0914 | 35.7130 | 2.674 | 83.03 |
| Allowance | 16/16 | 2.8345 | 0.9294 | 0.3618 | 35.6425 | 2.813 | 82.81 |

Closest is `loadprofile-0029-ed266c42` at 69.60525 s,
index 135, M6 unload at 4 kHz. The upper
bound is 2.843230 mm. The highest reaction is
35.852413 N on `loadprofile-0060-812551e9`.
Peak shaft and slide rates are 25.891 and
26.947 mm/s. All 40 new clock pairs stay within 1 mm.
The worst cases change between mass profiles. Adding
weight cannot certify a lower bound on clearance.

## Disagreement in distance readings

The raw MuJoCo guide distance reaches zero in
77 transfers and goes negative in 3 others.
Keep these readings in the CSV. Direct guide load stays
zero. Evaluate the [registered independent interval](stem.md)
using the actual box and finite cylinder in the moving
frame on 11,893,200 time steps. A separating plane
bounds the minimum from below and points in both
solids bound it above. Largest interval width is
9.99383 µm. No credit for geometry between
sampled steps, deformation, build error or contact noise.

| Attempt | Raw minimum (mm) | Time (s) | 200 Hz plane bound (mm) | Every step, lower bound (mm) |
|---|---:|---:|---:|---:|
| `loadprofile-0003-6316e9e5` | -84.9463 | 62.860 | 7.1037 | 7.1036 |
| `loadprofile-0031-d142193b` | -77.9214 | 65.500 | 8.9098 | 8.9096 |
| `loadprofile-0074-c70541bc` | -77.1989 | 66.780 | 5.7823 | 5.7822 |

## What was checked at compilation

Recreate each scene and match its XML digest. Reconstruct
each modified inertia from the principal axes and compiled
eigenvalues. All 464 full tensors are within
8.59e-07 relative Frobenius error of target.
Check body centers and masses, unchanged joint limits,
initial positions, actuator parameters, contact properties
and both changed housing boxes. In the Assembly to Guard
step, every saved grip, drive and plate motion remains
identical outside the distance and housing observations.
Run `python -m scripts.profile_report` for the full audit.

[Motion records with paired differences](loadprofile.csv) ·
[Frozen inputs](../scripts/load_profile.py) · [test protocol](../paper/experiments.md).
Keep the results on E and A starts separate.

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [loadprofile](configs/loadprofile.json) | [1](runs/loadprofile.0000.jsonl) · [2](runs/loadprofile.0001.jsonl) · [3](runs/loadprofile.0002.jsonl) · [4](runs/loadprofile.0003.jsonl) · [5](runs/loadprofile.0004.jsonl) · [6](runs/loadprofile.0005.jsonl) · [7](runs/loadprofile.0006.jsonl) · [8](runs/loadprofile.0007.jsonl) · [9](runs/loadprofile.0008.jsonl) | 80 | 80 | 0 | 16 |
