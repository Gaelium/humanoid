# F38v and F38y · one end across assisted chores

![Seven assisted motions and vacuum release](figures/common.svg)

The 64 mm end meets all 192 targets, tied with the full
control. The 44 mm step misses five. On both stepped
ends the fingertip projects 14 mm from a 104 mm heel.
Keep the 64 mm end for cloth and mass checks. These
results give no reason to eliminate the full pad.
Every pose, handle family and installation here is synthetic.

## What is matched

There are 176 new trials plus 16 identical reference
transfers from [F38s](nosearea.md), each compared with the
same motion using the full and 44 mm ends. Matched case,
clock, seed, mode and motor are fixed. Each widened input
differs from the earlier stepped input in strip width alone.
Every model hash changes. [Compilation tests](../tests/test_common_nose.py)
check the actual collision shapes on all fingers, aliases,
equal masses and changing inertia on each route. These
versions have a uniform 65 g pad and the original carrier.
The Early spring is idealized, with the programmed 24 mm/s
opening on the stick tool and 21 mm/s on the others.

Motion and drive flags are separated. No retries or
interventions. A target includes original checks, 36 N
spring and 40 mm/s shaft and slide limits, 8 mm plate
drift and 2 mm guide distance on rack motion, 1.60 mm
button and 36 mm/s on the stick vacuum. The last column
requires both targets and ≤1 mm drift change at the second
rate. Only paired runs can enter that column.

| End (mm) | Motion /192 | Drive /192 | Targets /192 | Plate targets /32 | 4 and 8 kHz /72 |
|---|---:|---:|---:|---:|---:|
| Full | 192 | 192 | 192 | 32 | 72 |
| 14 × 44 | 191 | 192 | 187 | 27 | 69 |
| 14 × 64 | 192 | 192 | 192 | 32 | 72 |

## Measured maxima on the 64 mm simulation

Drift means movement relative to the held object reference.
Plate distances use the full tracked route and an audited
lower bound. Clock Δ is absolute, for paired cases only.
Tip margin is the smallest modeled stability distance.
See the [trial rows](common.csv) for wheel slip, pressure,
contact, wrist duty, jaw stroke and paired changes.

| Task | Runs | Drift (mm) | Clock Δ (mm) | Wrist (N m) | Spring (N) | Shaft (mm/s) | Slide (mm/s) | Tip min (mm) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Stick | 96 | 3.467 | 0.012 | 4.888 | 35.1540 | 29.939 | 26.833 | 70.41 |
| Level | 16 | 6.678 | 0.036 | 5.149 | 34.9039 | 26.085 | 21.702 | 58.35 |
| Bevel | 16 | 7.159 | 0.035 | 4.864 | 34.8698 | 26.061 | 21.715 | 59.79 |
| Counter | 16 | 3.231 | 0.049 | 2.067 | 35.1559 | 25.886 | 21.668 | 82.77 |
| Load | 16 | 0.583 | 0.012 | 2.731 | 35.7799 | 25.869 | 24.291 | 82.74 |
| Unload | 16 | 1.209 | 0.043 | 2.780 | 35.9355 | 25.883 | 23.596 | 85.57 |
| Sink | 16 | 5.780 | 0.023 | 2.191 | 35.2293 | 25.820 | 21.658 | 87.32 |

## Keep control and sensing separate

| Mode | Targets | Peak plate drift (mm) | Minimum plate clearance (mm) | Least spring room (N) |
|---|---:|---:|---:|---:|
| M · exact reference | 80/80 | 0.668 | 8.934 | 0.1464 |
| E · execution | 56/56 | 0.950 | 5.746 | 0.0645 |
| A · limited sensing | 56/56 | 1.209 | 4.224 | 0.0713 |

4 kHz covers all three modes. The higher rate repeats M
for every task, plus E and A on stick returns. The two
narrowest margins on the wider plate hand both occur on
unload with seed 24001. E index 150 has 0.0645 N spring room.
A index 154 has 4.224 mm minimum plate distance.
Both need the new housing and 8 kHz checks. This is a
much smaller clearance than M suggests.

These are assisted cycles with synthetic stations, known
storage, the existing trajectories and registration checks.
Level and bevel are Swiffer proxies. The counter has a
known obstacle arrangement. Rack tests still use a tray
and sleeve. Sink trials keep the fixed brush and valve.
A counts limited sensing in these prepared scenes only.
Neither real tools nor a held-out ordinary home were used.

## Marked handle challenge

On the larger end all 32 registered A button cases meet
1.50 mm, up from 26/32 with the 44 mm tip. 24/32 improve.
The change ranges from -0.1525 to +0.1354 mm.
The largest new A reading on these pairs is 1.4741 mm.
At fixed width, changing only the mark changes all 16
pose estimates. The largest absolute button change is
0.1050 mm. The 4 to 8 kHz change reaches
0.0892 mm. An assumed label is assistance.

Keep the previous worst A start at 36 mm diameter,
−0.4 mm mark, +20 mm switch and 1,200 N/m return spring.
Add M and E, then refine all three. The following residuals
are in mm. Button motion is required, followed by release.
The 1.50 mm target is separate from the 1.60 mm gate.

| Mode | 4 kHz | 8 kHz | 16 kHz |
|---|---:|---:|---:|
| M | 1.199561 | 1.199417 | 1.197955 |
| E | 1.476304 | 1.477438 | 1.472928 |
| A | 1.414230 | 1.417893 | 1.420909 |

The initial tight A reading drops from 1.566713 to
1.414230 mm at unchanged timing. All 39 finish with the
button released. Peak drive speed is 29.885 mm/s. Through
the hold the smallest observed contact is 25.249 N
and minimum pressed travel 2.895 mm. This is one selected
start family. Mark accuracy and real button loads remain open.
Assess the CAD moments before using the larger tip on a prototype.

[39 switch tests](wideswitch.csv) · [earlier marked release](switches.md) ·
[Protocol](../paper/experiments.md). Run `python -m scripts.common_report`.

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [widetools](configs/widetools.json) | [1](runs/widetools.0000.jsonl) · [2](runs/widetools.0001.jsonl) | 48 | 48 | 0 | 0 |
| [widerack](configs/widerack.json) | [1](runs/widerack.0000.jsonl) · [2](runs/widerack.0001.jsonl) | 16 | 16 | 0 | 6 |
| [widewash](configs/widewash.json) | [1](runs/widewash.0000.jsonl) | 16 | 16 | 0 | 4 |
| [widestick](configs/widestick.json) | [1](runs/widestick.0000.jsonl) · [2](runs/widestick.0001.jsonl) · [3](runs/widestick.0002.jsonl) · [4](runs/widestick.0003.jsonl) | 96 | 96 | 0 | 0 |
| [wideswitch](configs/wideswitch.json) | [1](runs/wideswitch.0000.jsonl) · [2](runs/wideswitch.0001.jsonl) · [3](runs/wideswitch.0002.jsonl) | 39 | 39 | 0 | 0 |
