# F38l and F38m · unloading the vacuum switch

![Button travel at matched rates](figures/trigger.svg)

The earlier second spring with 24 mm/s opening passes this small
transfer screen. Its largest button travel outside the permitted
period is 1.514 mm. Changing just the speed to 27 mm/s with the
Middle spring also recovers the ordinary gate. Its 1.637 mm exceeds
the stricter 1.60 mm reserve criterion.

Use the same assisted stick reference and stepped M6 jaw for
two seeds in M, E and A at 4 and 8 kHz. M starts opening at
release. E and A first send positive demand 25 ms later.
Keep all delays and tests fixed. Fast travel must stay within
1.80 mm, with the sampled switch below 2.00 mm. The F38m
screen also reserves 4 mm/s on the 40 mm/s motion gate.

| Spring and mm/s | Ordinary passes | Max travel (mm) | Room to 1.60 (mm) | Peak speed (mm/s) | Max wrist (N m) | Min tip (mm) |
|---|---:|---:|---:|---:|---:|---:|
| Staged 21 | 12/12 | 1.5634 | +0.0366 | 30.19 | 4.57 | 73.96 |
| Middle 21 | 4/12 | 2.1093 | -0.5093 | 25.94 | 4.55 | 73.12 |
| Early 21 | 11/12 | 1.8106 | -0.2106 | 25.90 | 4.65 | 72.95 |
| Middle 24 | 11/12 | 1.8089 | -0.2089 | 29.57 | 4.55 | 73.12 |
| Early 24 | 12/12 | 1.5144 | +0.0856 | 29.51 | 4.65 | 72.95 |
| Middle 27 | 12/12 | 1.6367 | -0.0367 | 32.02 | 4.55 | 73.12 |

The speed column takes the peak over the full task, both hands,
both slides and the corresponding shaft speeds at the pinion.
Staged is the earlier control. It missed [light grip targets](seat.md).
Early 21 and Middle 24 both narrowly fail on the same E start at
8 kHz. The first 48 cases include 16 exact control repetitions
against [F38h](serial.md) and [F38j](middle.md), after removing
only the extra observer. All common scores, events and asset hashes match.

## What the hand does on E 199 at 8 kHz

| Spring and mm/s | Shaft opens (mm) | Racks open (mm) | Initial flex (mm) | Flex at guard (mm) | Spring (N) | Button (mm) | Unloaded (ms) |
|---|---:|---:|---:|---:|---:|---:|---:|
| Staged 21 | 2.424 | 0.817 | 2.162 | 0.555 | -0.549 | 1.563 | 222.5 |
| Middle 21 | 2.432 | 0.532 | 2.500 | 0.599 | -1.165 | 2.109 | 240.0 |
| Early 21 | 2.430 | 0.681 | 2.177 | 0.429 | -0.730 | 1.811 | 222.5 |
| Middle 24 | 2.799 | 0.684 | 2.500 | 0.384 | -0.600 | 1.809 | 212.5 |
| Early 24 | 2.798 | 0.872 | 2.177 | 0.252 | -0.347 | 1.514 | 197.5 |
| Middle 27 | 3.012 | 0.789 | 2.500 | 0.276 | -0.352 | 1.637 | 190.0 |

Values are travel per side, with a mean over the two racks.
Flex is rack position minus shaft travel. At the same 24 mm/s,
the shaft moves almost equally for both springs. Earlier engagement
stores less travel before opening and relieves more button pressure
by the guard. A negative spring force still holds the grip. Unloading
is the first nonnegative spring force sample and can occur well after
the button clears. The instrument reads command and force at the
start of the step and state at its end. Guard readings are at 170 ms
plus one step. The 2.5 ms observation interval limits timing precision.

![Drive envelopes](figures/trigger_speed.svg)

Use Early 24 only for the wider assisted stick regression. Keep
the controls for the other tasks and preserve the same mechanical
spring across chores for that comparison. No measured switch,
calibrated [spring pack](cell.md) or free-standing pickup is implied.

[All observations](trigger.csv) include IDs, prior matches, guard
times, both sampled and fast measurements and drive limits.
Traces are in the source records. Regenerate with `python -m scripts.trigger_report`.

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [lastpress](configs/lastpress.json) | [1](runs/lastpress.0000.jsonl) · [2](runs/lastpress.0001.jsonl) · [3](runs/lastpress.0002.jsonl) | 48 | 38 | 0 | 0 |
| [pressmargin](configs/pressmargin.json) | [1](runs/pressmargin.0000.jsonl) · [2](runs/pressmargin.0001.jsonl) | 24 | 24 | 0 | 2 |
