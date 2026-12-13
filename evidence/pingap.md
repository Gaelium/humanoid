# F39x · sensitivity to assembly and timing

![Static and dynamic reactions](figures/pingap.svg)

Allowing either spring to be nominal leaves one missed
20 N case with a fitted seat. The equal-and-opposite
subset clears all selected fitted cases, with just 0.039 N
minimum margin. Preserve that subset for further work.
Neither free-gap rule passes. Changing only the residual
gap bands recovers 45/46 misses without creating a new one.
Every miss uses a +5% secondary rate.

## Matched stop decisions

At each gap rule there are 17 rate pairs with signed errors
of opposite sign or at least one zero. Five have equal and
opposite errors, including the nominal pair. Enumerate
three independent radius, shoulder and gap levels on each
track for 12,393 discrete assemblies per rule. Free means
0, 22.5 or 45 µm of positive seat play or exact seating.
Fitted uses ±10 µm around 35, 22.5 or 10 µm for early,
nominal or late take-up. These are gaps after measuring
the spring and cavity. Neither permits negative play.

Select the highest and lowest computed static load at each
command separately for the 17 and five pair groups.
Each selected geometry runs on two motors over nine
offsets from −50 to +50 µm, with A at 8 and 48 kHz
and B at 48 kHz. Of 432 selections in each group, 108
are shared. The union has 756 distinct tests per gap
rule. Changing the rule retains the exact same rate,
radius and shoulder settings in all 756 comparisons.
Do not add overlapping rows or interpret these selection
counts as the yield of real parts.

| Seat | Selection | Pass | Least mean force margin at 1.07 / 2.3 / 20 / 31.5 N (N) | Peak spring (N) |
|---|---|---:|---|---:|
| Free | 17 pair extrema | 405/432 | 0.0041 / 0.0973 / -0.3550 / 0.1764 | 35.144 |
| Free | 5 pair extrema | 413/432 | 0.0041 / 0.0973 / -0.3894 / 0.2789 | 35.043 |
| Free | Union | 710/756 | 0.0041 / 0.0973 / -0.3894 / 0.1764 | 35.144 |
| Free | Intermediate, B | 96/96 | 0.0923 / 0.2078 / 0.5325 / 1.3456 | 33.864 |
| Fitted | 17 pair extrema | 431/432 | 0.0391 / 0.1824 / -0.1014 / 0.5578 | 34.753 |
| Fitted | 5 pair extrema | 432/432 | 0.0391 / 0.1824 / 0.1191 / 0.6624 | 34.647 |
| Fitted | Union | 755/756 | 0.0391 / 0.1824 / -0.1014 / 0.5578 | 34.753 |
| Fitted | Intermediate, B | 96/96 | 0.1123 / 0.2266 / 0.6247 / 1.4710 | 33.781 |

The intermediate series uses 12 further builds per rule,
eight of them with balanced rates. Each build has one of
four previously unused stop offsets. Eight motor and
request combinations per build give 96 per rule. All pass.
The series does not bound off-grid loads or establish
behavior of either rule after wear.

## Why a static check alone fails

The static estimate uses commanded spring extension with
sinusoidal pin motion and no sliding load or dynamics.
A static pass below means only that predicted force lies
in the mean band. The complete test includes the drive,
clearance, timing and final 200 ms mean. Clock changes
compare A at 8 to A at 48 kHz. Slot changes compare A
to B at 48 kHz. Each contrast uses 252 pairs.

| Seat | Static pass | Changed decisions | Largest difference (N) | Clock flips | Slot flips |
|---|---:|---:|---:|---:|---:|
| Free | 648/756 | 62 | 1.2460 | 1 | 1 |
| Fitted | 756/756 | 1 | 1.1674 | 0 | 1 |

The fitted miss `pinguide-0677-f74dcadc` uses M1 at +25 µm,
nominal primary, +5% secondary, both radii +50 µm,
both shoulders early and both gaps 25 µm. The static
estimate is 21.787879 N. The A readings at 8 and 48 kHz are
21.918841 and 21.965586 N. B reads 250 µs later
and reaches 22.101449 N, over the 22 N maximum.
All three show only code 23 during the last 200 ms.
The −5% primary in the paired B case gives 21.869433 N.
Try finite rate intervals with a softer secondary.
Tight spring and seat distributions remain unverified.

[1,512 selected motions](pingap.csv) · [192 additional builds and loads](pininside.csv) ·
[Generator](../scripts/pin_gap.py) · [Protocol](../paper/experiments.md).
Run `python -m scripts.gap_report`.

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [pingap](configs/pingap.json) | [1](runs/pingap.0000.jsonl) · [2](runs/pingap.0001.jsonl) · [3](runs/pingap.0002.jsonl) · [4](runs/pingap.0003.jsonl) · [5](runs/pingap.0004.jsonl) · [6](runs/pingap.0005.jsonl) · [7](runs/pingap.0006.jsonl) · [8](runs/pingap.0007.jsonl) | 756 | 710 | 0 | 0 |
| [pinguide](configs/pinguide.json) | [1](runs/pinguide.0000.jsonl) · [2](runs/pinguide.0001.jsonl) · [3](runs/pinguide.0002.jsonl) · [4](runs/pinguide.0003.jsonl) · [5](runs/pinguide.0004.jsonl) · [6](runs/pinguide.0005.jsonl) · [7](runs/pinguide.0006.jsonl) · [8](runs/pinguide.0007.jsonl) | 756 | 755 | 0 | 0 |
| [pininside](configs/pininside.json) | [1](runs/pininside.0000.jsonl) · [2](runs/pininside.0001.jsonl) | 192 | 192 | 0 | 0 |
