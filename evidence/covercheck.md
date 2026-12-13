# How far must the leading corner move?

F40c · Only the existing full housing took part in contact dynamics.
The three trims are calculations over the recorded path. None
moves the drive, changes the earlier decision or qualifies a cover.

The primary 25 mm front half-height still leaves a minimum of
1.3703–1.3719 mm at start 155 with
the margin mass at 4 kHz. That is below 2 mm.
Even the 24.8 mm variant misses. Advance the stepped cover with
a matching bracket to a separate full interactive comparison.

![Measured versus assumed front wall](figures/covercheck.svg)

## All 48 transfers

Each lower and upper value brackets the minimum across sampled
poses. The two parts meet at X = 97.4 mm. The perturbed front
extends to X = 121.4. Rear height stays at 26 mm. The partition
control preserves the original volume. Its distance intervals
intersect those from the unsplit model in all 48 cases.

| Geometry | Front half-height mm | ≥2 mm | Below | Uncertain | Lowest bound mm | Max width µm |
|---|---:|---:|---:|---:|---:|---:|
| original | 26.0 | 31 | 17 | 0 | 0.38127 | 9.9987 |
| thin | 24.8 | 46 | 2 | 0 | 1.56814 | 9.9804 |
| nominal | 25.0 | 43 | 5 | 0 | 1.37031 | 9.9915 |
| thick | 25.2 | 41 | 7 | 0 | 1.17249 | 9.9913 |
| partition | 26.0 | 31 | 17 | 0 | 0.38127 | 9.9987 |

The smallest original actual-path clearance is bounded by 0.3813
and 0.3828 mm. Maximum guide contact normal force across
these runs is 0.0000 N. A clearance miss
and an actual contact are distinct. Saved transforms cover 68–71 s
at 10 ms with 10,572,800 full-rate poses evaluated overall.
The primary trim changes the reported upper witness time by up
to 0.937 ms. The hardest original pose alone cannot
establish the limit under a geometry change.

## Which starts miss even with the primary trim?

| Start | Mode | Mass | kHz | Original mm | Revised interval mm | Spring N |
|---:|---|---|---:|---:|---:|---:|
| 154 | A | guard | 4 | 0.816 | 1.8052–1.8072 | 35.87 |
| 154 | A | guard | 8 | 0.880 | 1.8688–1.8709 | 35.88 |
| 154 | A | margin | 8 | 0.991 | 1.9793–1.9812 | 36.02 |
| 154 | A | margin | 16 | 0.572 | 1.5609–1.5627 | 36.03 |
| 155 | A | margin | 4 | 0.381 | 1.3703–1.3719 | 34.56 |

## Clocks and controls

32/32 matched 4 and 8 kHz controls reproduce original XML,
event sets, timestamps, metrics and outcomes after removing only
the new observer. All 48 recorded seated and latched
ends include 29 full passes. Keep the
6 spring-limit misses visible. Largest slip
1.465 mm, peak spring 36.031 N.
32/32 adjacent pairs meet 1 mm slip agreement.
14/32 also pass both earlier full decisions.
For clearance compare like bounds to one another, then test the
entire possible distance difference across the two intervals.

| Profile | kHz | Like bounds ≤1 mm | Entire interval ≤1 mm | Unresolved | Largest possible Δ mm |
|---|---|---:|---:|---:|---:|
| original | 4 and 8 | 10/16 | 10/16 | 0 | 4.4723 |
| original | 8 and 16 | 8/16 | 8/16 | 0 | 3.7907 |
| thin | 4 and 8 | 10/16 | 10/16 | 0 | 4.4490 |
| thin | 8 and 16 | 8/16 | 8/16 | 0 | 3.7777 |
| nominal | 4 and 8 | 10/16 | 10/16 | 0 | 4.4529 |
| nominal | 8 and 16 | 8/16 | 8/16 | 0 | 3.7799 |
| thick | 4 and 8 | 10/16 | 10/16 | 0 | 4.4567 |
| thick | 8 and 16 | 8/16 | 8/16 | 0 | 3.7820 |
| partition | 4 and 8 | 10/16 | 10/16 | 0 | 4.4723 |
| partition | 8 and 16 | 8/16 | 8/16 | 0 | 3.7907 |

The [rack observation](outbound.md) isolates a large change
in X before the hand acquires the dish. The [mechanical response](elastic.md)
also limits the feasible housing shape. Neither is an estimate
of wet hand friction or of collision probability between samples.

```bash
python -m robot.run replay covercheck-0001-3195282d
python -m scripts.cover_report
```

[Original outcomes](covercheck.csv) · [Geometry](trimpath.csv) · [Clock pairs](trimrate.csv)

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [plateguard](configs/plateguard.json) | [1](runs/plateguard.0000.jsonl) · [2](runs/plateguard.0001.jsonl) · [3](runs/plateguard.0002.jsonl) · [4](runs/plateguard.0003.jsonl) · [5](runs/plateguard.0004.jsonl) · [6](runs/plateguard.0005.jsonl) · [7](runs/plateguard.0006.jsonl) · [8](runs/plateguard.0007.jsonl) · [9](runs/plateguard.0008.jsonl) · [10](runs/plateguard.0009.jsonl) · [11](runs/plateguard.0010.jsonl) · [12](runs/plateguard.0011.jsonl) · [13](runs/plateguard.0012.jsonl) | 112 | 97 | 0 | 21 |
| [covercheck](configs/covercheck.json) | [1](runs/covercheck.0000.jsonl) · [2](runs/covercheck.0001.jsonl) · [3](runs/covercheck.0002.jsonl) · [4](runs/covercheck.0003.jsonl) · [5](runs/covercheck.0004.jsonl) · [6](runs/covercheck.0005.jsonl) · [7](runs/covercheck.0006.jsonl) | 48 | 29 | 0 | 11 |
