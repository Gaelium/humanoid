# F40a · two different failures during one unloading cycle

![Matched clearance and force](figures/plateguard.svg)

**97 of 112 new transfers pass.** Add 16 previously frozen
4 kHz controls to obtain 113 of 128. Thirteen lose the
2 mm distance margin between plate and enclosure. Four
exceed 36 N while gripping the dishwasher door after
placing the plate. Two runs have both problems. Keep the
full cycle rejected and test the two mechanisms separately.

## A wider enclosure costs clearance

Start at a closed dishwasher with a manual sleeve, one
upright disc and V supports. There are two plate sizes
(220 and 240 mm), two drive choices, two directions and
two clocks. Prior retains the earlier mass estimate. Assembly
uses the CAD mass and inertia. Housing adds the larger
collision envelope. Allowance adds unknown mass provisions.
See [the mass profiles](loadprofile.md). All models were
rebuilt, with matching XML digests. The control readings
include every original event, no retries and no interventions.

| Input | Build | Pass | Pairs | Minimum gap (mm) | Peak load (N) |
|---|---|---:|---:|---:|---:|
| Tracking | Prior | 16/16 | 8/8 | 5.7456 | 35.9355 |
| Tracking | Assembly | 16/16 | 8/8 | 4.8332 | 35.8858 |
| Tracking | Housing | 12/16 | 5/8 | 1.3395 | 35.8858 |
| Tracking | Allowance | 13/16 | 6/8 | 1.5009 | 36.0286 |
| Depth | Prior | 16/16 | 8/8 | 4.2244 | 35.9287 |
| Depth | Assembly | 16/16 | 8/8 | 4.1683 | 35.8882 |
| Depth | Housing | 12/16 | 5/8 | 0.8162 | 35.8800 |
| Depth | Allowance | 12/16 | 6/8 | 0.3813 | 36.0186 |

Both rates must pass, with at most 1 mm drift disagreement.
Maximum drift is 1.465 mm of 8. The largest clock
difference is 0.857 mm. Shaft and slide peak at 25.89 and
27.12 mm/s of 40. Stored wrist torque reaches
2.928 N m. The limiting events are elsewhere.

## Same hardware and household start, different inputs

Compare both builds with housing, restricting to unload.
Match the physical configuration and seed exactly across
[M](loadprofile.md), E and A, allowing the mode, its indices
and the depth diagnostic to differ.

| Unload | Both clocks pass | Least gap (mm) |
|---|---:|---:|
| M · reference | 8/8 | 2.8345 |
| E · tracking | 3/8 | 1.3395 |
| A · synthetic depth | 3/8 | 0.3813 |

All eight corresponding load pairs pass for each mode.
E updates the plate pose from the simulated state at rack
withdrawal. Its center error at this update is zero, yet
some carries fail. For E 139 with housing, X adjustment
changes from −8.735 to −1.331 mm as integration changes
from 4 to 8 kHz. The minimum distance changes from
5.804 to 1.339 mm. The rack motion can change the state
presented to the gripper. Drift agreement cannot establish
clock convergence of the complete transfer.

In A the plate estimate comes from simulated depth.
Adding the housing to assembly changes at least one
center correction component in nine of 16 A rows.
A 154 at 4 kHz with housing has a 3.863 mm center error
and 0.816 mm gap. E 150 at the same start leaves 1.816 mm.
Do not assign the entire A change to the mechanical envelope
or isolate a sensor cause from this comparison alone.

## The first flag and the later peak

All 13 gap misses are near the front lower edge at X = 121.4,
Z = −26 mm, 69.501 to 69.646 s from start. The minimum
lower bound is 0.3813 mm. Even the largest upper bound of
the misses is 1.9300 mm. All are positive distances and all
miss the modeling requirement. No recorded guide load.
The lower and upper bounds bracket sampled configurations
to 10 µm, with no interpolation guarantee between steps.
Try a two-height cover on the complete recorded poses.
A 1 mm trim cannot recover even 2 mm at the worst pose.

In all 128 trials the maximum spring load occurs between
finger closure and start of door motion on the final handle
grasp. M1 at 240 mm with added mass exceeds 36 N on E 150
and A 154 at both rates. The spring flag is recorded at
cycle completion. Use the separately recorded peak time.

| Input | Clock (kHz) | Peak (N) | Peak time (s) | Above 36 N (ms) |
|---|---:|---:|---:|---:|
| E 150 | 4 | 36.0252 | 118.9330 | 8.250 |
| E 150 | 8 | 36.0286 | 118.9429 | 9.375 |
| A 154 | 4 | 36.0186 | 118.9030 | 6.500 |
| A 154 | 8 | 36.0168 | 118.9129 | 6.125 |

Lower the cap only on the closing handle grip. Keep
the plate force, release timing, drive and thresholds
fixed. Repeat with a fitted pin cartridge. Neither change
addresses the size of the enclosure.

## Reproduction

Run `python -m scripts.clear_report`. Inspect [128 observations](plateguard.csv),
[64 matched modes](platemodes.csv) and [15 failed cycles](platefails.csv).
The earlier M results are retained separately. Attempts
interrupted before completion are identified in the ledger.

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [widerack](configs/widerack.json) | [1](runs/widerack.0000.jsonl) · [2](runs/widerack.0001.jsonl) | 16 | 16 | 0 | 6 |
| [plateguard](configs/plateguard.json) | [1](runs/plateguard.0000.jsonl) · [2](runs/plateguard.0001.jsonl) · [3](runs/plateguard.0002.jsonl) · [4](runs/plateguard.0003.jsonl) · [5](runs/plateguard.0004.jsonl) · [6](runs/plateguard.0005.jsonl) · [7](runs/plateguard.0006.jsonl) · [8](runs/plateguard.0007.jsonl) · [9](runs/plateguard.0008.jsonl) · [10](runs/plateguard.0009.jsonl) · [11](runs/plateguard.0010.jsonl) · [12](runs/plateguard.0011.jsonl) · [13](runs/plateguard.0012.jsonl) | 112 | 97 | 0 | 21 |
