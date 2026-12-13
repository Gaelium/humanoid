# Where did the rack pickup move?

F40g · A moving lower rack, one supported 220 mm plate, the full
robot and the existing door and bar aids. These 24 prefixes stop
before pickup. All finish both stages. None counts as a transfer.

The original plate moves from −8.74 to +15.74 mm in X at the
observation as the clock changes. The rack itself varies by
only 0.017 mm. The simulated camera adds up to
0.902074 mm of error in these starts.
The largest rolling length is the only hypothesis meeting the
1 mm position agreement check across all three rates. This
observation gives no reason to assign it to a real dishwasher.

![Split between rack movement and plate motion](figures/outbound.svg)

## Decompose the adjustment

Use X relative to the nominal pickup origin. For tracking E and
synthetic depth A the underlying state traces and contact counts
are identical at all 12 matched conditions. The difference in the
last column is from sensing. The camera only informs the next
motion. For each record X adjustment equals rack error plus
relative plate offset plus sensor error to within
0.000001 mm using the rounded fields.

| Law | kHz | Rack mm | Relative mm | True X mm | Depth error mm | Depth X mm |
|---|---:|---:|---:|---:|---:|---:|
| 4D original | 4 | 2.789 | -11.525 | -8.735 | -0.902 | -9.637 |
| 4D original | 8 | 2.772 | -4.103 | -1.331 | 0.135 | -1.195 |
| 4D original | 16 | 2.787 | 12.948 | 15.735 | 0.639 | 16.374 |
| 6D zero input | 4 | 2.788 | -11.082 | -8.294 | 0.740 | -7.554 |
| 6D zero input | 8 | 2.782 | 10.415 | 13.197 | 0.259 | 13.457 |
| 6D zero input | 16 | 2.788 | 12.226 | 15.015 | 0.476 | 15.491 |
| 6D 0.10 mm | 4 | 2.777 | -11.412 | -8.635 | -0.288 | -8.923 |
| 6D 0.10 mm | 8 | 2.762 | -0.785 | 1.977 | -0.357 | 1.620 |
| 6D 0.10 mm | 16 | 2.786 | -12.605 | -9.819 | -0.602 | -10.421 |
| 6D 0.50 mm | 4 | 2.786 | -6.111 | -3.325 | 0.108 | -3.217 |
| 6D 0.50 mm | 8 | 2.787 | -5.973 | -3.186 | 0.503 | -2.683 |
| 6D 0.50 mm | 16 | 2.788 | -6.158 | -3.369 | 0.516 | -2.853 |

## Clock and contact sensitivity

Each prefix matches the original start, mass and controller.
The six original-law cases also reproduce the complete asset hash,
adjustment, both stage results and any depth frame hash from F40c.
The repeated laws keep tangential and torsional friction fixed.
All sampled active deck and stop contacts have the requested
[MuJoCo dimension](https://mujoco.readthedocs.io/en/3.3.7/computation/index.html).
In 4D the stored 0.10 mm rolling slot is inactive. In 6D, entering
zero gives 0.010 mm in active contacts. The other two lengths
appear unchanged. Zero input is a joint test of the added contact
directions and coefficient floor.

| Contact | True X range mm | Relative range mm | Rack range mm | First 1 mm split | Within 1 mm at check |
|---|---:|---:|---:|---:|---|
| 4D original | 24.470 | 24.473 | 0.017 | 36.25 s | No |
| 6D zero input | 23.309 | 23.308 | 0.007 | 36.29 s | No |
| 6D 0.10 mm | 11.796 | 11.820 | 0.024 | 36.76 s | No |
| 6D 0.50 mm | 0.183 | 0.185 | 0.002 | None | Yes |

Across laws the true position spans 5.411, 16.383, 25.554 mm
at 4, 8 and 16 kHz respectively. All times use the recorded 50 ms
grid before 30 s and 10 ms thereafter. The motion command starts
at 34.22 s. Rack movement first exceeds 0.10 mm at 34.55 s.
Before the command all compared relative positions differ by ≤0.038286 mm.
The first 1 mm differences at 36.25–39.95 s are all after first
stop contact. This sequence alone cannot attribute the split to
a particular impact, collision law or perturbation.

On sampled deck-only contacts moving at least 1 mm/s relative to
the rack, the largest per-run median absolute difference between
relative X speed and radius times pitch rate is 0.0103 mm/s.
That proxy is consistent with substantial rolling. Tilt and contact
point changes can bias it. The peak difference includes the stops.
Counts describe active contact points at the sampled times, not
the number of impacts.

## Next discriminating measurement

Keep the earlier return decisions. Compare different slide and
rolling laws on the same prescribed rack history. A real test
should track a marked unbreakable plate and its rack separately
during an ordinary manual withdrawal. Include free roll before
contact and direction reversal after the first stop. Measure
repeat variation and the actual supports. Do not select the
simulator coefficient by whether pickup succeeds.

```bash
python -m robot.run replay outbound-0000-d4b15116
python -m robot.run replay outbound-0020-a187f1bb
python -m scripts.roll_report
```

[Each observation](outbound.csv) · [All rate pairs](rollpairs.csv) ·
[Sensitivity ranges](rollrange.csv) · [Observer](../robot/rack_observation.py)

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [covercheck](configs/covercheck.json) | [1](runs/covercheck.0000.jsonl) · [2](runs/covercheck.0001.jsonl) · [3](runs/covercheck.0002.jsonl) · [4](runs/covercheck.0003.jsonl) · [5](runs/covercheck.0004.jsonl) · [6](runs/covercheck.0005.jsonl) · [7](runs/covercheck.0006.jsonl) | 48 | 29 | 0 | 11 |
| [outbound](configs/outbound.json) | [1](runs/outbound.0000.jsonl) · [2](runs/outbound.0001.jsonl) · [3](runs/outbound.0002.jsonl) · [4](runs/outbound.0003.jsonl) · [5](runs/outbound.0004.jsonl) | 24 | 24 | 0 | 5 |
