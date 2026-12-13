# A longer stem trades margin against grip conditions

![Paired changes from 151 to 155 mm](figures/reach.svg)

## F37g · 155 mm working reach across tools and plates

Add 4 mm to each stem and 29.33 g to the whole robot.
Use identical setups and motion targets within each pair.
The 12 pilot unloads at this reach are included once. The
other 228 paths are new. [All matches and differences](reach.csv)
give the original ID for each of the 240 rows. Failures count.
These are reused development starts with two actuator models,
two finger profiles and three observation modes per start.
This sampling cannot estimate success rates in new homes.

Both reference and instrumented runs include actuator limits.
M uses known state, E adds execution and sensor errors, and
A uses the existing synthetic observation pipeline. The same
device configurations and prepared settings as [F34j](loaded.md)
remain. Floor paths use stands and the return stops. Level
and bevel distinguish swivel mop routes. The counter and
kitchen paths use surveyed stations. The dishwasher uses
handle aids. Sink runs still require two trays and fixed rails.

| Task | CPU | 151 mm | 155 mm | M | E | A | Recovered | Lost |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| Stick | 3.3.7 | 96/96 | 96/96 | 32/32 | 32/32 | 32/32 | 0 | 0 |
| Level | 3.3.7 | 24/24 | 24/24 | 8/8 | 8/8 | 8/8 | 0 | 0 |
| Bevel | 3.3.7 | 24/24 | 24/24 | 8/8 | 8/8 | 8/8 | 0 | 0 |
| Counter | 3.3.7 | 24/24 | 24/24 | 8/8 | 8/8 | 8/8 | 0 | 0 |
| Load | 3.3.7 | 24/24 | 24/24 | 8/8 | 8/8 | 8/8 | 0 | 0 |
| Unload | 3.3.7 | 16/24 | 23/24 | 8/8 | 8/8 | 7/8 | 8 | 1 |
| Sink | 4.1.0 | 24/24 | 24/24 | 8/8 | 8/8 | 8/8 | 0 | 0 |

For washes both hands use 4.1.0 and the local brush
substitution from [F37f](wet.md). Do not pool with 3.3.7.
F34j reported the 200 Hz guide gap. The dense bound is
an extra check on the longer hand. Use the common 200 Hz
observation to interpret the change plotted above.

### Maxima at 155 mm across each task

| Task | Slip mm | Spring N | Slide mm/s | Shaft mm/s | Wrist N m | Duty ratio | Min tip mm | Time s |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Stick | 3.128 | 35.512 | 36.897 | 25.688 | 3.605 | 0.572 | 71.309 | 43.750 |
| Level | 7.175 | 34.510 | 21.508 | 25.689 | 4.830 | 0.546 | 54.771 | 45.700 |
| Bevel | 7.583 | 34.542 | 21.538 | 25.704 | 4.718 | 0.528 | 57.110 | 45.700 |
| Counter | 4.616 | 34.883 | 23.013 | 25.602 | 1.927 | 0.537 | 82.026 | 47.200 |
| Load | 5.119 | 35.392 | 22.899 | 25.565 | 2.713 | 0.542 | 82.800 | 133.740 |
| Unload | 6.372 | 35.471 | 28.171 | 25.592 | 2.689 | 0.558 | 85.323 | 136.545 |
| Sink | 5.587 | 34.940 | 31.950 | 25.569 | 2.109 | 0.637 | 87.256 | 56.240 |

Wrist moment is the magnitude at the wrist cut. Duty is the
largest axis RMS divided by its assumed continuous allowance.
An active window in the floor work reaches
0.879. Peak values may occur on different arms and
at different times. Each row below gives the source for the
largest sampled axis effort. Use N and m/s for the lift and
N m and rad/s for rotary axes. These are 200 Hz observations.
Check the unobserved peaks, joint velocity under load and paired
motor sharing before translating a pass to a build decision.

| Axis | Max effort attempt | Effort | Assumed peak | Speed | Assumed speed | Duty |
|---|---|---:|---:|---:|---:|---:|
| Lift | reachrack-0028-4d58f115 | 71.8605 | 106 | 0.1644 | 0.18 | 0.5900 |
| Shoulder | reachtools-0093-16d637f0 | 8.1203 | 10.2 | 1.4292 | 1.8 | 0.2964 |
| Elbow | reachtools-0153-cdc2b5c2 | 7.9494 | 10.2 | 1.4177 | 1.8 | 0.2691 |
| Yaw | reachtools-0029-11bf6ebf | 3.2297 | 4 | 1.9035 | 2.75 | 0.5218 |
| Pitch | reachtools-0048-bac17608 | 4.9267 | 5 | 1.2448 | 1.65 | 0.6366 |
| Roll | reachtools-0029-11bf6ebf | 3.4510 | 4 | 1.4132 | 2.75 | 0.5560 |

### Dishwasher and plate support

The minimum dense lower bound is over all integration samples
of the plate transfer. The associated upper bound uses two
points on the bodies. Recompute the closest-pose geometry
in the recorded guide frame and retain bracket width in the CSV.
Over 4,757,280 samples the maximum bracket width is
9.981 µm. The largest measured guide force is
0.000 N. Small positive distances can still fail.
P05 uses measured forces on the two jaws, friction and weight.
The minimum shown is across paths, with a 1.5 lower gate.

| Task | Hand | Pass | Min gap mm | Min P05 | Worst slip mm | Peak pad N |
|---|---|---:|---:|---:|---:|---:|
| Load | Full | 12/12 | 7.9114 | 2.995 | 0.97 | 35.02 |
| Load | Step | 12/12 | 7.0322 | 3.141 | 5.12 | 35.08 |
| Unload | Full | 11/12 | 1.6184 | 2.628 | 1.19 | 34.64 |
| Unload | Step | 12/12 | 3.1440 | 2.762 | 6.37 | 34.82 |
| Sink | Full | 12/12 | — | 2.658 | 3.14 | 34.30 |
| Sink | Step | 12/12 | — | 2.810 | 5.59 | 34.45 |

### Negative results and controls

* reachrack-0033-5d6e073a matched to loadedhand-0153-297b419d (A, Full, M6)
  failed guide_clearance gap_margin with slip 1.192 mm.
  Gap is 1.6184–1.6197 mm at the transfer minimum.

In the sink the plate center changes by up to
0.409 mm at the end. All 24 release traces include
new load after first clearing, 5–18 returns.
The maximum later load rises to 13.716 N on reachsink-0019-36c8a5a1.
Time-step agreement remains open. Check the face and spring
through withdrawal on the new reach before changing the drive.

The longer hand helps many near misses but still leaves the
guide too close on the second unload. Test 159 mm separately
from changing rim height. The [wrist audit](wrist.md) confirmed
that the upper pitch drive clips on both mop routes. The stepped
profile retains a narrow front for cloth and a broad heel.
Test loaded cloth with the same moving mass and both motors.

Reproduce with `python -m scripts.reach_report`.

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [loadedhand](configs/loadedhand.json) | [1](runs/loadedhand.0000.jsonl) · [2](runs/loadedhand.0001.jsonl) · [3](runs/loadedhand.0002.jsonl) · [4](runs/loadedhand.0003.jsonl) · [5](runs/loadedhand.0004.jsonl) · [6](runs/loadedhand.0005.jsonl) · [7](runs/loadedhand.0006.jsonl) · [8](runs/loadedhand.0007.jsonl) | 240 | 228 | 0 | 15 |
| [wetlocal](configs/wetlocal.json) | [1](runs/wetlocal.0000.jsonl) | 24 | 24 | 0 | 0 |
| [stempilot](configs/stempilot.json) | [1](runs/stempilot.0000.jsonl) · [2](runs/stempilot.0001.jsonl) · [3](runs/stempilot.0002.jsonl) | 36 | 30 | 0 | 14 |
| [reachtools](configs/reachtools.json) | [1](runs/reachtools.0000.jsonl) · [2](runs/reachtools.0001.jsonl) · [3](runs/reachtools.0002.jsonl) · [4](runs/reachtools.0003.jsonl) | 168 | 168 | 0 | 14 |
| [reachrack](configs/reachrack.json) | [1](runs/reachrack.0000.jsonl) · [2](runs/reachrack.0001.jsonl) · [3](runs/reachrack.0002.jsonl) | 36 | 35 | 0 | 17 |
| [reachsink](configs/reachsink.json) | [1](runs/reachsink.0000.jsonl) | 24 | 24 | 0 | 5 |
