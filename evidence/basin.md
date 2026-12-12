# Wet-grip proxy with measured rim clearance

The lighter passive brush cleared the previous overload control.
Its first fresh evaluation still had two contacts with the sink rim.
The revised layout cleared 100 fresh simulated starts per mode.
Both sets use fixed palms and the previous 104 mm rectangular jaws.
The later adjacent-link audit F28a found penetration at this wrist
on related motions. Use the gaps to compare the cell layouts only.
Treat wet friction, fluid exposure and cleaning as unvalidated.

![Gaps and brush peaks](figures/basin.svg)

## F17f and h · two fresh sets

| Route | M with 95% CI | E with 95% CI | A with 95% CI | A extra images | Interventions |
|---|---:|---:|---:|---:|---:|
| [Initial positions](configs/washmass.json) | 99/100 (94.6%–99.8%) | 99/100 (94.6%–99.8%) | 100/100 (96.3%–100.0%) | 0 | 0 |
| [Moved stations](configs/rimgate.json) | 100/100 (96.3%–100.0%) | 100/100 (96.3%–100.0%) | 100/100 (96.3%–100.0%) | 0 | 0 |

Intervals are Wilson 95% intervals for one mode and route.
A repeated image is counted separately. There is only one
attempted chore per start and mode. Each triplet has identical
scenario inputs apart from mode and exactly equal model hashes.
These paired trials do not triple the number of independent starts.
Interrupted records outside the scored attempts total 5.
No excluded failures. P and F below follow M, E, A in that order.

| Route | PPP | PPF | PFP | PFF | FPP | FPF | FFP | FFF |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Initial positions | 99 | 0 | 0 | 0 | 0 | 0 | 1 | 0 |
| Moved stations | 100 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |

| Route | Failed attempt | Seed | First flag s | All flags | Matched interpretation |
|---|---|---:|---:|---|---|
| Initial positions | [washmass-0067-951777b4](runs/washmass.0000.jsonl) | 39067 | 35.120 | support | reference or mechanics |
| Initial positions | [washmass-0167-91977e60](runs/washmass.0001.jsonl) | 39067 | 35.165 | support | reference or mechanics |

M receives the known start. E adds actuator errors and delayed feedback.
A estimates pose from a calibrated camera. Each starts with a single
staged disc and uses an existing valve and two added passive brush
rails. Moving mass per rail is a uniform 45.95–56.17 g assumption.
The valve does not simulate fluid dynamics. A brush path or flow
exposure score cannot establish cleanliness.

## F17g · same input, one geometric change

Move spray and rinse pose 17 mm toward the back of the basin.
Move brushes, supports and scrubbing pose 28 mm back so the disc
can pass the idle brushes. At the integration rate check the swept
projection at low height. Require 8 mm to both rims and the idle
brush during rinse. Earlier F17f had no such margin check. Initial
implementation stopped before scoring three dispatches owing to
a variable-name collision. The corrected runner used identical
settings. All three interruptions are linked below.

| Geometry | Passed | Min front mm | Min rear mm | Min idle mm | Max force N |
|---|---:|---:|---:|---:|---:|
| Original | 6/12 | -0.209 | 66.166 | 6.314 | 7.265 |
| Moved | 12/12 | 16.830 | 38.066 | 17.304 | 10.174 |

Both 240 mm settings, 39067 and 39001, lost all modes under
the new margin check at the original positions. Actual contact
on 39067 started at 35.120 s in M and 35.165 s in E. The A
run on that seed missed the margin without registering contact.
Do not reinterpret that pass under the original protocol.

## Fresh F17h margins

Minima across the low approach and transfer, worst peak from 1 ms
samples, worst slip and lowest coverage across both faces. Each
row has 50 physical starts.

| Size | Mode | Pass | Front mm | Rear mm | Idle mm | N | Slip mm | Wash | Rinse | Slowest s |
|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 220 | M | 50/50 | 26.65 | 46.53 | 26.10 | 5.062 | 6.65 | 92.49% | 91.63% | 51.13 |
| 220 | E | 50/50 | 26.44 | 46.46 | 25.82 | 5.407 | 7.28 | 92.42% | 91.63% | 51.13 |
| 220 | A | 50/50 | 26.76 | 44.65 | 24.52 | 5.450 | 7.39 | 92.49% | 91.63% | 51.13 |
| 240 | M | 50/50 | 16.88 | 37.39 | 16.39 | 8.560 | 7.40 | 93.42% | 92.02% | 52.24 |
| 240 | E | 50/50 | 17.18 | 36.91 | 16.19 | 12.085 | 7.84 | 93.42% | 92.02% | 52.24 |
| 240 | A | 50/50 | 17.18 | 35.71 | 14.67 | 12.641 | 7.87 | 93.36% | 91.97% | 52.24 |

Smallest margin on rimgate-0259-8bc1d728. Measure installed rail spacing,
available travel and wet mass before testing an unbreakable article.
The next comparison changes the palm and forearm. Repeat the
geometry screen on any revision.

[Initial force study](kitchen.md) · [measurements](basin.csv) ·
[protocol](../paper/experiments.md). Rebuild with `python -m scripts.basin_report`.

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [washmass](configs/washmass.json) | [1](runs/washmass.0000.jsonl) · [2](runs/washmass.0001.jsonl) · [3](runs/washmass.0002.jsonl) | 300 | 298 | 0 | 0 |
| [rimretry](configs/rimretry.json) | [1](runs/rimretry.0000.jsonl) | 24 | 18 | 0 | 0 |
| [rimgate](configs/rimgate.json) | [1](runs/rimgate.0000.jsonl) · [2](runs/rimgate.0001.jsonl) · [3](runs/rimgate.0002.jsonl) · [4](runs/rimgate.0003.jsonl) | 300 | 300 | 0 | 5 |
| [rimspace](configs/rimspace.json) | [1](runs/rimspace.0000.jsonl) | 0 | 0 | 0 | 3 |
