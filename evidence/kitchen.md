# Kitchen trials with registered starts

A retimed approach cleared all counter, loading and unloading
screens. The tightest loading example left just 0.79 mm to the
15 mm longitudinal error limit during withdrawal. The second sink
evaluation exposed a brief front brush overload. These are simulation
results for one fixed work cell per chore. A person has installed
the fixtures and staged each article. Navigation is outside scope here.

![Clearance and approach](figures/kitchen.svg)

## Paired holdouts

M uses accurate state and reference tracking, E adds motor and
communication errors, A uses simulated depth and local feedback.
Each row has 100 new physical draws in each of the three modes.
The two counter rows have different gates. The two wash rows
differ in what is visible to the camera. Keep them separate.

| Route | M with 95% CI | E with 95% CI | A with 95% CI | A extra images | Interventions |
|---|---:|---:|---:|---:|---:|
| [Counter v1](configs/padeval.json) | 100/100 (96.3%–100.0%) | 100/100 (96.3%–100.0%) | 100/100 (96.3%–100.0%) | 0 | 0 |
| [Counter 1.7 s](configs/padcheck.json) | 100/100 (96.3%–100.0%) | 100/100 (96.3%–100.0%) | 100/100 (96.3%–100.0%) | 0 | 0 |
| [Load](configs/loadcheck.json) | 100/100 (96.3%–100.0%) | 100/100 (96.3%–100.0%) | 100/100 (96.3%–100.0%) | 1 | 0 |
| [Unload](configs/unloadcheck.json) | 100/100 (96.3%–100.0%) | 100/100 (96.3%–100.0%) | 100/100 (96.3%–100.0%) | 0 | 0 |
| [Wash v1](configs/washcheck.json) | 100/100 (96.3%–100.0%) | 100/100 (96.3%–100.0%) | 100/100 (96.3%–100.0%) | 0 | 0 |
| [Wash v2](configs/washview.json) | 100/100 (96.3%–100.0%) | 99/100 (94.6%–99.8%) | 99/100 (94.6%–99.8%) | 0 | 0 |

Intervals are Wilson 95% intervals for one mode and route.
A repeated image is counted separately. There is only one
attempted chore per start and mode. Each triplet has identical
scenario inputs apart from mode and exactly equal model hashes.
These paired trials do not triple the number of independent starts.
Interrupted records outside the scored attempts total 0.
No excluded failures. P and F below follow M, E, A in that order.

| Route | PPP | PPF | PFP | PFF | FPP | FPF | FFP | FFF |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Counter v1 | 100 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| Counter 1.7 s | 100 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| Load | 100 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| Unload | 100 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| Wash v1 | 100 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| Wash v2 | 99 | 0 | 0 | 1 | 0 | 0 | 0 | 0 |
| Route | Failed attempt | Seed | First flag s | All flags | Matched interpretation |
|---|---|---:|---:|---|---|
| Wash v2 | [washview-0117-3b2c80eb](runs/washview.0001.jsonl) | 38017 | 11.720 | brush_peak | feedback or dynamic sensitivity |
| Wash v2 | [washview-0217-5b040eb8](runs/washview.0002.jsonl) | 38017 | 11.715 | brush_peak | feedback or dynamic sensitivity |

See [1,800 compact holdout rows](kitchen.csv), [protocol](../paper/experiments.md)
and [edit decisions](../video/edit.md). No performance estimate
pools pilot, fault, retimed or repeated recordings. All M, E and
A triplets share a start. A new observation counts as a retry.

## Countertop pressure and the open-hand approach

The camera fits the surface, post and cup and vetoes extra obstacles.
A segmented pad is picked up, moved against a 610 or 660 mm deep
strip and parked. The five pilots per mode cleared the original
gates. The first 100 starts per mode omitted the approach speed gate.
They remain Counter v1. Rescoring new runs from the pilot starts
with a 120 mm/s descent limit exposes a violation in the first
second. Extending that reach by 0.7 s removed all 15 violations.

| Descent s | Pass | Fastest approach mm/s | Fastest later mm/s | Minimum area |
|---:|---:|---:|---:|---:|
| 1.0 | 0/15 | 165.2 | 8.3 | 96.44% |
| 1.7 | 15/15 | 95.1 | 10.8 | 96.44% |

Counter 1.7 s uses new starts. Report minima across all modes by
depth. Loaded cells require travel under pressure in the 7–13 N
band. Edges and corners retain the F5 definitions. Cup clearance
uses the smaller of backing and arm distances.

| Depth mm | M · E · A | Area | Edge | Worst corner | In band | Cup clearance mm | Cup motion mm | Parking mm |
|---:|---|---:|---:|---:|---:|---:|---:|---:|
| 610 | 49/49 · 49/49 · 49/49 | 95.77% | 91.71% | 83.33% | 97.82% | 11.92 | 0.190 | 12.75 |
| 660 | 51/51 · 51/51 · 51/51 | 96.06% | 91.89% | 80.56% | 97.43% | 12.16 | 0.190 | 12.65 |

The worst peak over the five-sample averaging window was 13.66 N.
Maximum approach speed 97.71 mm/s, subsequent
descent 10.63 mm/s. The highest estimated
cup center error in A was 3.71 mm.
One lost frame recovered. Two lost views, extra clutter, an unsuitable
cup position or missing post support prevented motion. See the
[regenerated depth pair](kitchen-views.json). No liquid, food,
soil transfer or measured cleanliness. Force is a surface-load proxy.

## One disc per closed-to-closed cycle

Use the [manual handle sleeves, single protected lane and V tray](../design/appliance.md).
The gripper opens the door, pulls the basket, transfers a free disc,
returns the basket and closes the door. The A controller checks six
poses with the station camera. The 36 static observations and 24
integrated pilot cycles passed. Static arrangements only exercise
the estimator. They never contribute a successful cycle.

The original softdish dispatch stopped on a software error. See
[interrupted records](runs/softdish.0000.jsonl). All sixteen cases
ran on the corrected revision. Unchanged fast paths failed the new
descent gate. The remaining 12 retimed motions passed. Maxima below
are measured across both lifts on those 16 trials, in mm/s.

| Timing | Open | Pull | Transfer | Push | Close | Transit |
|---|---:|---:|---:|---:|---:|---:|
| Original | 100.33 | 0.69 | 157.01 | 0.69 | 131.65 | 163.92 |
| Retimed | 97.00 | 0.75 | 97.49 | 0.72 | 97.37 | 97.51 |

Worst cases across modes for each direction and nominal wet mass.
Placement is the maximum absolute x/y/z excursion over the last 0.25 s
of the transfer. Impact and descent are measured independently.
Gaps count unseated 5 ms samples in that window.

| Move | g | M · E · A | Placement mm | Gaps | Impact mm/s | Down mm/s | Slip mm | A center error mm | Time s |
|---|---:|---|---|---:|---:|---:|---:|---:|---:|
| Load | 250 | 50/50 · 50/50 · 50/50 | 14.21 / 1.49 / 0.01 | 0 | 27.1 | 101.1 | 6.75 | 4.80 | 113.6 |
| Load | 600 | 50/50 · 50/50 · 50/50 | 12.74 / 1.31 / 0.01 | 0 | 19.4 | 102.8 | 3.64 | 3.70 | 113.6 |
| Unload | 250 | 50/50 · 50/50 · 50/50 | 11.78 / 1.02 / 1.73 | 0 | 38.6 | 101.0 | 7.14 | 4.33 | 116.4 |
| Unload | 600 | 50/50 · 50/50 · 50/50 | 6.61 / 0.94 / 0.95 | 0 | 26.5 | 100.4 | 2.67 | 5.49 | 116.4 |

loadcheck-0299-5be2c8e7 took another frame after dooropen (size). The second reading passed before the next motion.

Both 220 and 240 mm discs start upright. No test here covers a
bowl, glass, sharp utensil, another dishwasher, a preloaded rack
or a wet household object with measured friction. The camera
verification is specific to calibrated objects and known trays.

## Sink contact and valve control

A plate starts in a V support. The gripper lifts it through two
brush strokes, moves it into the spray region and seats it in a
second support. Another hand operates a normally closed valve.
The brush percentage measures swept distance under qualifying
contact. Rinse measures geometric exposure while the valve is open.
Water, bristle wear and soil removal are unvalidated.

| Version | g | M · E · A | Minimum wash | Minimum rinse | Brush peak N | Button N | Max duty ratio | Seat gaps |
|---|---:|---|---:|---:|---:|---:|---:|---:|
| Initial | 250 | 50/50 · 50/50 · 50/50 | 92.09% | 91.63% | 8.938 | 14.16 | 0.567 | 0 |
| Initial | 600 | 50/50 · 50/50 · 50/50 | 93.36% | 92.02% | 14.433 | 14.23 | 0.610 | 0 |
| Overlay isolated | 250 | 50/50 · 50/50 · 50/50 | 92.22% | 91.63% | 9.138 | 13.96 | 0.566 | 0 |
| Overlay isolated | 600 | 50/50 · 49/50 · 49/50 | 93.47% | 92.08% | 16.820 | 13.51 | 0.609 | 0 |
| Light pilot | 250 | 3/3 · 3/3 · 3/3 | 92.42% | 91.63% | 4.831 | 11.52 | 0.563 | 0 |
| Light pilot | 600 | 3/3 · 3/3 · 3/3 | 93.47% | 92.02% | 11.743 | 11.23 | 0.603 | 0 |

The first 18 pilots passed. In the dedicated fault group, one lost
image recovered, two lost images and a full destination inhibited
the start, and missing valve contact stopped motion. The same
decisions held for the light pilot. None of the stops is a completed
chore. [Continuous sources](clips.json) retain the valve stop.

The first recorded washcheck median had a different endpoint image
digest. A graphics-only spray volume was visible to depth rays in
the unfilmed run. All scalar scores agreed. Isolating the volume
from both sensor paths restored exact agreement on the two paired
[recording controls](kitchen-views.json). Wash v2 uses the corrected
observation with fresh seeds. The overload occurs in E as well as A.
M had known state, the same geometry and a lower peak.

### Why change the moving mass?

On 38017 E, the highest sampled 5 ms reading was 9.71 N. The integration
loop measured 16.82 N, spending 2 ms above the 15 N limit. A time
average would also miss the overload. The six-way comparison below
uses identical starts, reporting worst front peaks in N over all
three modes at both step sizes. Force duration, impulse, coverage
and handoff measurements are in the [shock records](runs/washshock.0000.jsonl).

| Change | 1 ms | 0.5 ms | 5 ms mean peak N | Peak over-limit ms | Minimum wash | Longest cycle s | Pass |
|---|---:|---:|---:|---:|---:|---:|---:|
| Control | 16.820 | 16.776 | 9.57 | 2.0 | 93.47% | 52.24 | 2/6 |
| 75% spring | 16.820 | 16.776 | 9.55 | 2.0 | 93.36% | 52.24 | 2/6 |
| 80 mm/s | 13.955 | 13.626 | 7.95 | 0.0 | 93.47% | 57.85 | 6/6 |
| 46% moving mass | 11.743 | 11.695 | 6.30 | 0.0 | 93.47% | 52.24 | 6/6 |
| 9 ms contact | 10.275 | 10.159 | 8.69 | 0.0 | 93.42% | 52.24 | 6/6 |
| 46% mass + 75% spring | 11.743 | 11.695 | 6.16 | 0.0 | 93.42% | 52.24 | 6/6 |

Changing spring rate alone left the peak unchanged. Reducing
moving mass to 51.06 g preserved the cycle time and contact model.
On six selected starts, three modes, the peak stayed at or below
11.743 N. The 9 ms contact alternative tests a numerical assumption
that would need physical indentation data. Require fresh starts, a
weighed wet assembly and sufficient clearance during rinsing.

## Pilot dispatches and reproduction

The first dishwasher dispatch retained 5 interruptions.
The [failed input](configs/softdish.json) and softretry have identical
case lists. No censored completed runs. The controls, holdouts and
recordings below retain their own revisions. Run after sourcing
`scripts/env.sh`. The example replays a brush overload.

```sh
python -m robot.run replay washview-0117-3b2c80eb
python -m scripts.kitchen_report
```

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [padeval](configs/padeval.json) | [1](runs/padeval.0000.jsonl) · [2](runs/padeval.0001.jsonl) · [3](runs/padeval.0002.jsonl) | 300 | 300 | 0 | 0 |
| [padcheck](configs/padcheck.json) | [1](runs/padcheck.0000.jsonl) · [2](runs/padcheck.0001.jsonl) · [3](runs/padcheck.0002.jsonl) | 300 | 300 | 0 | 0 |
| [loadcheck](configs/loadcheck.json) | [1](runs/loadcheck.0000.jsonl) · [2](runs/loadcheck.0001.jsonl) · [3](runs/loadcheck.0002.jsonl) | 300 | 300 | 0 | 0 |
| [unloadcheck](configs/unloadcheck.json) | [1](runs/unloadcheck.0000.jsonl) · [2](runs/unloadcheck.0001.jsonl) · [3](runs/unloadcheck.0002.jsonl) | 300 | 300 | 0 | 0 |
| [washcheck](configs/washcheck.json) | [1](runs/washcheck.0000.jsonl) · [2](runs/washcheck.0001.jsonl) · [3](runs/washcheck.0002.jsonl) | 300 | 300 | 0 | 0 |
| [washview](configs/washview.json) | [1](runs/washview.0000.jsonl) · [2](runs/washview.0001.jsonl) · [3](runs/washview.0002.jsonl) | 300 | 298 | 0 | 0 |
| [padpilot](configs/padpilot.json) | [1](runs/padpilot.0000.jsonl) | 15 | 15 | 0 | 0 |
| [padslow](configs/padslow.json) | [1](runs/padslow.0000.jsonl) | 30 | 15 | 0 | 0 |
| [counterfault](configs/counterfault.json) | [1](runs/counterfault.0000.jsonl) | 5 | 1 | 0 | 0 |
| [softretry](configs/softretry.json) | [1](runs/softretry.0000.jsonl) | 16 | 12 | 0 | 0 |
| [sight](configs/sight.json) | [1](runs/sight.0000.jsonl) | 36 | 36 | 0 | 0 |
| [dishpilot](configs/dishpilot.json) | [1](runs/dishpilot.0000.jsonl) | 24 | 24 | 0 | 0 |
| [washpilot](configs/washpilot.json) | [1](runs/washpilot.0000.jsonl) | 18 | 18 | 0 | 0 |
| [washfault](configs/washfault.json) | [1](runs/washfault.0000.jsonl) | 4 | 1 | 0 | 0 |
| [kitchenfilm](configs/kitchenfilm.json) | [1](runs/kitchenfilm.0000.jsonl) | 5 | 4 | 0 | 0 |
| [basinfilm](configs/basinfilm.json) | [1](runs/basinfilm.0000.jsonl) | 2 | 1 | 0 | 0 |
| [basinplain](configs/basinplain.json) | [1](runs/basinplain.0000.jsonl) | 2 | 1 | 0 | 0 |
| [basinredo](configs/basinredo.json) | [1](runs/basinredo.0000.jsonl) | 2 | 1 | 0 | 0 |
| [washshock](configs/washshock.json) | [1](runs/washshock.0000.jsonl) | 36 | 28 | 0 | 0 |
| [washlight](configs/washlight.json) | [1](runs/washlight.0000.jsonl) | 18 | 18 | 0 | 0 |
| [lightveto](configs/lightveto.json) | [1](runs/lightveto.0000.jsonl) | 4 | 1 | 0 | 0 |
