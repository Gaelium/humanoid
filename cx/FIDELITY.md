# Reality checks that affect the household robot

Use roughly one development hour in five for empirical checks. Keep
the integrated Codex/Fable action and recovery panels primary. Preserve
the original public tasks, sealed evaluations, reference engines and
all numerical vetoes. No measurement in this note comes from a built
robot. Do not move, power, buy or print anything for this comparison.

## Can the hand get past the handle?

[Calli et al., YCB, Table I](https://people.eecs.berkeley.edu/~pabbeel/papers/2015-ICAR-YCB-object-set.pdf#page=4)
list a metal mug of 118 g with dimensions 80 × 82 mm. They also
list a 30 g spoon, 14 × 20 × 195 mm. These figures do not specify
a mug handle envelope or the straight portion of the spoon handle.
Those two missing sections matter more to a collision check than
total length. Keep them in the [measurement priorities](../hardware/cx_gripper/MEASURE.md).

The [G8 development mug](MUG_PREDICTION.md) weighs 245 g in
simulation. It has a 74 mm foot, 16 wall boxes reaching 89 mm
in height, and a 6 mm radius capsule handle. Its maximum wall
diameter over headings is 2√(37² + 7.35976²) = 75.45 mm.
The handle reaches 86 mm from the axis. Along its direction the
full projection is 37 + 86 = **123 mm**, 19 mm beyond full travel.
An approach around the body must account for height and handle
heading. A body-only cylinder misses that failure. The source is
the frozen cxrigid04 fixture with SHA-256
`5415fc0f19b4494226633c1075a6f0d42555b17289ca04b8a7dd471daf0194d9`.

For parallel jaws centered on that mug and overlapping the entire
handle height, its projected half-width on an opening axis at angle
θ to the handle is at most max(37.725, 80|cos θ| + 6) mm. The
second term comes directly from the outermost capsule endpoint.
The acute angle must exceed 60° at 92 mm and 54.90° at 104 mm
for strictly positive clearance. A finite toe may bypass the handle.
These conservative whole-object projections cannot prove an actual
approach is infeasible. Keep the complete shape and wrist checks.

### Reading the [unpowered comparator](../hardware/cx_gripper/README.md)

Take 80 mm as an example transverse section only. The YCB table
does not establish which direction or section to use. For a centered
approach, the distance inside each jaw is half the difference between
opening and body width. Add the active thickness to obtain the
outer footprint per side. Both neighboring gaps must exceed that
footprint throughout approach and withdrawal.

| Opening | Free inside per side | Outside the body at 16 mm heel | At 4 mm toe |
|---|---:|---:|---:|
| 36 mm | Cannot enter | — | — |
| 92 mm | 6 mm | 22 mm | 10 mm |
| 104 mm | 12 mm | 28 mm | 16 mm |

A larger opening helps centering but costs outer space. For measured
widths from d₀ to d₁, use the smaller guaranteed side gap L, active
thickness t, worst absolute opening error b and allowed lateral
miscentering e. A nominal centered opening g for this cross section
must satisfy both strict bounds

```
d₁ + b + 2e < g < d₀ − b + 2(L − t − e)
g ≤ 104 mm
```

If the interval is empty, change the approach or section before
changing the drive. If both 92 and 104 mm fit, maximize the smaller
of inner and outer spare space after uncertainty. Repeat for every
occupied section, including spans, handle and return motion.
Use the real minimum travel if measured below nominal. A 12 mm
toe flat cannot stand in for a 44 mm heel or prove grip stability.
Retain the 160 mm palm, 164 mm carrier and unresolved guide load.

## Should the controller move on a contact prediction?

The [bounded push comparison](CONTACT_TRANSFER.md) tests the
simulator against real repeated outcomes on four surfaces. It has
no free tuning parameters after registration. Keep later camera
confirmation until both model credibility and closed-loop recovery
are demonstrated. Never apply the steel slider coefficients to
ceramic, cloth or an elastomer finger.

## What would validate the small garment margin?

[Blanco-Mulero et al., equations 2–3](https://arxiv.org/pdf/2310.09543#page=4)
compare simulated vertices to observed cloth points using the mean
and maximum of nearest-neighbor Manhattan distances. They separate
motion before contact from surface interaction. Their grippers and
fabrics differ from ours. Use that split for future registered data.
A distance to a surface can stay small even as material slides along
it. The [short-garment result](CUFF_LIFT.md) leaves about 0.30 mm
under the 12 mm slip gate. Neither the metric nor this margin
establishes physical reliability.

First record uncertainties in cuff size, relaxed thickness, layers,
seam position, fabric identity and dry mass from existing information.
A later authorized validation would require independent tracking of
the jaws and the **same material landmarks** through closure, lift,
hold and release. Compare in the pad frame, retain occlusions, report
repeat dispersion and registration error, and report free motion,
contact and post-release separately. Use whole-surface distances for
shape and the tracked patch for slip. Never substitute a changing
nearest point for a retained material point. A measurement interval
crossing 12 mm leaves the slip decision unresolved.

## Which recorded grips depend on the width of the pad?

The [contact check](CONTACT_SPAN.md) used 2,921 recorded poses
from all eight integrated G8 transfers. The pinned native position
calculation recovered 9,962 active article contacts at 20 Hz. None
had positive gap. The two coordinate calculations agreed to
1.18e−16 m. There were 1,035 frames with both fingers of one hand
in contact. No dynamics were rerun. [The full report](results/cxspan01_view.json)
retains every case, limiting contact and profile comparison.

| Original motion | Opposed frames | With one side definitely outside 64/64 | With one side definitely outside 64/48 or 48/48 |
|---|---:|---:|---:|
| Table, counter, bench at both angles | 763 | 0 | 0 |
| Bar −90° | 136 | 0 | 0 |
| Bar −45° | 136 | 2 | 136 |

For widths in mm the first number denotes the heel and the second
the flat and rounded tip. The first six transfers used only the
central ±10.81 mm including half the penetration distance. At the
bar both profiles contacted near their edges. On −90° a 48 mm tip
and 64 mm heel would exclude 548 of 1,093 contact points, with
other points still present on both sides. On −45° the same change
would exclude 1,622 of 1,740 points. Even on the original 104/64
geometry, edge uncertainty affected at least one side of the
−45° grip on 30 frames. No entire side was definitely out of
range on the original hand.

**Keep the broad hand.** The −45° bar transfer deserves a
less edge-dependent grasp even though it passed the original
placement criteria. For physical comparison prioritize the
available vertical span at the actual grasp, lateral approach,
mug taper, overhanging handle, height and neighbor clearance
on that layout. Check the [guide option](../hardware/cx_cost/guide-option.md)
against that geometry. Do not count a retained center as a force
or a preserved friction patch. A new contact set can form on a
narrower hand, and a 20 Hz tape cannot bound intersample loads.

### Correcting the inference from the contact points

The [follow-up geometry calculation](CONTACT_PATCH.md) changes
the conclusion for −45°. A collision manifold often reports the
ends of a contact region. Cropping those endpoints can produce new
contacts on the remaining face. At the same recorded poses, the
[native collision calculation](results/cxspan02_native.json)
found the following number of frames retaining opposing contacts.

| A heel / tip mm | First six G8 transfers | Bar −90° | Bar −45° | Smallest simultaneous box overlap at −90° / −45°, mm |
|---|---:|---:|---:|---:|
| 104 / 64 | 763/763 | 136/136 | 136/136 | 6.236 / 26.950 |
| 64 / 64 | 763/763 | 136/136 | 136/136 | 6.236 / 26.950 |
| 64 / 48 | 763/763 | 135/136 | 136/136 | 0 / 18.950 |
| 48 / 48 | 763/763 | 135/136 | 136/136 | 0 / 18.950 |

For each hand take the best individual axial extent per finger
and then the lesser of the two. Both 48 mm tips lost an opposed
contact on frame 229 (11.45 s) at −90°. Neither lost one at −45°.
The full reported centroid loss there was a property of how
contacts are represented. It overestimated the physical risk.
This is also why retaining old points alone missed the −90° risk.
The 64/64 profile is the **first reduced candidate for a new
simulation**. It trims about 42 g from the A hand in the earlier
pad model. The extra guide and bracket mass is a separate design
change. Do not combine either change with a wrist comparison.

[Device edge clipping](results/cxspan02.json) and independent
plane intersections agreed on 5,100 distinct pairs. The largest
difference was 1.91e−14 m or less. No native box contacts were
misclassified in any profile. No new box pairs appeared outside
that set. The two identical GPU passes took 1.826 ms for 10,200
intersections, including pose upload and result retrieval.
[Worker measurements](results/cxspan02_usage.json) show 160 MiB
peak allocation and a span too short for any process SM sample.
Setup took 10.50 s, guard 23.67 s, 323.73 s with admission,
64 °C CPU and 43 °C GPU. Native collision and controls took
31.70 guarded seconds with a peak of 73 °C. These are geometry
checks with no simulation steps. Closed-loop force, applied
torque, stable hold, slip and release all remain unverified on
the changed profile.

## Why recovery still needs a second look

The [registered push comparison](CONTACT_TRANSFER.md) tests a specific
shortcut. Can a more realistic friction lever arm on a support surface
make a single forecast reliable after a bump? Use the repeated
150 mm steel slider pushes from [Yu et al., Table IV](https://arxiv.org/pdf/1604.04038#page=7).
These are measurements from another physical apparatus. They
give a useful counterexample for model selection. They do not
calibrate a mug, a pad or any household success rate.

**Reject the four-point change.** Both independent CPU engines
showed substantial median improvement. Both lost more than one
reported spread on plywood translation under each friction
assumption. The measured plywood mean is (36.4, −93.6) mm. With
the initial friction assumption 3.3.7 ended at (38.04, −100.81) mm
on a conventional box and (37.14, −64.16) mm on four points.
The corresponding 4.1.0 coordinates are (38.28, −100.38) and
(37.24, −63.57) mm. The reduced yaw bias came at the expense
of too little travel along the push. It would be unsafe to infer
that an improved median permits blind pickup.

| Surface and assumed friction | 3.3.7 box → four points, mm / ° | 4.1.0 box → four points, mm / ° |
|---|---:|---:|
| ABS 0.15 | 32.66 / 20.12 → 4.32 / 1.08 | 32.66 / 20.14 → 4.98 / 0.83 |
| ABS 0.13 | 34.75 / 18.71 → 4.57 / 1.04 | 33.61 / 19.79 → 4.55 / 1.29 |
| Acetal 0.16 | 49.67 / 23.77 → 13.13 / 3.00 | 50.29 / 24.13 → 13.69 / 3.06 |
| Acetal 0.12 | 52.07 / 22.64 → 15.11 / 2.31 | 51.93 / 22.92 → 14.44 / 2.30 |
| Plywood 0.28 | 7.40 / 15.47 → 29.45 / 5.20 | 7.04 / 15.39 → 30.04 / 5.02 |
| Plywood 0.24 | 6.88 / 15.72 → 29.95 / 4.97 | 7.32 / 15.95 → 30.53 / 4.97 |
| Polyurethane 0.29 | 15.67 / 14.66 → 21.81 / 6.02 | 14.91 / 14.38 → 20.98 / 5.77 |
| Polyurethane 0.28 | 15.96 / 14.57 → 21.06 / 6.10 | 15.50 / 14.49 → 21.63 / 5.92 |

Entries are errors relative to the physical mean. The first row per
surface uses the initial scan and the second the run-in scan. The two
0.28 predictions share one simulated stroke per model. The 0.5 mm
and 0.5° probe perturbations, applied separately in both directions,
moved any individual CPU prediction by at most 2.82 mm and 1.11°.
The [3.3.7](results/cxpush01_native.json) and
[4.1.0](results/cxpush01_host.json) records include every predicted
central x, y and yaw, both spread ratios and all four perturbed
errors per surface. Both models held tilt below 0.021°, height
deviation below 0.007 mm and drive error below 0.000080 mm on both
native solvers at 5 ms sampling.

The two CPU runs provided independent controls for a 7.5 s contact
sequence. A GPU-only comparison would miss disagreements between
native versions. Each required 2.1 million physical steps. Loops
took 296.53 and 170.43 s with the existing pacing, using 36.29 and
20.83 CPU seconds. Supervision took totals to 301.14 and 177.88 s.
Package peaks were 68 and 71 °C. No robot transfer was attempted.

### Numerical and throughput checks

A [first capture](results/cxpush01_capture_stop.json) failed
because CUDA rejected a memory allocation inside the outer
conditional graph. This cost 395.69 s including admission and
yielded zero timed steps. The [fixed graph](patch_fixed.py)
records five unchanged steps and their per-step checks together.
Each 35-world stroke takes 6,000 submissions. Both graphs used
3,334,400 bytes of the separate 256 MiB scratch allowance.
Neither independent CPU control was repeated.

[Independent readback](results/cxpush01.json) reproduced the
comparisons and checked the two identical device passes for each
model. Every comparison below used 2,660 samples per model, from
35 worlds at 5 ms and every 100 ms through 7.5 s. For each model
and each pair of engines, the first observed departure was at
100 ms. The exact instant between samples is unresolved.

| Engines | Box failed samples / worlds | Four points failed samples / worlds | Maximum translation gap, box / four points, mm | Maximum 3D orientation gap, box / four points, ° |
|---|---:|---:|---:|---:|
| CPU 3.3.7 vs 4.1.0 | 1,166 / 33 | 1,453 / 34 | 1.949 / 2.063 | 1.154 / 0.817 |
| GPU vs 3.3.7 | 1,136 / 34 | 1,446 / 32 | 1.618 / 1.339 | 0.945 / 0.797 |
| GPU vs 4.1.0 | 1,386 / 33 | 1,493 / 34 | 1.827 / 2.916 | 1.010 / 0.946 |

The GPU also lost on both plywood travel errors, with central
translation errors on four points of 29.61 and 28.94 mm. All
four device perturbations per surface are in the readback.
Largest displacement of any simulated endpoint due to a probe
perturbation was 3.112 mm, largest yaw change 0.890°. Both models
passed planar checks with peak tilt 0.01841°, height change
0.00589 mm and drive residual 0.000081 mm. No forecast cleared
the numerical gates across the full panel.

| Cost for both models | Wall s | Useful steps/s |
|---|---:|---:|
| First passes, 2,100,000 distinct steps | 216.17 | 9,714 |
| First passes plus 2,100,000 repeat steps | 431.05 | 4,872 |
| Build and test | 445.79 | 4,711 |
| Complete successful guard | 475.48 | 4,417 |
| Successful guard with admission | 775.53 | 2,708 |

Throughput counts each distinct step once. The 331 samples
attributed to the worker during build and test averaged 5.61%
SM and peaked at 8%. Peak worker memory was 466 MiB, minimum
free 6,970 MiB. Package peak 75 °C, GPU 49 °C. The low occupancy
and long sequential dependency make these narrow pushes a poor
GPU speed demonstration. Use larger batches of independent robot
decisions. Keep a second camera observation for recovery and
avoid estimating model fidelity from computational agreement.
For a future physical comparison, preserve the worktop location,
grain or orientation, surface condition and order of resets
identified in the [study design](CONTACT_TRANSFER.md#limits-of-the-published-target).
No physical trial was performed.
