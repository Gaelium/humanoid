# When a plate appears to go through the hand

[All 76 scored runs](contact.csv) · [Protocol](../paper/experiments.md) · [Mechanical context](../design/transmission.md)

![Contact depth and direction](figures/contact.svg)

## F34f–g · reconstruct a release spike

On seed 42000, three of twelve washes with the original 3.3.7
settings exceeded the 40 mm/s slide gate. Each had peak pad
reactions above 26 kN. Case 2 used the 14 mm shoulder and M1.
The extra recorder reproduced the asset and every previous
measurement. At 50.9565 s, 106.50 ms after opening,
the right pad had 26.000342 mm reported penetration.
A translation of 0.000245 mm along the plate normal
suffices to separate those two solids. All four contacts at the
restored pose have the same impossible depth. A numerical failure
invalidates the load estimate. Keep the original failed run.

The peak pad load was 30240.65 N.
In the first step after that contact the slides were moving at
-114.47 and -125.94 mm/s, positive opening.
The maximum shaft speed over the release was 25.50 mm/s.
One contact contributed a reported 15,176 N. The forces are
inconsistent with the geometry. Do not size a motor from them.

### Complete matched trajectories at 0.25 ms

Depth and excess summarize the contacts deeper than 0.2 mm
observed on the two pads. A zero means none met this filter.
The single-contact run lost the plate. The inscribed polygon
lost the grip margin. Changing contact representation alters
support as well as numerical behavior.

| Solver | Release slide mm/s | Peak pad N | Slip mm | Depth mm | Excess mm | Events |
|---|---:|---:|---:|---:|---:|---|
| Default | 125.94 | 30240.65 | 4.74 | 26.000342 | 26.000097 | contact_geometry slider_speed |
| 1 nm | 20.17 | 34.60 | 9.09 | 0.000000 | 0.000000 | pass |
| Single | 20.21 | 43.41 | 852.11 | 1.015278 | 0.000000 | contact_geometry slip grip support collision tilt corridor placement measured_retention wash rinse impact slider_speed spring_force |
| Legacy | 23.02 | 46.69 | 3.12 | 0.726470 | 0.641880 | contact_geometry |
| 128 sides | 33.83 | 34.58 | 10.94 | 0.000000 | 0.000000 | slip |

## F34h · exact pad and plate poses

Two starting states were stored in hexadecimal, from original
and legacy failures. Each was restored within the 1 pm and
1e−12 rotation tolerances. Sample five local rotations at 15
axial offsets on each. The following counts combine these two
selected grids per algorithm. Overstated penetration, contact
across a gap and missed certified overlap are checked separately
from the independent signed-distance API. Small errors or
unresolved directions can pass these one-sided checks.

| CPU version | Method | Poses | Contact errors | Distance API errors | Worst excess µm |
|---|---|---:|---:|---:|---:|
| 3.3.7 | Default | 150 | 3 | 8 | 26000.1166 |
| 3.3.7 | 1 nm | 150 | 0 | 0 | 0.0000 |
| 3.3.7 | 10 pm | 150 | 0 | 0 | 0.0000 |
| 3.3.7 | Single | 150 | 3 | 8 | 26000.1166 |
| 3.3.7 | Legacy | 150 | 14 | 150 | 659.8289 |
| 3.3.7 | 128 sides | 150 | 0 | 0 | 0.0000 |
| 4.1.0 | Default | 150 | 0 | 0 | 0.0000 |
| 4.1.0 | 1 nm | 150 | 0 | 0 | 0.0000 |
| 4.1.0 | 10 pm | 150 | 0 | 0 | 0.0000 |
| 4.1.0 | Single | 150 | 0 | 0 | 0.0000 |
| 4.1.0 | Legacy | 150 | 14 | 150 | 659.8289 |
| 4.1.0 | 128 sides | 150 | 0 | 0 | 0.0000 |

Default and single-contact 3.3.7 both failed at the right
pad's zero angle and −0.01, 0 and +0.01 µm shifts. The left
pad had 14 contact errors with legacy in both versions.
At 1 nm and 10 pm, 100 iterations, neither engine flagged
a pad pose. This narrowly scoped result does not generalize
to brushes or to all motions.

## F34i · motion is still sensitive

The 1 nm repeat of contactcheck 1 reproduced all prior metrics.
Three of twelve 1 nm washes in 3.3.7 failed brush peak gates.
Two of four 10 pm trials exceeded 10 mm slip. At 0.25 ms the
four default and four 1 nm 4.1.0 native CPU trials passed the task
gates. The interrupted 4.1.0 reset remains under contactnew.
Contactlib preserves every original input. Gate counts alone
cannot establish step convergence. F34k checks the displacement
between signed tray positions and intermediate motion.

## F37b · a reversed brush contact

Contactstep 5 and its exact replay brushcheck-0000-839462d4 report
28.488011 N at 14.502 s on the negative rail.
Time over 15 N was 0.125 ms, a single step,
with 1.686 mN s excess impulse.
The same rail peaked at 2.775 N on the
200 Hz monitor. The largest rolling 5 ms average was 2.627 N.
These observation rates explain why an apparently gentle contact
can still exceed the gate. Neither replaces the raw signal.

The analytic reference finds the distance from the capsule's
centerline segment to the finite solid cylinder. The squared
distance to a convex body along a line is convex. Bracket a
minimum by its derivative using the projection onto the cylinder.
The segment and solid are disjoint in all poses. Expanding the
segment by its radius subtracts that radius from the signed
separation. The nearest pair supplies the ideal contact normal.
The second check compares each direction against the capsule
radius through the reported point. Both account for contact order.

The independent penetration is 0.361041 µm.
All three reported depths agree to six decimals in µm, yet the
middle contact points backwards, cosine -0.999999.
It carried 13.183737 N in the dynamic run. The original
positions give the exact same normals at rest to the saved
precision. A force cannot be subtracted after the coupled solve.
Retain the failure and reject this particular load measurement.

| CPU version | Method | Rail and pose pairs | Bad directions | Depth or existence errors | Distance API errors |
|---|---|---:|---:|---:|---:|
| 3.3.7 | Default | 150 | 0 | 0 | 0 |
| 3.3.7 | 1 nm | 150 | 1 | 0 | 0 |
| 3.3.7 | 10 pm | 150 | 0 | 0 | 0 |
| 3.3.7 | Single | 150 | 0 | 0 | 0 |
| 3.3.7 | Legacy | 150 | 0 | 0 | 150 |
| 4.1.0 | Default | 150 | 0 | 0 | 0 |
| 4.1.0 | 1 nm | 150 | 0 | 0 | 0 |
| 4.1.0 | 10 pm | 150 | 0 | 0 | 0 |
| 4.1.0 | Single | 150 | 0 | 0 | 0 |
| 4.1.0 | Legacy | 150 | 0 | 0 | 150 |

The 4.1.0 CPU library cleared both local contact grids with
its native default and 1 nm settings. The legacy distance API
failed every brush pair even when the contacts passed. These
experiments isolate a local numerical problem. New force estimates
still require temporal and material validation. Continue logging
contact direction at every step during wet motion. Keep different
CPU libraries and their Python environments separate.

## Source attempts

| Batch | Records | Scored | Passed | Geometry or API flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [washrelease](configs/washrelease.json) | [1](runs/washrelease.0000.jsonl) | 12 | 9 | 0 | 6 |
| [contactcheck](configs/contactcheck.json) | [1](runs/contactcheck.0000.jsonl) | 5 | 1 | 3 | 0 |
| [poseclassic](configs/poseclassic.json) | [1](runs/poseclassic.0000.jsonl) | 12 | 8 | 4 | 0 |
| [posenewer](configs/posenewer.json) | [1](runs/posenewer.0000.jsonl) | 12 | 10 | 2 | 0 |
| [contactstep](configs/contactstep.json) | [1](runs/contactstep.0000.jsonl) | 16 | 11 | 0 | 0 |
| [contactlib](configs/contactlib.json) | [1](runs/contactlib.0000.jsonl) | 8 | 8 | 0 | 0 |
| [brushcheck](configs/brushcheck.json) | [1](runs/brushcheck.0000.jsonl) | 1 | 0 | 0 | 0 |
| [railclassic](configs/railclassic.json) | [1](runs/railclassic.0000.jsonl) | 5 | 4 | 2 | 0 |
| [raillib](configs/raillib.json) | [1](runs/raillib.0000.jsonl) | 5 | 5 | 1 | 0 |
| [contactnew](configs/contactnew.json) | [1](runs/contactnew.0000.jsonl) | 0 | 0 | 0 | 1 |

Regenerate with `python -m scripts.contact_report`. All simulations
used the native CPU engine, including the 4.1.0 comparison in
the accelerated environment. The two static grids contain 1,800
pad poses and 1,500 rail and pose pairs. Each run record holds
the complete signed readings, including the nonqualifying cases.
