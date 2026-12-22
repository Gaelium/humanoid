# Recovery planning near a side return · cxroute03

The earlier [development watch sessions](RECOVERY_SIDES.md) recorded
upper-arm interference in a cup and a block approach. The original
motion had already passed its planning checks. Can the integrated
planner detect this risk from its own first view, and find an
approach that respects the detected return after a visible change?

Use the same four public roots, in order 2, 201, 0, 200, and their
five existing watch records. Keep the two original conflicts and
the two regression controls. This is a readback and planning study.
No new integration, hidden rooms, registered G9 attempts, task credit
or change to the donor controller. The original G9 comparison still
requires its native qualification and preceding G8 trials.

## Inputs

Recover a first depth frame once per room using the original reset,
camera and instrument noise. Check its digest and the observer's
estimated place against the saved records. Require the same initial
observation before reusing it. Run the original single-frame estimator
and the original optional side measurement on that same image.
Only the brief and these estimates go to a fresh planning copy. Do
not send a true pose, obstacle location, event type or collision log.

Replay the first commit look when one exists. Retain unavailable
and unseen outcomes separately. Apply the unchanged donor motion
detector to the two camera estimates and require the logged reasons.
On a detected move, replace only the estimated position and heading
using the second odometry-registered observation. The logs preserve
these four coordinates. Dimensions, support assumptions, side map
and calibration come from the first view. This tests a bounded
update with an incomplete map. Never claim to have reproduced the
full later camera frame.

## Comparisons

Plan each distinct available estimate with and without observed
sides. Deduplicate unchanged observations. Use the controlled
Codex static reuse in Fable's single-arm search and its original
12,000-check setting. Reconstruct the recorded first plan digest
on the corresponding unmodified input. Keep every failure to plan.
Use a fresh planner per estimate. Do not rank by an outcome.

Measure the body sweep against **only** camera-detected side boxes
at every 200 Hz command sample, including retreat. Use boxes fixed
relative to the base or arm links. Exclude moving finger assemblies.
Their actual opening depends on execution. Never infer room clearance
from an unseen panel. Keep the original exact pair filter, 12 mm
band, 2.5 mm near-contact requirement, and all of the registered
[box thresholds](MUG_ROUTES.md). Run ordered native forward kinematics
and signed contacts as the independent control. This work is essential
for checking a GPU implementation before any planner decision.

Run double precision forward kinematics, conservative broad phase,
exact box distances and the clearance reduction together on CUDA.
Include command upload, synchronization and compact output retrieval.
Recheck every pose and ordered distance against native. Require ≤1 nm
coordinate and distance errors, no missed pair, no threshold change
and stable repeats. Report usable rates separately from setup, native
readback and full guarded time. Count unique programs and poses
separately from repeats. Reject speed credit on any discrepancy.

A detected approach conflict, a candidate route, and a successful
recovery are separate findings. These samples cannot certify a sweep
between commands, slip, balance, controller tracking, non-box shapes
or actual delivery. Preserve all original native physical checks.

### Upper-arm contacts

A model check before the first planning pass found that the upper
arms implicated in the recorded collisions are capsules. Box pairs
alone cannot measure those conflicts. Preserve the box test above
and add every collidable rigid robot capsule against each observed
side box, with the same finger exclusions. Record the smallest native
MuJoCo contact gap for each pair, clipped at 12 mm. For the GPU,
transform the capsule into panel coordinates, measure the finite
axis against the box and subtract the radius. Use separating axes
for an axis that enters the box. Check the complete ordered table,
closest gap, 2.5 mm test, all other thresholds and 1 nm error limit
independently for each shape class. Keep discrepancies and withhold
the combined result on any failure. A missing side measurement
cannot establish clearance. No new CPU dynamics.

## First sweep · 18 December UTC

The native pass matched every original first plan digest and every
commit-look detector decision. There were 15 unchanged, one unseen
and four changed observations, all four on a push during the wait.
There were 14 distinct planning inputs, including two with no side
detection. Two pairs of the 12 remaining outputs were byte-identical.
The ten unique sweeps include 39,464 poses and 1,302,312 shape pairs.

| Task and input | Original path nearest box / capsule gap in mm | With sides, mm |
|---|---:|---:|
| Cup 2, first | ≥12 / −46.29 | ≥12 / ≥12 |
| Cup 2, after measured shift | ≥12 / −49.13 | ≥12 / ≥12 |
| Block 201, first | −50.10 / −53.92 | ≥12 / 9.97 |
| Block 201, after measured shift | −52.93 / −53.80 | ≥12 / ≥12 |
| Cup 0, both | No detected panel | No detected panel |
| Block 200, both | ≥12 / ≥12 | ≥12 / ≥12 |

These are native planning distances to the camera model. On the
original cup reach, its upper arm intersected a side at 153 commanded
samples. The corresponding box-only check showed no concern. The
revised approach also takes longer. Keep the original recorded alarm
and lack of placement. A different plan cannot replace that history.

**Hold device adoption.** Repeated GPU transforms agreed with native
to 1.12 × 10⁻¹⁵ and all ordered box gaps to 2.23 × 10⁻¹⁶ m. Capsule
distances and all decisions passed on eight of ten sweeps. On the
two original block paths, 58 and 61 capsule gap signs changed,
and 49 and 51 comparisons at 2.5 mm changed. The largest distance
difference was 129.45 mm. No native near pair was omitted. The
disagreement includes deep overlap. Retain both sets of distances.

Three timed repetitions took 0.488 s in aggregate GPU calls including
command uploads and two minimum arrays per frame. There were 3,906,936
pair evaluations in those calls. Their span including checks was
17.18 s. Guard 44.42 s, 344.45 s with admission. Five worker samples
each read 1% SM, 192 MiB peak allocation, 67 °C package, 43 °C GPU.
The native camera replay, planning and independent checks took
237.48 s in the light guard at up to 68 °C. No speed or recovery credit.

### cxroute04 · Check crossing and intervening motion

Repeat the ten device sweeps once and authenticate the full results
against the original digests. Use a separate CPU geometric reference
on the saved native poses. Clip the finite arm segment against the
panel slabs. For disjoint sets minimize squared distance over all
intervals split at face crossings. For a crossing segment, measure
the translation needed to clear the box swept by the segment using
its facet support values. Include the capsule radius. Record any
segment intersection even where native contact is absent. Require the
same 1 nm and threshold checks. Preserve the native veto separately.

For each adjacent pair of 200 Hz samples also bound intervening
motion assuming straight interpolation in joint coordinates.
For each geometry sum absolute joint changes times upper bounds
on its point speeds per unit change. Translations contribute their
length and rotations use the maximum lever arm over descendants.
A constant base orientation is required. Subtract half the travel
bound of both shapes from the smaller endpoint gap. Every instant
is within half the total parametric distance of one endpoint.
Require a positive gap over the relevant 2.5 mm and 8 mm tests,
retain each separate decision and verify all interval bounds
against a CPU calculation. Use the original complete native program
checks independently. No claim for actual tracking, an unseen
object or another collision pair.
