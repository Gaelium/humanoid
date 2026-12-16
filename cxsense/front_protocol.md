# cxmotion02 · Front-surface warning with moving arms

In [cxmotion01](cxmotion01.md) the mask hid two inserted canisters at
the end of Reach. Those placements already intersected the arm.
During Approach the moving background also raised 13 false stops
in 16 pairs. Test a narrower question. Can measured foreground
evidence identify a newly occupied volume during motion, despite
self-occlusion, displacement and calibration error?

**No physical or simulated motion is authorized by this warning.**
It only assesses the appearance of a nearer surface. A missing
warning does not clear the path. Retain all unknowns and the original
broad change detector. No earlier result or command is altered.

## Observations

Use the same [S/native plate recording and sensor boundary](motion_protocol.md)
as cxmotion01 in MuJoCo 4.1.0. Use the exact prior, moving, frozen,
outage and can images at all 32 earlier nominal pairs and verify every
M decision. Also check all consecutive 20 Hz pairs within Approach
and Reach for ordinary nominal motion, starting at the second index
of each phase. The extra observations contribute to nuisance costs
only. For the original 32 anchors repeat the complete panel with
constant additional rotation (0.10°, 0.25°, −0.12° in XYZ) applied to
the installed rays before rigid body motion, and ×1.005 depth scale
before noise. Keep common random noise per pixel and frame across
conditions. This is drift relative to the nominal camera used by the
controller. No label, true pose, trajectory phase, drift flag or optical
parameter from the simulator is an input to the warning.

At each anchor compare ordinary motion with these single-object
insertions relative to the plate center. Keep every existing object in
place. The diameter is 58 mm throughout. Use grounded, opaque cylinders.

| Region | X, mm | Y, mm | Height, mm |
|---|---:|---:|---:|
| Original can | 0 | −210 | 124 |
| Front | −90 | −210 | 124 |
| Side | 0 | −290 | 124 |
| Outer | 0 | −420 | 124 |
| Low control | 0 | −290 | 16 |

Require support and separation from the article and existing neighbors.
At each exposure re-evaluate the minimum distance to all robot
primitives with `mj_geomDistance` (capped at 120 mm), also checking
contact distances. A physically admissible observation needs **more
than 1 mm** separation. Record excluded placements and their results
individually. Never mix them into physical event rates. Mark gaps
above 1 mm and at most 30 mm as close. Report each region, phase
and calibration separately. Require at least one physical example
per region, phase and profile. If absent, fail the test and retain
the gap in coverage. No position is chosen from measured outcomes.

Visibility retains the earlier criterion of 15 paired pixels in a
5 × 5 patch at least 5 mm nearer, measured before masking. Keep the
low control separate from the four tall insertions. A removal
challenge inserts the original can in the earlier frame only and
retains normal motion in the second. Check clearance at the frame
that contains it. Report an explicit warning on removal separately
from insertion credit. Also report previously defined frozen-pose
and outage responses. The counterfactual insertion or removal has no
trajectory or subsequent dynamics.

## Methods

M is the unchanged previous mask with direct depth comparison.
Q adds an advisory one-sided warning on the same inputs. If M
returns unknown then Q returns the same unknown. Otherwise Q tests
the original unmasked images for new surfaces. It does not cancel
an M alert or authorize motion. The recorded Q `pass` category
means only that its foreground criterion was unmet.

- Work in the [fixed calibrated crop](refresh_protocol.md). For each
  new valid return compare a 5 × 5 window in the original image at
  the same location. Require ≥15 valid depths, all over 20 mm farther.
- Also transform the measured 3-D point into the previous camera
  using the 50 ms delayed constant-curvature wheel estimate. Require
  the same support and minimum signed clearance at the projected
  pixel in the first image using the transformed depth. The two
  comparisons avoid declaring an event explained by either a static
  background or estimated travel. Missing evidence has no positive
  foreground vote. A substantial camera shift or nonrigid target
  can defeat this test.
- Project nominal robot depths for the most recent delayed arm
  encoders and their one-frame linear forecast. Bound the incremental
  forecast by 20 mm lift, 0.12 rad rotary travel and 2 mm finger
  displacement per slide, with slides limited to 0–60 mm. Report
  clipped predictions. Reject a foreground vote if a projected
  robot depth within six pixels in either direction matches within
  20 mm on either posture. This is a surface check, allowing a
  distinct depth behind a predicted silhouette. The search radius
  includes about two pixels for a 0.25° misalignment at 375 px focal
  length and margin for nominal installation and motion error.
- Require ≥15 votes in a 5 × 5 window. A 20 mm margin screens for
  substantial protrusions only. The 16 mm control explicitly probes
  the cost of that choice. No general object or motion detection
  claim follows.

Q runs two dedicated CUDA kernels. Verify all eight artificial
smoke cases. At both ends of each phase and profile compare every
scene cast to 4.1.0 CPU on valid masks, 10⁻⁸ m depth tolerance,
article attribution and image bytes. Check both projected robot
depth arrays against CPU rays on ordinary pairs there. Verify
foreground counts and peak window votes against an independent
NumPy implementation on all conditions at these points. Time the
entire decision including M, the forecast projection, host transfers,
event bookkeeping and readback. Record CUDA events over the two new
kernels separately. Keep thermal pauses in wall times.

## Evidence and decision

Credit only a physically valid and visible event that changes a
matched ordinary pass to an explicit warning. Report gains, losses
and every raw M warning turning into Q no-evidence, including cases
where M already stopped on ordinary motion. Include hidden physical
observations in the raw warning/miss table. Report the physically
impossible examples separately. The primary target is the four tall
regions, with an independent breakdown for clearances within 30 mm.

For ordinary nominal motion report the number of stopped frames,
consecutive stop bursts and longest burst by phase. Show the assumed
extra acquisition cost of waiting one or four 50 ms frames per burst.
These are hypothetical sensing delays if a policy acted on that
detector alone. This replay has no braking model and no actual
intervention. Comparison of sparse drift pairs has no burst metric.

For an additional **tall foreground** shadow study require every
control above, plus, independently in both phases and both profiles,
at least 32 valid visible tall observations and 90% attributable
detection, no new unflagged valid tall M warnings, ≤5% ordinary
pauses, ≤1/16 frozen pauses, all outages unknown, and each specified
region represented. Require ≥4 net attributable gains over M in total
and at least one valid visible close observation. Require Q p95
wall time ≤40 ms over all calls. Retain all misses and timings. This
one trajectory gives no home-level interval or qualification.

Run sequentially under the common storage and thermal guards. Budget
about 30–65 active seconds on the authorized GPU worker plus thermal
delays and cached compilation. Allow up to 30 MB of local evidence.
No private images or models in Git.

```sh
bash cx/gpu.sh front-smoke
bash cx/gpu.sh front
taskset -c 28 python -m cx.cool cxsense.frontbench report
taskset -c 28 python -m cx.cool cxsense.frontbench csv
```
