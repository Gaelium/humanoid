# cxoptic01 · Separate geometric visibility from reassigned range noise

[cxray01](cxray01.md) reproduced 0/320 earlier images while its
three-way D outcome still agreed 280/280. [cxray02](cxray02.md)
found two sources of earlier ray rejection on a cup and a plate.
The camera generator draws Gaussian noise **only for surviving
returns**. A single lost pixel can therefore change later samples.
Test whether either mechanism changes the estimated grasp geometry,
side/clutter assessment or decision to decline a request.

## Locked panel

Reuse the [forty public worktop requests](refresh_protocol.md) with the
single right physical mount, at the recorded stowed state. Use only
ordinary initial R and same-post repeat R2. No new homes, held-out
inputs, actions or hardware changes. Analyze the first exposure as
primary. The second is a sensitivity check on noise. Preserve separate
denominators. Freeze the code and these decisions before running.

First export the original 3.3.7 unmodified `mj_multiRay` distances and
geometry IDs under the CPU guard. Save hash-linked local arrays and
require matching old XML, initial state, camera and archived uint16
images. Then cast the same scene with the 4.1.0 CUDA renderer validated
within its environment. Check both 4.1.0 images against the prior
cxray01 digest and both legacy images against cxrefresh01. Verify
the population, request identity, physical models and calibration.
Record geometry changes on the sensor domain. No pose estimate
receives a ray label, world state, robot pose, seed, noise assignment,
mask, renderer identity or scoring result.

## A paired 2 × 2 design

Let G0 and G1 denote the original and newer first-hit geometry. Generate
optical depth z in metres and the respective surviving masks after
the unchanged (0.28, 3) m sensor interval and common per-pixel 5.5%
dropout. For each slot, draw the same stream of N standard normal
numbers as the original sensor continued to all N pixels. The first
six uniform draws for mounting error remain consumed on the initial
frame. R2 starts from its independent noise stream.

Construct two *complete* normal fields E0 and E1. For each original
mask independently, place the first K normals on its K surviving
pixels in raster order. Place its unused tail on its N−K missing
pixels, also in raster order. This is a deterministic permutation
preserving measured noise exactly. It gives an independent normal
to a previously unmeasured location if the alternate geometry makes
it visible. No value ever fills a missing observation. A reused
normal is multiplied by the noise standard deviation at the measured
depth of the selected geometry. Integer millimetre rounding remains
unchanged.

| Cell | First-hit geometry | Assignment | Interpretation |
|---|---|---|---|
| 00 | G0 | E0 | Actual 3.3.7 archive |
| 10 | G1 | E0 | Geometry change at fixed E0 |
| 01 | G0 | E1 | Noise reassignment at fixed G0 |
| 11 | G1 | E1 | Actual 4.1.0 CUDA stream |

Cells 01 and 10 are synthetic controls. Only 00 and 11 must reproduce
the archive. All four share the identical camera, layout, initial
state, disturbance amplitudes and standard-normal sequence.

## Estimates, checks and decisions

Use [S and R](protocol.md) as registered for cxview01 on every image.
S is primary. R uses the same correction, direct handle evidence and
approach checks as before, with only the [validated CUDA cleaning
operation](cxdepth01.md) substituted. Verify every cleaned image against
the original CPU function byte for byte. Compare the 00 R-slot S
estimate digest against cxrefresh01 and the S and R endpoint records
against cxview01 on those same image bytes. Record any disagreement
in the archived estimate hashes separately. Report results without
attribution if input agreement, cleaning equality or historical
endpoint checks fail.

Report 40-case acceptance, target and complete scene counts, wrong
acceptances, gains and losses for both geometry-only comparisons
(00→10, 01→11), both noise-only comparisons (00→01, 10→11), and
the joint comparison 00→11. Use the [existing directed-target,
pose, side and clutter criteria](protocol.md). Include Wilson 95%
descriptions per nominal endpoint and conditional 95% paired
whole-task resampling for joint changes. Compute geometry and noise
contributions in percentage points by averaging their two matched
contrasts. These sum to the joint change. Report the interaction as
(11−01)−(10−00). Do not infer independent household probabilities or
add the two exposures together.

For jointly accepted estimates report the magnitude of XY center,
support height and three size changes, and flags from
[fresh.difference](fresh.py). Note new refusals and restored estimates
separately. Compare each stream's repeated-frame fit decision with its
own first estimate. A changed target, scene result or availability,
or a geometry change exceeding 0.25 mm in center or any dimension,
0.10 mm vertically or 6° directed mug yaw, motivates a matched dynamics
check. These are sensitivity triggers prompted by the small shift in
[cxview02](cxview02.md). They do not prove altered physical behavior.
Keep both streams and record negative findings. Even complete success
does not qualify these renderers as interchangeable.

## Cost and commands

640 static fits on one guarded worker, with 40 legacy and 40 CUDA
casts, 320 CUDA cleaning controls, about 95 MB of new private arrays,
under 150 MB total local artifacts and about 30 active seconds before
thermal rests. End-to-end times include host verification. No
controller speed comparison. Keep phases sequential.

```sh
taskset -c 28 python -m cx.cool cxsense.visibility legacy
bash cx/gpu.sh visibility
taskset -c 28 python -m cx.cool cxsense.visibility report
taskset -c 28 python -m cx.cool cxsense.visibility csv
```
