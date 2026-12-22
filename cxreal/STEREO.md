# cxreal01 · Can a single right-mounted rig retain the mug decision?

## First protocol · 19 December 2026

The integrated gripper places eight selected G8 mugs with one depth view.
For the near-broadside mugs the stem cue recovered four refusals. A
missing handle can reverse that cue. Before changing the sensor or
adding a second housing, test whether correspondence loss defeats
this single-view decision. Keep the original camera, motion checks,
budget, G8 metrics and task list as controls.

**Development subset.** Use existing `cxjoin01` inputs 0 and 7, table
−90° and high bar −45°. One hard direction and one higher-station
control. Reproduce the original camera depths and hashes in 3.3.7.
Use the exact XML and initial state for rendering and check world-space
geometry against the 3.3.7 reference before evaluating. If a different
version only draws pixels, retain its identity. No new dynamics, room
variants or motion credit. Do not select a different pair if either
fails. Calibrate the port first on a frontoparallel textured plane at
a known disparity, invalid and out-of-range inputs, and a measured
change of optical center.

**Representation.** The two ideal parallel eyes straddle the existing
right mounting point. Use the donor's nominal 63 mm baseline only for
this synthetic check. Render RGB at 512 × 384 with 375 px focal length
in both axes and principal point (255.5, 191.5) in pixel-center
coordinates. Keep the original up, look direction and 0.28–3.0 m
open interval. Each eye has the same orientation. Measure disparity
as left minus right. Use the full frame and 2 px margin. Require a
positive metric baseline, rectified projections, declared units and
coverage of the requested range. Reject a range above 128 disparities
instead of clipping it. Reproject valid left pixels to the physical
midpoint by subtracting half the disparity, taking the nearest optical
depth for collisions. No hole filling. Supply only the calibrated
millimetre image with zeros for invalid pixels to the estimator.

A cold rendered comparison checks **geometry and planner sensitivity**.
It omits real surface response, lighting variation, stereo electronics,
lens errors, self-calibration drift and noise. The native G8 reference
retains its original noise. Keep simulated left-eye depth for scoring
only. Verify the rendering on the known plane independently, checking
depth to 1 mm and horizontal shift to 0.5 px. Freeze the [donor matcher](SOURCES.md)
and require the original parameter digest. On a textured rectified
integer-shift pair require at least 95% valid interior and median
absolute disparity error at most 0.25 px. Require exact camera
ray round trips to 1 nm before rasterization and nearest-pixel error
at most 0.5 px after. Refuse inconsistent calibrations.

## Before owner capture

See [sheets](sheets.py) and the [A1 evidence register](../SIM_GAP.md).
Use active raw intrinsics and distortion with a separate rectification
rotation per eye and the two active projection matrices for that
resolution. Retain factory values too. [StereoLabs documents how startup
calibration changes the active intrinsics](https://docs.stereolabs.com/docs/development/zed-sdk/modules/camera/camera-calibration).
Do not treat an ideal rectified simulation as measured calibration.
On real pairs require the same input order, units, axis sign and
synchronization. Record signed disparity and vertical residuals on
independently labeled common landmarks, including corners. Require
median vertical residual ≤0.5 px and p95 ≤1 px with at least 12
correspondences spanning all four quadrants. No silent rectification
or disparity range fallback.

Before inspecting errors, assign whole sessions, setups and specimens
to fit, validation or a sealed final check. Use a pilot if these
cannot be separated. Preserve independent objects for unseen-object
claims. Real and matched simulated views share a group. Freeze source
code, exclusions, supported range and versions before the final
check. Keep group-level results, including refusals.

* Label material polygons from the reference before matching. Separate
  board, box, towel, light shirt, dark shirt, ceramic, metal, glass,
  door and cabinet surfaces. Split mixed finishes, mark unknowns and
  retain silvery and transparent pixels. Mark a 3 px band **inside**
  independently located range discontinuities and material silhouettes
  on the left image at capture resolution. Erode interiors by the same
  band. Report missing fraction on the whole in-frame material mask.
  Include search borders, occlusions and invalid rectification borders.
  Do not remove a bad matcher output from the denominator.
* Missing means absent validity, nonfinite, zero or negative disparity,
  or optical depth outside the declared interval. Use the SDK validity
  in addition to the same depth interval. Report signed bias, absolute
  median and p95, and mean absolute error in the edge band, all in mm
  against independent geometry. Report counts with valid reference
  and estimates. If there is no trustworthy reference or no valid
  overlap leave accuracy unresolved. Never use SDK depth as truth.
* For each material, lighting condition and method require absolute
  difference in missing fraction ≤max(1 percentage point, 20% of the
  measured fraction) and difference in edge MAE ≤max(1 mm, 20% of
  measured edge MAE). The 1 mm floor is one fifth of the 5 mm grip
  width tolerance. The 1 point floor limits spurious missing data to
  one pixel per hundred. Require both. Pair independent setup means,
  weighting a setup once across ten frames. Bracket reference
  measurements by their stated uncertainty. Report a paired 95%
  interval over independent groups. A bound crossing a gate or a
  single group leaves the decision open.
* Compare SDK depth and the same SGBM code on real and rendered
  rectified views. The [commercial model card](https://huggingface.co/nvidia/c-fast-foundationstereo)
  separates [weight terms](https://www.nvidia.com/en-us/agreements/enterprise-software/nvidia-open-model-agreement/)
  from the [research code license](https://github.com/NVlabs/Fast-FoundationStereo/blob/master/LICENSE.txt).
  Keep that code out of this project. The third arm of the comparison
  is pending explicit verification of a compatible inference stack.
  No weights or inference code loaded.

## Decision

Measure the same target and transformed widths using [G8](../BENCHMARKS.md).
Keep 10 mm planar, 5 mm support, 5 mm grip width, 6 mm article height,
6° relevant axes and a separate directed 6° handle test. A half turn
is a failure on a directional cue. Record refusals due to missing
depth, false clearance, interference, collision, lift, carry, release
and strict completion separately. A pose pass alone earns no movement.

After freeze compare all 75 public G8 requests under the same seed,
controller, mount, rooms and scoring. Require no paired strict loss,
no new collision, tip or unresolved false clearance, no additional
intervention and no increase in missing-depth refusals. Report gains
and losses by task. Keep the inherited timeouts and memory reserves.
For deployment additionally require full sensor plus planner wall
time ≤2 s on every request, no missed control deadline, measured peak
device allocation under the shared guard, and both physical fidelity
checks. Report cold and warm acquisition, matching, projection,
estimation and planning separately. No second housing or model training
is selected here.

## Mounted pair calibration and scoring

Before drawing either mug, use the guarded NVIDIA EGL renderer and
the original optical convention on 12 isolated white markers. Their
fronts lie at 1.18125 m, giving exactly 20 px of disparity. Cover
all four quadrants. Require a centroid within 0.25 px in each eye,
a disparity and epipolar residual within 0.25 px and optical depth
within 0.1 mm at each center. The separate texture test requires at
least 95% valid interior and median absolute disparity error ≤0.25 px.
Reject a reflected axis, reversed baseline, excessive disparity
budget, invalid lens model or vertical bias.

Use the original 3.3.7 XML and stowed state. Allow 4.1.0 only to
position the same geometry and draw pixels. Require identical types
and maximum size, position and rotation-element errors ≤1e-9 in
metres or dimensionless units. The 3.3.7 scorer independently casts
ideal left-eye rays and labels the mug and handle. The optics receive
only RGB pairs and the synthetic calibration. Retain all missing
pixels in each visible mask. Mark the 3 px band inside silhouettes,
finite-reference boundaries and jumps above 20 mm in ideal depth.
The field denominator is the entire frame. Physical material labels
and independent K1 data remain required for an accuracy claim.
Reject a lost directed decision on either scene for promotion to
a wider controller comparison. Report missing-depth causes as
unresolved where the estimator cannot separate them from bad
correspondences or a bad pose fit.
