# cxview04 · Do camera decisions survive a change of depth renderer?

On [earlier controls](cxray02.md) the original 3.3.7 visibility
queries sometimes skipped a nearer surface. Those legacy observations
remain the reference for cross-branch reproduction. This separate
optical test uses the 4.1.0 CPU renderer and our CUDA primitive
intersector. It tests synthetic stowed decisions before considering
another exposure or a second camera. No motion commands or purchases.

## Matched data

Run the complete [cxview03 study](pairs_protocol.md) first. Bind
its 710 groups, source hashes, historical image digests and raw row
digest in the Codex checkout. Preserve the original reference.
Require identical scene, XML, stowed state, image calibration and
noise parameters. Do not generate any hidden scenes.

Recreate all three exposures for every group, including both posts,
the second right exposure, rolling time offsets, independent drop
patterns, glass and glare. Use the same image noise implementation
twice per exposure, starting from the same seed. The only change
between modern images is the unmasked ray query. Check exact input
digests over calibrated directions, origins, poses and rotations
per band. Material-selective secondary rays in glass mode run on the
CPU in **both** arms of the comparison. Report their count and time
separately. The CUDA renderer itself does not support that mask.

Use the [existing kernel](raykernels.py) with the same transfers
and synchronization. Warm the first glass group on both devices,
outside the timing records. The smoke check adds the first nominal,
moving and reverse groups. Do not choose a fast repeat. Alternate
first method by group and camera index. Record complete unmasked
query wall time including geometry, transfer and return arrays.
Sum 16 bands for each rolling exposure, one call for other profiles.
Exclude frame construction, noise, estimation, evidence checks and
model setup from those paired query timings. Report the entire
batch elapsed and processor times separately. Shared thermal pauses
can land on either method.

## Decisions and costs

Require all 2,130 paired exposures to agree on integer depth,
in-range masks, attribution to the article at every jointly valid
pixel, glass secondary count and ≤10⁻⁸ m error at jointly valid
pixels. Report geometry index disagreements even where article
identity is preserved. Record all failures. No claims of interchangeable
part labels, real camera accuracy or household safety. Only consider
accelerating these primary rays if all conditions hold and total
unmasked CPU time divided by CUDA time is ≥1.10.

Evaluate S, R, H, T, V and TV on the CUDA-side images, always
without scene or simulator parameters in the estimator. Unverified
results remain diagnostic only. Any discrepancy blocks application
of the camera gates. Compare target and whole-scene successes with
their own legacy values, paired within profile. Count shifts in both
directions and use the original task bootstrap. Apply the [original
static and motion gates](pairs_protocol.md) unchanged. Compare
ordinary stationarity, imposed translation and yaw, and stationary
vibration separately. The historical and modern arms also differ in
software environment. Report disagreements as cross-runtime effects,
without assuming all are caused by visibility pruning.

## Commands

Run the registered `bash cx/gpu.sh pair-rays-smoke`, then
`bash cx/gpu.sh pair-rays` for a new batch. Use the additional
`-resume` after a reviewed interruption only. Verify the per-group
journal, including the separate shared sensor lock, under the
[project supervisors](../cx/GPU.md). Check `cxsense.paircast report`
and `cxsense.paircast csv` in the isolated modern CPU environment
with CUDA hidden. Keep all images and the raw journal local.
