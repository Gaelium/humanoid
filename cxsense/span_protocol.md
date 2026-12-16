# cxview06 · Can an older right image reveal slow drift?

[The adjacent-bin veto](cxview05.md) retained static scene scores
and detected four additional reverse motions. At 0.08 m/s forward
it allowed all 75 pairs. A 33.3 ms interval gives only 2.67 mm
of true travel against a 4 mm threshold. In-place yaw also escaped.
Before changing sensor hardware or lowering a threshold, test a
100 ms interval with exactly the same detector. This requires
retaining two extra frame periods of history from one camera.

## Freeze the observation and veto

Repeat all 1,310 public groups from cxview05. Recreate both of their
right images with identical SHA-256, assets and pose. Reproduce the
complete old detector decision including supported bin count and sign.
Use the validated GPU renderer for unmasked rays with CPU masking
in the glass control. Reproduce the earlier scene-grounded T and
TV endpoints by reference. All sources are bound by hash. Do not
read hidden seeds, render new households or infer physical camera
performance from these optical faults.

1. Short uses the latest image and one at −1/30 s, as in cxview05.
2. Long uses the same latest image paired with one at −3/30 s.
3. Both is the primary choice. Keep any short refusal. Only a
   short clear is eligible for the additional long veto. A missing
   reference still refuses and earns no motion detection credit.
   No accepted proposal changes its target or environment estimate.

Use the same right calibration, mount, scale error, changing poses,
16-band scan where applicable, 40 ms nominal age and vibration
frequency and phase. Model the additional frame using the same
static fault implementation or a shifted copy of the rolling
camera model. Derive its read noise and varying mask by extending
the preceding frame streams with index 3. Keep all persistent
masks and extrinsic errors shared. Match the new exposure against
MuJoCo 4.1.0 CPU on each nominal request in all eligible profiles,
262 exposures in total, checking the [cxview04 parity criteria](paircast_protocol.md).
Interleave CPU and GPU order by the nominal exposure index. Require
unchanged geometry data and valid frame history. No parameter fitting.

## Selection and limits

Require Both to pause explicitly on ≥72/75 separately in all ten
nonstationary conditions including both signs of slow motion and
in-place turn. Require at most 2/75 nominal false pauses and no
more than two additional nonclear pairs per stationary profile.
No lost T or TV correct scenes in nominal light or dusk. Count
a correctly estimated but moving scene as a refusal when vetoed.
Compare Long separately to expose the effect of one longer pair
at constant exposure count. Report every change, confidence
intervals within this same task mix and the added observation
time. No score from an imposed motion label reaches the detector.
Never treat these optical gates as an independent stop certificate.
Check wheel feedback and recent base commands separately.

## Reproduction

With the reviewed [project device guard](../cx/GPU.md), start
`bash cx/gpu.sh span-smoke --paced` then `bash cx/gpu.sh span --paced`.
Use `span-resume` only after reviewing an interruption. Use
`cxsense.span report` and `cxsense.span csv` in the guarded
modern environment with CUDA hidden. Keep all local journals
separate and raw frames outside Git.
