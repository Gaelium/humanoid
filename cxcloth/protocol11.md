# cxcloth11 · Does closure gather the cuff?

## Engineering question

Are both fingers pressing on a supported article, or does part of
that article rise between the two ends? A pad can produce a normal
load while sliding over an almost stationary surface. Even a
bilateral normal load might come from two separate regions on a
level pile. Use the existing records to distinguish pressure alone
from a resolved rise between the ends. This analysis adds no solver
calls and changes no score in [cxcloth09](protocol09.md).

This is a development diagnostic proposed after seeing the historical
R2 and R8 pickup failures, the earlier rigid replays and the unloaded
R2 profile. Retain the exact matched cells and running order of
cxcloth09. Include every completed, authenticated Grip prefix. Report
unavailable or interrupted prefixes separately. Do not pool hands,
duplicate a prefix across restarts, or treat video frames as
independent household trials. This is scene truth in mechanical mode.

## Geometry and clock

Use the [recorded geometry reader](coupled_frames.py), including the
full input, block, journal, observer and score checks. Use the two
cylindrical `nose` primitives in [the R2 end](../robot/short_end.py)
or [the R8 end](../robot/pad_shape.py), with radius R and half span
32 mm. Their measured centers define a line from outboard to inboard.
Define local x along that line, local y along the cylinder axes and
z normal to both, positive toward world up. Require parallel cylinder
axes perpendicular to x, and a level-facing hand with local z within
30° of world up. Center the frame halfway between the axes.

Let g be measured center distance minus 2R. Intersect the actual top
mid-surface triangles with the prism |x| ≤ g/2 and |y| ≤ 32 mm.
A nonpositive g has no open prism. Clip through the triangles, carrying
linear interpolants for world height change and the original rest
chart. Measure area in that chart in mm². This counts upright folds
even when their horizontal projections have zero area. The prism
follows the narrowest geometric opening. It can miss material on
the lower curved surfaces. It does not model finite-thickness
compression, friction or the cause of a force.

Use measured 25 Hz poses, post-exchange display vertices and matching
250 µs mean loads. The first frame after the original observer start,
tick 38,240 at 9.56 s, defines the world height of each material point.
Require both loads at or below 1 mN on the top at that reference.
Describe the 40 Grip frames from ticks 40,800 through 47,040 every
160 ticks. Keep the first Lift tick 47,200 separate. Store individual
frames locally. Keep full precision through thresholding.

## Interpretations fixed before applying the reader

- Report first sampled outboard load above 1 mN, first simultaneous
  top loads at least 50 mN each, their measured gaps, and frame
  counts. Preserve the full-rate bilateral count and original 24-sample
  acquisition fraction. The first sampled event need not be the true
  onset. Report the strongest lower load and original collision tick.
- Within the prism report the highest tip-relative height, highest
  rise since 9.56 s, and area at or above the z = 0 center plane.
  Then require the **same** material to have risen by at least 2 mm
  in world height, half the nominal article thickness. A descending
  hand alone can move the center plane through stationary cloth.
- Flag a visible raised patch at 16 mm² of this doubly clipped area,
  one nominal 4 × 4 mm element footprint. Record the maximum area,
  all flagged frames, and which also have both top loads at least
  50 mN and a gap at least the 4 mm nominal thickness. Flag an
  observation for further inspection only when this last combination
  appears at two consecutive Grip samples, 40 ms apart. This cannot
  establish continuous dwell, a connected patch, the same material
  at both times, or retention through Lift.
- Compare the registered edge and body motion, relative travel,
  coverage, lower-layer effects and safety events alongside the
  geometry. If loads rise without a resolved patch, investigate
  earlier engagement and available feed before recommending more
  compression. If the top slides away, prioritize transport and
  retention. If a raised patch occurs without bilateral load, inspect
  asymmetry and contact onset. A compressed, shallow or brief fold
  can fail this diagnostic and still be relevant to pickup. No
  hardware recommendation or task credit follows from this alone.

## Controls and reproduction

Exercise synthetic aperture, clipping, vertical fold, reference rise,
frame invariance and temporal guards before reading a scored file.
Use native MuJoCo 4.1.0 with CUDA hidden on the supervised CPU lane.
For each available `CELL`, beginning with `nodes2`, run separately.

```bash
source scripts/gpu-env.sh
taskset -c 28 nice -n 10 "$GPU_PYTHON" -m cx.cool unittest tests.test_cxcloth_gather
taskset -c 28 nice -n 10 "$GPU_PYTHON" -m cx.cool cxcloth.gather nodes2
```

Use [.local/cxcloth/cxcloth09](protocol09.md) only as immutable input.
The [reader](gather.py) creates a distinct run directory under
`.local/cxcloth/cxcloth11` and publishes a summary only after all checks
pass. Keep per-frame data outside Git. Link the compact summary to its
source, exact input and row digests. A retry reads the same complete
Grip record from the start. It does not modify or reclassify a trial.
