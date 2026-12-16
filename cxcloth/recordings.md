# Rendering the coupled pile records

The [simulation worker](coupled_study.py) captures the display state
every 160 rigid ticks. The [reader](coupled_frames.py) reuses that
25 Hz sequence directly. No controls, contacts or solver steps are
regenerated. Full attempts include 449 samples from 0 to 17.92 s.
Grip diagnostics end with sample 296 at 11.8 s, the first Lift tick.
Playback duration includes the last frame's display interval.

## Verification

Require the same software, numerical inputs and plant assets as the
record. Verify the original input digest, every state block digest,
the reaction journal and the final chain digest. Within each block
validate frame counts, finite arrays and proper rigid rotations. At
each displayed instant require the recorded simultaneous weakest top
and strongest lower pad loads to match the same 4 kHz reaction row.
For completed Grip and full runs also reassemble all 200 Hz observer
rows, reproduce the motion and acquisition scores and require the
same published values.

The cloth stays in its original approach configuration until the
original activation tick. Active images use recorded post-exchange
vertex positions in world coordinates, saved in single precision for
display only. Rigid geometry uses the simulation's corresponding
display transforms in double precision. Preserve these original clock
conventions when examining contact. A 25 Hz image cannot resolve every
250 µs event. The force plots sample the recorded exchanges. Use the
full journal for peaks or durations.

## Display

The [adapter](coupled_view.py) uses the original NVIDIA EGL
[Studio](../robot/sheetfilm.py) and [robot geometry](../robot/coupled_film.py).
The main camera moves from a whole-machine view to the cuff while
the inset pulls back. Both run at the original speed. The article
surfaces show the actual mesh and material grid. The force panel
shows individual inboard and outboard top reactions, maximum lower
reaction and highest top displacement. The label identifying a pad
collision uses the first rigid contact tick and remains during Grip.
A Grip prefix ends before carrying. Keep all generated media, traces
and graphics telemetry private.

The CPU verification and three-frame rendering check use the two
pre-contact blocks of the R2 profile. They remain separately
verifiable after subsequent blocks are added. The smoke check renders
the initial frame and both saved active frames at 9.40 and 9.44 s.
It tests actual graphics execution and geometry handling. It provides
no evidence of gripping or lifting.

```bash
source scripts/gpu-env.sh
taskset -c 28 nice -n 10 "$GPU_PYTHON" -m cx.cool unittest tests.test_cxcloth_coupled_view
taskset -c 28 nice -n 10 "$GPU_PYTHON" -m cx.cool cxcloth.coupled_view check nodes2 profile
bash cx/gpu.sh cloth-view-smoke
```

Use the same shared clearance and GPU guards as the [scored
campaign](protocol09.md#execution-and-resumption). The GPU supervisor
accounts for this process's graphics allocation. The internal
graphics meter checks every drawn frame and verifies the NVIDIA
renderer. Each invocation writes to a private unique folder under
`.local/cxcloth/views`. Successful runs have a `verified.json`
record with independent display and source digests. The complete
movie mode accepts only a registered supervisor job whose worker
arguments are `cxcloth.coupled_view render CELL STAGE`, for a
completed Grip or full stage. It streams the actual states to H.264.

## Close-up visibility check

The [first EGL profile](results/cxcloth09_egl.json) verifies 237 frame
states and six rendered images. The foreground partition intrudes
from the right in the close view, without covering either finger at
this opening. Keep the original projection selectable. Compare it
to two alternatives using the exact same tick 37,760, the same
lighting and the same rigid and cloth geometry. The supervisor job
is `bash cx/gpu.sh cloth-view-angles`. The alternative [projection
calculations](coupled_angles.py) have a separate synthetic test in
`tests.test_cxcloth_coupled_angles`.

- `original` aligns the horizontal sightline with the nominal end axes.
- `oblique` uses −96° azimuth at 13° elevation over the same 165 mm
  vertical span, preserving the focal point.
- `tight` uses the original sightline and 120 mm vertical span.
  Move the focus 30 mm toward the free edge along the material axis.

First check whether the projected leftmost edge of the near partition
lies beyond the right screen edge at 864 px. Next measure the two
finite end silhouettes along the image horizontal axis. With current
end axes and centerline direction, predict the horizontal separation
at a hypothetical 4 mm opening. Positive clearance is preferable for
contact inspection. Negative clearance means horizontal overlap.
Keep the camera that clears the partition and preserves visible
separation, subject to inspection of the actual previews. This
projection changes no simulated geometry. The recorded opening is
still wide. Check the selected shot again when loaded frames exist.
These options affect only simulated inspection footage. They give
no performance credit to an onboard camera or targeting system.

## Result · 16 December 2026 UTC

**Select `--view tight` for the next loaded inspection.** At the
actual wide opening all three views show two finger ends. The
tighter aligned shot also clears the foreground partition and shows
all three layers around the cuff. The inset retains the whole machine.
Keep `original` as the default replay control.

| View | Near partition edge, px | Actual projected gap, mm | Projected gap at 4 mm, mm |
|---|---:|---:|---:|
| Original | 680.8 | 35.824 | 3.675 |
| Oblique | 1,352.0 | 19.914 | −11.315 |
| Tight | 910.1 | 35.824 | 3.675 |

The [three-way check](results/cxcloth09_angles.json) used the same
237 authenticated frame states as the [first graphics
check](results/cxcloth09_egl.json). Both images of the original
projection at 9.44 s matched the earlier PNG digests exactly.
The original pose projects 0.325 mm of the barrel length horizontally
in the aligned close-up, versus 15.200 mm at −96°. This accounts for
the oblique view's lost visibility near nominal closure. At the
tighter 190.59 mm horizontal span, 3.675 mm corresponds to about
16.7 px. Recheck this projection with measured loaded poses. The
hypothetical comparison neither simulates closure nor verifies a grasp.

The first smoke ran from a working tree based on `f1b0067`, with
the original adapter subsequently committed at `68d26a3`. The angle
test used the subsequent adapter changes on top of `ab17771`.
The two supervised invocations took 1.862 and 1.937 s. Both measured
41.05 MiB peak graphics allocation, at least 7,195 MiB free, 45 °C
peak GPU temperature, and CPU package peaks of 68 and 71 °C
respectively. The inspected images and source geometry remain local.

## First complete R2 Grip film · 16 December 2026 UTC

The tight inspection view follows all 296 saved times from 0 to
11.80 s, including the approach, closure, contact and failure to
gather the top. Last sample held for one frame, total 11.84 s.
The first export exposed a label/value ordering error, fixed with a
two-frame overlay test at `af8a540`. A second was interrupted on
CPU heat. Both remain separate. The next invocation completed using
NVIDIA EGL, 48 °C peak GPU, 93 °C peak CPU, 41.05 MiB attributed,
7,192 MiB minimum free and 44.523 s of supervisory holds.

[Decoded stream and hashes](../cx/results/cxfilm01.json) bind the
video and trace to the original numerical Grip record. [The
decoder](../cx/film_audit.py) checked every 1280 × 720 RGB frame,
the encoded rate, duration and every 40 ms trace timestamp with CUDA
hidden. It took 1.05 s with a 68 °C package peak. Output remains
local. Recheck with the installed GPU interpreter on one supervised
CPU lane using `cx.cool cx.film_audit DIRECTORY_NAME`, passing the
specific folder beneath `.local/cxcloth/views`. Each export has a new
directory. No new dynamics, task credit or real-world evidence.
