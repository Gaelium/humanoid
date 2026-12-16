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
