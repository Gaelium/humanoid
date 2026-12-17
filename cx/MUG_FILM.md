# cxfilm05 · The first common mug transfer

Use the [authenticated first comparison](results/cxjoin01_table.json)
only. One right depth camera, original machine and table at
−90°, a public development case. The original checkpoint and
frozen Fable both returned range_no_object, which has no
trajectories to render. Display their responses as text. Show
the unbroken 20 Hz tape of the integrated controller from start
through the final settle, using two fixed external witness views.
Neither view is an extra observation for the controller.

These are 348 simulation frames covering 17.38 simulated seconds.
Do not accelerate, trim, duplicate or interpolate the state
sequence. The final sample is at 17.35 s and encoded playback
over 348/20 s is 17.40 s. The release error, delay and packet
count come from the simulation score. Recompute the height trace
from the recorded mug positions. Rebuild every rendered pose
from the original compiled model, qpos, qvel and ctrl using
MuJoCo 3.3.7. Require the reconstructed article center within
0.5 mm of each recorded center. Use the existing GPU and CPU
supervisors, process and memory guards and one GPU lease.
No new controller trial or real-time inference.

Run `bash cx/mug_film.sh preview`. Inspect the four keyframes,
then seal the accepted preview with `python -B -s -m cx.mug_film
report previewmug-ID` at `cx/results/cxfilm05_previewmug.json`.
Repeat using render, then decode. The independent decoder reads
the entire MP4 and confirms its hash, duration, dimensions and
frame count. Keep previews, tapes and the movie local.
