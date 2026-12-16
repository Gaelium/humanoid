# cxcase01 · Can the yaw drive recover side-wall clearance?

## Freeze before collection

On the public G7 E executions with the checkpoint controller, Fable's
flatmixed changed 135 outcomes. Among the 49 losses, 35 named a yaw
housing against a side or opposite return in the sampled route check.
This points to a specific mechanical decision. Reuse its real screening
poses before paying for a new dynamics campaign. Compare all 35
witnesses, the other 14 losses and all 86 gains. No selection on new
outcomes. The previous outcomes select these groups, so never estimate a
household success rate from this study.

Use the reviewed `9824e719022a6a34198d291a9e92998af14a4aaa`
development observations `fxhwctl-flatmixed-01` and the original
Codex checkpoint. Reconstruct **C** with unmodified route selection,
legacy MuJoCo 3.3.7 and the frozen Fable post-compile geometry edits.
Recheck room hash, stop, selected arm, option count, sample witness
and minimum distance against the owner-side observations. Mark a
refusal as such. Do not fabricate an approach for an infeasible
program. Extract both forearm case poses and every existing side and
opposite return from the very same selected sweep, including stage
boundaries and the original ≤75 ms grid. Keep the actual state given
to the screen even if a shifted stop was tried after the first one.
Audit the published fixed geometry, transform axes, wall count,
timestep count and captured samples before admitting a panel.

The first diagnostic is the 35 witness subset. Publish all losses
and gains before accepting a design for dynamics. Leave all computed
positions private. The procedure reads only approved development
rows. It does not replay the independent working copy.

## Engineering alternative

Keep the 94 × 100 × 78 mm box intact, parallel to the forearm. Keep
the flat beam and one slim and one broad hand. The single primary
change moves the yaw drive **167 mm along the link**, from local x
−57 to +110 mm at the same z 84 mm. The original Codex drive used
x 110 and z 119 mm. Keeping the lower height isolates the horizontal
effect, preserves axial volume for the wrist and avoids moving the
package past the back of the elbow. The reference box occupies
x 63–157 mm when placed forward. It must be integrated around the
load path and the belt. The present volumes intersect the beam and
do not constitute a verified internal design. Reroute the beam or
provide a split rail with measured stiffness before build release.

Include original C, the primary forward move, ±10 mm tolerance probes
about that move, and the original x and z location. The last is a
housing-only control on C's motion, not an A trajectory. No resizing,
per-case selection, arm-specific edits or task-dependent reconfiguration.

For upright rectangular prisms use the maximum of their five unique
separating-axis gaps. A negative sign represents strict overlap and
a positive value gives a conservative lower bound on separation.
The bound can be smaller than Euclidean corner distance. Report
minimum gap over both arms, walls and all sampled times. A wall-free
path is inapplicable. Do not attribute a lack of observed contact to
a new success. Samples can miss intervening events and these tests
do not check the robot against itself or against a different obstacle.

## Independent numerical checks

Test the double CPU expression against a separate explicit vertex
projection on small synthetic cases including zero separation, deep
overlap, inclined axes in plan and separation in height. Compare
the Warp CUDA result against CPU for every entry with tolerance
10⁻⁹ m. Compare sign at 0 and 4 mm excluding values within 10⁻⁹ m
of a boundary and list all such ambiguous entries. Recheck warm
repeatability. Require numerical agreement before interpretation.
Time eight alternating vector CPU and GPU calls after a warm-up,
including upload and readback. Keep setup, CUDA events and thermal
rests distinct. No extrapolation to whole planner speed.

Advance the **fixed primary location only** to a new integrated
route comparison if at least half the 35 witness paths reach a
minimum wall gap of 4 mm and no more than two previously positive
G7 gains cross from ≥4 to <4 mm. Report any new intersections by
group and request. New self, overhead or wall interference found
later must be reported independently. Never promote a physical
design from this screen alone.

## Reproduce

Use the [resource guards](GPU.md) in the Codex root. Point the native
collector at the explicitly authorized read-only development runs.
Use `--resume` only for an existing journal. Keep observation files off
Git. Do not inspect any other Fable batch.

```bash
taskset -c 28 nice -n 15 python -m cx.cool cx.case_panel --observations "$CX_FABLE_DIR/.local/fable/runs" --panel witnesses
taskset -c 28 nice -n 15 python -m cx.cool cx.case_panel --observations "$CX_FABLE_DIR/.local/fable/runs" --panel full --resume
bash cx/gpu.sh case-witnesses
bash cx/gpu.sh case-full
```
