# cxjoin01 · Can the robot actually put the mug down?

## Original controls and a decision to make

The [direct stem study](../cxsense/cxangle02.md) recovered 23
previously refused headings in images. It did not lift a single
object. The [nine-action panel](../cxsense/cxview02.md) showed
a real regression when a general estimator changed the estimated
plate pose by less than a millimetre. Keep the strongest supported
control as shipped for non-mugs, and isolate one restricted change.
Use the original single right camera here. This is a new comparison,
separate from the registered **two-housing** cxmug02 and from the
uninterrupted public room experiment.

## Cases fixed before actions

Use the unaltered `cxsense.angles.scene` with its fixed article,
wall, load and noise values. All are public development cases.
The eight conditions are indexed in the order below.

| Index | Layout | Offset |
|---|---|---:|
| 0 | table | −90° |
| 1 | table | −45° |
| 2 | counter | −90° |
| 3 | counter | −45° |
| 4 | bench | −90° |
| 5 | bench | −45° |
| 6 | bar | −90° |
| 7 | bar | −45° |

Use both offsets in all layouts, independent of first outcomes.
Offset is relative to the view, with the original shape adjustment.
The 90° challenges test known body-fit refusals. The 45° controls
test the cost of demanding direction. Do not infer population
success. Keep offsets paired by layout for intervals. Never
inspect reserved scenes.

## Choices

| Key | Physical machine | Controller |
|---|---|---|
| k | Checkpoint | Real checkpoint G8 `home_percept.solve`, sidescan |
| s | Checkpoint | Frozen Fable G8 `sight.attempt`, S |
| i | Checkpoint | Fable S with Codex U and accelerated single-arm V |
| u | Checkpoint | Fable S with U only |
| m | Flatmixed | Same as i |
| f | Forward housing on flatmixed | Same as i |

Run k, s and i on all eight. On both table and counter pairs
also run u, m and f. For u versus i require identical planning
inputs, checks, candidate counts, full commands, paths, events,
state digests and score. Take no acceleration credit if these
differ. No outcome copying. Test one component at a time by
comparing u to s, i to u, m to i and f to m. The s and k
controllers both retain checkpoint side detection. S changes
the planner and executor. Credit the Fable implementation to
`9824e719022a6a34198d291a9e92998af14a4aaa`, and original sensing,
plant and control to `0db3004dc9689f8f8f0aa4af2199df5ce8d044ee`.
No optional safety feature, supplementary depth exposure,
force increase, learned case identifier or room-dependent
planner options. No goal, gripper or clearance relaxation.

Give every estimator just task, calibration and one frame.
Verify the registered view on the same hardware in each pair.
Pass only machine options, category, mount, estimated geometry
and seed zero to planning. Keep the actual seed for imaging and
the inherited lossy channel. Use the checkpoint nominal sidescan
request with external scene and seed replaced, with no second
physical camera. Rebuild the actual imaging, planning and
execution robot for m and f, recording both the full scene
and robot-only fingerprints. Those physical changes can also
change visibility. Do not require identical pixels across
different machines. Every comparison on the same hardware
requires matching scene, asset, initial state and frame hashes.
Check the command, delayed feedback and start state before
scoring. Native MuJoCo 3.3.7, 250 µs steps, 200 Hz delayed
controller. Keep continuous local 20 Hz tapes for every
executed request, including failures.

## Credit and check points

Require complete G8 success with no events and nonnegative
predicted clearance. Report the stricter subset with no monitor
interference separately and use it for advancement. A refusal,
failed grasp, excessive slip, collision, tip, actuator failure or
unfinished release earns no strict credit. Count interrupted jobs
as missing until explicitly resumed in a new folder after review.
Do not replace a completed result. Report matched gains and
losses, Wilson intervals and uncertainty over whole layouts,
planning time (wall and process), execution time, measured duty,
peak memory, exposure to the native control and actual interventions.
Only consider a method for a broader simulation if it adds a
strict transfer over **each** control without any strict loss,
new collision or tip. Record failures even when a new motion
is better than refusing by some other metric. Do not promote
a physical configuration on this evidence. The housing shift has
not cleared the design envelope. Latency and untested materials
also prohibit a deployment claim.

Run one registered cell with `bash cx/join.sh 0 k`, changing
only the two arguments above. Use the original cxtwin01 limits
and native lease, with five cool minutes before entry. Leave
the running CPU benchmark and its speed unchanged. No third
worker. Bind code at launch, keep unique directories and read
only complete attempts. Freeze the comparison before scoring.
These early actions test the single-view path of the combined
controller. Its monitored path requires its own matched
disturbance comparison. Never count these as retries or
claim a complete kitchen chore from a single mug.

## Recorded observer failure · 17 December UTC

The [first i invocation](results/cxjoin01_start.json) at table
−90° wrote a 348-frame tape and exited nonzero before producing
a result. Fable's `sight.score` stores a pose measurement in
`error`, also used for tracebacks. The Codex observer wrongly
treated that dictionary as an exception. Frozen Fable, the
estimator, controller, score and case order are unchanged.
Validate the measurement structure and still reject traceback
strings, execution errors and failed true-room checks.

Use a fresh invocation with the same physical inputs. Require the
entire compressed recording to match the preserved first take
before accepting a repeat. No credit or timing from the failed
start. Include its conservative exposure bound in the primary
timing analysis. Keep both previously verified range refusals.
Do not count this as an extra trial or as an autonomous retry.
