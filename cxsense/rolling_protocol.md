# cxwheel02 · Can camera motion or actuator feedback catch a sliding base?

The [preceding sensor test](cxwheel01.md) found 21 missed windows
on a bin trial after arm contact. Raw wheel odometry also missed
plate motion after a separate contact. No new sensing hardware
is needed to test two possible explanations using archived evidence.

## Scope and fixed rules

Use all 20 distinct cxview02 tapes, 8,494 overlapping intervals
from eight requests. Use only 20 Hz observations at recorded times.
The reference remains the 4 mm rigid-camera anchor criterion over
the last three snapshots. Reproduce P and every registered miss
and quiet-hold count. Keep timestamps, mechanism, scenes, effort
limits and raw trajectories fixed. These are offline observations,
with no intervention, no new control credit and no new rooms.

1. **P** is the prior command and encoder veto.
2. **Camera** uses the frozen plane checks from cxview05, retaining
   any earlier refusal as in cxview06. Compare the latest right
   exposure with the preceding ones 50 and 100 ms earlier. A
   missing reference holds without earning motion detection credit.
   Use the nominal right sensor and existing cxmotion frame model
   at the recorded free-joint pose. Capture all visible surfaces,
   including robot and moving object. A moving arm can cause extra
   holds. No masking, sample interpolation, frame labels, injected
   drift, distinction by phase or retuning after evaluation.
3. **Latch** compares measured lift, shoulder and elbow positions
   to the actual applied position-servo inputs on both arms. Use
   the simulated quantized Sensors readings including fixed zero
   offsets. Require the same sign of demand at or above each axis'
   peak static effort on two successive samples and a change of
   at most two encoder counts between them. Use the servo position
   gain, omitting damping in this low-motion screen. Latch until
   end of recording. Never use true contact, pose, event times or
   phase labels. This is a saturation proxy. Never equate this
   with a measured contact force or automated stop response.
4. Compare P, Camera, P plus Camera, P plus Latch, and all three.
   Each additional channel can only veto. No release of a latch
   without a separately reviewed recovery.

Test the latch against all archived collision times after the
decisions. A timely detection must be no earlier than contact and
at most 250 ms later. Report every early, late or missing alarm and
each alarm in a collision-free recording. Require every collision
detected on time and zero false alarms for latch promotion. Timing
is an engineering screen for a diagnosis, with no physical safety
claim. A combined standstill veto can advance only with zero missed
moving windows and at most 10% quiet holds overall. A candidate
including the latch must pass both tests. Count missing camera
references separately. Give recording-level counts and paired
95% request resampling as in cxwheel01. Never treat overlapping
frames as independent. Keep all failure traces.

## Reproduction and numerical checks

Read each published tape by hash using the original 3.3.7 native
environment. Rebuild the exact original XML from the public G8
request, check matching assets and joint layout. Use the recorded
base pose only to synthesize photons and independently score motion.
Keep sensing and scoring interfaces separate. Export the native
visible geometry transforms under the local study folder for
comparison. Keep every binary and all images local.

Reconstruct the same kinematic snapshots in MuJoCo 4.1.0. Require
matching XML digest, visible IDs, primitive types, sizes and transforms
to 10⁻¹². Never load an older binary model into a newer runtime.
Use the guarded CUDA FP64 renderer for all 8,534 exposures.
At the first, middle and last exposure in each tape, compare against
the modern CPU renderer, alternating order. Require identical valid
masks and integer images, no changed article ID, and depth difference
at most 10⁻⁸ m. Record raw label differences and elapsed times.
Composition and noise use the same recorded seed and frame index
on both backends. Repeating a seed across variants preserves the
original condition. It does not produce independent optical samples.

Use `cxsense.rolling native` under the CPU guard. Run
`bash cx/gpu.sh rolling-smoke --paced` before
`bash cx/gpu.sh rolling --paced`. Use `native-resume` and
`rolling-resume` only after review of a stopped attempt.
Read back via `cxsense.rolling report` with CUDA hidden under the
modern CPU guard. Retain separate elapsed time, suspension and
active timing estimates. No physical camera or purchase.

### Source preflight correction

The first native preflight at `b18c3602703f35a1b4e12e2e161ce9aa5146c01a`
stopped before processing a frame. Its assertion incorrectly excluded
the machine's independent wrist clock. The lift, shoulder and elbow
axes run outside that clock. The replacement requires the installed
clock, verifies all six drive names and rejects overlap with any
clocked wrist ID. Retain the empty `cxwheel02native` attempt and
write the new native journal under `cxwheel02bridge`. No trajectory,
policy, threshold or score changed.
