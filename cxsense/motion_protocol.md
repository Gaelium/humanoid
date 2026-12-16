# cxmotion01 · Can a depth veto work while both arms move?

**Shadow decisions only.** The [last stationary check](cxrefresh01.md)
could not see anything changing afterwards. Test whether the same
camera can distinguish a new object from the approaching robot's own
motion. Do not change the recorded commands, score an avoidance or
issue a hardware recommendation. Keep earlier 3.3.7 decisions and
physics intact. Based on the [pruning diagnosis](cxray02.md), render
observations and controls together using the separate 4.1.0 model.

## Locked motion and views

Use [cxplate01](cxplate01.csv) S/native plate/room, the same recording
as [cxrigid01](../cx/RIGID.md). Verify the original rows, 20 Hz tape
and serialized XML by digest. Load only numeric states, phase and
time. Compile the matched plate XML from cxray02. Forward-evaluate
recorded coordinates, velocities and controls at each frame with
no integration. The 20 Hz callback captures post-step positions
labelled by the step start, a common 250 µs offset.

Take 16 equally spaced end indices rounded down from the second through
the last recorded frame of each of Approach and Reach. Compare each
index i with its immediate predecessor 50 ms earlier. No hand-object
transport, lift or successful execution can be inferred. These 32
points share one trajectory. Do not infer independent home-level
uncertainty or continuous detection between images.

Transform the physically perturbed right camera rigidly with the
chassis. Retain its seeded installation errors, 512 × 384 rays,
0.28–3 m optical range, 5.5% dropout, [range noise](protocol.md)
and uint16 millimetres. This is an instantaneous exposure, without
a rolling scan. Draw range noise on **every** pixel, including missing
ones, in raster order. The same index has the same noise and dropout
across interventions. This avoids changing all later noise assignments
when an inserted object changes the valid mask. The poses, ray
intersection labels, camera errors and scoring masks never enter
a decision.

| Second image | Question |
|---|---|
| moving | Can the check pass during ordinary execution without an intrusion? |
| can | Does an inserted 58 × 124 mm canister 210 mm toward −Y from the plate cause an explicit change? |
| frozen | Does the first pose repeated with new noise cause a false pause? |
| outage | What happens when every return is missing? |

The canister follows the [registered insertion](refresh_protocol.md).
Check penetration in the reposed model. Record all intersections,
including any physically impossible ones, outside the primary
denominator. The event is an instantaneous optical perturbation,
with no new forces or continuation of motion. Frozen holds the pose
for the second exposure. Its delayed encoder packet still describes
the earlier pose. A fifth scenario has identical observations to
moving, followed by a later change. Reuse that exact decision and
count unflagged late changes without granting extra observations,
timing samples or credit.

## Competing checks

D receives only the two depth frames. M and P additionally receive
simulated delayed [output encoders](../robot/instruments.py).
Use the same seed, axis offsets, geared quantization, measured
finger-slide increments and wheel scale errors as the plate request.
Supply readings at i−2 and i−1. The 50 ms lag matches one tape sample
and exceeds the 20 ms actuation delay. No interpolation of ground
truth. Gaps or mismatched calibration are unknown. In the encoder
methods fail closed if odometry implies over 40 mm translation or
0.05 rad turn during one frame.

- **D** uses the unchanged registered [two-image test](refresh_protocol.md)
  on raw input. It assumes a stationary platform and background.
- **M** masks the robot. Compile a separate robot from nominal chassis
  and arm geometry. Remove every external primitive before the first
  projection. At each delayed reading set the twelve measured arm
  joints and four measured finger slides. Compute the nominal
  counterweight linkage and leave the passive centering slider at
  zero. Do not read the actual base or item pose. Project the nominal
  robot on CUDA from the nominal right camera. Dilate the union of
  projected robot hits by eight pixels in each direction. At 0.8 m
  this is roughly 17 mm to tolerate stale poses and mounting error.
  Exclude the same pixels in both frames, then run D. This intentional
  loss of monitored area can hide an intrusion.
- **P** adds delayed wheel compensation to M. Estimate constant-curvature
  displacement from the older encoder interval. Transform the first
  measured point cloud into the newer camera frame, assigning the
  nearest projected depth to each pixel without filling holes. Exclude
  the union mask before and after projection. Assume a level base.
  No pitch, roll, slip or acceleration correction. Run D.

No choice receives the phase, trajectory, canister, task label, seed,
scoring mask, command, calibrated simulator camera extrinsic error or
future packet. The check returns pass, unknown or changed. A pass
leaves a hypothetical prior choice intact. Never interpret it as a
safety authorization.

## Criteria and cost

Primary evaluation is M versus D. P is a secondary control. For each
phase count ordinary pauses, frozen pauses, outages and every outcome
on all inserted images. A usable observation requires no inserted
penetration beyond 10⁻⁶ mm and at least 15 measured canister pixels
in a 5 × 5 window at least 5 mm closer than their paired ordinary
values. This test uses unmasked sensor output identically for
all methods. Count hidden and intersecting cases separately.
Credit an attributable detection **only** if this condition holds,
the ordinary pair passed, and the paired insertion gave an explicit
change. Report matched gains and losses versus D even when D pauses
on the ordinary motion.

To advance either candidate to another shadow study, require in *each*
phase at least eight usable observations, ≥90% attributable detections
on these, ≤2/16 ordinary pauses, ≤1/16 frozen pauses and 16/16 unknown
outage stops. Require at least four net additional attributable
detections overall versus D, and ≤40 ms p95 wall time across unique
decisions for that method. This reserves 10 ms of a 50 ms period but
omits camera capture, depth calculation, communication and physical
stopping delay. Test results cannot set stopping distances.

On the first and last pair per phase verify the three dynamic casts
against native 4.1.0 CPU rays, including identical measured images,
valid masks, article attribution and valid depths within 10⁻⁸ m.
Independently regenerate each mask on the CPU and demand identical
prepared image bytes and matching D records within the same score
tolerance. Require all checks for advancement. Keep all discrepancies.

Alternate the first method by frame index and scenario. Include both
self-projections in **each** M and P invocation. Report monotonic wall
times including kinematics, projections, dilation, transfers,
synchronization, depth reduction and output. Keep thermal outliers
and report preprocessing separately. Also bracket each of two
self-intersection kernel launches and the three D kernels with
individual CUDA events. Record the sums by stage. Device intervals
exclude tree construction, upload, CPU processing and readback,
and may include dispatch stalls. Report scene rendering separately.
Budget about 15–35 active seconds plus thermal rests on the single
CUDA supervisor and under 20 MB new local data. Store no new videos,
models or images for this optical replay. The original tape and its
prior rendered demonstration remain available.

```sh
bash cx/gpu.sh motion
taskset -c 28 python -m cx.cool cxsense.motionbench report
taskset -c 28 python -m cx.cool cxsense.motionbench csv
```
