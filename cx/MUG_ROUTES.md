# cxroute01 · Can a GPU plan a continuous mug carry?

Start with the verified camera estimate in the [first G8 motion](JOIN.md).
Use only the planner's original estimate and robot declaration. Never
pass a scoring pose or the recorded successful program into the search.
Hold the scene fixed. Check its input digest and machine against the
original invocation. Preserve the registered G8 and G9 results.

Use Fable's first proposed placement, the first eight generated grasps
(or all if fewer), its five ordered base stops, both arms and both elbow
branches. Keep every proposed approach, carried path and withdrawal in
original order. Sample each line at the same 6 mm step with the
original angular wrapping, endpoint inclusion and branch jump criterion.
Each choice must have one valid approach, one complete carried path
and one withdrawal on the same arm and branch. A valid first leg
alone is insufficient. Do not stitch different proposals or branches.

Compare the CUDA float64 inverse, segment reduction and ordered path
selection to the vectorized CPU inverse of the committed Fable control.
Require the [original IK tolerances](IK.md) of 1e−9 on all coordinates,
margins and signs, zero changed branch or selection decisions and stable
repeat results. Time all inputs and result retrieval. Keep compilation
and the dense validation pass separate. Report actual guarded wall time,
unique candidate counts and the cost of repeated calculations. Require
at least 1.5× median speed over the CPU vector control before considering
integration. Evaluate a whole robot action separately before use.

This is a kinematic planning stage. It has no collision, force or task
authority. Keep the exact native obstacle checks, contact allowances,
load, gripper fit, random search, budgets and full program validation.
Never use a predicted kinematic success as permission to move.

## cxroute02 · Signed distance along the integrated motion

Use every pose from the existing 348-frame, 20 Hz table mug replay.
Use the original 3.3.7 kinematics, collision model and unmodified
Fable planning copy on the registered robot. Recheck the machine and
asset hashes and each article location. Record the exact ordered
box table independently with World.contacts. No integration or new
task takes. This retrospective geometry check is separate from the
camera-only search above. Never send a tape state into the planner.

Evaluate all eligible box pairs with the original 12 mm band.
Retain the [conservative broad phase](BOX.md) with its 0.1 µm
allowance. Test all separating axes and the vertex and crossed-edge
distances in float64 on the GPU. Preserve the frozen face overlap
metric when boxes intersect. Compare the full ordered clipped table
and the nearest robot to room box distance per frame with Fable.
Test the 28 original boundaries plus 80 skew poses. Require finite
values, error ≤1 nm, no change across the 0, 0.2, 0.8, 2, 8 and
12 mm thresholds, no omitted near pair and stable repeat results.
Any numerical disagreement blocks adoption.

Use one warm pass, then eight alternating pairs against the vector
NumPy control in the same process. Time pose input, synchronization
and all distance and room minimum outputs with geometry resident.
Exclude pose extraction from this stage ratio. Keep full wall costs
and report unique pairs separately from repeated evaluations.
Retain native checks and the original 10% improvement gate including
them before use in a planner. These recorded samples cannot certify a
sweep, non-box contacts, manipulation forces or between-frame clearance.

## Results on the recorded table transfer · 18 December UTC

**Both numerical stages passed on the registered development data.**
The 40 grasp and stop proposals produced 2,320 ordered paths and
7,040 segments. Of 160 arm and elbow combinations, 145 had feasible
kinematic choices for all three stages. Both methods selected the
first proposal with path indices 0, 14 and 46. The largest coordinate
difference was 3.59 × 10⁻¹⁵ or less. No point, jump, segment, path
or selection decision changed across eight paired timings. The
integrated controller already chose its first physical candidate
in this task. Screening later choices would require extra work there.

The first native vectorization of the recorded box poses disagreed
with the original table. Restoring the contiguous row-major rotation
layout used by World.contacts restored exact equality. No comparison
failed after that correction. For each of 348 recorded poses, the
device tested 1,687 pairs. It sent 8,512 to the narrow phase and
retained all 8,375 inside the band. Worst gap difference was below
9 × 10⁻¹⁸ m. No threshold or closest-room result changed. The 108
additional boundary and skew tests agreed. None of the 370 eligible
robot-room pairs per frame entered the band. This gives no bound on
intermediate contacts, non-box shapes or other rooms.

| Stage | Evaluations per pass | Median CUDA event | Median GPU wall | Median CPU process | Median paced CPU wall |
|---|---:|---:|---:|---:|---:|
| Arm and branch IK with path selection | 551,040 | 1.630 ms | 4.781 ms | 188.69 ms | 1,548.28 ms |
| Signed box contacts and room minimum | 587,076 | 4.968 ms | 7.438 ms | 147.11 ms | 1,268.71 ms |

With all eight repeats there were 4,408,320 IK evaluations in
37.60 ms of timed GPU calls and 4,696,608 pair evaluations in
431.32 ms of timed calls. One preemption can dominate a short call.
For planning the whole guard took 38.78 s, 338.82 s with admission,
192 MiB worker allocation, package peak 65 °C, GPU peak 43 °C.
For contacts those numbers were 39.43 s, 339.50 s, 160 MiB, 68 °C
and 43 °C. The 16.67 s mixed planning span returned three PID
samples, all 1% SM. The 11.24 s mixed box span returned none. Neither
series resolves SM occupancy during the brief calls. Guarded stage
ratios are affected by host pacing. No complete action, collision
clearance, controller adoption or task improvement follows from them.
