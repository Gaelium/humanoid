# cxbox01 · Can accelerated culling help the two-arm planner?

The public D plate action entered at 23:15:53 UTC on 16 December
2026 and still occupied the native worker 20 minutes later. The
existing V optimization covers seven one-arm tasks. The two-arm
dish planner instead checks many pairs of boxes at each state.
Determine whether reducing the number of pairs could lower its
CPU cost while preserving the original narrow phase. A timing
improvement here is not a planner or task success.

## Immutable numerical controls

Use `ExactWorld.near_boxes` from Fable
`9824e719022a6a34198d291a9e92998af14a4aaa`,
`fable/skills_bimanual.py`. Use the same 64 previously authenticated
states in [cxrigid01](RIGID.md) from the native plate motion in
cxplate01. Replay qpos only for geometry. Verify model inventory,
kinematics, complete pair order and input hashes. Do not use the
unqualified device release model. No force or posture is generated
by this screen. No reserved input. Retain all body pairs eligible
under the original world filters.

First measure the unmodified Fable routine and a CPU cull in
the native 3.3.7 environment. Then compare a Warp implementation
on CPU and GPU using the same transmitted geometry. A pair can
only be culled if the centres are further apart than the sum of
their original radii plus the band, or if a face-normal axis
already separates them by more than the band. Expand screening
by 0.1 µm. Keep equality and ambiguous cases. Preserve the
original exact routine on the retained indices, in the original
order. Keep all its cross axes, witness rules, MuJoCo refinement
and physical contact checks. Neither camera nor collision data
feeds back into this benchmark.

Compare single-state dispatch and batches of 8 and 64 on the
same states. Repeats measure throughput only. Separate memory
transfers, CPU rechecking and kinematic setup. The CPU proposal
and the Warp proposal may differ in candidate count. All must
retain every original near pair and reproduce the complete
ordered original distance table bit for bit after its native
recheck. Require finite data. Stress short separations, parallel
and rotated boxes, and the margin with synthetic cases.

Consider testing inside the planner only on exact agreement and
a projected ≥10% improvement in the applicable geometry stage
including transfer and native recheck. Do not adopt a device
solution based solely on resident batch times. Check the
end-to-end controller separately. Different MuJoCo versions
in the current native and CUDA environments preclude an
unqualified solver substitution. Record the CPU alternative
even if faster. No new household outcome is credited.

Use the same storage, heat, primary worker, CPU and GPU leases
as the other bounded overlap pilots. Do not overlap a garment
job or audit. Test under the same measured CPU budget and wall
pacing as approved by the coupled trial on GPU. Preserve the
canonical native timing series and all original controls.
