# cxik01 · GPU screening of ordinary grasp and placement proposals

## Why run this

Five difficult refusal pairs remain in [the G7 timing panel](PLAN.md).
The historical planner also needs many reachability checks when a
collision or wrist limit forces another approach. A fast path filter
would be useful only when grouped by request and before expensive
contact checks. Test both the per-request size and the much larger
offline aggregate. Preserve the vectorized Fable control and the
existing scalar search and scoring order.

## Frozen inputs

Use the 14 public requests from cxplan01, seven task families. Select
the original hardware and M observations with Fable
`9824e719022a6a34198d291a9e92998af14a4aaa`. Use each skill's original
placement proposals at the requested heading and the full set of
its original grasps. At every grip and corresponding release pose
enumerate the five nominal stops and Fable's straight pre-approach
offsets (Codex port in cx.motion). No initial reach or collision
filter. Deduplicate exact start, goal and chassis X. Use up to 128
evenly spaced entries per request, indices rounded down. No
selection by result.

Use the nominal fixed base yaw and zero lateral shift, original arm
parameters, signs and bounds, both arms and both elbow branches.
Densify lines using the original 6 mm linear sampling distance and
at least two intervals. The other pose dimensions are constant along
each line. Evaluate the entire closed interval including both ends.
No interpolation between samples is certified. Preserve candidate
order in every implementation. Guard the CPU preparation and save
the panel as immutable private numeric arrays. No telemetry, logs
or invalid approaches enter a policy as observations.

## Control and alternatives

Use the isolated frozen Fable inverse over the entire provided
station array in one vector call per arm and branch. Compute minimum
signed reach and joint margin over each line. The mixed units (m or
rad) retain the original test of the margin's sign. The CUDA treatment
uses a Warp float64 kernel with assignment per pose and signed
double minimum reduction per segment. The dense version returns all
six joint values and point and segment margins. Compact returns
only the segment margins. Time the same vector CPU reference against
both versions in the same process. Check the actual CUDA path first
on disjoint synthetic poses.

For the aggregate and every individual room, discard one warm call
per method then alternate vector, dense, compact with the reverse
order across eight measured repetitions. Include segment setup,
device input transfer, launch, synchronization and readback. Exclude
common candidate proposal generation, pose interpolation and
persistent buffer allocation. Report startup separately. Keep
outliers and temperature rests. Device events time the kernel only.
Compute agreement, signs and output hashes outside the timed region.

Require every available coordinate and signed margin to differ from
CPU by at most 10⁻⁹ in its original units, no change to any tested
feasibility decision and bitwise repeatability of each method.
Any nonfinite result is invalid. Require ≥1.5× median compact speed
over the vector control for the measured workload size before
advancing to a shadow planner. This is a candidate filtering test
only. The dense transfer cost is reported separately. Never infer
clearance, feasibility between samples, full planning latency or
successful execution. No original arm motion changes.

## Reproduction

```bash
source scripts/env.sh
bash cx/gpu.sh ik-smoke
python -m robot.storage --gb .3 taskset -c 28 nice -n 15 python -m cx.cool cx.ik_panel
bash cx/gpu.sh ik
```

Keep the paired measurements and failures separate from cxplan01.
A lack of per-request speedup would leave short searches on the CPU.
Do not tune batching thresholds on the sealed home evaluation.
