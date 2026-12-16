# cxmug02 · Does a visible handle enable a transfer?

The [cxangle01 screen](cxangle01.md) refused clearly visible mugs even
before looking for their handles. The [axis study](axis_protocol.md)
changes only the mug heading restriction on the body fit. On 2026-12-16
UTC, before reading cxangle02 outcomes, select the following paired
**development** actions. Freeze this protocol and its implementation
before any action. No household data or reserved evaluation is involved.

## Eight requests and three choices

Use `cxsense.angles.scene` unmodified on each of table, bench, counter
and bar. In each layout use −90° (a previous common refusal) and −45°
(a previous acceptance with the initial body fit). Preserve all eight
requests regardless of detection, feasibility, latency or result. These
are four linked layout pairs. The second offset is a regression control.
Keep all repeated observations coupled by layout in interval estimates.

| Method | Body fit | Direction |
|---|---|---|
| S | Checkpoint, side panels included | Original folded angle or default |
| B | Same as S | Direct stem required |
| U | Same estimator with mug axis eligibility relaxed | Direct stem required |

Use a single right-post frame with cxangle01's paired physical mount.
No additional exposures or alternate plans. Verify the right-image
digest and seed against the [first registered challenge](cxangle01.csv).
Require the same S and B estimates or refusals to the precision of the
archived measurements. Supply just the calibrated image and task to
each estimator. The planner receives the estimate and `sight.brief` with
seed zero and machine parameters. The true room, layout name, case
offset, channel seed, scoring inputs and visibility labels never enter
planning. Retain the default frozen Fable planner from
`9824e719022a6a34198d291a9e92998af14a4aaa` through `cx.frozen`. Keep
the original checkpoint plant at
`0db3004dc9689f8f8f0aa4af2199df5ce8d044ee` with the declared mount.
Use the actual native gap, force, controller, reach, segment times and
grasp. No effort adjustment or feedback change.

## Geometry and command identity

Apply the same two-post assembly for frame synthesis, plan search,
diagnostics and delayed physical execution. Check identical robot XML
for optical, planning and action models, including both camera housings.
Check identical complete physical XML and initial state for imaging
and dynamics. The planning copy contains only the estimated scene, with
the planner's native contact query margins. It must never receive the
hidden scene. Preserve the actual scenario for the final dynamic action.

Allow cached planning only for exactly equal estimated rooms in one
request. Preserve the complete numerical program in local records.
Binding includes the planning source, input estimate, image and world
digests, initial state, delayed channel seed, full program parameters,
arm limits, path segments, gap, effort, controller configuration and
reach. Reject feedback hooks and runtime command mutation. Reuse an
execution only for byte-identical commands and binding in the same
request. Store source identifiers, outcome digests and timings for
every copy. Path hashes alone cannot authorize reuse.

Keep the 200 Hz delayed lossy control, 250 μs solver steps and seeded
loss stream. Require matching initial states and verify delay and drop
counts independently from each seed and action length. Keep all G8
gates including predicted clearance, contact, acquisition, slip, carry,
lift, placement, stable final support, release and actuator limitations.
The reported true-room open-hand path clearance is post-choice only.
It cannot certify the carried geometry or a continuous dynamic trajectory.

## Evidence and decisions

- Primary outcome is unchanged G8 credit. Require actual execution,
  nonnegative planned clearance and no scorer events. A refused request
  receives zero. Report outcomes and gains and losses separately on
  four challenge and four regression requests, and on the fixed eight.
  Report descriptive Wilson 95% summaries and paired 95% intervals from
  10,000 whole-layout resamples retaining both offsets.
- The G8 10 N peak support gate applies to plates, bowls and spoons.
  Mugs still require successful final support. Report a second,
  conservative transfer outcome requiring G8 credit plus support excess
  ≤10 N at all 5 ms monitor samples from 0.30 s onwards, and no negative
  sampled open-hand clearance in the post-choice diagnostic. Record the
  full-run sampled support maximum including initialization separately.
  Log peak per-pad normal load, samples above 12 N and the per-step
  wrist motor audit. These are simulation diagnostics. No physical
  force or fracture limit is established.
- Retain U for broader development only if it restores ≥2 challenge
  credits versus both S and B, loses no credited regression against
  either, adds no collision or actuator failure, keeps all regained
  credit under the conservative outcome and requires ≤60 s planning
  CPU per request. No selective broad-panel gain claim is permitted.
- Record raw events, estimate and plan latency, simulated action duration,
  simulation wall time, CPU and memory, requested effort, intervention
  count and continuous 20 Hz local replay tapes for every unique
  execution, including failures. Report refusals separately from actions.
  Distinguish thermal pauses from simulated time. No physical operation.

## Reproduction

Use one assigned CPU with the shared thermal and storage guards. Keep
CUDA disabled. After an interruption `resume` requires identical inputs.

```sh
taskset -c 28 nice -n 15 python -m cx.cool cxsense.transfer run
taskset -c 28 nice -n 15 python -m cx.cool cxsense.transfer report
taskset -c 28 nice -n 15 python -m cx.cool cxsense.transfer csv
```
