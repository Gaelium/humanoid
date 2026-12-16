# Mug development protocols · cxmug01 and cxangle01

Freeze the source, criteria and cases before execution. These two
studies use public development data and additional disclosed layouts.
They do not open either line's reserved evaluation. No physical operation.

The [one-frame pilot](cxview02.md) fixed the mug slip but also lost a
plate. Its grip command, pose filter and handle estimator changed together.
Keep frozen S for general comparison. Isolate those factors on the five G8
mug requests and test what a camera can actually know when the handle is
hidden. No additional whole-panel gain may be inferred by selecting prior
outcomes.

## cxmug01 · A matched factorial experiment

Use the same checkpoint (0db3004dc9689f8f8f0aa4af2199df5ce8d044ee),
plant, initial states, frame hashes, 20 ms channel and G8 scorer as
cxview02. Use the default Fable planner at
`9824e719022a6a34198d291a9e92998af14a4aaa`, through the reviewed
`cx.frozen` export. Five mug requests in order both, item, nominal, same,
room. Every request receives all eight combinations, with refusals kept.

| Code | Input geometry | Direction |
|---|---|---|
| S | Exact checkpoint pose plus side planes, checked against frozen S | Original half-turn axis or prior |
| D | Same S geometry | Resolve sign by optical votes, then by exclusion if needed |
| F | Remove isolated returns, apply qualified level-floor fit, refit pose and side planes | Original half-turn axis or prior |
| FD | Same as F | Same sign test as D |

Use the [cxview01 filter](protocol.md) and [cxview02 sign tests](action_protocol.md).
Only the sign may change between S and D or between F and FD. Preserve
mass, friction, fitted size and the measured axis. Reject an unresolved
sign explicitly in D and FD. Keep the approach probe diagnostic separate
from decision-making in all four arms of the experiment. Non-mug requests
map to S. Inputs to estimation are task, calibration and the optical frame.
The Fable planning brief contains no scene ID or generator seed.

Cross these choices with **native**, the exact per-jaw effort the planner
selected, and **test12**, 12 N per jaw in simulation. Do not hard-code a
9 N native value. The reference top grasp has a 9 N minimum and the
planner may request more. Deep-copy each planned program, preserving its
timing, gap, reach, controller and physics while changing only the requested
effort for the second execution. The true room and physical seed are used
for observation generation and for dynamics and scoring after the choice.

A repeated planning input within a request may share its plan. A physical
execution may be reused only within that same case when the full binding
matches. Hash the estimated room, source, channel seed, frame, scene and
initial state plus the complete command object, including arms, segments,
gap, effort, reach, control settings and initial configuration. Reject
feedback hooks. Check for runtime mutation. Do not use the legacy path
digest alone. Export plan sharing and execution reuse separately. Require
equal paths across each force pair and distinct command digests whenever
effort differs. The unchanged S native cell must reproduce all five
cxview02 S paths and terminal states for the matched comparison to hold.

### Outcomes and decision rules

- Primary comparison is D native versus S native. Report all twelve
  one-factor contrasts independently using paired gains and losses, plus
  raw events, drift, refusals, action duration, estimator wall time, planner
  wall and process time, simulation time, interventions and Wilson 95%
  summaries per five attempts. A task-mix interval is undefined for one
  category. No independent-home confidence claim.
- Retain a method for further investigation only if it recovers at least
  one S failure, loses no S successes, introduces no collision, actuator
  gate or other scored failure and stays below 60 s maximum planner CPU per
  request. Any new hidden-angle error is a separate qualification failure
  for estimating directed pose. Test12 stays a diagnostic even if credited.
- Read the frozen observer's per-step requested and applied torque for all
  six wrist axes, and record the separate peak wrist wrench moment. Sum
  normal reactions over all mug contacts on each pad at each 5 ms monitor
  sample. Record per-pad maxima, phase and time of the global maximum,
  cumulative sampled time above 9, 12, 18 and 22 N on any pad, and peak
  support excess over article weight. These are scoring-only measurements.
  Sampled peaks can miss transients. The 10 N checkpoint support gate
  applies to plate, bowl and spoon. It is not a mug squeeze limit.
- Preserve the 20 Hz local state tapes. Compare only against audited,
  input-matched fxsight07 and fxsight08 S observations using the optional
  `archive` command. Recheck their full JSONL digests. Fxsight08 includes a
  depth field, different mass/friction assumptions and handle inference.
  Its wall times came from different jobs. This comparison avoids
  rerunning the voxel field and does not reproduce that implementation.

### Fragility and the upper force question

The 12 N comparator limits the new experimental command to one third
above the 9 N reference minimum. It is below the pilot's 18.045 N in
the lost mug case. **No safe contact force for household drinkware has
been established.** Hold the ordinary reference at native settings in
simulation and flag every sampled peak above 12 N. A command limit does
not bound a contact impulse. Unknown condition, thin walls, pad compliance,
local tensile stress and defects preclude a universal limit. The
[NIST fractography guide](https://nvlpubs.nist.gov/nistpubs/specialpublications/NIST.SP.960-16e2.pdf#page=108)
describes the roles of tensile stress and flaw severity in brittle failure.

For scale only, two vertical friction contacts at assumed μ = 0.25
and 12 N per side can support at most 6 N statically in this simple
model. With Fable's 2.2 load factor the corresponding idealized mass is
about 278 g, before any taper. Slippery, tapered or filled mugs may
require a different grasp, support from below or refusal. Rigid-body
success cannot establish fracture safety. Any real limit would require
separate material-specific validation and contact-force measurements.

## cxangle01 · Hidden handle and bounded reobservation

New optical-only challenge, with the cxview01 two-post plant and nominal
noise. Four fixed layouts use the following dimensions in millimetres.
X is measured at the planned stop. Camera addresses and ray generation
remain unchanged.

| Layout | Surface Z | X | Y | Drive | Diameter × height | Shape | Mass g |
|---|---:|---:|---:|---:|---|---|---:|
| table | 705 | 513 | 120 | 231 | 74 × 89 | standard | 245 |
| bench | 815 | 561 | 86 | 365 | 80 × 100 | tapered | 285 |
| counter | 940 | 595 | −52 | 305 | 87 × 104 | tapered | 320 |
| bar | 1,090 | 608 | 178 | 351 | 95 × 102 | standard | 375 |

Bench and counter have a neighbouring object and opposite choices of
side panel. For each layout take 12 directed handle offsets relative
to the ray away from the right camera, in degrees, −135, −90, −67.5,
−45, −22.5, 0, 22.5, 45, 67.5, 90, 135, 180. Keep the mounting and
noise draw fixed within layout using the first eight SHA-256 hex digits
of `cxangle01/` followed by the layout name. The 22.5° spacing follows
the 16-fold symmetry of the synthetic cup walls. Test for pairs with
identical depth bytes and true angles more than 30° apart. No single
deterministic estimate can meet ±15° on both members of such a pair.
This conclusion is limited to the tested optical channel and geometry.
Score visible handle pixels using IDs only after all choices are fixed.

Use S and D above plus three optical estimators with the same raw S pose.
B requires direct evidence from the upright handle stem. Seek returns
25–58 mm beyond the rim between 15% and 85% of height. Use 72 angular
bins and a five-bin window, at least 12 votes, at least 20 mm vertical
span and 3:1 dominance over directions ≥35° away. Otherwise refuse.
BT and BV may request exactly one more exposure when the stem is
ambiguous, from the same and opposite post respectively. Keep the
right-frame target center. Refuse if even the first pose was unsupported
or the second observation is inconclusive. No movement between exposures.

Report pose-plus-directed-angle credit, wrong accepted angles, refusals
and second views per 48 requests and by complete handle occlusion.
Apply the cxview01 ≤15° directed and pose thresholds. A second angle
merits further investigation only if it gains at least five net target
credits over the repeat, adds no wrong accepted angles and fits a 100 ms
incremental budget using one 33.3 ms frame period plus the measured
95th percentile second-image computation. Measure CPU and wall times.
This excludes USB, SDK, exposure and queue delay and cannot guarantee
real-time behavior. A second-camera purchase is outside this study.

## Reproduction

Run one registered batch at a time through the shared project storage
guard, on one allotted CPU, with CUDA disabled. The launcher uses
`cx.thermal` for package temperature supervision. Thermal pauses are
included in elapsed wall times. Add `--resume` only after an interruption
on the exact same inputs. Full logs stay in `.local/cxsense/`.

```sh
python -m cxsense.supervise cxangle01
python -m cxsense.angles report
python -m cxsense.angles csv
python -m cxsense.supervise cxmug01
python -m cxsense.ablate report
python -m cxsense.ablate csv
python -m cxsense.ablate archive --runs "$CX_FABLE_DIR/.local/fable/runs"
```
