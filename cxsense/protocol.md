# cxview01 · One optical view, repeat exposure or opposite post

Registered on 2026-12-16 UTC before scoring. This is a development **observation**
experiment. A successful estimate earns no motion or chore credit. No reserved
layouts or fresh evaluation seeds are used. This protocol remains unchanged
after the run. Record subsequent action trials in a separate protocol.

## Motivation and hypotheses

The [audit](review.md) found four collisions without side detection, a mug
slip with side detection and lengthy planning with a voxel field. First test
whether observations alone support a grasp and its nearby obstacles. A view
from the other post may resolve occlusion, or two exposures from the same
hardware may be just as useful. A signed handle estimate and a conservative
local coverage test may reduce false commitments. These tests are cheaper than
executing every sensor variant. They cannot establish that a plan works.

Use checkpoint `0db3004dc9689f8f8f0aa4af2199df5ce8d044ee`, the public
`scenes/sightmove.json` only, 15 tasks × nominal, same, item, room and both.
Freeze all 75 requests. There are only two different seeds. Compare policies
within a task, condition and optical profile. Keep profiles separate. No
Fable code is executed. The Fable reference is
`9824e719022a6a34198d291a9e92998af14a4aaa`, especially `fable/sight.py` and
`fable/perception.py`. The second camera test, signed point counts,
coverage gate and floor fit are Codex changes. The mug friction assumption
of 0.25 and footprint scaling draw on Fable's `assume` option.

## Matching and information boundary

For optical ablation, install **both** rigid posts in every physical model
and suppress images as appropriate. This isolates the value of observations.
The original right camera is widened to 134.5 mm for a Mini plus guards.
Each post keeps the checkpoint masses of 69 g riser, 47 g seat and 116 g
housed sensor. The second 108 mm envelope exceeds the 335 body width.
Both optical centers are 1.475 m high, 0.470 m apart, aimed at the same
work area. Each uses the inherited 512 × 384 virtual crop, 375 pixel focal
length. This is a matched geometric study, with no simulated advantage from
active illumination or a global shutter. Real mounting tolerances, splash
protection, cable sweep, connector clearances and optical baselines remain
to be verified. [Device constraints](README.md) describe the distinctions.

All optics are captured once for each task, condition and profile. Every
method receives only task category, fixed policy options, nominal optical
calibration and immutable uint16 millimetre depth. Zero is unknown. The
policy has no access to scene, cell, seed, fault selection, material label,
actual pose, elapsed motion, IDs or scoring functions. The renderer alone
can remove the glass article from rays. All estimates are fixed before the
scorer accesses true geometry. Validate model, initial state, room, image and
estimate digests. Count right-frame matches to the original camera control.

| Method | Frames | Estimator |
|---|---|---|
| S | Right | Unchanged checkpoint pose plus observed side panels |
| R0 | Right | Codex without the floor correction |
| R | Right | Codex with the floor correction |
| L | Left | Same policy, opposite post only |
| RR | Right plus a second exposure 33.3 ms earlier | Same policy, one physical camera used |
| RL | Right plus opposite post 8 ms earlier | Same policy, two physical cameras used |

The same two-frame logic pools both corrected clouds. For static profiles
the intervals are bookkeeping only. Simultaneous views and perfectly
independent failures would be optimistic. Repeated exposures share mounting
errors, imaged surfaces and the persistent component of texture dropout.
The posts share the imposed drift and robot motion. The second post's random
mount deviations use a fixed independent stream.

## Optical hypotheses

The following disturbances are sensitivity tests with declared amplitudes,
without claims about their frequencies or device-specific calibration.
All retain the inherited opaque raycast, 0.28–3 m depth limits and 1 mm
quantization except for the listed interventions. Baseline mounting offsets
are uniform within ±1.5 mm and angular components within ±0.7 mrad.
At range z metres the baseline Gaussian optical noise standard deviation
is 1.2 × (0.5 + 0.5 z²) mm. Independent dropout is 5.5%.

| Profile | Cases | Change |
|---|---:|---|
| nominal | 75 | Checkpoint first returns |
| dusk | 75 | 32 × 32 pixel tiles, 15% persistent and 20% changing loss, independent dropout raised to 12%, noise doubled |
| drift | 75 | Common mount rotation of 0.10°, 0.25°, −0.12° in x/y/z, and +0.5% depth scale |
| moving | 75 | Nominal observation age 40 ms, imposed motion 0.20 m/s and 10°/s over the observation interval, 16 rolling bands across 16 ms, 0.12° pitch vibration at 44 Hz |
| glare | 75 | Image band within 26 vertical pixels of a line through image center, slope ±0.52 by post. Lose 70%, add 35 mm to another 18% |
| glass | 35 | Cup, mug, plate, bowl, sink, rack, shelf. On article hits replace 78% with background raycasts, lose 18% and retain 4% |

Moving views transform the chassis, camera and stowed robot together while
the room remains fixed. Pose scoring uses the terminal chassis frame.
There is no motion compensation. The test approximates capture age and
distortion, with no physical acceleration or blur model. The opaque and
glass views omit refraction. Dusk and glare are synthetic patterns. Treat
wrong plausible returns as possible even on valid pixels.

## Candidate logic

Discard pixels without at least two of eight neighbours within 8 mm. Leave
holes empty. If a sufficiently wide, low-residual floor patch near z = 0
is available, fit its plane and adjust tilt and range scale about the
nominal optical center. Require at least 350 inliers, at least 80% support,
minor-axis standard deviation ≥70 mm, median residual ≤3 mm, slope ≤0.012
and scale change ≤1.2%. Otherwise retain the nominal calibration. Slanted
floors and changing mount height can confound this correction.

Use the checkpoint shape priors and side detector on the resulting cloud.
Project a 5 × 5 lattice 20 mm above the target or in front of a furniture
handle. Require at least 16 rays reaching their probes within 8 mm and
some evidence in each outer quadrant. Missing or occluded rays give no
positive evidence. This gate covers only the final approach samples. It
cannot certify swept space or hidden geometry.

For mugs, count points along both signs of the estimated handle axis, 15–58
mm outside the measured radius, within 18 mm laterally and between 12% and
90% of height. Require at least 12 votes and 3:1 support. Flip by π if the
negative side wins. For later planning only, use friction 0.25 and nominal
mass scaled upward by squared measured diameter ratio. The extra 30% mass
factor in Fable is omitted. Force and material safety still need evaluation.

## Endpoints and decisions

- **Target** is the primary endpoint. Apply checkpoint `pose_score` within
  10 mm XY, 5 mm vertical and 5 mm grasp span error. Also require ≤6 mm
  height error outside furniture, ≤6° axial yaw for elongated shapes and
  ≤15° full directed mug-handle error. Report unmodified pose separately.
- **Scene** requires target success, every actual side detected with ≤5 mm
  uncovered extent, zero false sides, and one-to-one neighbour matches
  within 15 mm XY and 10 mm in support height. This metric tests a subset
  of geometry. It cannot certify reachability or clearance.
- Record observations accepted, refusals, accepted wrong targets and scenes,
  panel omissions, elapsed estimation time, wall time, CPU time, peak resident
  memory and individual errors. Every refusal stays in the denominator.
  Missing jobs invalidate the panel. Software exceptions halt the run and
  require a recorded correction before restarting.
- Compare S→R, R0→R, R→L, R→RR, R→RL and RR→RL on both endpoints with
  gains and losses. Give 95% Wilson target intervals and conditional 95%
  paired task-mix intervals from 10,000 whole-task resamples. No inference
  of generalization from the reused seeds. The other profiles are repeated
  interventions on the same rooms.
- Investigate the opposite post for dynamic benefit if RL gains at least
  five net target or scene credits over **both** R and RR on any one
  75-case profile without increasing accepted wrong targets on that profile.
  Also report every nominal regression and glass failure. No device purchase
  follows from this screen. A future recommendation requires a matched gain
  in complete actions, adequate measured safety, feasible latency and a
  delivered total within budget. If the screen fails, prioritize the cheaper
  fixed-camera policy and specific failure diagnostics.

## Reproduction

Use the isolated CPU environment from the repository root. After the
protocol and code are committed, the following commands run one worker
without activating Fable. No graphics context is needed.

```sh
python -m unittest discover -s tests -p 'test_cxsense*.py' -v
python -m cxsense.study run
python -m cxsense.study report
python -m cxsense.study csv
```

The first run creates `.local/cxsense/cxview01` exclusively. A local lock
prevents competing sensor workers. Use `resume` only for an interrupted,
identical Codex batch. The manifest records commit, Python and package
versions, thread settings, dependency and case digests. Append-only JSONL
keeps all 410 profile groups and 2,460 decisions. The CSV carries digest
prefixes and per-case fields. Times and full log hashes vary between runs.
Compare the categorical fields, estimates and frame digests independently.
