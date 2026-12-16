# cxview03 · Selective fusion and reversed motion

Development observation protocol. No action credit. Retain the original
[cxview01 measurements](cxview01.md), exact simulator and [scoring
definitions](protocol.md). The right-plus-left pooled cloud in that study
introduced a 119.6 mm nominal rack error and accepted a 119.1 mm error
on glass. The floor correction appeared to improve one direction of
movement but cannot observe base translation or yaw. This warrants a cheap
sensor test before more manipulation dynamics.

## Panel

Use the same 75 public G8 cases and only those cases. The original 410
task/profile groups are joined by identity and every method's ordered
image digest prefix to the compact cxview01 table. The hash of that entire
table is recorded. Keep the same two-post plant and image calibration.
Add four 75-case optical variants from the same stowed states. The original
moving profile used +0.20 m/s, +10°/s and zero initial pitch vibration
phase. Each additional profile retains the same 16-band scan,
40 ms age, 33.3 ms repeat spacing, 8 ms opposite-post skew, 44 Hz
vibration, 0.12° amplitude and small mounting errors.

| Added profile | Signed travel m/s | Signed turn °/s | Vibration phase |
|---|---:|---:|---:|
| reverse | −0.20 | −10 | 0° |
| right_turn | +0.20 | −10 | 90° |
| back_left | −0.20 | +10 | 270° |
| vibration | 0 | 0 | 90° |

Total 710 groups. Use S, R0 and R from cxview01 on the new groups.
No new home, robot, true scene input, optical time parameter or fault
label reaches the policy. The extra profiles change multiple factors.
Only reverse isolates a direction change with the same vibration phase,
and even there translation and yaw change sign together.

## Methods

| Method | Exposures | Purpose |
|---|---|---|
| H | Latest right | [Mug handle extension](action_protocol.md) of R |
| T | Latest and preceding right | One-camera temporal check and selective fusion |
| V | Latest right and left | Two angles with the same frame count as T |
| TV | Latest and preceding right plus left | Additional post after the same temporal check as T |

The last three methods use identical calibrated-cloud processing. Fit
each view separately before combining observations. Prefer the most
recent right target, otherwise the first target successfully fitted.
Preserve the chosen center, dimensions and orientation. Refuse if
centers disagree by >15 mm in XY or >8 mm vertically. Refuse if any
size differs by >15 mm or both footprint dimensions differ by >9 mm.
Take the union of measured clutter with 35 mm duplicate suppression.
Merge measured panels on each side conservatively, rejecting conflicting
inner positions >15 mm apart. Preserve the optical approach test,
direct mug votes and single-view fallback using measured free space.
A view without a fitted target may still provide panel or approach
evidence. This policy cannot prove that an unseen object is absent.

When two right exposures are available compare sparse identical-pixel
rays above 1.08 m, within 0.40 m of center, in front of the chassis.
Keep changes <40 mm in forward point position. If fewer than 150
paired rays qualify, refuse for lack of reference. Otherwise refuse if
the absolute median forward shift exceeds 4 mm, either over all rays
or on an outer band with at least 100 samples. This is an optical
stationarity check. Small motion, moving foregrounds, motion parallel
to an untextured wall, rolling distortion or heavy dropout may defeat it.

## Decisions

Primary static endpoint is scene credit. Keep target, false target,
false scene, refusal, temporal pause, missing reference, estimate time,
CPU time and RSS separately. For T versus TV, extra hardware merits a
matched action test only with ≥5 net additional correct dusk scenes,
no increase in wrong accepted targets on nominal or dusk, no nominal
scene regression and no wrong glass acceptance. Repeat the earlier
RR→T and RL→V comparisons to separate replacing the algorithm from
adding another camera. Fail the optical stationarity gate if either
T or TV detects fewer than 72/75 explicit motion pauses in any imposed
travel profile, or more than 2/75 false pauses in nominal. Missing
references and other refusals earn no motion detection credit. Report
the stationary vibration response separately. A paused proposal remains
a refusal in the unchanged pose and scene denominators. No result
authorizes a purchase or physical motion.

Freeze before running. Each shared control must match the existing
image digest. Preserve 95% Wilson summaries and conditional paired
whole-task bootstrap intervals. Keep 4 new methods × 710 groups plus
3 controls × 300 new groups, giving 3,740 new rows. Never pool profiles
for claims about independent homes. Use the isolated CPU environment
with the project storage guard, one worker, CUDA disabled and sufficient
thermal headroom. Reproduction commands follow.

```sh
python -m cxsense.pairs run
python -m cxsense.pairs report
python -m cxsense.pairs csv
```

The first command creates `.local/cxsense/cxview03`. An interrupted
compatible batch can use `resume`. Keep raw records local.

### Execution details fixed before launch

Use native 3.3.7 to reproduce every historical frame digest.
The [ray crossover](cxray02.md) found that the original renderer
can omit nearer geometry. Preserve its observations for historical
agreement. Evaluate a modern GPU renderer independently before
transferring a camera decision. For these three commands, place
`cxsense.pairs` and its arguments after `python -B -s -m cx.cool`
inside the same [guarded launcher](../cx/GPU.md) used for other
single-worker native checks. The historical and alternate camera
profiles are diagnostic simulations. They contain no actual household
imagery.

Also report T→V, the matched two-exposure comparison. In the static
gate a wrong glass acceptance means an accepted proposal failing
the complete scene score, including side clearance and clutter.
Compare nominal and dusk incorrect targets separately. A successful
static gate permits an action test on stationary frames only.
Use one process per study and the recorded frame labels R, R2, L.
Retain full source hashes and every row. No estimator sees cell or
profile names. Record CPU wall times independently of the previous
profile runs and do not treat clock ratios across sessions as paired
speed measurements.
