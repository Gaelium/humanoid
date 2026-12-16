# cxangle01 · Handle visibility and the orientation prior

**Keep one camera.** A second angle recovered four of 48 targets over a
same-camera repeat, falling one short of the [registered gate](mug_protocol.md).
Requiring direct evidence for the handle stem avoided all wrong headings
in this panel. The largest loss came earlier. Every method refused the
same 23 scenes during the initial mug fit.

These are optical estimates in four simulated **development** layouts.
There were no actions or physical tests. The planned hidden-handle test
failed to produce a fully occluded right view. Every case had between
three and 200 valid pixels on the handle. No two incompatible poses had
byte-identical right depth. The study therefore cannot establish how any
method performs under complete occlusion or prove intrinsic ambiguity.

## Matched results

Use the same 48 primary frames for each estimator. A target needs the
checkpoint body-pose tolerances and a directed heading within 15°. The
pose test alone accepts a 180° sign error on a circular mug.

| Estimator | Targets / 48, Wilson 95% | Wrong accepted headings | Refusals | Extra exposures |
|---|---:|---:|---:|---:|
| S · inherited axis or prior | 8 [8.70%, 29.58%] | 17 | 23 | 0 |
| D · sign votes then exclusion | 16 [21.68%, 47.46%] | 9 | 23 | 0 |
| B · direct stem | 15 [19.95%, 45.33%] | 0 | 33 | 0 |
| BT · B plus right repeat | 15 [19.95%, 45.33%] | 0 | 33 | 10 |
| BV · B plus opposite post | 19 [27.02%, 53.69%] | 0 | 29 | 10 |

| Layout | Common refusals | S | D | B | BT | BV |
|---|---:|---:|---:|---:|---:|---:|
| Table | 6 | 2 | 4 | 5 | 5 | 5 |
| Bench | 6 | 2 | 4 | 3 | 3 | 5 |
| Counter | 6 | 3 | 5 | 3 | 3 | 4 |
| Bar | 5 | 1 | 3 | 4 | 4 | 5 |

Each layout uses the same noise seed across 12 geometric offsets.
The intervals describe this panel only. Correlated observations preclude treating them as
48 independent homes.

- Changing only the sign rule (S → D) gained eight targets without
  losing any. All eight were at +135° or +180° relative to the bearing
  away from the camera. All 12 direct sign votes were correct, while
  only four of 13 exclusions gave a correct heading. Inferring the sign
  of a default zero axis still leaves the angle unknown. On bar/+45°,
  D predicted 0° despite 103 handle pixels. B estimated 70.02°, with
  a 1.67° error.
- B gained three and lost four correct targets versus D. It refused
  the four previously correct cases supported by exclusion. BT's ten
  repeat exposures recovered none. BV gained four and lost none versus
  BT, at bench/0° and bench, counter and bar/+22.5°. Neither extra-view
  method could revisit an initial body-fit refusal.
- The 95th percentile of extra BV computation was 39.4 ms wall and
  11.4 ms CPU. Including the protocol's 33.3 ms frame budget gives
  72.7 ms wall, within the 100 ms screen. BT took 259.8 ms wall at the
  same percentile but only 8.0 ms CPU. One of ten samples took 466.3 ms
  wall and 8.57 ms CPU. The launcher paused for temperature control.
  These timings exclude device acquisition and USB or SDK delays.

## Why clearly visible mugs were refused

Each of the 23 common refusals was `no_object`. The right frame still
contained **86–200 handle pixels** on these requests, verified with IDs
only after all decisions. The checkpoint's `robot/depth_pose.py` fits
a circular rim and then folds the measured handle heading onto a
half-turn axis. In `article`, the absolute fitted angle must be below
0.77 rad (44.12°) for the entire object to qualify. With insufficient
connected handle evidence `circular` instead defaults the axis to zero.
Consequently an informative view can disqualify a fit that an
uninformative view would accept.

In 22 of the 23 refusals the **true** half-turn angle is outside that
window. The exception is table/−67.5°, at 41.93°. This calculation uses
the known synthetic pose for diagnosis only. Add the declared offset
to the bearing from the right optical center to the article and reduce
modulo 180° to the interval from −90° to +90°. The original log has no
intermediate rejected fit. The association alone cannot distinguish
an angle rejection from a rim, position or size failure.

The next controlled test should keep every layout, noise draw, image
and success threshold fixed. Record the rejected candidates. Remove
only the mug's angle gate, require stem evidence, and compare with B.
Keep unsupported directions unknown. Reserve a separate challenge for
complete handle occlusion. No camera purchase follows from these data.

## Provenance

Protocol and estimator registration `4dfd7c9`, run on 2026-12-16 UTC at
`85771424b3a507ff13c5a3127aa9bf8fce4fd4cc`. One CPU under `cx.cool`
used 25.879 CPU seconds, 40.721 summed case wall seconds and 216,920 KiB
peak RSS. The local thermal log reached 78°C with 14.704 s of pauses.
[Summary and digests](cxangle01.json) and [240 matched decisions](cxangle01.csv)
retain failures. The primary image hashes, layout definitions, seeds
and scorer are public. Raw logs remain local.

Run the following from the isolated environment, with one assigned CPU,
storage guard and no GPU. The central thermal launcher supersedes the
earlier launcher in the frozen protocol.

```sh
taskset -c 28 nice -n 15 python -m cx.cool cxsense.angles run
taskset -c 28 nice -n 15 python -m cx.cool cxsense.angles report
taskset -c 28 nice -n 15 python -m cx.cool cxsense.angles csv
```
