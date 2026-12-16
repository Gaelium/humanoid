# cxangle02 · Does the angle prior hide valid mug fits?

[The first optical study](cxangle01.md) refused 23 of 48 mugs before
directed heading inference. Each refused view contained 86–200 valid
handle pixels. The true half-turn angle was outside the allowed
0.77 rad in 22 cases. The previous log did not record the intermediate
fits. Test the mechanism on the same pixels before considering another
camera or a new gripper.

## Controls and assignment

Freeze this document, runner and tests before scoring. This is a
follow-up on **development** data. Preserve the [cxangle01 protocol](mug_protocol.md)
and all 48 requests exactly, including the four layouts, twelve
headings per layout, optics, hardware geometry, noise draw, paired
frames and scoring. Those scenes contain partially occluded handles.
None provides complete occlusion of the handle in the right image.

Use `cxsense.angles` and `cxsense.mug` registered at `4dfd7c9`.
The original run used `85771424b3a507ff13c5a3127aa9bf8fce4fd4cc`.
Recompute each old control. Compare all 192 control decisions, scores
and rounded headings with the [original table](cxangle01.csv). Verify
the full primary image digest and the published 16-digit prefixes of
both alternate frame digests. Log full digests of all new frames.
Fail the comparison for any mismatch. Keep the entire denominator.

| Frozen | New | Directed orientation rule |
|---|---|---|
| S | U0 | Half-turn estimate, zero when the connected handle evidence is insufficient |
| B | U | Accept only a directly observed vertical stem |
| BT | UT | Same stem rule, one repeat from the right if necessary |
| BV | UV | Same stem rule, one view from the opposite post if necessary |

The only difference within each pair is the eligibility of mugs with
an absolute **fitted** half-turn heading of at least 0.77 rad (44.12°).
Frozen methods discard those components. The new methods keep them.
The S and U0 estimates diagnose the body fit and do not establish a
directed handle angle. A separate observation is available only after
a body fit and only if the first direct stem test fails. No retries
after an ambiguous second view. No other task changes.

## Measurement boundary and checks

`cxsense/rim.py` adapts the mug path in `robot/depth_pose.py` from
checkpoint `0db3004dc9689f8f8f0aa4af2199df5ce8d044ee`. It reuses the
worktop, components, circular fit, neighbor finder and side-panel
implementation. The eligibility, ranking and room construction for the
mug are repeated locally to keep each change explicit. First reinstate
the original angle cutoff in the diagnostic fit. Require identical S
refusal or exact canonical estimated room per request. Preserve all
other size, position and rank criteria. Require identical ordered
candidate diagnostics before changing eligibility and unchanged
decisions whenever the winning component is unchanged.

Emit each component's pixel count, first failed check and, where
available, measured axis, diameter, height and rank. A refusal counts
as **angle only** if the original response was `no_object` and the
sole eligibility change yields an accepted body fit. Separate cases
where the relaxed fit then fails layout, every candidate fails before
the orientation gate, or the old winner is replaced by another
component. The diagnostic never uses true yaw to infer the cause.

Only calibrated depth and the requested task reach the estimator.
The sensor callback returns at most one further calibrated frame.
Scoring receives true geometry after all decisions. Use the original
target definition, requiring center error ≤10 mm, support height error
≤5 mm, diameter error ≤5 mm, body height error ≤6 mm and directed
heading error ≤15°. Distinguish wrong accepted headings, wrong body
poses, refusals and correct targets. No contact or execution result
is implied by these estimates.

## Decisions

Primary comparison is U against B over all 48. Retain U for an action
experiment if it gains at least five targets, loses none, accepts no
incorrect target and uses at most 50 ms at the 95th percentile of
estimator CPU time. This engineering budget screens a single consumer
of a 100 ms perception cycle. It is not an end-to-end latency guarantee.

Separately retain the opposite view for further evaluation only if
UV gains at least five **net** targets over UT, adds no incorrect
accepted targets and the 95th percentile extra wall computation plus
one 33.3 ms frame fits within 100 ms. Use the same timing precision as
cxangle01. Count thermal pauses in wall times. Report CPU times too.
The screen excludes hardware exposure, USB and depth processing.
No second-camera purchase is authorized or recommended here.

Report Wilson 95% summaries per method, paired gains and losses and
conditional 95% layout-mix intervals from 10,000 resamples of the four
whole layouts. The latter preserve all twelve related headings per
layout. They describe sensitivity to layout weighting. Neither
summarizes uncertainty in an unseen household.

## Reproduction

Use one assigned CPU under the project storage and thermal guards with
CUDA disabled. `resume` is only for an interrupted run with matching
identity. Freeze source before opening any scores.

```sh
python -m cx.cool cxsense.axis run
python -m cx.cool cxsense.axis report
python -m cx.cool cxsense.axis csv
python -m cx.cool cxsense.axis candidates
```
