# cxview05 · Can a second optical veto detect the reverse misses?

The [modern renderer comparison](cxview04.md) found only 71/75
explicit pauses in reverse, even though two consecutive depth
frames were available. Four requests passed the displacement
check in the high background window. An optical pass alone cannot authorize
motion. There are no physical commands, commercial camera claims or
reserved scenes in this study.

## Registered detector

Retain every original `fusion.motion_check` decision. On clear
pairs only, deproject every fourth row and column with nominal
calibration. Estimate local planes by centred differences on the
current frame and reject discontinuities ≥40 mm or missing
neighbours. Keep forward-facing surfaces with |nx| ≥0.80 and
|nz| ≤0.35 after normalization. Use 0.48 < x < 1.80 m,
|y| < 0.70 m and 0.80 < z < 1.80 m measured from the base.

At each accepted pixel, divide the point-to-plane range change
by the forward component of the plane normal. In a translating
camera viewing a stationary front plane this estimates forward
translation directly. Pool medians in nonoverlapping 0.20 m
cells in y and z. Use at least 12 measurements per bin. Veto
only if two edge-adjacent medians exceed 4 mm with the same sign.
Do not send motion labels, exact pose, task names, images of
object identity or controller state to this detector. Rotation,
vibration or moving objects can also change depth. A veto does
not identify the cause.

## Development conditions

Repeat all 710 public cxview04 groups. Match the original right
image and preceding right image by full digest, confirm the original
decision against both T and TV and report any extra refusals.
The check precedes fitting. An unchanged decision keeps its exact
prior outcome, so no second fitting or dynamics pass is required.
Every additional pause counts against coverage. Keep all previous
scores and the original detector as selectable controls.

Use the same 75 public requests for each additional optical
diagnostic. Use the same [rolling scan model](reverse.py) with 16
bands, 40 ms nominal age, 1/30 s spacing, 44 Hz pitch vibration
of 0.12° amplitude and all other sensor faults fixed. The first
five public request cells share each task. No new household sample
or independence is assumed.

| Diagnostic | Travel m/s | Yaw °/s | Vibration phase ° |
|---|---:|---:|---:|
| ahead | 0.20 | 0 | 180 |
| astern | −0.20 | 0 | 180 |
| creep | 0.08 | 0 | 0 |
| creep_back | −0.08 | 0 | 0 |
| spin | 0 | 12 | 0 |
| spin_back | 0 | −12 | 0 |
| still_zero | 0 | 0 | 0 |
| still_half | 0 | 0 | 180 |

Use only the [validated primary rays](paircast_protocol.md) on
the GPU. Keep the masked glass recast on CPU. For all 120 extra
nominal task/diagnostic pairs, repeat both exposures with the
modern CPU control. Alternate first path and require the same
cxview04 parity gates. Other additional pairs use the same kernel
and optical model. Do not use the extra scenes to change thresholds
or to replace an existing registered comparison.

## Decisions

The new veto merits further integrated testing only if every original
travel condition reaches ≥72/75 explicit pauses, with no previously
clear travelling estimate still accepted on either T or TV, ≤2/75
nominal false pauses, no extra nominal or dusk scene losses and
at most two additional false pauses per stationary condition.
For ahead and astern separately require ≥72/75. Report both signs
of yaw and creep as diagnostic limits, including every wrong clear.
Any missed motion precludes using this optical signal alone. An
unobservable reference is a refusal with zero detection credit.
Use Wilson 95% bounds and paired whole-task bootstrap intervals
conditional on the panel. Record host time and guard costs.

## Commands

Use `bash cx/gpu.sh still-smoke` after preflight. Use
`bash cx/gpu.sh still` then `cxsense.still_study report` and
`cxsense.still_study csv` through the [modern host guard](../cx/GPU.md).
Use `still-resume` only after reviewing an interruption. Source
and both input hashes must remain fixed. Keep raw rows private.
