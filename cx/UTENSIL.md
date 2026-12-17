# cxspoon01 · Choose room to open the jaws before moving a spoon

## Problem and controls

The changed spoon and room in the public trial were a common
failure. The checkpoint tried the action and failed. Frozen
Fable B and D refused after 90,137 and 92,126 checks, with the
neighboring canister among the carry witnesses. Fable already
tries a set of free headings, after trying to place the spoon at
its original orientation. A search can run out of checks before
it reaches an alternative. On the base layout and spoon only
flatmixed D succeeded, with a slim hand and a turn of −1 rad.
Do not treat these development cases as unfamiliar data.

Use exactly these **two** scene cells, both then same for spoon
8374322817247443. Compare to the completed cxrooms02 A, B, C,
D and J records on each. Use frozen Fable
`9824e719022a6a34198d291a9e92998af14a4aaa` and Codex V acceleration
in each new trial. Keep the separate cxfast01 validation and
do not credit V with a task gain. Use four new trials per scene.

| Key | Machine | Heading order |
|---|---|---|
| b | Original | Codex priority |
| d | Fable flatmixed | Codex priority |
| f | Codex forward housing | Frozen Fable |
| t | Codex forward housing | Codex priority |

Compare b to B, d to D, t to f, and t to d. Only the last two
have identical new instrumentation. Evaluate the two remaining
cell combinations separately after the complete original room
benchmark. Do not change it or consult any private reserve.

## Algorithm fixed before planning

For each of Fable's original candidate goal positions, project
the canisters into the final stem frame. Use a box for the
handle, a bounding circle for the scoop, and one box spanning
the pads including full opening at release. Use the narrowest
available hand and Fable's three grip offsets. Ignore vertical
clearance and upper links at this stage. This is a ranking
heuristic. Its computed distance is **never** a safety test.

Score the least clearance to all canisters, maximized over those
placements and grip offsets and capped at the planner's desired
clearance. Include the original seven turns and a one-degree
grid limited to ±90°. On ties favor the smallest turn. If the
best score improves on zero turn by over 0.5 mm, try that
heading first. Then let the original loop try its normal
headings within the same overall check budget. Retain its
early-exit rules, full 3D checks, grip forces, release positions,
dynamics and original delayed scoring including the unconstrained
final yaw for a spoon. Report the physical turn. No secondary
placement, altered goal tolerance or retuning after the first
observation.

## Decision and operation

Verify the physical model, reset, room and seed on the matching
machine. Score the completed delayed transfer and the subset
without monitor interference. Retain a 20 Hz tape for every
execution, including failures. Advance a variant for additional
simulation only with a strict gain over its matched control and
the checkpoint, no new strict loss or new collision or tip. Report
regressions against D explicitly even for a different machine.
Two neighboring cases cannot support a generalization estimate.
Record search checks, planning CPU and wall time, as well as
whole invocation cost. This is a known-room comparison. No
camera inference, novelty or on-time execution claim.

Run `bash cx/spoon_trial.sh 0 d` under the unchanged cxtwin01
guard, then the remaining letters and row 1. One CPU at 1:7,
1,800 s ceiling per job, no GPU companion. Validate each with
`python -B -s -m cx.spoon_trial report spoont0d-ID`. Check
admission, host load, CPU and GPU locks and storage before
each trial. Review interruptions before a new launch. Reject
any changed input or failed verification.
