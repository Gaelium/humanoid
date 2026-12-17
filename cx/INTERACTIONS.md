# cxjoin03 · Does changing the robot change the controller gain?

## Decision and prior information

Fable's flatmixed wrist improved some checkpoint tasks and
obstructed others. The Codex forward housing improved several
clearances. Whether those differences survive a better planner,
a camera estimate and a monitored recovery is open. The prior
[one-camera table observation](results/cxjoin01_table.json)
succeeded with i on the original body. No other cxjoin01 or
cxjoin02 physical result was available for selection. Use all
of the hardware subset already specified, including refusals.
These are selected development challenges. No held-out inputs.

## Factorial completion

Preserve [cxjoin01](JOIN.md) indices 0, 1, 2 and 3 and
[cxjoin02](JOIN_RECOVERY.md) indices 0, 1, 9 and 10 separately.
Each has two environments with two conditions. Keep their
original checkpoint k, unmodified frozen Fable s, and new
software i, m and f. Add exactly sixteen sessions, two per
condition. Do not replay any of the existing task rows to
fill the following table.

| Controller | Original machine | Fable flatmixed | Codex forward |
|---|---|---|---|
| Frozen S or watch software | s | x | y |
| Integrated software | i | m | f |

For x and y use the exact s call path with just the machine
declaration changed, including the registered m and f camera
model corrections for G8. The motion and recovery software is
from `9824e719022a6a34198d291a9e92998af14a4aaa`. The two new
controls are hardware adaptations. Neither replaces the frozen
s reference. Preserve all decisions, monitor thresholds, human
intervention counts and timing rules. Require the same plant,
reset, initial frame, simulator, scene and seed to match each
within-machine comparison, plus identical pulse, tick-700
state and destination for G9. Across bodies allow the robot
and resulting observation to differ. Require identical external
scene, seed and imposed pulse. Report any post-wait target shift.
An unintended mismatch precludes matched conclusions. Never
switch hardware between cases to choose an easier result.

## Analysis

Report strict gains and losses for i, m and f against **both**
k and s. Show the paired controller gain on each machine, the
paired hardware changes for each controller and the change in
controller gain when moving the original wrist to flatmixed
and when moving the housing forward on flatmixed. For example
the latter interaction is (f − y) − (m − x) for each request.
Use strict binary outcomes without rescaling or deleting ties.
The interaction ranges from −2 to +2 per request. Show all
four paired differences and an exact enumeration of resampled
environment means (both linked conditions travel together).
Only two environments are available per panel. Intervals are
descriptive. Never pool G8 and G9 scores or measure recovery by
counting alarms as successful household work.

Report interference, event labels, silent failures where
defined, absolute execution and planning times, memory, wall
clock and processor time. Present elapsed comparisons only
under matched pacing. Treat a new collision, safety event, tip,
silent error or strict loss as a veto. A hardware candidate must
add a strict success over the corresponding original integrated
machine on at least one panel with no losses on either to warrant
a larger trial. For any combined candidate require a net strict
gain over each historical control on at least one panel and no
new strict losses on either. Continue to report the eight-scene
and thirteen-session main panels separately. Mechanical review
and independent validation are still required. Do not nominate
a purchase, build or production controller.

Use `bash cx/interactions.sh view 0 x` and
`bash cx/interactions.sh watch 0 y` with the registered cases.
Use the same original CPU companion 1:7 guard, five cool minutes,
one companion slot, no GPU overlap, thermal and hardware checks,
and unique local tapes. Publish only verified outcomes. Preserve
stopped starts separately with measured exposure. Run
`python -B -s -m cx.interactions report` after the finite panel.
A missing row leaves its contrast incomplete.
