# cxorder02 · Defer grips that cannot pass an early test

The first [grasp ranking](GRASP_ORDER.md) changed the −90° bar
command. An earlier feasible attempt can change the path planner's
random state before it reaches the winning grasp. It is worth testing
a smaller change. Use the same authenticated GPU observations and
original controls. The GPU work has already been charged to cxorder01.
Do not rerun the earlier experiment, reuse a command or add credit
to the household scores.

## Decision under test

On the first goal of the first stop only, try the first grip in
the original order, on both arms and both elbow branches as usual.
If still searching, use both original sequences below in turn.

1. Every remaining grip that passed at least the GPU grip and put
   tests on one arm and elbow branch. Retain all three acceptable
   tiers together, in the original sequence.
2. All other grips in the original sequence.

Do not change the selected goal, headings, opening, force, budget,
random seed, collision rules, thresholds or stop order. If the first
stop was blocked, use the entire native sequence. A failed keyframe
can only defer a candidate. It never removes one. Check the full
ordered grasp list against the GPU input digest and use every index
exactly once. No task name, outcome, prior command or scorer
measurement may influence the choice.

The original algorithm can carry out trials of nonwinning grips,
including random sampling and path shortening. Preserve the order
of the most promising attempts even when a later grip offers greater
clearance. Check the actual commands. No assumption of equivalence
follows from the screen.

## Controls and advancement

On all eight camera estimates check the same machine, estimates,
program feasibility, full command digest, opening, effort, duration
and clearance against the preserved measured G8 records. If the
native planner accepted the first arm and first branch of the first
grasp, the search never requests a GPU order. Verify this prefix in
the original record and charge no added online ranking cost there.
Keep those cases separate from observed speed measurements. On
the two bar plans measure the native remainder including the lazy
dispatch, charge each original proposal formation, GPU transfer,
selection and retrieval time, and report individual graph setup
separately. Include any service holds. Require both matched
schedules and ≥10% aggregate warm elapsed improvement, all eight
command matches and no new failed feasibility check.

For the ninth estimate use a fresh native 3.3.7 comparison with
the unchanged integrated planner and no ordering. Require the same
command and all the same checks against it before considering any
motion. Never reuse a command in execution. Require another
independent check of the fresh image and input identities at
execution. The execution must also pass the original physical
scoring and independent continuous tape review before any claim.
No changes to the original G8 and G9 studies.
