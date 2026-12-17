# cxpair01 · Test the accelerated geometry inside two-arm plate planning

## Motivation

On the publicly inspected changed plate and room (5844933649569252,
both), original frozen Fable B and D made 109,426 and 103,867 checks
and both refused. Total CPU 202.67 and 190.64 s. No part of a
speedup on a refusal can be called a task success. On the changed
plate with ordinary room (item), both completed after 283 checks.
These are the two *finished* plate fixtures available at registration.
Retain them as development controls. Leave the full room panel and
the separate 56 single-arm comparisons under their original rules.

## Candidate

Use the independent [native screen](BOX_STABLE.md) only after
≥10% increase on the long run with zero ordered gap changes and
the original machine guard gates. Compute both arms' inverse
kinematics on the full straight rigid segment, preserving the
original scalar transforms at every point, the order of rejection
by station then arm, branch and refinement. Do not share cached
results or modify Fable. Preserve original check and candidate
budgets, controller, rules, setup, timebase and dynamics. One
planning instance per job. Fable commit
`9824e719022a6a34198d291a9e92998af14a4aaa`.

## First validation

Try B then D on item. Each runs the **original and new** box
query at every call, with the very same world state, comparing
the full ordered pair lists with hexadecimal gaps. At every
rigid call require bitwise equality of every angle or the
original reason including arm order. Require the complete
delayed outcome against the frozen reference after removing
only batch, run and wall times. Include a continuous 20 Hz tape,
original assets, scene, path, checks, candidate counts, credit,
events and final state. Stop the investigation for review on
any discrepancy. Shadow work gives no timing credit.

Use a separate qualified cxtwin01 CPU companion at the original
1:7, 600 s bound on each, all thermal limits, storage budgets,
native lease, 5 cool minutes and no GPU consumer from this line
during the audit. Require peak package <85 °C, p95 ≤65 °C,
worker ≤68 °C, primary loss ≤2 points to advance. Use
`bash cx/pair_audit.sh b`, then `python -B -s -m cx.pair_read
auditb-ID`, then d if B passes. No reinterpretation of original
room records. No hardware, autonomy or new room credit.

Before applying it to a full two-hand plan, compare timing
without doubled checks in a separate study including both
successes and refusals, with identical inputs, clocks and
termination rules.
