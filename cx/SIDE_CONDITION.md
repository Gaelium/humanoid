# G9 side rooms · Check the robot on both contact surfaces

## Why the observer stopped

The first side cup k attempt completed. The first s worker aborted
at the planning identity check. There is no terminal result,
observation or tape. Preserve its start, failure record, stderr,
clock, thermal transitions and cost. It cannot earn credit.
The frozen controller and physical generator remain unmodified.

The [four original side-case robot descriptions](results/cxjoin02_side_conditions.json)
were independently reconstructed from calibrated stow images,
including the two additional cup wrists. This involved no dynamics
or motion planning. The original observer hashes the base subtree,
including the wheel contact model. This is an important check.
The two wheel friction fields are supplied by the environment.
The camera cannot measure traction. The planner assumes 0.68,
the cup room uses 0.7308981 and the block room 0.5789617. The
nominal cases all used 0.68. Keeping the original mismatch in
these public side rooms is part of testing generalization.

## Conditioning the identity check

Restrict the following procedure to the exact registered side
fixtures, images and machines. For each planner invocation require
the complete original raw machine digest under the planner's
assumption. Independently require the registered digests for
physical assets, base, scene and initial state. Preserve the
checkpoint, every original controller, all thresholds, compute
budgets, noise and the true wheel coefficients used for dynamics.
No measured or hidden friction enters a planner, estimate or
command. Keep the raw disagreement visible in the record.

The observer separately reads the generated planning XML. On an
in-memory copy for comparison only, prove the literal values of
the two named friction triplets and change only their first
components to the registered room values. Require the resulting
entire base subtree digest to equal the original physical machine
digest. Check the inverse projection against the unmodified
planning digest. Failure of any check withholds the trial. A
change to wheel radius, either of the other friction values,
housing, finger, camera, any other robot parameter, or even an
unexpected planning tire coefficient must still fail.

Save both hashes per planning call. The existing machine field is
the complete robot compared at the physical contact condition.
The raw planning digest in the condition record is also the label
of the original command digest. Check those fields again on
readback, including for the x and y wrist controls. Never use an
unconditional hash substitution, ignore a friction attribute or
claim literal equality between the raw models. This only establishes
the intended common hardware and the two stipulated interaction
models. It cannot validate either coefficient for real flooring.

Require a new complete five-minute admission after independent
review. Continue with the interrupted s cell and the pending
ordered actions. Do not rerun k, reuse prior elapsed time, or
discard any observed tip, interference, traction or transfer
failure. Reconcile the split clocks and report the stopped cost
separately from the completed comparisons.
