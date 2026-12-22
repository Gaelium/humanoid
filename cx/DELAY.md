# cxrigid07 · A stale command during a monitored transfer

The original [table mug](MUG_PREDICTION.md) established a bounded
graph, yet two CPU solvers disagree during support transitions.
This makes a single common endpoint impossible for some states.
Check a control question directly on the GPU. Would holding the
preceding observed command on the same machine change a position,
angle or velocity by more than one of the registered limits?

## Prospective inputs

Use the first integrated [G9 late cup](JOIN_RECOVERY.md) recording,
one attempt after a detected movement. Use the 457 frames unchanged
and all 456 pairs with the preceding recorded command. The run and
file digests are fixed before the first prediction. Neither recovery
nor the other G9 controllers can read the results. This uses a public
development trajectory. It is one correlated sample.

Keep the [original 5 ms forecast](RIGID.md). Reset all omitted state
to model defaults at each frame and integrate the same measured
position, velocity and held command for twenty 250 µs steps. Do not
re-inject the bump or synthesize actuator history. Predictions near
the pulse retain only the state that is already recorded. The earlier
command is from the previous 20 Hz observation. The interval between
frames is 50 ms and the new prediction lasts 5 ms. Neither quantity
replaces the actual lossy channel delay. Integrate each distinct
triple once per pass and report aliases after conversion to FP32.

Use one double-precision pass in each native CPU engine on the exact
XML with the pinned settings. These independent controls test whether
the GPU can detect a materially different response, including velocity
and the four moving pad centers. The GPU cannot establish that reference
for itself. This is not a CPU timing experiment. Count all steps and
times. Record active article contacts with fixed and moving bodies
and angular velocities at each substep to locate the earliest source
of disagreement. Leave solvers, contact settings and limits unchanged.

## Device work

Use the existing isolated Warp guard and actual worker utilization
reader. One dense, fully deterministic conditional CUDA graph for
all twenty steps with 192 contact slots, 160 rows, a 144-row
rejection limit, repeated single-precision clocks and per-step
finite, constraint and overflow checks. Keep the 1,984 MiB ceiling
on aligned capture temporaries from the [pulse test](WATCH_PULSE.md).
Omit the extra single-step graph. Refresh forward kinematics at
the true endpoint. Evaluate all pairs on device, using double
precision for the distance, quaternion and decision arithmetic.
Retain original safety checks, independent endpoint geometry,
transfers and exact command and prediction identity. Use one warm
batch then five timed passes. Include all transfers in the batch
wall time. Measure setup and validation separately.

At every endpoint compare the GPU result against each independent
control and the controls against one another. Compare the on-device
features with independently forwarded geometry on the GPU endpoint,
then compare the actual on-device pair decisions with those from
that independent geometry. The registered limits remain 0.25 mm for
the article and each pad, 0.25° angle, 0.05 m/s linear and 0.10 rad/s
angular velocity. The response changes when any one exceeds its
limit. Resolve quaternion sign and normalize before comparison.

## Referral and decision

Retain the two earlier rules unchanged. Refer a pair if either
prediction has simultaneous moving and fixed support or a change
of active counts. In the second rule also refer every fixed support.
Separately test a more conservative third option. Start with the
second rule, refer any endpoint pair with peak normalized response
in the closed interval [0.9, 1.1], and refer any distinct commands
indistinguishable to the device after conversion. The extra interval
is a guard band requesting independent review. Every numerical and
response comparison still uses the original limits. No method
receives the phase, index, desired label or reference outcome.

Count individual and pair failures even for referred states. Any
endpoint failure, CPU disagreement, response mismatch, missing
warning, changed repetition or insufficient speed withholds general
adoption. A rule with any unflagged failure also fails as a routing
candidate. Report usable coverage, including the fraction of all
changed responses retained. Zero observed misses on the retained
set only warrants independent shadow tests on another article. It
does not validate uncaught cases elsewhere. No manipulation or
generalization credit and no change to the original controls.
