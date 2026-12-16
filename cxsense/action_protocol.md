# cxview02 · Matched one-frame execution pilot

Selected 2026-12-16 UTC before reviewing the optical screen. This follows
the historical G8 failure audit, uses only the public development cases,
and addresses nine diagnostic requests. No generalization claim.

1. The mug in all five conditions checks the sole S regression, possible
   regressions in four other cases and whether changed grip assumptions
   affect actuation.
2. Plate in room and bin in both exercise each collision family observed
   without side planes.
3. Bowl in nominal is a loaded control for the 10 N gate.
4. Shelf in room checks a known refusal under unchanged geometry.

Run frozen A and S from `9824e719022a6a34198d291a9e92998af14a4aaa` with
the default options through `fable.sight.attempt` on the unchanged
checkpoint G8 hardware. Run R as registered for [cxview01](protocol.md)
using **one** right-post frame on that identical hardware. Use the same
frozen planner, channel and scorer. A uses the inherited pose fitter and
S adds side panels. R modifies optical filtering, coverage and mug
estimation. No Fable cloud, optional safety module, selective retries or
planning hints from true geometry. The true scene is available only for
frame synthesis, subsequent scoring and dynamics. The only planner
inputs are the estimated room and the existing whitelisted `brief`
with seed zero. All camera actions use the request seed for the delayed
execution channel. Confirm identical room, initial state and depth frame
within the three policies, link to committed fxsight07 records, and
report any difference from the archived source. S copies A only when
the original frozen implementation determines that estimates are identical.

Primary endpoint is G8 credit, including nonnegative planner clearance
and ≤10 N support peaks for bowl, plate and spoon. Every refusal or
runtime failure counts against the denominator. Independently verify
credit and report raw pass, events, source and path hashes, estimate
and planning wall time where available, simulated action duration, wall
time for simulation, CPU time, intervention count and load outcomes.
Record both gains and losses, including changed failure types and
refusals. Cite 95% Wilson summaries and paired task-mix intervals only
as descriptions of this deliberately unbalanced diagnostic sample.
An engineering signal requires the lost mug credit to return without
regressions against S, no new collision or support-gate failure, and
no slower worst-case planning than the larger of 60 s or S's maximum.
Any such signal merits broader tests, without authorizing hardware use.
Preserve negative outcomes. Investigate incomplete software runs separately.

The unchanged `execute.run` hook records 20 Hz continuous simulation
states and compiled model locally. Capture only copies arrays for later
rendering. No rendering, GPU, hardware or network is required. Run a
single CPU worker after source registration with the isolated environment
and current project resource limits.

```sh
python -m cxsense.actions run
python -m cxsense.actions report
python -m cxsense.actions csv
```

Use `resume` only for an interrupted compatible local batch. Retain the
full records and replay tapes under `.local/cxsense/cxview02`.

## Registered H extension after cxview01, before dynamics

Keep all nine cases and the three original methods. Add **H**, which uses
R unchanged except when it explicitly refuses an ambiguous mug handle.
The static screen found three such refusals. The inherited fitter may have
no direct view of a handle on the far side. H tests both signs of an
upright D-handle, projecting 18 samples of the expected vertical stem at
each of nine orientations within ±20° of the fitted axis. Each sample is
38 mm outboard of the rim, 2 mm to either side of center and 30–68% up the
cup. Reject a sign only when ≥60% of samples have valid rays continuing
at least 10 mm farther at **every** orientation. Require ≥60% of samples
blocked at least 10 mm earlier on the opposite central axis. A missed
return provides no evidence either way. Preserve the original refusal if
neither sign qualifies. Also retain R's friction and mass settings.

This decides the likely sign under a shape assumption. The fallback
retains the prior axial yaw if the fitter has no visible handle. A synthetic
counterexample with a hidden handle at 0.58 rad gives an assumed 0 rad.
That uncertainty matters for collision and grasp planning. The extension
is restricted to development evaluation. Run the same registered
credit and timing checks against S and R. If the independently calculated
room matches R exactly, copy R's deterministic outcome and identify that
reuse. Count the two methods separately. Never pool their outcomes.

The exported direction field distinguishes an unknown sign with a prior
axis, an unknown sign with an observed axis, direct signed votes,
the inferred sign with prior axis, and refusal with unknown direction.
A/S may still execute with an unknown sign under the unchanged control.
All refusals are charged to their original denominator. H's inferred
orientation is never reported as a direct observation.
