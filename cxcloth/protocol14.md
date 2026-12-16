# cxcloth14 · Does the pinch depend on pressure sampling?

The [R2 combined motion](results09.md) passed one simulated setup.
In that scene, 0.25 mm less compression erased acquisition. Before
using this to change hardware or gripper control, test whether
integration sites alone decide the outcome. A sensitivity failure
favors improving the contact model before further jaw optimization.
Use a fresh journal, with no shared shell state across cells.

## Cross the fixed path with quadrature

Keep the three textiles, 10,644 inertial vertices, material laws,
initial state, rigid mechanism, 2 mm end, hand contact law, self
contact, active clock, controller, camera, actuator and monitor
identical to [cxcloth09](protocol09.md). Reproduce the completed
`nodes2` control with the archived 33,482 exchanges, rigid terminal
hash, event times and outcome before any promotion. Require a
verified, successful `both2` full record. The new motion is exactly
that combined 5.5 mm aim, 1.10 mm compression command. Check its
coordinates and initial assets by hash before running. Do not
compute a new aim or select a force threshold based on a result.

| Cell | Hand pressure rule | Reason |
|---|---|---|
| coarse2 | Original sites throughout | Test the motion on the original numerical robot |
| both2 | Stagger12 on the leading 56 mm, existing record | Primary reference |
| aligned2 | Aligned12 over the same region | Same local site density, different phase |
| dense2 | Stagger24 over the same region | Finer transverse and longitudinal integration |

Use the [existing contact rules](material_sites.py). Require every
integrated area moment per vertex to agree with the same lumped
mass fraction to within the original tolerance. Verify unchanged
lower sites, device upload and fixed accumulation population.
The coarse cell uses the original pressure arrays and the same
explicit upload path as the other altered motions. Its name is
distinct from the archived controller. Its pressures should differ
from the archived controller because the joint commands differ.
Do not relabel it as an archive replay.

Recheck the full CPU production hand kernel for all three rules
against the scalar analytical control in [cxcloth09](protocol09.md).
Verify the selected displacement hashes, updated pressure hashes
and feasible programs. Preserve original simulation tolerances.
Run through first Lift in the listed new-cell order. Report every
attempt and stop on source, archive, clock or numeric disagreement.
Record all failed and incomplete stages. Prioritize full continuations
of cells passing ≥90% bilateral acquisition and all machine gates
through first Lift. A failed acquisition is a final failure of that
criterion even if a later continuation is performed for diagnosis.
Never assign a full pass on prefix evidence.

## Decision

Compare Grip dropout, 24 acquisition observations, bilateral duty,
first interfering pair, lower reactions and sampled coverage margin.
Recheck successful continuations through release with the same
[full reader](carry.py) and original gates. Compare Hold height,
mass raised, slip, load, clearance, retreat and settle explicitly.

Any difference in acquisition or full pass across the paired rules,
or any new collision or lower-layer pickup, is a consequential
sensitivity. If all pass, label the result consistent across
these quadratures only. Flag >2 mm change in Hold height or slip,
>0.05 change in minimum raised mass fraction, or >20% change in
peak pad force versus both2 even within passes. These exploratory
engineering tolerances have no metrology calibration. Never pool
different quadratures as independent household samples. A test
of area sampling does not refine the material mesh, compare physical
drape or test item variation. Those require further evidence.

Use [the same guards](../cx/GPU.md) for one trial at a time.
Archive all new blocks below `.local/cxcloth/cxcloth14`. Keep device
telemetry local. Freeze the adapter, CPU checks and protocol together
before any new simulation. No change to any original controller,
machine file, published run or `cxcloth09` journal is permitted.

The precheck is the modern CPU module `cxcloth.quadrature check`
under `cx.cool`. Verify the JSON before recording it as
`results/cxcloth14_setup.json`. The [adapter](quadrature.py)
checks both full references, the setup file and each new registration.
Use label `cloth-q-CELL-grip` with `bash cx/gpu.sh` for the first
stage. Only use the additional `-resume` on interruption. Full trials
always use `cloth-q-CELL-full-resume`. After a completed trial
use `cxcloth.quadrature audit CELL` in the guarded modern host.
