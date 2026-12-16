# cxrooms01 · New public development layouts

These development inputs are independent of the 1,500 legacy G7 requests.
They are visible for debugging. They never use Fable's reservation or
the private Codex evaluation source. **No held-out claim** follows.

## Freeze

The [generator](homes.py) names each stochastic field so the four cells
in one task and block share independent room and object draws. Use
blocks 0–3, all 15 original rigid families and each of same, room,
item and both, in that order. Each block supplies 60 requests, two
levels of shared household dimensions, task-specific workstations and
paired sensor streams. An open reference layout contrasts with a
corner, galley or low return. Changed objects vary dimensions, mass,
surface friction, orientation and where applicable vessel geometry.
Handling a known distribution is a development baseline even on fresh
draws. Sixteen blocks are available for engineering tests. Additional
blocks must be declared before observing their outcomes.

For each of the 240 rigid scenes use the original outboard posts and
independent lifts, installed right camera and the same stowed reset.
Compile in MuJoCo 3.3.7 with both the original body and the frozen
flatmixed alternative on identical scene input. Compare compiled
nonrobot geometry and initial qpos, qvel and time. Verify actual
side wall positions, the same article identity and contact properties.
Keep the original conservative support and penetration diagnostics.
Nonpositive structural margin, >0.01 mm article overlap or a failed
reset is a fixture finding. Record every such case with no redraw.
Any robot overlap is an architecture failure, never a reason to
remove a room. Report the actual measured penetration, including
sub-threshold events. Neither static validity nor simulated static
clearance proves a trajectory can be executed.

Check the separate 48 textile descriptions for positive planar
support margins only. The original mixed pile has no matched physical
transfer yet. Do not treat these as a new cloth solver or as trials.
The camera, contacts, motion budgets, feedback, assets and actuators
used by any later execution must be documented separately. Compare
multiple directions of change within the same household, avoiding
independence claims across paired room or object draws.

## Reproduction

Use the original native environment and a single cool CPU lane.
No CUDA assumption applies to compiling the original 3.3.7 models.
The numerical run records reset and scene hashes locally, with an
exclusive output per request. Use `resume` only after an interruption.
Recompute the public scenes with `homes.case(task, block, cell)` and
validate the digest. Start with the prior unit tests and use

```bash
taskset -c 28 nice -n 15 python -m cx.cool cxbench.audit start
taskset -c 28 nice -n 15 python -m cx.cool cxbench.audit report
```

The final evaluation requires its own frozen complete generator,
protocol, scoring and candidates as described in [the reservation](README.md).
