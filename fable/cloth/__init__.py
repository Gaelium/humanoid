"""Qualification of implicit GPU cloth solvers for laundry manipulation.

CPU-only pieces (importable in the native environment, numpy + scipy only):
  material   fabric parameters and the mapping to solver coefficients
  elastica   heavy-elastica cantilever reference (Peirce test)
  mesh       structured, rotated and equilateral triangle meshes, hinge weights
  audit      independent triangle-triangle intersection, layer-order and facing audit
  reference  float64 minimiser and explicit integrator of the same discrete energy

GPU pieces (need the accelerated environment: Warp + Newton):
  sim        thin wrappers around Newton SolverVBD / SolverStyle3D
  telemetry  nvidia-smi polling with a thermal abort and a host-memory guard
  bench      the qualification tests (cantilever, release, hang, friction, fold, stack, towel)

Outcome (see .local/fable/notes/cloth.md): use SolverVBD with potential gravity ("vbd-pot") on
equilateral meshes for static shape, friction thresholds and small folds; no tested
configuration is trustworthy for a towel-scale fold (time-dilated dynamics, lag strain).

Nothing here touches the inherited `robot/` or `accelerated/` code.
"""
