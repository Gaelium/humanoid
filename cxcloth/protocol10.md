# cxcloth10 · Matched CPU and CUDA hand contact

## Decision

Does the forward hand operator used in [the coupled study](protocol09.md)
run faster on the GPU while preserving pressure, force, moment and
tangential state? Include both the time to first answer and the steady
cost when reusing one initialized worker. This test concerns the hand
operator alone. It cannot establish the speedup of the whole solver,
the quality of the contact law, physical slip or pickup success.

## Inputs and controls

[The runner](coupled_speed.py) uses the original pilelift 4 mm charts,
all three free articles at their archived 9.55 s settled positions and
the authenticated 4 kHz [pose packets](results05.md). Keep every
vertex fixed and velocity zero for this measurement. Test R2 original,
R2 stagger12, R8 original and R8 stagger12 in that order. Use the
[56 mm focus](coupled_plan.md) of cxcloth09, with exactly 41,883 or
48,153 hand sites, 10,644 vertices and two tips per case. Match the
accelerated environment including native MuJoCo 4.1.0 and Warp
1.20.1+cu12. Record solver sources, both site stencils and inputs by
content hash. Never use reserved data or reconstruct missing geometry.

Per case use the following three known development poses twice,
first with zero rigid twist and then the original measured twist.

| Tick | Why include it |
|---:|---|
| 41,120 | Weak load and the one [transverse center error](results07.md) on R2 |
| 41,280 | Positive original and staggered quadrature on both radii |
| 45,245 | First 4 mm opening, with both original quadratures missing the load |

Reset memory and fault flags for each pose. Measure one 250 µs exchange
per pose. Execute all 60 substeps from the production
[hand interface](../robot/coupling.py), including face checks, contact
search over both ends, shear history and fixed reduction onto the
vertices. Zero the vertex buffer before each substep. The time offset
within an exchange advances the measured twist. Omit elasticity,
gravity, interlayer interaction, vertex integration and rigid response.
The same calls run directly on Warp CPU and as a captured Warp CUDA
graph, following the execution model of [Shell](../robot/shell.py).

## Timing

One batch contains 24 exchanges, hence 1,440 hand substeps. Run one
first batch and five warm batches. Repeat once outside timing to read
back final vertex forces, fault flags and shear memories. Keep all
timings, including pauses and outliers. Use the same isolated single
worker core for CPU and GPU submission. Use the separate supervisor
lane for CUDA monitoring. The two runs are sequential.

- Count from entering fixture preparation through first completed
  batch. Include source and input checks, plant reconstruction, runtime
  import, device setup, compilation with the existing cache, one warm
  substep per case, graph capture, uploads, pose transfers, average
  wrench readback and synchronization. Record common preparation and
  setup separately. Process startup, writing results, final state
  readback and comparison are outside this first-answer estimate.
  Retain the outer measured invocation time as well.
- Warm samples reuse resident geometry and plans. Include a pose
  assignment and synchronous mean wrench readback per exchange.
  Include internal meter checks at most four exchanges apart. Report
  the median, minimum, maximum, process CPU time, rates, GPU activity,
  VRAM, temperature and guards. The CUDA event interval spans the
  six timed batches and can include submission gaps and pauses.
- Compute CPU wall time divided by GPU wall time for first answers
  and warm medians. Estimate cumulative time through batch n as
  first answer plus (n−1) warm medians. Report the first n where GPU
  cumulative time is no higher. Mark it unresolved when the GPU has
  a slower start and no warm advantage. Thermal state, cache reuse,
  Python dispatch and resets limit extrapolation. Timing samples
  from this single host supply no reliability interval.

## Numerical gates

All reaction components must be finite. Within a backend require
identical mean reaction arrays for all timed and diagnostic batches.
For stationary poses compare both scalar normal sums with the double
precision fixed-site evaluations in [cxcloth07](results/cxcloth07.csv).
Those 32 mm focus results apply here because the pressure band at all
three original arm poses lies within the smaller patch. Keep its
known quadrature errors separate from backend disagreement.

Require per-component CPU/CUDA agreement to relative tolerance 0.0005
plus absolute 5 µN for forces and normal sums, 0.5 µN·m for moments.
Use the same force tolerance for stationary scalar controls. Require
zero outboard and lower loads, zero diagnostic fault flags, maximum
absolute final vertex component difference ≤5 µN and maximum absolute
shear history component difference ≤0.1 µm. Report every failure.
Only call the warm backend faster for this workload if both controls
and agreement gates pass and the warm median ratio reaches 1.20.
A slower first answer remains a regression even then.

## Reproduction

Use the same resource checks, scheduler and GPU abort policy as
[cxcloth09](protocol09.md#execution-and-resumption). Before either
run verify the shared leases, both project storage budgets and the
host's CPU and CUDA thermal readings. Run the CPU first. Preserve
interrupted starts. This short benchmark reruns an unfinished backend
from the beginning, writing fresh private data. A completed backend
cannot be overwritten. The local directory is
`.local/cxcloth/cxcloth10`.

```bash
source scripts/gpu-env.sh
taskset -c 28 nice -n 10 "$GPU_PYTHON" -m cx.cool unittest tests.test_cxcloth_coupled_speed
taskset -c 28 nice -n 10 "$GPU_PYTHON" -m cx.cool cxcloth.coupled_speed cpu
bash cx/gpu.sh cloth-kernel
```
