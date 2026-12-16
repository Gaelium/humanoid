# cxcloth10 · Paired CPU and CUDA hand contact

**Use the captured CUDA graph for repeated hand contact.** On the
RTX 4070 Laptop GPU the first 24 exchanges including setup took
6.787 s versus 16.405 s on one guarded CPU core, a 2.42× speedup.
After setup the median was 46.87 ms versus 10.723 s, a 228.78×
difference. All 24 paired reaction arrays met the registered
tolerances. The result applies to this operator and its dispatch
pattern. The cost and accuracy of the full moving pile remain
separate [coupled tests](results09.md).

## What was timed

Both workers constructed the original three-layer meshes and both
tip radii in the same environment. Each measured 24 independent
exchanges, 60 hand substeps each. The workload crosses two tip sizes,
two material sampling rules, three archived poses and stationary or
measured rigid twist. The measured poses include both weak and
positive pressure and a known sampling failure. Each exchange resets
shear, transfers the poses, checks finger faces, computes contact and
returns both average reaction wrenches and layer loads. The vertices
stay fixed. The CPU dispatches the production Warp kernels directly.
CUDA replays the same sequence through a captured graph.

| Metric | Warp CPU | Warp CUDA |
|---|---:|---:|
| Input checks and geometry, s | 3.248 | 2.765 |
| Total setup including above, s | 6.628 | 6.639 |
| First measured batch, s | 9.778 | 0.1480 |
| Time to first result, s | 16.405 | 6.787 |
| Median of five warm batches, s | 10.723 | 0.04687 |
| Warm wall range, s | 10.204–15.583 | 0.04558–0.09146 |
| Warm process CPU median, s | 7.961 | 0.04666 |
| Exchanges per second at median | 2.24 | 512.05 |
| Hand substeps per second at median | 134 | 30,723 |
| Full supervised invocation, s | 90.85 | 8.233 |
| Outer guard suspension, s | 28.46 | 0.741 |
| Peak CPU package, °C | 86 | 77 |

The observed setup-inclusive crossover was the first batch.
Setup includes runtime initialization and the existing compilation
caches. The CUDA hand module was already cached. Compilation from
an empty cache can change this result. Each supervised invocation
also includes process startup, an extra diagnostic pass, state
readbacks, verification and local recording outside the timed
batches. The reported times include thermal pauses. The CPU warm
median of 7.961 process seconds by itself already exceeds the GPU
wall median by a large margin. The CUDA worker also used nearly as
many CPU seconds as wall seconds during warm batches. A host
synchronization cost warrants investigation.

The CUDA guard measured a peak of 85% GPU activity, 166 MiB worker
allocation, 7,069 MiB minimum free, 23.53 W peak device power and
52 °C peak GPU temperature over the invocation. Across the six
measured batches the inner meter recorded 450.26 ms of CUDA event
interval with 37.38 ms device guard waits, seven paced groups and two
software thermal samples. The event interval includes submission
gaps. No hardware thermal event appeared. This was one sequential
host comparison. The five warm times share the same device, workload
and cache, so their range describes this run only.

## Agreement and limits

| Numerical check | Result |
|---|---:|
| Paired 60-step mean reactions within tolerance | 24/24 |
| Stationary per-pad checks against double precision fixed sites | 24/24 CPU and 24/24 CUDA |
| Maximum stationary normal discrepancy | 8.95 µN CPU and 8.67 µN CUDA |
| Maximum CPU–CUDA force component difference | 0.312 µN |
| Maximum CPU–CUDA normal sum difference | 0.316 µN |
| Maximum CPU–CUDA moment component difference | 8.45 nN·m |
| Maximum final vertex force component difference | 0.114 µN |
| Maximum final shear displacement component difference | 5.76 nm |

The opposing fingers and lower articles remained unloaded. The six
timed batches on each backend matched its own diagnostic reactions
exactly. Floating-point differences remain between backends. Both
pass against their respective [fixed-site controls](results07.md).
Both can also reproduce the original missed contact. At the 4 mm
opening, the original sites return zero on both radii while stagger12
recovers the inboard load. A faster backend preserves this distinction.

Neither elasticity, self-contact, lower-layer motion, integration of
the vertices nor feedback to the robot is timed here. Even 512
independent exchanges per second falls short of the 4 kHz simulated
exchange clock. This measurement gives no real-time guarantee,
successful pickup, physical calibration or new simulation transfer
claim.

## Audit

Registration and both workers used
`8da1a13c5de0cf23d11f23937a7953c555d47bf6`.
The [protocol and commands](protocol10.md) identify the original
scenes and fixed timing rules. The [CPU report](results/cxcloth10_cpu.json)
and [CUDA report](results/cxcloth10_cuda.json) contain source, pose,
stencil and result digests, every timing, the static checks and
agreement tests. The [runner](coupled_speed.py) retains individual
reaction arrays, final vertex forces and shear state privately.
