# cxreach01 · Whole planner time with early rejection

The [fixed array test](IK.md) accelerated per-request reach calculations.
Six of nine earlier searches planned on their very first grasp, while
a rack refusal tried 56,160 candidates. A device can waste more time
than it saves on that first group. Measure the entire request in the
original dynamics runtime. No motion is executed.

## Frozen design

Use the nine development requests in the [cxplan01 diagnostic](PLAN.md)
in identical order. The saved B and V plans are independent prior
controls. Use the same G7 M scene, original hardware and reviewed
`9824e719022a6a34198d291a9e92998af14a4aaa` single-arm PickPlace
planner. Keep Python, NumPy, MuJoCo 3.3.7, XML, budgets, random stream,
program serialization, idle arm and every collision query fixed.

- V reproduces the Codex vector and cache planner.
- N adds a vector NumPy endpoint screen. Group at most 128 consecutive
  grasps at one placement, heading and stop after the first four
  individual candidates. Test both arms and both elbow branches, two
  endpoints per grasp. Keep the exact frozen moved_grasp calculation.
- G replaces only N's endpoint inversion with the [Warp
  kernel](ik_warp.py) and a single CUDA worker. Pad unused slots with
  the last endpoint and discard those outputs. Transfer numeric packets
  through two unnamed local pipes to keep both installed interpreters
  separate. The CUDA process yields while the native planner uses the same
  CPU lane. No collision or stage decision is delegated to MuJoCo 4.1.

A minimum strictly below −10⁻⁷ in the original signed margin units
permits only a reach rejection. Reproduce assignment of the idle arm
and rejection counter exactly. Everything else follows the ordinary V
code including full native inverse and contact checks. Do not skip
actions on a missing response. Record unsuccessful runs separately.
Before any timed panel, check small and full batches on synthetic
poses and compare each sign against the native inverse. For every
real packet recompute the NumPy control after the timed return. Fail
agreement on any change of sign, raw maximum error over 10⁻⁹ or
different choice of skip at the declared threshold.

Use the cyclic order VNG, NGV, GVN over successive requests. First
execute the synthetic warm-up. Time the fresh skill construction,
search and return for each request. Exclude scene generation, imports,
GC before the trial, post-hoc verification and serialization. Include
packet preparation, interprocess costs and any pauses in elapsed time.
Report CPU search time and device service CPU separately. Service CPU
includes receiving payload, device execution and packing the reply,
excluding final send and idle waits. Report GPU events separately.
Cold allocation, runtime setup and a warm synthetic packet are part
of job startup and outside steady request timing. One diagnostic per
row, no fastest-of selection. Persist start records and full rows
separately. Preserve interrupted attempts and continue at the first
unfinished request and method after checking the cause. Confirm the
source and ordered global plan on every continuation.

Require equality of all cxplan01 comparison fields and programs
against V and both stored controls. Also require equal raw checks
within the cached group V, N and G. B has no cache. Compare sums and each
request separately. Run a paired family-mix sensitivity with all
seven families, 20,000 resamples and seed 16122026 as for cxplan01.
Report slowdowns. These are timings, with no new independent rooms,
task outcomes or safety credit. Advance a screen to the remaining
five difficult requests only if it agrees on every case, saves at
least 10% of summed V search wall time and increases the median
historically completed search by at most 0.05 s. Prefer the simpler
native screen unless G reduces N time by at least 5%. If both fail,
target the remaining bottleneck on a separate protocol.

## Reproduction

Use the [guarded environments](GPU.md) with the completed nine
cxplan01 pairs in the local evidence directory. Run unit tests on
the native lane. The synthetic GPU smoke test has no scene inputs.

```bash
bash cx/gpu.sh reach-smoke
bash cx/gpu.sh reach
# On explicit continuation use reach-resume instead.
taskset -c 28 nice -n 15 python -m cx.cool cx.reach_report
```

This tests a performance optimization only, with no change to the
frozen control or autonomous execution policies.
