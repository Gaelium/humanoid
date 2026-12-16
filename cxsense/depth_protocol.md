# cxdepth01 · Matched CUDA and CPU depth operations

Long plans leave old observations at risk of becoming stale.
[cxrefresh01](refresh_protocol.md) measures the optical value and
limitations of one final check. This separate implementation test
asks how much time two existing optical operations take on the shared
GPU, including the cost of moving images on and off it. It introduces
no new classifier, motion, task score or camera purchase.

## Controls and inputs

Keep all forty public worktop requests, their initial right image
and every **distinct** second image from cxrefresh01. Compare repeat,
forward, lateral, can, dusk, glare, drift and outage. Exclude the two
late-event aliases, which copy repeat. The 320 pairs share rooms,
initial images, masks and noise streams. They are fixed development
cases. A new version of MuJoCo on the GPU host could change ray
intersection results. Load the archived original unsigned 16-bit
depth arrays verbatim from local storage. Verify the manifest, room,
state and right-image links to checkpoint
`0db3004dc9689f8f8f0aa4af2199df5ce8d044ee` and the SHA-256 of every
archive and image. Do not regenerate rays against geometry or use scene
labels. The GPU receives only nominal calibration and measured depth
values. No new ground truth input is permitted.

The original CPU decisions were computed separately under the
checkpoint environment. Recompute D in the CUDA host interpreter
and compare to those archived CPU outputs first. Record differences
in interpreter and package versions. Fail the retention gate on any
control mismatch. Run the host and GPU implementations from one
single-CPU process with single-thread numerical libraries.

## Two standalone operations

1. **clean** compares `policy.clean` with a Warp 3 × 3 unsigned
   depth filter on the second image only. Keep a measured return if
   at least two of its eight neighbors are within 8 mm. Keep missing
   data at zero. Require byte identity on all 62,914,560 second-image
   pixels, explicitly counting altered or inadvertently filled holes.
2. **direct** compares unmodified `fresh.direct` with a CUDA version
   of the raw two-frame check. Neither receives cleaned images.
   Keep the exact crop, error law, clipping, validity, paired coverage,
   7 × 7 loss window, 5 × 5 signed depth window and decision thresholds
   in [the optical protocol](refresh_protocol.md). Use float64 for
   range arithmetic and separate horizontal and vertical sums.
   Reduce only integer counts and maxima globally. Return four
   integers and a double. Final thresholding runs on the CPU.
   Require exact counts of prior and paired returns, maximum local
   loss, status and reason, and absolute peak-score difference ≤10⁻⁸
   where evaluated. Do not credit unknown as detected change.

A disjoint six-pair synthetic check covers positive and negative
changes, missing data, out-of-range pixels and boundary patterns.
It warms kernels and host functions on every process start. Report
startup including compilation or cache lookup separately. Reject a
device mismatch, unsupported calibration or synthetic check failure
before measuring fixtures. Every CUDA repeat pair is submitted twice
and must produce identical results. Exclude the second submission
from timing and from the number of scored comparisons.

## Timing and decision

Preallocate single-frame buffers and fixed ray calibration in CUDA
device memory. Each timed operation independently uploads its inputs,
launches its own kernels, synchronizes and reads back the complete
required output. Include host thresholding in direct and the full
CPU-visible image in clean. Clean moves 393,216 bytes each way.
Direct uploads 786,432 bytes and returns 24 bytes. No speedup is
inferred from asynchronous launch time. Use one measured call of
each backend per original pair, alternating CPU or GPU first by the
parity of request and condition indices. Use a monotonic nanosecond
clock. Keep all scheduling delays and thermal suspensions. Exclude
synthetic rendering, archive I/O, hashing, startup and repeated checks
from per-call latency. These two operations do not include a complete
pose fit, stereo matching, camera transfer, planning or execution.

For each operation report paired median and 95th percentile wall
times, the ratio of CPU median to GPU median, number of pairs faster
on GPU, and the mean of within-task median time savings. Report a
conditional 95% interval by resampling eight intact task groups
10,000 times and a descriptive Wilson summary for agreement.
The timing interval describes task mix on this laptop only.
Retain an operation for a later integrated test only with all controls
and all repeats matched, all operation-specific parity checks passed,
at least 1.5× ratio of medians and GPU wall p95 ≤5 ms. The budget
allocates one twentieth of a 100 ms refresh cycle to this operation.

The private array payload is below 16 MiB plus driver and compiler
overhead. The archive from cxrefresh01 occupies about 142 MB. No new
media or binaries belong in Git. Measure device usage under the common
GPU supervisor, retaining the shared headroom and thermal guards.
No CPU fallback and no concurrent GPU experiments.

## Reproduction

Run cxrefresh01 first under the checkpoint environment. Use the outer
storage guard and the parent's allowlisted device supervisor in the
isolated GPU environment. Select two assigned CPU lanes for the
supervisor. CPU-only reports run on one lane in the ordinary project
environment and import no Warp kernels. Use the registered resume job
only after an interruption on identical inputs.

```sh
taskset -c 24,28 .local/gpu/bin/python -m cx.device depth-smoke
taskset -c 24,28 .local/gpu/bin/python -m cx.device depth
taskset -c 28 python -m cx.cool cxsense.depthbench report
taskset -c 28 python -m cx.cool cxsense.depthbench csv
```
