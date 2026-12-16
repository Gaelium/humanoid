# cxwait01 · Reducing CPU work during device synchronization

In cxcloth10 the median CUDA contact batch used 46.66 ms process CPU
in 46.87 ms elapsed. In cxrigid01 it used 37.63 ms CPU in 38.27 ms
elapsed. The coupled worker stopped after a CPU package spike at 95 °C
with a 59 °C peak GPU temperature. Determine whether the host can spend
less CPU time waiting. This experiment cannot attribute a package
temperature spike to one application.

Use the existing [cxrigid01](RIGID.md) 64-world plate test, one worker
and an independent NVML supervisor. Use the existing compiled kernel
cache. Create a fresh process for each measurement. Compare CUDA's
default scheduling policy with the documented
[blocking wait flag](https://docs.nvidia.com/cuda/archive/12.6.0/cuda-driver-api/group__CUDA__PRIMARY__CTX.html).
The worker sets a flag only on its own uninitialized process context,
before Warp starts. Require an unused default primary context and
verify active flags afterward. Never reset any device, install anything,
or change clocks, operating system, drivers, other processes or
machine-wide policy.

Run the following order. Save one discarded warmup and 12 measured
batches per process by method and order, reporting the warmup cost
as part of setup. Preserve every interruption separately. No new
controller or physics parameters. Compare all terminal features
of every measured batch against cxrigid01's first CUDA result
using the frozen limits. The prior rigid release failures still count.

```bash
bash cx/gpu.sh wait-auto1
bash cx/gpu.sh wait-block1
bash cx/gpu.sh wait-block2
bash cx/gpu.sh wait-auto2
```

Pool the 24 measured calls per method and report medians with all
outliers intact. Include host transfer costs and thermal pauses.
Retain blocking synchronization for additional guarded testing if
all batches match the reference within tolerance, median process
CPU falls by at least 50%, and median batch elapsed time grows by
at most 25%. Check the process-level medians and tails for order
effects, cold setup amortization and guard interference. Failure
retains the default policy. A positive result only justifies a trial
in the coupled shell. Compare actual throughput and previously
archived reactions again in that workload. Report package and GPU
temperature, free memory and independent telemetry for both methods.
