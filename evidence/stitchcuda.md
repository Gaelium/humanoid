# F43a · transferring seam forces to CUDA

All 768 prescribed cases pass on each device.
Maximum CPU–GPU difference is 0.000068 N/m
on the logged responses. Worst CUDA error relative to
the analytical target is 0.753 ppm against
100 ppm. The unbalanced force rounds to zero and the
peak moment residual is 0.0903 µN·m.
The CPU and GPU use the same pattern and force-case hashes.
These checks use [two cut patterns](stitch.md) with
known extensions. They verify the force calculation.
The physical textile, contact model, seam stiffness,
grasp and free motion need separate checks.

| Item | Grid (mm) | Diagonal | Max difference (N/m) | CPU (ms) | CUDA run (ms) | Device event (ms) |
|---|---:|---|---:|---:|---:|---:|
| T-shirt | 10 | alternate | 0.000068 | 47.7 | 119.9 | 119.7 |
| T-shirt | 10 | shifted | 0.000068 | 46.9 | 99.9 | 99.9 |
| T-shirt | 5 | alternate | 0.000068 | 50.6 | 104.4 | 104.3 |
| T-shirt | 5 | shifted | 0.000068 | 50.0 | 101.6 | 101.5 |
| Pants | 10 | alternate | 0.000068 | 49.1 | 97.2 | 97.2 |
| Pants | 10 | shifted | 0.000068 | 48.6 | 97.1 | 97.0 |
| Pants | 5 | alternate | 0.000068 | 53.4 | 103.3 | 103.2 |
| Pants | 5 | shifted | 0.000068 | 53.2 | 102.5 | 102.4 |

The small 96-load checks take 399.3 ms combined
on CPU and 825.8 ms on the GPU including
synchronization and monitoring within each measurement.
Both omit startup. The CPU is faster here. These are short
kernel checks run at different times under concurrent
system load. Throughput of whole cloth motions is a
different comparison. Reported GPU events span the
device timeline and can include idle intervals.

## Reproduce the pairs

Use the [accelerated environment](../accelerated/README.md)
for both backends. Examples from the last pair follow.

```bash
bash scripts/gpu-run.sh replay stitchcpu-0007-5448db04
bash scripts/gpu-run.sh replay stitchcuda-0007-e7520322
```

Rebuild the [matched table](stitchcuda.csv) and this
text from the original logs using `python -m scripts.stitch_pair`.

## Device measurements

8 CUDA trials on NVIDIA GeForce RTX 4070 Laptop GPU, each with device-resident
states, nonzero compute-process allocation and CUDA event timing.
Across 21 readings the device averaged 7.0% utilization.
Maxima were 9%, 60 °C, 11.5 W and 160 MiB for the process.
The whole device used up to 801 MiB. Host worker peak was
438.0 MiB. The driver reported
21 software and 0 hardware thermal samples.
Recorded guard waits totaled 0.2 s.
Process and board peaks are sampled. Utilization includes other clients.
Timing excludes setup and includes synchronization and pacing.
CPU evaluations ran concurrently on this laptop. Rates are
indicative of this workload. [Environment and limits](../accelerated/README.md).

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [stitchcpu](configs/stitchcpu.json) | [1](runs/stitchcpu.0000.jsonl) | 8 | 8 | 0 | 0 |
| [stitchcuda](configs/stitchcuda.json) | [1](runs/stitchcuda.0000.jsonl) | 8 | 8 | 0 | 0 |
