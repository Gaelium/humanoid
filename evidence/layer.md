# Does a free upper layer slide at the right rate?

With interlayer friction 0.35 the upper sheet moved 13.31–13.36 mm,
against 13.284 mm from integrating the excess acceleration. Without
interlayer friction the target was 99.179 mm. The leading edge ran
off the lower piece and contacted the table on every equal-size run.
Adding 120 mm of material under the travel path resolved all eight
disagreements. This isolates a boundary condition in the metrology.
The household scenes have no added support.

![Free-layer travel](figures/layer.svg)

Use [all recorded outputs](layer.csv), [F23b and F23c](../paper/experiments.md)
and `python -m scripts.layer_report`. The distributed acceleration is
a numerical test. It is never applied to a grasped article.

| Configuration | Passed | Worst travel error mm | Lower drift mm | Min separation mm | Min upper gap to table mm |
|---|---:|---:|---:|---:|---:|
| layergrid · traction | 9/9 | 0.0726 | 0.0009 | 2.778 | unmeasured |
| layergrid · overhang | 0/8 | 10.3709 | 0.0000 | 2.766 | unmeasured |
| layerdrag · overhang | 0/8 | 10.3713 | 0.0000 | 2.768 | -0.0093 |
| layerdrag · no table friction | 0/8 | 1.8141 | 1.8037 | 2.774 | -0.0092 |
| layerdrag · supported | 8/8 | 0.0251 | 0.0000 | 2.992 | 2.9949 |

The extended-support control preserves the frictionless interface,
gravity, 0.8 table coefficient and 0.29 s schedule. The upper sheet
stayed at least 2.99 mm clear. The two shorter controls show small
negative clearances inside the plane penalty band. With the table
coefficient also set to zero the lower sheet can recoil and the
upper piece overshoots. Edge reactions can transfer horizontal
momentum even without tangential friction. Every drift and travel
failure remains in the denominator. Refinement and offset variants
are deterministic comparisons, not population reliability estimates.

The CPU reference uses two 60 × 40 mm sheets at 10 mm pitch with the
same initial offset and settings as layergrid case 0. Their travel
differed by 0.000003 mm at recorded precision. The measured loop took
3.832 s on CPU and 0.690 s on CUDA.
The first CPU dispatch selected the single-sheet reader and stopped.
The [interruption](runs/layercpu.0000.jsonl) and [original inputs](configs/layercpu.json)
are preserved. The repeated case changed only the routing. Both
devices passed after correction. No lost candidates or a continuous
collision guarantee can be inferred from the pass count alone.

## Device measurements

41 CUDA trials on NVIDIA GeForce RTX 4070 Laptop GPU, each with device-resident
states, nonzero compute-process allocation and CUDA event timing.
Across 872 readings the device averaged 96.8% utilization.
Maxima were 100%, 57 °C, 31.6 W and 196 MiB for the process.
The whole device used up to 819 MiB. Host worker peak was
509.7 MiB. The driver reported
5 software and 0 hardware thermal samples.
Recorded guard waits totaled 0.1 s.
Process and board peaks are sampled. Utilization includes other clients.
Timing excludes setup and includes synchronization and pacing.
CPU evaluations ran concurrently on this laptop. Rates are
indicative of this workload. [Environment and limits](../accelerated/README.md).

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [layerretry](configs/layerretry.json) | [1](runs/layerretry.0000.jsonl) | 1 | 1 | 0 | 0 |
| [layergrid](configs/layergrid.json) | [1](runs/layergrid.0000.jsonl) | 17 | 9 | 0 | 0 |
| [layerdrag](configs/layerdrag.json) | [1](runs/layerdrag.0000.jsonl) | 24 | 8 | 0 | 0 |
