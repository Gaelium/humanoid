# F36j, l and m · agreement and grip load are different tests

![Stop reactions under the sampled drive](figures/seat.svg)

Each trial compares two seconds of native MuJoCo on the CPU with
a one-axis Warp implementation. The three-bus schedule samples at
0 or 250 µs into a 1 ms window and applies at 750 µs. Loop uses
zero wire delay. The [original stop tests](knee.md) define the
mechanism, sample clocks and control tolerances. No cloth touches
the fingers here. The agreement check asks whether the two solvers
behave alike. The regulation check asks whether the load is usable.

## Tests against native MuJoCo

| Batch | Warp | Spring | kHz | N | Passed / starts | In band in both | Max force difference (N) | Max stroke difference (mm) |
|---|---|---|---:|---:|---:|---:|---:|---:|
| slotsgpu | cuda:0 | staged | 4 | 2.3 | 3/6 | 0 | 1.1920 | 0.1015 |
| slotsgpu | cuda:0 | staged | 4 | 20 | 6/6 | 6 | 0.3350 | 0.1020 |
| slotsgpu | cuda:0 | staged | 8 | 2.3 | 3/6 | 0 | 1.2008 | 0.1029 |
| slotsgpu | cuda:0 | staged | 8 | 20 | 6/6 | 6 | 0.3181 | 0.1016 |
| slotsgpu | cuda:0 | staged | 48 | 2.3 | 3/6 | 0 | 1.2162 | 0.1045 |
| slotsgpu | cuda:0 | staged | 48 | 20 | 6/6 | 6 | 0.3124 | 0.1012 |
| kneegear | cuda:0 | middle | 8 | 2.3 | 4/4 | 4 | 0.0340 | 0.0162 |
| kneegear | cuda:0 | middle | 8 | 20 | 4/4 | 4 | 0.3331 | 0.1031 |
| kneegear | cuda:0 | middle | 48 | 2.3 | 20/20 | 20 | 0.2168 | 0.0162 |
| kneegear | cuda:0 | middle | 48 | 20 | 20/20 | 20 | 0.3339 | 0.1033 |
| earlystop | cpu | early | 8 | 2.3 | 4/4 | 4 | 0.0340 | 0.0162 |
| earlystop | cpu | early | 8 | 20 | 4/4 | 4 | 0.1935 | 0.1020 |
| earlystop | cpu | early | 48 | 2.3 | 20/20 | 20 | 0.2168 | 0.0162 |
| earlystop | cpu | early | 48 | 20 | 20/20 | 20 | 0.1953 | 0.1015 |

The original comparison gives 27/36 passes on each device, with three
light-load disagreements at each frequency. All 18 light requests are
outside ±20% on at least one solver. The original gate checked native
versus Warp. It did not require regulation. Retain all failures in those
records. The replacement tests require both, plus drive limits.

Middle on CUDA passes all eight nominal and 40 shifted trials. Early
on Warp CPU also passes all 48 under the same commands. Both include
M1 and M6, both bus slots and a 100 µm jaw scale. The 48 kHz trials
use shifts −50, −25, 0, 25 and 50 µm. The relative seated load error
peaks at 8.68% for light load on each spring. At 20 N the worst cases
are 3.68% for Middle and 2.63% for Early, rounded up. Early has no
device equivalence result yet. A shift of the stop tests encoder
phase. It does not model spring production tolerance or backlash.

## Same inputs on CPU and CUDA

Each CUDA comparison has a [matched CPU control](seat_pairs.csv)
and an identical asset hash, outcome and flag set. Isolate device
effects with two separate comparisons per start. Compare native to
native and Warp to Warp across the CPU and GPU batches. CUDA runs
the Warp calculation only. The maximum 10 ms sampled position
difference is 0.000001 mm at saved precision. The [speed enclosure](../scripts/shaft_report.py)
between samples is at most 0.2717 mm.
All 168 comparisons meet the force, touch, release, speed and
position limits. Across the 84 Warp comparisons the largest absolute
seated-force change is 0.000001 N at saved precision. Force regulation
is therefore a problem with the modeled response even with matching
compute backends.

See [the observations](seat.csv) for all clocks, absolute changes
and peak loads. For Early the paired source is the corresponding
Middle CPU start, so the change measures a different spring. Across
those springs Warp changes final position by up to 0.323 mm and last
touch by 15.8125 ms. Test the real release on the button and the wet
rim before choosing hardware. See also [the physical force envelope](cell.md).

## Device measurements

84 CUDA trials on NVIDIA GeForce RTX 4070 Laptop GPU, each with device-resident
states, nonzero compute-process allocation and CUDA event timing.
Across 298 readings the device averaged 77.7% utilization.
Maxima were 100%, 59 °C, 23.2 W and 160 MiB for the process.
The whole device used up to 801 MiB. Host worker peak was
496.6 MiB. The driver reported
36 software and 0 hardware thermal samples.
Recorded guard waits totaled 0.0 s.
Process and board peaks are sampled. Utilization includes other clients.
Timing excludes setup and includes synchronization and pacing.
CPU evaluations ran concurrently on this laptop. Rates are
indicative of this workload. [Environment and limits](../accelerated/README.md).


This is a single-axis check. Short runs include few device samples.
Utilization includes other activity. No throughput extrapolation to cloth.

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [slotscpu](configs/slotscpu.json) | [1](runs/slotscpu.0000.jsonl) | 36 | 27 | 0 | 0 |
| [slotsgpu](configs/slotsgpu.json) | [1](runs/slotsgpu.0000.jsonl) | 36 | 27 | 0 | 0 |
| [kneeprobe](configs/kneeprobe.json) | [1](runs/kneeprobe.0000.jsonl) | 64 | 55 | 0 | 0 |
| [kneefine](configs/kneefine.json) | [1](runs/kneefine.0000.jsonl) | 80 | 60 | 0 | 0 |
| [kneegear](configs/kneegear.json) | [1](runs/kneegear.0000.jsonl) | 48 | 48 | 0 | 0 |
| [earlystop](configs/earlystop.json) | [1](runs/earlystop.0000.jsonl) | 48 | 48 | 0 | 0 |

Regenerate with `python -m scripts.seat_report`.
