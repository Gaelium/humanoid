# cxray01 · Agreement within MuJoCo 4.1 and failure against the earlier archive

**Do not substitute these renders for the historical benchmark.**
CUDA and CPU produced the same 320 images in the MuJoCo 4.1.0
environment. Neither reproduced **any** of the 320 archived 3.3.7
images. Zero of 280 direct checks matched the entire earlier record,
including coverage counts and scores. This is a failure of the
[registered crossover gate](ray_protocol.md), despite the lower cast
times. Keep the original version, camera archive and result.

## Geometry, calibration and sensor behavior

The rig uses the original single right post. The nominal camera looks
from (0.002, −0.235, 1.475) m toward (0.873, 0.074, 0.807) m with
a 375 px focal length on a 512 × 384 grid. Each setup uses seeded
mounting offsets of up to 1.5 mm and 0.0007 rad per axis. The drift
condition adds (0.10°, 0.25°, −0.12°) in XYZ and scales returns by
1.005. Range noise, quantization, dusk, glare and dropout act after
intersection. All 160 original and perturbed scenes matched archived
XML and initial-state digests. This checks the inputs to model
compilation, without establishing identical ray implementations.

- Both renderers found 32,052,178 valid optical depths among
  39,321,600 rays in 200 casts. All in-range masks agreed. Largest
  depth discrepancy was 3.51 × 10⁻¹² m. The 37 conflicting geometry
  identifiers never changed article attribution. Do not assume
  interchangeable part labels.
- Identical integer depths and missing masks on 320/320 paired images
  give a descriptive Wilson 95% interval of 98.81–100%. All 40
  repeated CUDA casts matched bitwise. The conditional comparisons
  reuse 40 requests and eight task types.
- The [earlier archive](cxrefresh01.md) differs substantially. For
  cup/nominal alone, 79,167 pixels changed in the initial exposure.
  The first-image crop for D retained 90,469 returns previously and
  87,061 here. Both ordinary repeats still led to a pass. The zero
  full-record agreement rate does not imply 280 opposite commands.
  A different mask can shift subsequent noise samples because the
  simulator draws range noise on surviving pixels in raster order.
  Isolate raw intersection, calibration and noise before carrying
  this renderer into comparisons with the checkpoint.

## Timing and thermal effects

| Cast | Median, ms | p95, ms | Maximum, ms | Total, s |
|---|---:|---:|---:|---:|
| CPU multiRay | 166.3253 | 593.0745 | 7,445.6047 | 58.691807 |
| CUDA analytic primitives | 3.3150 | 3.8313 | 57.7886 | 0.728052 |

Every paired CUDA cast was faster. The wall median ratio was
50.17×. Mean saving across task medians was 163.359 ms with a
conditional resampling interval of 161.790–165.948 ms. All timings
retain host pauses. The guard suspended the worker 37.242 s in
70.742 s elapsed. Even charging **every** suspension to the CPU cast
total and leaving all CUDA delays in place gives a conservative
aggregate ratio for the recorded rests of
`max(0, 58.691807 − 37.242) / 0.728052 = 29.46×`.
This sensitivity calculation cannot identify individual pauses, remove
other host interference or predict sustained latency. CUDA wall timing
includes host preparation, transfers, tree construction, synchronization
and both outputs. It excludes model setup (2.273 s), shared ray setup
(2.943 s), sensor effects (1.667 s CPU and 1.666 s on CUDA-rendered
distances, both applied on the host), and GPU D checks (0.137 s).

The supervisor recorded peak GPU 47 °C, CPU package 85 °C, worker
160 MiB and minimum free VRAM 7,075 MiB. Peak board activity 64%
includes desktop use. Cases consumed 32.164 CPU seconds and 69.451
summed wall seconds with peak host RSS 601,760 KiB. Setup was 0.697 s.
No demonstrated improvement in motion, safety or physical sensing
follows from this result. Finite rigid primitives only.

Source `a6c252bcae003f52e130a5f53edf540d1354ad5f`, 2026-12-16 UTC.
Warp 1.20.1 on the RTX 4070 Laptop GPU. [Cast records](cxray01.csv)
and [summary](cxray01.json). The local guard log is
`ray-a9c5824523e34166b1834de8632f357d.csv`.
