# cxview04 · Matched camera rays and a limit on reversing

**Use CUDA for unmasked primary depth rays in this simulated rig.**
Across 710 stowed public groups and three exposures per group, modern
CPU and GPU produced identical uint16 images. The scene estimator
still missed the required motion detection count. The result supports
a further camera-guided simulation. It provides no physical validation,
purchase recommendation or clearance for base motion.

## Timing and fidelity

Both paths ran on the same guarded laptop under MuJoCo 4.1.0. The
GPU path used Warp 1.20.1 on the RTX 4070 Laptop. Each paired test
checked the band poses, origins and directions. Both used identical
camera noise and masking. First method alternated by camera and
group. CUDA ran first on exactly 1,065 exposures.

| Measurement | Modern CPU | Modern CUDA |
|---|---:|---:|
| Unmasked primary rays per method | 418,775,040 | 418,775,040 |
| Calls | 19,005 | 19,005 |
| Combined query wall time, seconds | 655.540 | 30.491 |
| Exposures with lower query time | 6 | 2,124 |
| Additional masked glass rays on CPU | 103,415 | 103,415 |
| Masked CPU seconds | 0.065 | 0.119 |

The unmasked ratio was **21.50×** with geometry preparation,
transfers and return arrays on the GPU path. The timings include
possible thermal rests. Even deducting all 572.551 s of guard
pauses from the CPU queries alone leaves a ratio of 2.72×. That
bound addresses these pauses only. It cannot remove other system
activity or predict real-time throughput. The complete experiment
used 1,147.722 s wall and 572.623 s worker CPU, 634,736 KiB peak
resident memory, peak GPU activity 43%, 160 MiB attributed and
at least 7,304 MiB free. CPU package and GPU peaked at 92 and
48 °C. Frame construction, image effects, repeated CPU checks and
estimation remain outside the paired timers.

There were no disagreements in the valid depth mask, measured
article membership or final depth pixels. Largest in-range difference
was 8.37 × 10⁻¹² m. **1,533 geometry labels differed** at jointly
valid pixels. Keep exact part attribution and masked casting on the
CPU. This test does not cover other sensors, deformables or a general
replacement for the dynamics solver.

## Whole-scene estimates

Each count is correct scenes / accepted wrong scenes. Remaining
requests are refusals, including pauses. All rows except glass
use the same 75 requests, with glass limited to the 35 eligible
cases. H uses the right image, T adds the preceding right frame,
V uses both posts once, TV adds a left frame to T.

| Profile | H | T | V | TV |
|---|---:|---:|---:|---:|
| Nominal | 70 / 2 | 68 / 2 | 72 / 0 | 70 / 0 |
| Drift | 69 / 3 | 69 / 3 | 72 / 1 | 72 / 1 |
| Dusk | 22 / 5 | 31 / 7 | 34 / 5 | 38 / 6 |
| Glare | 30 / 6 | 33 / 4 | 37 / 5 | 40 / 4 |
| Glass | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 |
| Forward and positive turn | 68 / 4 | 0 / 0 | 70 / 2 | 0 / 0 |
| Reverse and negative turn | 2 / 71 | 2 / 0 | 2 / 71 | 2 / 0 |
| Forward and negative turn | 16 / 56 | 0 / 0 | 15 / 55 | 0 / 0 |
| Reverse and positive turn | 46 / 26 | 0 / 0 | 47 / 25 | 0 / 0 |
| Stationary vibration | 69 / 3 | 68 / 3 | 72 / 1 | 70 / 1 |

**Second post.** TV improved over T at dusk by eight gains and
one loss, +9.33 points [1.33, 18.67], and nominally by two gains
with no losses, +2.67 [0, 8.00]. TV Wilson 95% intervals were
39.60–61.67% and 85.32–97.12%, respectively. Wrong targets fell
from five to three at dusk and remained zero nominally. Both
methods refused every glass case. TV still accepted six wrong
scenes at dusk. The third exposure also cost time. Median nominal
estimator latency rose from 53.5 to 93.8 ms. At equal frame count,
V over T gained 14 and lost 11 at dusk, +4.00 [−13.33, 21.33],
and skipped the temporal check. Intervals resample whole tasks
on fixed scenes. None is a generalization estimate.

**Stationarity.** T and TV each paused in all 75 cases of three
travel profiles but only 71/75 while reversing with a negative
turn, below the 72 threshold. Two unpaused cupboard requests now
scored correctly and two shelf requests refused for other reasons.
The requirement remains explicit detection. Both methods paused
zero times nominally and four times under stationary vibration.
Without the temporal check V accepted 71 incorrect reverse scenes.

**Runtime transfer.** Zero of 2,130 images matched the older
3.3.7 runtime byte-for-byte. The [native reference](cxview03.md)
still had identical nominal scene decisions for all six matched
policies. At dusk the modern runtime gained four T scenes and
three TV scenes with no losses for either. Under glare TV gained
one and lost one. The aggregate count alone concealed both changes.
The legacy and modern environments differ in several respects.
Keep the original checkpoint environment as the legacy control.

See the [protocol](paircast_protocol.md), [report](cxview04.json),
[4,260 paired decisions](cxview04.csv) and
[portable checks](../tests/test_cxsense_view04.py). Run the
registered commands on source `407abf0fc3fe34864f8f31c8af1ade8ecb6c9ad3`
with the local cxview03 control and its exact exported summary.
Rebuild public scores via `unittest tests.test_cxsense_view04`
under the native guard.
