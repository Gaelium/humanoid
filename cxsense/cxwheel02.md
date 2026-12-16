# cxwheel02 · Latching a drive alarm closes the observed wheel gap

**The wheel plus arm check missed zero of 952 moving windows.**
All 21 previous misses followed a simulated arm collision. The
drive alarm helped by refusing to clear again until reset.
It cannot sense sliding in general. In particular, a chassis
already sliding with still wheels and unloaded arms could pass.
Retain independent optical evidence while testing a response.

## Results on recorded actions

| Veto | Misses / 952 moving | Largest miss, mm | Holds / 7,542 quiet | Quiet holds without collisions / 6,782 |
|---|---:|---:|---:|---:|
| Wheels P | 21 | 14.87 | 552 | 60 |
| Camera | 37 | 8.95 | 28 | 28 |
| Wheels and camera | 8 | 7.60 | 560 | 68 |
| Wheels and arm latch | 0 | 0 | 672 | 60 |
| All three | 0 | 0 | 680 | 68 |

The camera missed 24 plate and 13 bin windows. These involved
the original A estimator. No frame lacked a motion reference.
The camera added to wheels reduced misses by 1.37 percentage
points [0, 3.58]. The arm latch reduced them by 2.21 points
[0, 5.79] and added 1.59 points [0, 4.31] of quiet holds.
All 120 extra holds from the latch came in the two failed
trajectories. Both combinations with the latch met the registered
quiet-hold gate. The camera added eight quiet holds to the full
combination and no further detections here.

The 95% intervals resample **eight complete requests**, keeping
modes and successive snapshots together. These diagnostic tapes
were selected before testing. The many overlapping windows share
the same two collisions. No new independent homes, generalization
or extra chore credit.

## Timing matters

| A trajectory | Contact, s | Latched, s | Detection lag | First tip flag, s | Nominal lead |
|---|---:|---:|---:|---:|---:|
| Plate in changed room | 5.830 | 5.900 | 70 ms | 6.060 | +160 ms |
| Bin with both changes | 6.605 | 6.700 | 95 ms | 6.685 | −15 ms |

Both signals met the 250 ms diagnostic criterion. Neither
contact was prevented. The bin signal already followed the first
tip flag. There were zero alarms on the remaining 18 recordings.
A persistent demanded effort at a nearly stationary output could
have causes other than contact. No wrist force, collision label,
scoring data or future motion reached the decision. Check
[all sampling phases](clock_protocol.md) before trying a response.

## Numerical evidence

The native preparation verified all P decisions in aggregate per
tape. The modern replay compared every visible rigid transform
with the old runtime to within 3.56 × 10⁻¹⁵. Validity masks,
article membership and integer images matched on all 60 paired
exposures. The maximum depth discrepancy was 7.64 × 10⁻¹³ m.
There were 207 raw label differences. Keep label-based inferences
separate.

Primary rays on the paired subset took 34.51 s CPU and 1.059 s
CUDA, an elapsed ratio of 32.58× including scheduling. The
complete 8,534-frame job took 726.037 s with 555.708 s suspended.
The RTX 4070 Laptop reached 66% device activity, 160 MiB worker
peak and 46 °C, with at least 7,336 MiB free. The CPU package
reached 86 °C. No termination. Tapes are at 20 Hz without the
imposed vibration of cxview06. Elapsed times include shared-host
effects. No end-to-end real-time claim.

Reproduce the [registered protocol](rolling_protocol.md) at
`4972401309831da89c02c25f6b072961eb8baccc`. See [the full per-tape
table](cxwheel02.json) and [prior wheel control](cxwheel01.md).
The empty original preflight is preserved separately. No simulation
control or physical device changed during this comparison.
