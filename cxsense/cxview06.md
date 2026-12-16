# cxview06 · A longer image interval catches slow travel and pure turns

**Advance the 100 ms veto to recorded actions.** Across ten imposed
travel profiles the combined check requested 750/750 explicit pauses,
up from 605. A single long pair gave exactly the same 1,310 decisions
as the two checks together. This equivalence is limited to this panel.
No extra camera was needed for either motion check.

## Gains and regressions

| Profile | 33.3 ms | 100 ms | Either veto | Paired gain in detection points [95%] |
|---|---:|---:|---:|---:|
| Forward at 0.08 m/s | 0/75 | 75/75 | 75/75 | +100 [100, 100] |
| Yaw +12°/s | 28/75 | 75/75 | 75/75 | +62.67 [46.67, 78.67] |
| Yaw −12°/s | 52/75 | 75/75 | 75/75 | +30.67 [18.67, 44.00] |
| Seven other travel profiles, each | 75/75 | 75/75 | 75/75 | 0 [0, 0] |

**False pauses** rose from 4 to 8 among 560 stationary groups.
The two additional vibration phases each added 2/75 at the registered
boundary, +2.67 points [0, 8.00]. All four changes were shelf
requests in the changed room, with or without the changed object.
The original phase retained its four pauses. Nominal, drift, dusk,
glare and glass produced none. No previously correct nominal or
dusk T or TV scene was lost. Glass observation failure still
prevents manipulation. No pair had a missing motion reference.

The 75 cases recur across profiles. Intervals resample complete
task families within one profile. A 75/75 profile has a Wilson
interval of 95.13–100%. Constant results across the sampled families
give a degenerate mix interval. Do not pool all 750 into an
independent reliability estimate. The total counts describe this
finite development panel only.

## Cost and fidelity

The additional history spans 66.7 ms beyond the earlier pair.
Once populated, the buffer need not delay a fresh observation.
Cold starts, frame loss and fast reversals within the history still
need separate checks. The imposed forward creep covers 8 mm in
100 ms versus 2.67 mm in 33.3 ms. No threshold was lowered.
Both original frame hashes matched on every group. In 262 matched
additional exposures, modern MuJoCo and CUDA returned identical
integer depth images with maximum depth discrepancy 2.47 × 10⁻¹² m
and 47 different geometry labels. No changed article labels.

- The paired primary ray work took 132.03 s on CPU and 15.26 s on
  CUDA, 8.65× by elapsed time including possible guard pauses. It
  used both orders equally. This comparison excludes fitting and
  other observation costs. Masked secondaries remain on CPU.
- The full study required 3,930 exposures and 772,669,440 primary
  rays. Wall time was 1,008.821 s including 769.683 s suspended.
  The GPU reached 55% activity, 160 MiB worker memory, 46 °C and
  a minimum of 7,332 MiB free. CPU package peak was 83 °C. The
  [concurrent observer](../cx/results/cxthermal09_span.json) cost
  0.572% of one logical CPU. Neither the observed intervals nor
  the full run reached 85 °C CPU. This does not resolve the
  intermittent higher peaks on other runs.
- The combined test for forward creep took 6.00 ms median and
  168.86 ms at the 95th percentile. This measures both checks even
  if the short check already refused. Do not infer a hard deadline.

Reproduce the [protocol](span_protocol.md) at
`dcf77e9f4f4d22089708380e668d006f01f26acd`. See the [results](cxview06.json),
[all decisions](cxview06.csv), [public audit](../tests/test_cxsense_view06.py)
and [joint motion protocol](rolling_protocol.md). The next check
combines optics with the [separate wheel readings](cxwheel01.md)
on moving, failed and successful trials. These observations do
not authorize physical motion.
