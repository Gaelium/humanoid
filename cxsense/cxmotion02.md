# cxmotion02 · Foreground evidence while driving and reaching

**Keep both methods in diagnostic mode.** Q removed all 54 ordinary
false alarms and retained the one unknown. It missed seven physically
valid Approach events that M flagged, and did not warn on any low
object or removal. It cannot authorize movement or replace M.
The [protocol](front_protocol.md) required zero such tall losses.
These cases share one simulated plate trajectory.

## Matched results

M is the original delayed-encoder mask. Q uses depth differences in
the raw images and predicted robot surfaces. A tall detection is
attributable when an ordinary pass becomes a warning on a visible
inserted cylinder at more than 1 mm clearance. A raw loss includes
every physical insertion where M warned and Q found no evidence,
even if M also warned without the intrusion.

| Profile and phase | Ordinary pauses M → Q | Visible tall / physical | Attributable M → Q | Gains / losses | Raw losses |
|---|---:|---:|---:|---:|---:|
| Nominal Approach | 47 → 0 / 56 | 63 / 64 | 11 → 57 | 46 / 0 | 7 |
| Nominal Reach | 8 → 1 / 163 | 57 / 60 | 49 → 56 | 7 / 0 | 0 |
| Drift Approach | 13 → 0 / 16 | 63 / 64 | 11 → 57 | 46 / 0 | 7 |
| Drift Reach | 1 → 0 / 16 | 57 / 60 | 50 → 56 | 6 / 0 | 0 |

The ordinary nominal M warnings spanned one uninterrupted 47-frame
Approach burst, then two Reach bursts with a longest run of six.
Q retained only a one-frame Reach unknown. The hypothetical cost of one
50 ms re-observation per burst falls from 150 to 50 ms, or from
600 to 200 ms for four. Neither latency nor extra observations were
applied to simulated motor commands. All four groups had 16/16
unknowns on outage, 0/16 Q pauses on frozen observations, and no
forecast clipping.

At Approach indices 38, 42, 45, 49, 53 and 56 the outer cylinder was
visible and Q passed. The remaining loss at index 38 was an obscured
side cylinder. All seven were at the 120 mm clearance cap, and M
warned on the matched ordinary motion. At Reach all nine physical
and visible near cases within 30 mm were detected by both methods
in each calibration. No close Approach example was available.
Four Reach placements of the original cylinder failed clearance per
profile. Those four are excluded, including when testing removal.

For each profile the 16 mm control was visible in 10/16 Approach and
15/16 Reach observations. Q detected none. M attributed 2 and 13.
Q also missed all 28 visible physical removals, as expected for a
one-sided test. Count changes to geometry in both directions before
reconsidering a veto. A continuous sliding object would test lead
time more directly than these single-frame substitutions.

## Implementation checks

[Compact results](cxmotion02.json) and [763 decisions](cxmotion02.csv)
derive from 251 registrations. All 32 original paired controls,
72 host decisions, eight robot projections and 64 scene comparisons
passed. CUDA foreground events took 0.161 ms median and 0.215 ms p95.
Including M, Q took 15.38 ms median and 19.04 ms p95 versus 9.47 and
11.57 ms for M. Thermal holds produced maxima of 8.30 and 5.04 s.
The guard measured 79.787 s total, 46.210 s suspended, 160 MiB worker
peak, 7,075 MiB minimum free, 67% board peak and 49 °C GPU peak.
The host reached 90 °C. A fast median cannot establish a timing
guarantee. Recreate from the [registered inputs](front_protocol.md)
at `ef8b01da05bf205b0782e67c3f4604fb387a51ed`. Read both outputs
using the original CPU environment with `cx.cool cxsense.frontbench
report` or `csv`. Preserve all earlier optical and motion controls.
