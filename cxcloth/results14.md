# cxcloth14 · Pressure sampling at fixed motion

The [protocol](protocol14.md) fixes the motion, all physical
settings and thresholds. The question is sensitivity to pressure
integration on one simulated cuff in an ordinary three-layer stack.
Every cell used an independent initial state copied from the same
assets. This is not a test across different garments.

## First lift prefix

The three new runs matched the [CPU preparation](results/cxcloth14_setup.json)
and the exact combined trajectory at 5.5 mm aim and 1.10 mm nominal
compression. All four variants sustained both ≥50 mN loads at 24/24
acquisition observations and 480/480 acquisition exchanges. They
recorded zero inboard dropouts in the 4,978 pre-impact exchanges,
no lower reaction and no early monitor event.

| Cell | Sites | Peak pad loads N | Wall / rest s | Peak CPU / GPU °C |
|---|---:|---:|---:|---:|
| [Original sites](results/cxcloth14_coarse2_grip.json) | 41,883 | 2.713 / 2.606 | 237.302 / 31.957 | 88 / 60 |
| [Stagger12 reference](results/cxcloth09_both2_grip.json) | 48,153 | 2.358 / 2.335 | See [cxcloth09](results09.md) | Prior run |
| [Aligned12](results/cxcloth14_aligned2_grip.json) | 48,153 | 2.359 / 2.337 | 242.482 / 35.950 | 85 / 62 |
| [Stagger24](results/cxcloth14_dense2_grip.json) | 55,713 | 2.356 / 2.335 | 273.757 / 56.105 | 88 / 61 |

The coarse peak exceeds the primary by 15.1%. Both peaks of
each of the two denser alternatives are within 0.1% of the primary.
This comparison ends at first lift. The separate depth-only failure
in cxcloth09 shows why pickup credit requires the complete motion.
Minimum sampled focus margin exceeded 17.77 mm. All three new prefixes
completed 9,682 exchanges (580,920 shell steps) in 49 blocks, without
restarts. Individual device logs for [original](results/cxcloth14_coarse2_jobs.csv),
[aligned](results/cxcloth14_aligned2_jobs.csv) and [dense](results/cxcloth14_dense2_jobs.csv)
show 94–95% peak GPU activity, 166–192 MiB peak worker allocation
and at least 7,272 MiB free. These are peaks, not duty fractions.
