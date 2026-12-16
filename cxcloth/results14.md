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

## Through lift, hold, release and settling · 16 December 2026 UTC

[Matched results](results/cxcloth14_sensitivity.csv) show that all
four pressure rules passed the **same one** simulated R2 pickup.
Every run kept bilateral contact for 6,120/6,120 carry exchanges,
including 1,400/1,400 during Hold. The full motion had no lower
reaction or flagged interference. The smallest sampled separation
from the unrefined portion exceeded 5.74 mm in every run.

| Control | Minimum height mm | Minimum raised mass % | Slip mm | Peak N at 200 Hz | Peak N at 4 kHz |
|---|---:|---:|---:|---:|---:|
| [Original](results/cxcloth14_coarse2_full_audit.json) | 75.889 | 33.54 | 8.522 | 5.992 | 5.992 |
| [Stagger12](results/cxcloth09_both2_audit.json) | 73.543 | 31.72 | 8.513 | 5.927 | 5.927 |
| [Aligned12](results/cxcloth14_aligned2_full_audit.json) | 73.555 | 31.72 | 8.479 | 5.928 | 5.929 |
| [Stagger24](results/cxcloth14_dense2_full_audit.json) | 73.537 | 31.72 | 8.514 | 5.925 | 5.925 |

Only the original sites crossed a sensitivity threshold. Their
minimum height rose 2.346 mm against the 2 mm flag. The absolute
mass fraction change was 0.01823, slip change 0.009 mm and 200 Hz
peak change 1.10%. The two other fine controls each stayed within
0.013 mm of the reference height, 0.034 mm of its slip and 0.03%
of its sampled peak. All use the same material mesh. This result
supports replicating the aim and compression factors at R8.
It cannot select a real jaw or establish transfer to a garment.

The 4 kHz column is an additional diagnostic. [Pad clock](pad_clock.py)
hashes the joined reaction journal against each archived result,
checks the original monitor and sweeps all 20 possible 200 Hz phases.
[Across the eight linked R2 runs](results/cxcloth14_clock.csv) every
phase saw at least 95% of the respective maximum. On the four
combined motions the recorded phase missed at most 0.018% of that
peak. This does not bound loads between rigid exchanges. The small
grip peaks earlier on this page concern the pre-lift interval only.

The three new continuations ran for 622.013, 595.742 and 637.733
seconds including 131.771, 100.009 and 131.843 seconds of thermal
rests. Each completed 24,519 more exchanges for 34,201 total and
2,052,060 shell steps. [Original](results/cxcloth14_coarse2_full_jobs.csv),
[aligned](results/cxcloth14_aligned2_full_jobs.csv) and
[dense](results/cxcloth14_dense2_full_jobs.csv) device records show
94–95% peak activity, 166–192 MiB peak worker allocation, at least
7,272 MiB free, and 62–63 °C GPU peaks. Package peaks were 89, 88
and 93 °C. The last peak occurred during a pause at worker core
60 °C. Both monitored throttle counters were unchanged. No retry
or change to limits. The earlier reference retains its historical
interruptions.

Reconstruct the primary table from the committed summaries using
`python -B -m cxcloth.pile_table coarse2 both2 aligned2 dense2`.
With all eight private R2 histories, run `cxcloth.pad_clock r2`
inside the native CPU guard. The original monitors and journals
remain unchanged.

An exploratory contact difference warrants attention. On the original
sites the two pads integrated 9.116 and 13.599 N·s across the motion,
versus 8.269 and 16.075 N·s with Stagger12. That is +10.3% on one
face and −15.4% on the other, despite small changes to peak force.
Aligned and dense impulses were within 0.21% of Stagger12. These
are normal impulses accumulated separately on moving pads. They
cannot be summed into a vertical impulse or used to infer friction.
