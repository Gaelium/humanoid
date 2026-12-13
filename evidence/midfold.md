# F36t · forming the crease from the center

![Hems and strip cross section](figures/midfold.svg)

**No complete fold in 12 starts** with either placement
rule. All 12 hold both sides through the carry. Every
one misses the 15 mm median pairing and 20 mm height
requirements. On the straight 36 mm path the two powered
hands approach the alignment target before release,
then the loose edge moves back. Keep that path for
a controlled release comparison.

## Geometry of the two scores

Begin with a flat 240 × 320 mm proxy on a continuous
horizontal surface. Two palms descend at the midline
from above, 208 mm apart, using the 155 mm hand with
the 44 mm stepped end. No attached points or supports.
The table, contact and self-collision are simulated.
M supplies the pose. Arm paths are prescribed after
reach and rate checks. Guide directly drives the finger
carriages. M1 and M6 use the Staged drive and finite
shaft dynamics. Keep the 10 mm grid, order two pressure
sampling and 48 kHz integration as development choices.

The [previous edge test](twohands.md) moves the near half
over a stationary far half. Its two direct guides gave
one pass. Its four powered starts lost the grip. The
new target brings both hems together toward the center
and transports the center crease forward. Even a
synthetic exact reflection of the far half on the
25 × 33 grid yields 60 mm of median movement against
the original 45 mm limit. Both placement scores were
fixed before testing. The extra score keeps every gate
except that displacement test and adds stricter alignment,
clearance and height requirements. See F36t in [the protocol](../paper/experiments.md).
The [edge controls](twohands.csv) and center tests share
assets but span source revisions and different motions.
Do not attribute the difference to one component.

## Grip and release

Hands have 117.3 mm minimum modeled reach reserve and
use up to 71.5% of the joint rate limits. Lowest
lift is 77.53 mm. Through the 0.4 s high pause both
hems stay at least 29.91 mm clear. Both fingertips
on each hand maintain ≥0.05 N through every pre-release
carry sample. Largest tracked grip drift is 10.56 mm
during the hold and 14.00 mm through transport.
No deep face events. Minimum retreat is 94.09 mm.
End force is zero on every attempt.

Read the planar 90th percentile mismatch between paired hem
points at the end of placement (9.80 s), during the opening
command (11.00 s) and after retreat (13.38 s). Record
first near and far hem returns to within 0.05 mm of the
table after exceeding 5 mm clearance in 10 ms samples.

| Path | Start (mm) | Drive | Near / far return (s) | Hem p90, three times (mm) | Median / p90 pairing (mm) | Height (mm) | Above (%) |
|---|---:|---|---:|---:|---:|---:|---:|
| Line | 36 | Guide | 6.62 / 6.61 | 10.50 → 18.31 → 18.28 | 18.00 / 20.40 | 24.91 | 91.7 |
| Line | 36 | M1 | 7.36 / 7.35 | 11.56 → 18.68 → 18.73 | 18.84 / 21.71 | 24.23 | 91.7 |
| Line | 36 | M6 | 7.36 / 7.35 | 10.91 → 17.72 → 17.71 | 17.70 / 20.61 | 24.25 | 91.7 |
| Line | 22 | Guide | 6.63 / 6.62 | 13.24 → 25.30 → 25.33 | 25.17 / 27.00 | 23.27 | 83.3 |
| Line | 22 | M1 | 6.64 / 6.64 | 9.83 → 25.33 → 30.59 | 30.51 / 31.39 | 24.26 | 83.3 |
| Line | 22 | M6 | 6.65 / 6.64 | 11.22 → 26.55 → 31.22 | 30.21 / 31.57 | 23.55 | 83.3 |
| Arc | 36 | Guide | 6.62 / 6.61 | 50.19 → 50.40 → 50.25 | 44.14 / 49.96 | 21.25 | 49.7 |
| Arc | 36 | M1 | 7.77 / 7.76 | 46.08 → 64.34 → 64.33 | 63.30 / 64.30 | 21.55 | 16.7 |
| Arc | 36 | M6 | 7.78 / 7.76 | 44.92 → 63.07 → 63.06 | 63.02 / 63.19 | 21.72 | 16.7 |
| Arc | 22 | Guide | 6.63 / 6.62 | 33.82 → 45.80 → 45.80 | 43.73 / 45.83 | 21.66 | 52.8 |
| Arc | 22 | M1 | 6.64 / 6.64 | 32.11 → 43.83 → 43.83 | 43.83 / 44.00 | 20.82 | 50.0 |
| Arc | 22 | M6 | 6.65 / 6.64 | 33.99 → 45.28 → 45.29 | 45.27 / 45.44 | 20.73 | 50.0 |

Above requires ≥1.5 mm vertical separation with the near
half on top. This concerns corresponding material pairs
and does not establish that the entire folded area is
in contact. Straight and curved matched traces coincide
through 6.80 s. The curved path moves the ridge sooner
in the forward direction while keeping the hems in the
air longer on the two wide powered starts. All six arcs
fail the original ordering test.

In straight 36 mm M1, from 9.8 s to final rest the
gap grows by 7.17 mm. For M6 the increase
is 6.80 mm. Test the same openings with a lower
ridge, longer forward reach and a one-sided release.
No path met the rule for mesh refinement. A clean release
alone is insufficient evidence to advance to garments.

[Outcomes and drive measurements](midfold.csv) ·
[hem histories](midhems.csv) · [face audit](midfaces.csv) ·
`python -m scripts.crease_report`.

## Device measurements

12 CUDA trials on NVIDIA GeForce RTX 4070 Laptop GPU, each with device-resident
states, nonzero compute-process allocation and CUDA event timing.
Across 8,221 readings the device averaged 90.5% utilization.
Maxima were 99%, 61 °C, 31.2 W and 264 MiB for the process.
The whole device used up to 905 MiB. Host worker peak was
1640.5 MiB. The driver reported
32 software and 0 hardware thermal samples.
Recorded guard waits totaled 0.9 s.
Process and board peaks are sampled. Utilization includes other clients.
Timing excludes setup and includes synchronization and pacing.
CPU evaluations ran concurrently on this laptop. Rates are
indicative of this workload. [Environment and limits](../accelerated/README.md).

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [midfold](configs/midfold.json) | [1](runs/midfold.0000.jsonl) | 12 | 0 | 0 | 0 |
