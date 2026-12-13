# How much plate rim should the hand cover?

![Dishwasher transfer](figures/rim.svg)

## F37i · assisted lower rack development

A 155 mm hand aiming 28 mm above the rim cleared the
registered checks on every matched load and unload. This
preserves the shorter fingers. Keep the 104 mm rear pad
height for tool handles. The ideal overlap at this target is
24 mm. The reference center uses the estimate after pulling
the rack out. The motion does not adapt to the observed gap.

Each start uses a manual sleeve, V tray, one upright rigid disc
and a closed door. The two disc sizes are 220 and 240 mm in
diameter at 250 and 600 g. Each direction uses both seeds with
two motor fits, both faces and M, E and A. M uses known state,
E adds control and sensing errors and A uses the simulated
observation path. The early single unload is a development
case. The other three are regressions on seen inputs. These
are placements and retrievals with an assisted setup. They
cannot establish general dish handling in a new kitchen.

## Same twelve second unloads

| Group | Pass | Gap mm | Slip mm | Grip p05 | Error mm | Duty | Time s |
|---|---:|---:|---:|---:|---:|---:|---:|
| 155 mm, aim 24 mm | 11/12 | 1.618 | 2.276 | 2.628 | 4.338 | 0.5579 | 136.445 |
| 159 mm, aim 24 mm | 12/12 | 3.597 | 2.229 | 2.631 | 3.899 | 0.5595 | 136.465 |
| 155 mm, aim 28 mm | 12/12 | 5.389 | 2.267 | 2.628 | 4.338 | 0.5584 | 136.445 |
| 159 mm, aim 28 mm | 12/12 | 7.364 | 2.198 | 2.631 | 3.899 | 0.5600 | 136.465 |

Columns give the least gap, maximum slip, minimum fifth
percentile retention ratio, maximum center estimation error,
maximum full cycle duty ratio and longest motion. Each column
can represent a different trial. Duty here is the original
joint RMS screen. The [wrist constraints](wrist.md) are
a separate hardware requirement.

The gap is a conservative lower bound over all sampled poses
in the transfer. The verification script reconstructs witness
points and checks the upper bound. Worst uncertainty was 9.981 µm
over 11,780,160 pose samples at 4 kHz.
This does not bound motion between samples. The only failed
trial in the table missed a 2 mm gap. No direct guide load
above 0.0000 N was recorded.

### Matched case 153 · sensed unload, full-width M6

| Attempt | Closest s | Gap mm | Correction x, y mm | Slip mm | Result |
|---|---:|---:|---|---:|---|
| reachrack-0033-5d6e073a | 69.47575 | 1.6184 | -13.610, -2.456 | 1.1916 | guide_clearance gap_margin |
| rimtarget-0000-6b5d20cb | 69.37050 | 8.9310 | -5.866, -2.421 | 0.8758 | pass |
| rimtarget-0001-9fdb9d24 | 69.47525 | 5.3895 | -13.610, -2.456 | 1.1914 | pass |
| rimtarget-0002-900a43f8 | 69.37575 | 12.5253 | -5.866, -2.421 | 0.8134 | pass |

The 159 mm hand changed the plate correction before the
pick. Its gain in the table includes prior rack interaction.
Changing only the rim target preserved every x and y correction
and center error to the precision recorded on all 48 pairs.

## Selected 155 mm, 28 mm setting

| Group | Pass | Gap mm | Slip mm | Grip p05 | Error mm | Duty | Time s |
|---|---:|---:|---:|---:|---:|---:|---:|
| Load M | 8/8 | 10.689 | 2.207 | 2.995 | 0.000 | 0.5418 | 133.730 |
| Load E | 8/8 | 10.823 | 6.484 | 2.994 | 0.000 | 0.5419 | 133.730 |
| Load A | 8/8 | 10.808 | 5.545 | 2.994 | 1.370 | 0.5419 | 133.740 |
| Unload M | 8/8 | 9.101 | 2.584 | 2.629 | 0.000 | 0.5582 | 136.415 |
| Unload E | 8/8 | 7.074 | 5.874 | 2.628 | 0.000 | 0.5584 | 136.545 |
| Unload A | 8/8 | 5.389 | 6.008 | 2.629 | 4.338 | 0.5583 | 136.545 |

All 48 gap changes were positive, 3.206 to 3.822 mm.
Slip changed by -1.160 to 2.631 mm. The largest increase
was case 114. Retention changed by -0.078 to 0.026.
Total retries 0, interventions 0.
No guarantee extends to different pad compliance, a wet object
with another profile, a changed wrist or an upper rack.
Repeat with the candidate transmission and vary height error
on a retained plastic disc before selecting the grasp.

[All 120 motions](rim.csv) · [72 differences](rim_pairs.csv).
Rebuild with `python -m scripts.rim_report`. Source counts
include other reach settings in the earlier pilot. Only its
twelve 155 mm controls appear above.

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [reachrack](configs/reachrack.json) | [1](runs/reachrack.0000.jsonl) · [2](runs/reachrack.0001.jsonl) · [3](runs/reachrack.0002.jsonl) | 36 | 35 | 0 | 17 |
| [stempilot](configs/stempilot.json) | [1](runs/stempilot.0000.jsonl) · [2](runs/stempilot.0001.jsonl) · [3](runs/stempilot.0002.jsonl) | 36 | 30 | 0 | 14 |
| [rimtarget](configs/rimtarget.json) | [1](runs/rimtarget.0000.jsonl) · [2](runs/rimtarget.0001.jsonl) · [3](runs/rimtarget.0002.jsonl) | 36 | 36 | 0 | 5 |
| [rimcheck](configs/rimcheck.json) | [1](runs/rimcheck.0000.jsonl) · [2](runs/rimcheck.0001.jsonl) · [3](runs/rimcheck.0002.jsonl) | 36 | 36 | 0 | 0 |
