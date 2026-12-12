# F11 · crossing the crease

Each integration begins with open hands and an unfolded towel.
Every trial includes the first crease and the panel attempt unless
the solver fails. Score all failures. Diagnostics can overlap.
The second column includes speed, grip, motion, cloth and retreat
gates. The third checks only the initial fold geometry and release.
For the two error columns use all completed integrations.

| Test | Full pass | First shape and release | Solver | Median cross error mm, best–worst | Worst prior crease mm | Common flags |
|---|---:|---:|---:|---:|---:|---|
| [First assembly](runs/crossfold.0000.jsonl) | 0/4 | 0/0 | 4 | — | — | solver ×4 |
| [Dense equations](runs/densefold.0000.jsonl) | 0/4 | 4/4 | 0 | 155.3–253.2 | 191.7 | collision ×4, handle_drift ×4, pinch ×4 |
| [Slower stow](runs/paneltime.0000.jsonl) | 0/4 | 4/4 | 0 | 179.7–237.2 | 155.2 | collision ×4, handle_drift ×4, pinch ×4 |
| [Pin and edge fence](runs/rimstop.0000.jsonl) | 0/6 | 6/6 | 0 | 113.4–207.0 | 233.2 | retreat ×6, cross_align ×6, retain ×6 |
| [Bimanual](runs/holdline.0000.jsonl) | 0/8 | 8/8 | 0 | 60.8–137.0 | 100.0 | pinch ×8, handle_drift ×8, collision ×8 |
| [Hinge and friction](runs/panelface.0000.jsonl) | 0/12 | 12/12 | 0 | 110.6–161.5 | 155.2 | cross_align ×12, retain ×12, board ×12 |
| [Internal contact and bending](runs/gridlock.0000.jsonl) | 0/8 | 8/8 | 0 | 114.8–115.3 | 135.5 | cross_align ×8, retain ×8, board ×8 |

## Registration against the lower layer

Mirror paired material coordinates across the middle mesh row.
Cross is final median horizontal mismatch. Prior repeats the first
crease metric on that final shape. Shift measures the movement of
the receiving half since the first release. A centered pile can
still fail the shape gates. Press is summed normal contact on the
supporting fingertips, checked at 200 Hz. See [protocol](../paper/experiments.md).

| Series and case | Mesh | Max angle rad | Peak press N | Longest pin offset mm | Cross / p90 mm | Prior / p90 mm | Shift mm | Board | Result |
|---|---|---:|---:|---:|---:|---:|---:|---:|---|
| densefold 0 | 7 × 5 | 2.694 | — | 19.0 | 179.0 / 251.7 | 141.2 / 175.5 | 196.6 | 49% | fail |
| densefold 1 | 7 × 5 | 2.877 | — | 23.5 | 155.3 / 279.5 | 191.7 / 284.6 | 500.1 | 0% | fail |
| densefold 2 | 7 × 5 | 2.701 | — | 22.9 | 180.7 / 252.2 | 150.1 / 189.2 | 194.7 | 63% | fail |
| densefold 3 | 7 × 5 | 2.747 | — | 360.8 | 253.2 / 360.0 | 92.6 / 103.5 | 126.9 | 77% | fail |
| paneltime 0 | 7 × 5 | 2.699 | — | 19.2 | 237.2 / 336.8 | 145.5 / 250.2 | 290.5 | 0% | fail |
| paneltime 1 | 7 × 5 | 2.845 | — | 32.5 | 198.9 / 337.5 | 155.2 / 259.1 | 430.7 | 0% | fail |
| paneltime 2 | 7 × 5 | 2.701 | — | 22.8 | 180.6 / 252.0 | 150.1 / 189.1 | 196.5 | 63% | fail |
| paneltime 3 | 7 × 5 | 2.876 | — | 26.7 | 179.7 / 245.3 | 152.2 / 203.2 | 206.3 | 57% | fail |
| rimstop 0 | 7 × 5 | 2.700 | — | 0.8 | 207.0 / 302.5 | 233.2 / 388.0 | 439.1 | 0% | fail |
| rimstop 1 | 7 × 5 | 2.543 | — | 40.4 | 140.6 / 245.1 | 127.9 / 157.7 | 31.6 | 69% | fail |
| rimstop 2 | 7 × 5 | 2.395 | — | 387.7 | 129.2 / 224.5 | 100.4 / 146.4 | 22.1 | 63% | fail |
| rimstop 3 | 7 × 5 | 2.603 | — | 40.8 | 113.4 / 181.3 | 133.8 / 155.1 | 28.9 | 66% | fail |
| rimstop 4 | 7 × 5 | 2.608 | — | 55.3 | 159.4 / 225.0 | 151.2 / 209.9 | 95.9 | 51% | fail |
| rimstop 5 | 7 × 5 | 2.444 | — | 386.6 | 141.3 / 230.5 | 111.6 / 142.1 | 51.5 | 54% | fail |
| holdline 0 | 7 × 5 | 2.377 | 18.3 | 387.6 | 107.6 / 162.4 | 90.3 / 124.9 | 11.9 | 71% | fail |
| holdline 1 | 7 × 5 | 2.414 | 21.4 | 387.9 | 60.8 / 140.7 | 99.5 / 132.2 | 14.1 | 66% | fail |
| holdline 2 | 7 × 5 | 2.398 | 24.5 | 384.5 | 114.4 / 177.4 | 82.3 / 136.5 | 16.7 | 74% | fail |
| holdline 3 | 7 × 5 | 2.484 | 28.6 | 60.5 | 137.0 / 215.3 | 100.0 / 129.4 | 22.7 | 74% | fail |
| holdline 4 | 7 × 5 | 2.369 | 18.3 | 387.4 | 108.1 / 163.3 | 87.4 / 116.2 | 14.1 | 71% | fail |
| holdline 5 | 7 × 5 | 2.326 | 21.4 | 383.8 | 104.0 / 152.0 | 91.2 / 138.4 | 15.4 | 71% | fail |
| holdline 6 | 7 × 5 | 2.397 | 24.5 | 385.5 | 101.9 / 158.2 | 82.5 / 132.9 | 17.8 | 74% | fail |
| holdline 7 | 7 × 5 | 2.414 | 28.6 | 259.3 | 130.8 / 214.8 | 85.2 / 121.6 | 14.6 | 77% | fail |
| panelface 0 | 9 × 7 | 2.694 | — | 0.8 | 145.2 / 224.4 | 117.7 / 191.5 | 35.7 | 76% | fail |
| panelface 1 | 9 × 7 | 2.681 | — | 3.8 | 110.6 / 215.5 | 111.1 / 145.3 | 34.0 | 71% | fail |
| panelface 2 | 9 × 7 | 2.455 | — | 367.8 | 150.9 / 213.1 | 115.2 / 179.3 | 57.6 | 73% | fail |
| panelface 3 | 9 × 7 | 2.635 | — | 48.8 | 120.0 / 216.3 | 107.8 / 161.6 | 71.7 | 70% | fail |
| panelface 4 | 9 × 7 | 2.698 | — | 0.7 | 115.0 / 208.1 | 118.9 / 162.7 | 23.3 | 71% | fail |
| panelface 5 | 9 × 7 | 2.700 | — | 0.7 | 115.0 / 254.4 | 104.9 / 141.3 | 54.4 | 70% | fail |
| panelface 6 | 7 × 5 | 2.587 | — | 34.6 | 115.0 / 162.6 | 135.1 / 166.3 | 33.3 | 66% | fail |
| panelface 7 | 7 × 5 | 2.632 | — | 27.5 | 147.1 / 214.9 | 155.2 / 190.7 | 42.7 | 60% | fail |
| panelface 8 | 7 × 5 | 2.326 | — | 367.7 | 135.4 / 156.8 | 128.6 / 155.1 | 40.2 | 66% | fail |
| panelface 9 | 7 × 5 | 2.652 | — | 23.7 | 161.5 / 257.8 | 147.1 / 170.4 | 55.1 | 69% | fail |
| panelface 10 | 7 × 5 | 2.699 | — | 0.8 | 115.2 / 181.6 | 135.4 / 158.6 | 23.3 | 66% | fail |
| panelface 11 | 7 × 5 | 2.699 | — | 0.8 | 118.8 / 190.7 | 133.1 / 159.1 | 10.8 | 69% | fail |
| gridlock 0 | 7 × 5 | 2.699 | — | 0.8 | 115.3 / 181.6 | 135.5 / 158.6 | 23.2 | 66% | fail |
| gridlock 1 | 7 × 5 | 2.699 | — | 0.8 | 114.8 / 180.4 | 132.1 / 158.6 | 21.5 | 66% | fail |
| gridlock 2 | 7 × 5 | 2.699 | — | 0.8 | 115.0 / 180.9 | 135.1 / 158.4 | 22.8 | 66% | fail |
| gridlock 3 | 7 × 5 | 2.699 | — | 0.8 | 115.2 / 179.8 | 132.7 / 158.2 | 22.0 | 66% | fail |
| gridlock 4 | 7 × 5 | 2.699 | — | 0.8 | 115.2 / 181.6 | 135.4 / 158.6 | 23.3 | 66% | fail |
| gridlock 5 | 7 × 5 | 2.699 | — | 0.8 | 114.9 / 180.2 | 132.3 / 158.5 | 21.4 | 66% | fail |
| gridlock 6 | 7 × 5 | 2.699 | — | 0.8 | 115.0 / 180.9 | 135.1 / 158.3 | 22.8 | 66% | fail |
| gridlock 7 | 7 × 5 | 2.699 | — | 0.8 | 115.0 / 179.9 | 132.6 / 158.3 | 22.0 | 66% | fail |

## Diagnostic comparison

Four original integrations failed near first contact. With a dense
Jacobian all four finished but the stow exceeded the speed bound.
Retiming removed that problem. The palm then hit the corner. Moving
the pin rearward cleared the path but shortened the final retreat
to 75 mm. Pull back 15 mm more in later attempts.

On rimstop case 0 the wing moved but the whole packet slid 439 mm.
In holdline case 0 both open fingers pressed the lower side, limiting
median shift to 11.9 mm. The first finger lost the pin at 48.46 s,
offset exceeded 15 mm at 48.71 s, the finger stem hit the forearm
and tip reserve fell below 30 mm at 49.18 s. The earlier transient
palm touch stored as the first pair is distinct from that sustained
collision. This mechanism must stay out of a hardware plan.

[Section traces](figures/panel.svg) · [Source](../scripts/panel_report.py) · [Towel](../design/towel.md)
