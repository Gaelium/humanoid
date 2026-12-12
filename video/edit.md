# Edit decision list

Local rough cut in `.local/reel.mp4`. All times in seconds.
Each hard cut follows a 3 s title card. Original simulation footage at 1× throughout.
No narration audio. Use the card text as draft narration.

| Reel in–out | Original ID | Source in–out | Result | Card |
|---|---|---|---|---|
| 3.00–9.70 | featured-0000-4df4acfd | 0–6.70 | fail | At 2 N the independent fingers drift sideways during the turn. |
| 12.70–19.40 | featured-0001-fcb6846e | 0–6.70 | pass | Opposed racks center the handle. Both pads still rely on friction. |
| 22.40–29.10 | featured-0002-8dc1df2f | 0–6.70 | pass | 5 N is the median path-error case among three coordinated passes. |
| 32.10–38.80 | featured-0003-ad990a6b | 0–6.70 | fail | 15 N exceeds the assumed roll rating even though the head returns. |
| 41.80–48.50 | featured-0004-599dfd33 | 0–6.70 | fail | At 40 N the wheels slip and the load shifts toward a support edge. |
| 51.50–61.55 | floorfilm-0000-6a496e5a | 0–10.05 | pass | 420 mm spacing and a slower stroke reduce wrist demand. |
| 64.55–71.25 | floorfilm-0001-b40eff87 | 0–6.70 | fail | A 4 mm square lip stalls this synthetic Swiffer head. |
| 74.25–84.30 | floorfilm-0002-72de9d69 | 0–10.05 | pass | The higher hand swaps sides. A wider shaft swing steers the pad. |
| 87.30–94.00 | floorfilm-0003-19bb41ce | 0–6.70 | pass | This 10 N case uses a spring and a 40 mm floor bevel. |

See [local paths and digests](../evidence/clips.json). Regenerate individual clips
with `python -m robot.run replay ID --capture` from the project root. Replays carry
a different overlay and checksum. Original and replay footage stay local.
