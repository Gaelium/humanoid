# Releasing a free edge

Local rough cut `.local/cloth.mp4`. Real-time playback, no audio.
Every full take is a recorded repeat with its own simulation ID.
Hard cuts at five-second cards. Titles and text are the draft narration.
No clips at higher resolution here. See the [convergence table](../evidence/placement.md).

Can both hands let go? Four guided simulations on an ordinary tabletop. Each starts with empty hands above a flat 240 × 320 mm sheet.

| Cut s | Original ID | Source s | Result | Card |
|---|---|---|---|---|
| 10.00–21.00 | barefilm-0001-83c918cf | 0–11 | fail | Both hands move the sheet. Watch the edge at the end. The rollers still hold material after retreat. |
| 26.00–37.00 | placefilm-0000-e26a4fbe | 0–11 | pass | The locked cylinders lift, carry and let go. The lightweight drive passes on a flat sheet at this resolution. |
| 42.00–53.00 | placefilm-0002-76542f9b | 0–11 | fail | Round the working edge and withdraw 18 mm as the grip opens. The earlier pickup exceeds the drive speed limit. |
| 58.00–69.00 | placefilm-0001-79b368cb | 0–11 | pass | Increase damping from 58 to 72 N s/m. Both pairs clear the cloth. Their peak opening or closing speed is below 40 mm/s. |

What the recordings miss. The wide rounded tips lost the grasp with finer pressure sampling. Neither design passed all mesh checks. A motor and real cloth still need testing.

Duration 74 seconds. [Files and hashes](../evidence/cloth_cut.json).
Build with `python -m scripts.cloth_cut` after verifying source media.
