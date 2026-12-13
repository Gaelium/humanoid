# When the grip changes under refinement

Silent 1× rough cut. Each card precedes a complete real-time
recording with its own ID and directed hand motion. The tool
geometry, pressure order and elapsed time are burned into each
frame. The four illustrated failures come from the [16-case
audit](../evidence/intrusion.md). Keep the original motion and
the simulation model limitations visible together.

| Cut s | Recorded attempt | Source s | Inspect cut s | Card |
|---|---|---|---:|---|
| 5.00–19.80 | facefilm-0000-3a8e8801 | 0–14.80 | 13.25 | Round tips lift a loose drop from a bare table. At 8.25 s the counter shows a crossing. The pickup has also drifted 14 mm. |
| 24.80–39.60 | facefilm-0001-ad95e3f4 | 0–14.80 | 33.30 | Locked rollers use the same start. Pickup drift stays below 12 mm. Watch the crossing count at 8.50 s during spreading. |
| 44.60–59.40 | facefilm-0002-b1c8cea6 | 0–14.80 | 51.05 | Same rollers and drop. Denser contact samples and a faster search refresh avoid the recorded crossing. Pickup drift passes 12 mm at 6.45 s. |
| 64.40–79.20 | facefilm-0003-749a63e4 | 0–14.80 | 70.85 | A different drop on a finer mesh. Coverage reaches 99.98%, but the grip drifts 12.80 mm during pickup. The same 12 mm limit applies. |

All 16 selected tests missed a gate. Keep penetration and grip motion separate. Repeat with rounded ends and a better-settled start.

Local export `.local/contact.mp4`, 84.2 seconds at 20 fps. [Edit list](../evidence/contact_cut.json).
Rebuild via `python -m scripts.cloth_contact_cut` after verifying
the [camera records](../evidence/facefilm.json).
