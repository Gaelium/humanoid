# When the switch releases

The [35 s comparison](../evidence/switch_cut.json) uses the
[original recordings](../evidence/switchfilm.json). The context
is the 24 N return, shown at normal speed. At the support, the
two runs switch to simultaneous close views. Both share E 196,
seed 41095, the Early drive, full M1 pads and an 8 kHz physics
clock. NVIDIA EGL renders the CPU simulation. Neither the rail
nor the switch has been checked against household hardware.

| Edit (s) | Source | Timing |
|---|---|---|
| 0–5 | Introduction | Same opening time |
| 5–11 | Take 3, 33.65–39.65 s | 1× arrival |
| 11–16.7 | Takes 0 and 1, −400 to +165 ms | 1/10× hold and reversal command |
| 16.7–19.75 | Both at +170 ms | Frame 114 followed by 60 duplicate frames |
| 19.75–26 | Both from +175 to +795 ms | 1/10× withdrawal |
| 26–30 | Take 3, 40.90–44.90 s | 1× retreat |
| 30–35 | Result | Development limits |

Bars span 0–3.2 mm of button travel. A yellow tick marks
1.60 mm. The comparison applies at the guard. The numerical
value retains the slight negative excursion of the compliant
joint after release. The graph floors that excursion at zero.
Request and spring force come from step start. Switch travel
comes from step end, 0.125 ms later. The stand and support
stay in the two 49.15 s uncut views, takes 2 and 3.
Neither camera motion nor pixels determine the pass.

Read [the paired evidence](../evidence/parkload.md).
Run `source scripts/env.sh` at the repository root and use
`python -m robot.run replay switchfilm-0000-a1f17d50` for
a dynamics replay. With the original local media available,
`python -m scripts.switch_cut` checks metrics, instrument data
and hashes before writing `.local/switch.mp4`. Files generated
by replay are separate. A new encoder may change the digest.
