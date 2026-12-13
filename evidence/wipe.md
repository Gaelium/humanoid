# G6f · What a dry wipe can tell us

**The apparent workspace failure depends on the implement model.** With a free rigid sponge the robot never completes the work. A compliant pad with the same mass, envelope and 0.6 mm press meets the original and high-rate gates on all ten paired attempts. The decision survives increasing the press to 1.8 mm. Keep the [original score](twin.md) until actual implement compliance is known.

![Load continuity](figures/wipe.svg)

There are five starts per implement, each run with reference (M) and execution (E) feedback. Both original models reproduce their source events, scene assets, states and all prior metrics exactly with the additional observer active. All ten same-press comparisons keep the robot motion request. The free sponge response can change wrist feedback. Forces are dry, idealized contact normals. The work gate uses 2–18 N over at least 120 mm, without a peak above 30 N, plus the original acquisition, placement, clearance and drive checks.

| Model | M | E | 4 kHz work only | 200 Hz distance, mm | 4 kHz distance, mm | Time below 0.05 N, % | Peak, N |
|---|---:|---:|---:|---:|---:|---:|---:|
| Rigid sponge | 0/5 | 0/5 | 0/10 | 7.99–24.88 | 5.66–28.73 | 51.55–66.31 | 6.94–13.44 |
| Spring pad · 0.6 mm | 5/5 | 5/5 | 10/10 | 211.81–216.40 | 211.83–216.37 | 0.00–0.00 | 3.54–3.98 |
| Spring pad · 1.8 mm | 5/5 | 5/5 | 10/10 | 215.19–216.38 | 215.19–216.39 | 0.00–0.00 | 4.37–5.01 |
| Handled brush | 4/5 | 4/5 | 10/10 | 124.22–213.98 | 129.27–213.98 | 0.00–1.31 | 5.91–12.49 |

The rigid proxy remains in both jaws but regularly loses the counter. Travel requires consecutive samples in the force window with both pads touching. It cannot count interruptions as continuous contact. Across 12,560 samples per wipe the largest rigid distance is 28.73 mm. The 200 Hz gate and 4 kHz audit agree on every pass decision. The brush completes the work section on all ten. On the changed room start its return misses the 25 mm tolerance with 36.51 mm and 46.62 mm endpoint error. E also loses terminal stability.

Nine independent normal sliders carry 20% of the mass. They use an assumed combined 2.2 N/mm spring, damping ratio 0.6, a pad up to 12 mm thick, and travel limited to 60% of thickness. Maximum individual compression ranges 1.59–1.65 mm at the original setting and 1.93–2.09 mm at the deeper one. Even at the original setting a modeled spring can spend 138 ms outside the work window without losing contact. There is no lateral pad deformation or measured viscoelastic, wet or bristle response. The change also discretizes the contact patch, so it cannot isolate stiffness alone.

Use the [compression and rebound check](../hardware/dry-pad.md) before committing to a hand, control or wrist change. Favor a readily available handled implement provisionally. Repeat the comparison using a measured force curve and independently check visible bounce and tangential slip. These dry strokes cannot establish soil removal, finish protection or wet dish safety.

[Per-attempt data](wipe.csv). `python -m scripts.wipe_report` regenerates this comparison. The first spring replay is `python -m robot.run replay wipeload-0001-6a505cc8`.

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [twinhome](configs/twinhome.json) | [1](runs/twinhome.0000.jsonl) | 30 | 28 | 0 | 4 |
| [twinrooms](configs/twinrooms.json) | [1](runs/twinrooms.0000.jsonl) | 60 | 49 | 0 | 7 |
| [twincontrol](configs/twincontrol.json) | [1](runs/twincontrol.0000.jsonl) | 60 | 49 | 0 | 0 |
| [wipeload](configs/wipeload.json) | [1](runs/wipeload.0000.jsonl) | 40 | 28 | 0 | 0 |
