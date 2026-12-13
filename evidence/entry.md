# G5c–f · A spoon handle, a dish wall and a support

The straight handle with 2 mm fingertips resolves this utensil case. With the same fingers, both arms can lift, rotate, place and release the nominal bowl under the excess load screen. The plate still crosses the screen with realistic execution limits. The peak now occurs as the fingers close. Keep the load exclusions.

![Matched grip and pressure tests](figures/entry.svg)

[148 comparison rows](entry.csv) include repeats, time refinements and selected G4–5b controls. These are development starts. All free objects start on ordinary surfaces. M is the simulated reference and E adds execution errors. Both know the room.

## Utensil

The R8 scoop approach left the spoon behind. Its reported displacement includes the subsequent empty motion. R2 on the scoop transported the spoon but missed the 8 mm limit in M and E. The same end on the straight handle kept drift below 0.18 mm at both time steps in both modes. R8 failed on the handle four times.

| Contact | Mode | Rate, Hz | Lift, mm | Drift, mm | End error, mm | Result |
|---|---|---:|---:|---:|---:|---|
| R8 scoop | M | 4000 | 0.00 | 172.56 | 151.57 | fail |
| R8 scoop | E | 4000 | 0.00 | 173.29 | 152.07 | fail |
| R2 scoop | M | 4000 | 70.85 | 10.69 | 0.84 | fail |
| R2 scoop | E | 4000 | 69.22 | 11.41 | 1.14 | fail |
| R8 handle | M | 4000 | 0.12 | 172.50 | 151.79 | fail |
| R8 handle | M | 8000 | 0.12 | 172.52 | 151.81 | fail |
| R2 handle | M | 4000 | 83.33 | 0.18 | 0.68 | pass |
| R2 handle | M | 8000 | 83.33 | 0.18 | 0.68 | pass |
| R8 handle | E | 4000 | 2.73 | 172.55 | 152.35 | fail |
| R8 handle | E | 8000 | 5.05 | 172.57 | 152.33 | fail |
| R2 handle | E | 4000 | 83.33 | 0.17 | 1.43 | pass |
| R2 handle | E | 8000 | 83.33 | 0.17 | 1.44 | pass |

Halving the step changed successful end error by at most 0.007 mm. R2 on the handle passed 4/4 M development requests compared with 2/4 on the scoop. An ordinary spoon still needs a dry physical trial. Include the scoop as a difficult control.

## Dishes

A static open-hand query in `scripts.lip_trials.witness` found 3.56 mm overlap at the nominal bowl. Sliding down the wall left the wide heel in the way. A shallower insertion, a 3 mm inset and a wider open aperture cleared this pose with both end shapes. This is a geometric diagnostic.

A pass in the last column needs all task gates and at most 10 N excess. The summed contact normals between the article and support, less modeled weight, are sampled every 5 ms from 300 ms onward. This is an engineering screen with no physical damage calibration. Never interpret it as a safe limit for glass or ceramic. The original program score is preserved.

| Condition | Requests | Simulated | Task passes | Peak range, N | With screen |
|---|---:|---:|---:|---:|---:|
| Deep, vertical | 12 | 12 | 1 | 22.68–200.15 | 0 |
| Deep, along wall | 12 | 12 | 0 | 27.19–254.25 | 0 |
| Shallow | 12 | 12 | 12 | 14.17–24.75 | 0 |
| Staged | 8 | 8 | 8 | 7.02–12.52 | 4 |
| Wrist | 8 | 8 | 8 | 7.02–12.52 | 4 |
| Wrist, R2, 8 kHz | 4 | 4 | 4 | 7.25–10.91 | 3 |
| Varied, shallow R2 | 8 | 4 | 3 | 9.61–158.53 | 1 |
| Varied, wrist R2 | 8 | 4 | 3 | 2.85–131.18 | 2 |

Deep and shallow rows include a mixed pair as well as two symmetric sets. Staging and feedback use only the symmetric sets. All shallow nominal peaks occurred during placement. Staging the final 6.5 mm of descent moved the peak to grip closure on all 16 repeats. The two hand settings gave the following results.

| Ends | Item | Mode | Peak, N | Over 10 N, ms | Final Z trim, mm | End error, mm | Admissible |
|---|---|---|---:|---:|---:|---:|---|
| R8 | bowl | M | 10.98 | 125 | 0.618 | 0.73 | no |
| R2 | bowl | M | 9.61 | 0 | 0.208 | 0.82 | yes |
| R8 | plate | M | 7.32 | 0 | 0.586 | 1.53 | yes |
| R2 | plate | M | 7.02 | 0 | 0.311 | 1.13 | yes |
| R8 | bowl | E | 10.73 | 100 | 0.852 | 1.04 | no |
| R2 | bowl | E | 9.22 | 0 | 0.379 | 1.03 | yes |
| R8 | plate | E | 12.52 | 190 | 0.742 | 1.08 | no |
| R2 | plate | E | 10.62 | 15 | 0.488 | 0.80 | no |

Mean absolute error of the last logged wrist estimate relative to the 3 N unloading request fell from 1.90 to 0.40 N. This signal is internal to the controller. Independently scored excess peaks and pass counts were unchanged by feedback. Use it to manage height variation only if later tests justify the sensor.

Halving the R2 feedback step kept all four nominal decisions. The largest changes were 0.287 N in peak, 0.006 mm in drift and 0.011 mm in end error, rounded up. The E plate exceeded the limit for 15 ms at each rate. Contact peaks between 5 ms samples remain unresolved.

Across the eight R2 wrist M development requests, four were infeasible before execution. The shifted plate hit the support with the guide and incurred a 131.18 N excess. The familiar bowl at a different start exceeded the screen by 0.15 N. Check full housing clearance, grip direction and room for lift before further material changes.

## Uninterrupted simulation recordings

The [frame and hash index](endfilm.json) identifies the local movies and numeric traces. All repeated inputs, physical metrics, failure times and final states match. With a load audit the display retains the maximum through the current frame. Each file starts at zero.

| File stem | Original | Item | Mode | Duration, s | Task | Load screen |
|---|---|---|---|---:|---|---|
| endfilm-0000 | stowroute-0019-a18391e9 | spoon | E | 19.70 | fail | unscored |
| endfilm-0001 | shortstow-0019-51888de9 | spoon | E | 19.70 | fail | unscored |
| endfilm-0002 | rimreach-0011-31caa279 | spoon | E | 19.70 | pass | unscored |
| endfilm-0003 | rimpath-0015-b51ae6a6 | bowl | E | 22.35 | fail | excluded |
| endfilm-0004 | lipstart-0007-1d4d93c1 | bowl | E | 22.35 | pass | excluded |
| endfilm-0005 | landseat-0010-dc25188a | bowl | E | 25.05 | pass | within |
| endfilm-0006 | landseat-0011-f302d232 | bowl | E | 25.05 | pass | within |
| endfilm-0007 | landseat-0015-3cc33960 | plate | E | 25.05 | pass | excluded |
| endfilm-0008 | landrooms-0005-c954c2d6 | plate | M | 25.05 | fail | excluded |

Regenerate with `python -m scripts.entry_report`. For the spoon, `python -m robot.run replay rimreach-0011-31caa279`. The source counts retain every parent trial, including actions outside this comparison. Recording repeats are excluded from the comparison.

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [stowroute](configs/stowroute.json) | [1](runs/stowroute.0000.jsonl) | 30 | 22 | 0 | 0 |
| [shortstow](configs/shortstow.json) | [1](runs/shortstow.0000.jsonl) | 30 | 22 | 0 | 0 |
| [shortrooms](configs/shortrooms.json) | [1](runs/shortrooms.0000.jsonl) | 60 | 34 | 0 | 0 |
| [rimreach](configs/rimreach.json) | [1](runs/rimreach.0000.jsonl) | 12 | 3 | 0 | 0 |
| [rimrooms](configs/rimrooms.json) | [1](runs/rimrooms.0000.jsonl) | 24 | 4 | 0 | 0 |
| [rimpath](configs/rimpath.json) | [1](runs/rimpath.0000.jsonl) | 24 | 1 | 0 | 0 |
| [stemcheck](configs/stemcheck.json) | [1](runs/stemcheck.0000.jsonl) | 8 | 4 | 0 | 0 |
| [lipstart](configs/lipstart.json) | [1](runs/lipstart.0000.jsonl) | 12 | 12 | 0 | 0 |
| [liprooms](configs/liprooms.json) | [1](runs/liprooms.0000.jsonl) | 16 | 5 | 0 | 0 |
| [landseat](configs/landseat.json) | [1](runs/landseat.0000.jsonl) | 16 | 16 | 0 | 0 |
| [landclock](configs/landclock.json) | [1](runs/landclock.0000.jsonl) | 4 | 4 | 0 | 0 |
| [landrooms](configs/landrooms.json) | [1](runs/landrooms.0000.jsonl) | 8 | 3 | 0 | 0 |
| [endfilm](configs/endfilm.json) | [1](runs/endfilm.0000.jsonl) | 9 | 5 | 0 | 0 |
