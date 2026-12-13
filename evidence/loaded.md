# Can one gripper drive cover the other chores?

[240 scored simulations](loaded.csv) · [400 matched contrasts](loaded_pairs.csv) · [Release audit](wash.md)

![Screen results and paired clearance and slide speeds](figures/loaded.svg)

## F34j · repeat the earlier task matrix

The same spring drive passed 228 of 240 simulation screens.
The comparison uses twenty development starts. Eight involve
a switch on a synthetic stick vacuum. Each start crosses both
tips, both motor models and the three evaluation modes.
These observations reuse locations, objects and approximations.
The physical tools and endurance remain untested.

All floor tools start on a passive rest. The scrub implement
and cup start on a calibrated counter. The rack has a manual
sleeve and the plate starts upright. The sink uses sprung
brush rails and locating trays. Keep these assisted results
separate from free pickup and hand-held washing. The full and
stepped hands both have an 8 mm rounded nose. The 14 mm
shoulder shortens the wide portion of the stepped face.
Each start uses an open grip, the loaded actuator and the
same MuJoCo 3.3.7 solver at 4 kHz and 1 nm tolerance.

| Task | Mode | Pass | Worst slip mm | Peak wrist N m | Minimum tip reserve mm | Peak slide mm/s | Largest duty ratio |
|---|---|---:|---:|---:|---:|---:|---:|
| Stick | M | 32/32 | 3.155 | 3.484 | 71.07 | 35.850 | 0.569 |
| Stick | E | 32/32 | 3.196 | 3.518 | 71.86 | 36.038 | 0.570 |
| Stick | A | 32/32 | 3.184 | 3.519 | 71.40 | 35.927 | 0.570 |
| Level | M | 8/8 | 7.193 | 4.819 | 55.25 | 21.486 | 0.539 |
| Level | E | 8/8 | 7.152 | 4.830 | 54.59 | 21.508 | 0.536 |
| Level | A | 8/8 | 7.190 | 4.829 | 55.66 | 21.509 | 0.536 |
| Bevel | M | 8/8 | 7.068 | 4.712 | 57.76 | 21.500 | 0.522 |
| Bevel | E | 8/8 | 7.143 | 4.716 | 57.50 | 21.539 | 0.522 |
| Bevel | A | 8/8 | 7.524 | 4.716 | 57.22 | 21.512 | 0.522 |
| Counter | M | 8/8 | 3.766 | 1.681 | 82.86 | 21.508 | 0.535 |
| Counter | E | 8/8 | 3.842 | 1.845 | 82.50 | 21.509 | 0.534 |
| Counter | A | 8/8 | 4.445 | 1.871 | 82.51 | 21.526 | 0.534 |
| Load | M | 8/8 | 3.591 | 2.551 | 83.45 | 22.301 | 0.540 |
| Load | E | 8/8 | 4.244 | 2.647 | 83.13 | 21.795 | 0.540 |
| Load | A | 8/8 | 4.760 | 2.629 | 83.16 | 21.795 | 0.540 |
| Unload | M | 8/8 | 3.127 | 2.486 | 86.19 | 21.497 | 0.556 |
| Unload | E | 5/8 | 5.569 | 2.606 | 85.37 | 21.797 | 0.556 |
| Unload | A | 3/8 | 5.548 | 2.597 | 85.18 | 24.310 | 0.556 |
| Sink | M | 8/8 | 9.159 | 1.863 | 87.78 | 33.043 | 0.621 |
| Sink | E | 6/8 | 9.333 | 1.989 | 87.47 | 45.048 | 0.620 |
| Sink | A | 6/8 | 9.590 | 1.996 | 87.36 | 43.817 | 0.622 |

M uses known state. E introduces execution error. A uses
the synthetic depth observations available to its planner.
Duty uses the complete motion. On floor strokes the active
section alone reached 0.876. Maximum wrist force was
35.94 N, wheel slip 0.390 mm and reach reserve
at least 16.53 mm. The switch moved up to
1.379 mm early and 1.524 mm late against a 1.8 mm gate.

## Matched effects

Entries are counts of decrease / equality / increase at
logged precision, including failed tasks. Higher clearance
and measured retention are desirable. Gap compares only
rack transfers. P05 compares all dish transfers. Rescue
and loss are flips in the complete task screen. The CSV
gives second minus first for every paired metric and both
source IDs. None of these contrasts is a fresh holdout.

| Mode | Change | Pairs | Rescue | Loss | Slip | Peak slide | Gap | P05 |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| Across | M → E | 80 | 0 | 5 | 20/0/60 | 42/0/38 | 11/0/5 | 11/0/13 |
| Across | E → A | 80 | 0 | 2 | 39/0/41 | 34/4/42 | 9/0/7 | 17/0/7 |
| M | Full → Step | 40 | 0 | 0 | 28/0/12 | 18/0/22 | 6/0/2 | 6/0/6 |
| M | M1 → M6 | 40 | 0 | 0 | 21/0/19 | 28/0/12 | 2/0/6 | 10/0/2 |
| E | Full → Step | 40 | 2 | 1 | 23/0/17 | 20/0/20 | 7/0/1 | 6/0/6 |
| E | M1 → M6 | 40 | 0 | 1 | 16/0/24 | 32/0/8 | 4/0/4 | 11/0/1 |
| A | Full → Step | 40 | 2 | 3 | 27/0/13 | 22/0/18 | 7/0/1 | 6/0/6 |
| A | M1 → M6 | 40 | 0 | 1 | 18/0/22 | 27/0/13 | 5/0/3 | 12/0/0 |

## Limits reached

Minimum nominal static retention was 2.980 times gravity.
The least fifth percentile using measured pad reactions was 2.624
against 1.5. The minimum individual ratio was 2.607. A favorable
static ratio cannot certify torsion, moving rim slip or release.
Pad reactions peaked at 35.19 N. The spring reached
35.604 N of 36 N and 2.277 mm of 3 mm. The
31.5 N command is distinct from the transient spring reaction.
Shaft speed reached 25.702 mm/s, under the 40 mm/s gate.
Maximum torque reached 1.192 N m, RMS up to
0.625 N m and peak fraction of the assumed torque-speed
curve 0.788. Verify against a loaded motor and encoder.

The smallest 200 Hz guide bound was 0.149 mm.
Peak measured guide reaction was 0.000 N.
A failed margin alone does not establish collision. Test
longer stems with the extra mass charged to both arms.
The largest contact depth anywhere was 0.430 mm against
the 5 mm inspection flag. No pair broke the constructive
depth bound. Direction checks remain essential. The brush
spike on case 173 needs the F37c review. The four slider
overruns exceed the instantaneous limit regardless of averages.

| Failed run | Seed | Mode | Face | Motor | Slip mm | Guide bound mm | Slider mm/s | Flags |
|---|---:|---|---|---|---:|---:|---:|---|
| loadedhand-0137-c08e3a84 | 24000 | E | Full | M6 | 1.313 | 0.149 | 21.797 | guide_clearance |
| loadedhand-0138-ed91a93b | 24000 | E | Step | M1 | 5.437 | 0.814 | 21.496 | guide_clearance |
| loadedhand-0139-883201d2 | 24000 | E | Step | M6 | 5.569 | 0.602 | 21.640 | guide_clearance |
| loadedhand-0141-19a05980 | 24000 | A | Full | M6 | 1.253 | 0.291 | 21.797 | guide_clearance |
| loadedhand-0142-ad671885 | 24000 | A | Step | M1 | 5.548 | 1.093 | 21.512 | guide_clearance |
| loadedhand-0143-2d69f847 | 24000 | A | Step | M6 | 5.517 | 0.848 | 21.640 | guide_clearance |
| loadedhand-0154-df998da9 | 24001 | A | Step | M1 | 2.499 | 1.472 | 21.470 | guide_clearance |
| loadedhand-0155-102af404 | 24001 | A | Step | M6 | 2.827 | 1.311 | 24.310 | guide_clearance |
| loadedhand-0172-330cecf1 | 42001 | E | Full | M1 | 3.098 | — | 42.325 | slider_speed |
| loadedhand-0173-48ed8a25 | 42001 | E | Full | M6 | 3.112 | — | 45.048 | brush_peak slider_speed |
| loadedhand-0176-737ce0c7 | 42001 | A | Full | M1 | 2.942 | — | 43.817 | slider_speed |
| loadedhand-0177-f5fc79a9 | 42001 | A | Full | M6 | 2.958 | — | 41.997 | slider_speed |

## Resources

The CPU spent 9.39 aggregate worker-hours on completed paths,
with median 102.5 s per motion, maximum 629.7 s
and peak 189.8 MiB per worker. Parallel workers overlap.
Logged 0 interventions and 0 in-motion retries.
Interrupted attempts remain in the source table. Rebuild with
`python -m scripts.loaded_report`. The numerical flag column
below uses the shared simulation event list. The individual
gripper checks and numerical concerns are reported above.

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [loadedhand](configs/loadedhand.json) | [1](runs/loadedhand.0000.jsonl) · [2](runs/loadedhand.0001.jsonl) · [3](runs/loadedhand.0002.jsonl) · [4](runs/loadedhand.0003.jsonl) · [5](runs/loadedhand.0004.jsonl) · [6](runs/loadedhand.0005.jsonl) · [7](runs/loadedhand.0006.jsonl) · [8](runs/loadedhand.0007.jsonl) | 240 | 228 | 0 | 15 |
