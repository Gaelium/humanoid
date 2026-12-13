# A collision at the rim can change the verdict

![Grip and release by collision method](figures/wet.svg)

## F37c, F37d and F37f · assisted washing

A single contact per brush and plate removes all flagged
brush directions in these motions while keeping the gripper
patches. All 24 paths pass the existing gates with this
change. Every release has at least one later touch.
These development cases use one synthetic disc, two trays
and a fixed brush insert. They cannot qualify a handheld
implement, an ordinary sink or actual cleaning.

[Every scored motion](wet.csv) · [Paired time steps](wet_pairs.csv).
Passes count all required gates for each path, including any
observed direction below 0.99. Counts of contacts include
repeated solver samples and are correlated. Fields for later
events stay empty on early termination. The first row covers
only seed 42001. Other rows include both seeds.

| Solver | Pass | Aborts | Bad brush / pad | Raw peak N | 5 ms peak N | Slip mm | Slide peak mm/s |
|---|---:|---:|---:|---:|---:|---:|---:|
| 3.3.7 multi | 8/12 | 0 | 1 / 0 | 4.64–28.60 | 3.49–4.09 | 2.94–6.66 | 28.05–45.05 |
| 4.1.0 multi | 5/24 | 0 | 39,742 / 0 | 3.34–4.68 | 2.53–3.59 | 1.76–5.37 | 21.33–31.26 |
| 4.1.0 single | 0/24 | 16 | 40 / 1 | 7.93–367.54 | 3.03–205.95 | 579.19–868.98 | 346.63–404.45 |
| 4.1.0 rail only | 24/24 | 0 | 0 / 0 | 3.04–4.68 | 2.49–3.37 | 1.74–5.77 | 21.36–34.55 |

Ranges use every available observation, including invalid runs.
The eight globally single-contact paths to reach evaluation
show catastrophic slip. The other sixteen abort during grasp.
Any prior flags survive in the raw record and the CSV.

### Check both the direction and the force

All 12 original 3.3.7 repeats preserve the previous assets,
scores and event times. Case 173 reproduces one reversed
contact carrying 12.93 N.
The native 4.1.0 multi-contact paths include
19 with oblique rail contacts,
minimum cosine 0.569874, maximum offending
contact 1.559 N. No negative projections
occur there. Eight cases completed before a camera API mismatch.
The vision call stopped the ninth, which was recorded.
Only cases 8–23 continued in wetray with the corrected API.

The brush check uses the radial direction of the capsule. The
plate check also requires a normal to the flat disc at verified
interior contacts. The rim lacks that second independent test.
The local change leaves 1,925,878 brush and
4,983,115 pad observations outside this test.

### Static repeats on 4.1.0

75 perturbations × two rails per row. Reproducing the two
recorded starting manifolds recovers their direction error.
The API distance check alone misses these errors.

| Attempt | Setting | Direction faults | Depth faults | API faults | Missing | Spurious |
|---|---|---:|---:|---:|---:|---:|
| railrim-0000-e1b628ff | multi | 54 | 54 | 0 | 0 | 0 |
| railrim-0001-5993db54 | single | 0 | 0 | 0 | 0 | 0 |
| railrim-0002-1dc544d5 | multi | 54 | 54 | 0 | 0 | 0 |
| railrim-0003-d8c18732 | single | 0 | 0 | 0 | 0 | 0 |
| raillocal-0000-83f36482 | local | 0 | 0 | 0 | 0 | 0 |
| raillocal-0001-4e8f6367 | local | 0 | 0 | 0 | 0 | 0 |

The [MuJoCo collision table](https://mujoco.readthedocs.io/en/latest/APIreference/APIglobals.html#mjcollisionfunc)
is process global. A scoped serial worker routes only the
two named capsule and cylinder pairs through single contact,
then restores the previous function. Each rail has 151 calls
per grid. Both local grids match the single-contact poses
exactly. Treat this as a contact model sensitivity test.

### Clearance after the first light sample

The original timing gate uses the first sample with both sides
below 0.05 N. The second observation measures uninterrupted
clearance through 200 ms. A return means crossing back to
at least 0.05 N on either side. The observation window begins
50 ms before opening. A value of −50 ms on a lost plate has
no meaning as an intentional release.

| Setting | First ms | Sustained ms | Loaded at end / observed | Returns | Later peak N | Pad support P05 |
|---|---:|---:|---:|---:|---:|---:|
| 3.3.7 multi | 84.50–118.25 | 121.00–172.75 | 0/12 | 12–25 | 1.84–6.14 | 2.66–2.80 |
| 4.1.0 multi | 81.75–124.00 | 121.50–200.00 | 1/24 | 4–32 | 1.34–11.56 | 2.66–6.73 |
| 4.1.0 single | -50.00–-50.00 | -50.00–-50.00 | 0/8 | 0–0 | 0.00–0.00 | 0.00–0.00 |
| 4.1.0 rail only | 86.75–121.00 | 122.25–199.75 | 1/24 | 6–34 | 1.18–5.89 | 2.66–6.73 |

Case 173 remains loaded at 200 ms with the local change.
Treat its sustained time as unknown. A repeatable last contact
also needs stability in the approach, separation and retreat.
The test measures the simulated normal load, which can include
contact chatter. It cannot count physical bounces.

### Refinement at seed 42000, known scene and command

Each finer step retains the same controller and dish. Use
the coarser step as reference. The F34f gate compares flags,
signed endpoints, slider and shaft rates, slip, mean pad forces,
peak seat force and first clearance. The last column flags
disagreements. Sustained clearance is diagnostic only.

| Hand | From kHz | To kHz | Center mm | Δ first ms | Δ sustained ms | Disagreements |
|---|---:|---:|---:|---:|---:|---|
| Full M1 | 4 | 8 | 0.0017 | +2.250 | -2.750 | — |
| Full M1 | 8 | 16 | 0.0012 | -9.562 | +2.188 | clear |
| Full M6 | 4 | 8 | 0.0027 | -21.625 | -0.625 | clear |
| Full M6 | 8 | 16 | 0.0009 | +0.250 | -3.125 | — |
| Step M1 | 4 | 8 | 0.0077 | -7.500 | -7.000 | clear |
| Step M1 | 8 | 16 | 0.0035 | -2.750 | +2.938 | — |
| Step M6 | 4 | 8 | 0.0095 | +1.875 | -2.000 | — |
| Step M6 | 8 | 16 | 0.0004 | -3.125 | -1.500 | — |

5/8 adjacent comparisons agree.
Keep the local brush change for a sensitivity control. Measure
the full release until the hands withdraw. Check loaded slide
play, elastic recoil and pad damping before increasing grip
force or claiming that the solver predicts safe release.

Regenerate with `python -m scripts.wet_report`.

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [wetclassic](configs/wetclassic.json) | [1](runs/wetclassic.0000.jsonl) | 12 | 8 | 0 | 0 |
| [wetlib](configs/wetlib.json) | [1](runs/wetlib.0000.jsonl) | 8 | 3 | 0 | 1 |
| [wetray](configs/wetray.json) | [1](runs/wetray.0000.jsonl) | 16 | 2 | 0 | 0 |
| [railrim](configs/railrim.json) | [1](runs/railrim.0000.jsonl) | 4 | 2 | 0 | 0 |
| [wetsingle](configs/wetsingle.json) | [1](runs/wetsingle.0000.jsonl) | 24 | 0 | 0 | 0 |
| [raillocal](configs/raillocal.json) | [1](runs/raillocal.0000.jsonl) | 2 | 2 | 0 | 0 |
| [wetlocal](configs/wetlocal.json) | [1](runs/wetlocal.0000.jsonl) | 24 | 24 | 0 | 0 |
| [wetfine](configs/wetfine.json) | [1](runs/wetfine.0000.jsonl) | 8 | 8 | 0 | 4 |
