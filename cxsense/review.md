# One-frame autonomy in the G8 development benchmark

Independent audit on 2026-12-16 UTC of the **records**, separate from rerunning the
controller. Sources are checkpoint `0db3004dc9689f8f8f0aa4af2199df5ce8d044ee`
(`scenes/sightmove.json`, `evidence/sight.csv` and `evidence/sides.csv`) and Fable
`9824e719022a6a34198d291a9e92998af14a4aaa` (`fable/evidence/fxsight{02,07}.{csv,json}`).
Both Fable manifests flag modified working sources when the runs were made. See
[audit.json](audit.json) for source and file digests. A source digest identifies a
snapshot, which may differ from the subsequent commit.

## What matched

Each camera mode has the same 75 requests, 15 task categories in five conditions,
one frame each. M uses exact geometry and ideal control. E adds delayed lossy
control. A has delayed control and a room inferred from one right-post depth
frame. S adds detected side planes to the estimate from that same frame. **S
still uses one camera**. These mode letters have no relation to the
hardware/controller configuration labels in the cross-branch comparison.

The program checks request identities, unique runs, seeds, room and frame
digests, old run links and registered credit. For the matching local fxsight07
JSON it also checks initial states and reuse links. All matched. A credited
completion needs execution, a nonnegative predicted clearance, a pass with
no scorer events, and support peak ≤10 N for plate, bowl and spoon. Raw
pass alone can overstate performance. No rounded Fable export lay exactly
on a tested clearance or load boundary.

| Comparison | Credits before → after | Newly credited | Newly failed | Difference in points, 95% task mix interval |
|---|---:|---:|---:|---:|
| Checkpoint A → fxsight02 A | 54 → 67 | 13 | 0 | +17.33 [5.33, 32.00] |
| Checkpoint S → fxsight02 S | 60 → 69 | 10 | 1 | +12.00 [0, 26.67] |
| Checkpoint A → fxsight07 A | 54 → 67 | 13 | 0 | +17.33 [5.33, 32.00] |
| Checkpoint S → fxsight07 A | 60 → 67 | 11 | 4 | +9.33 [−5.33, 26.67] |
| Checkpoint S → fxsight07 S | 60 → 70 | 11 | 1 | +13.33 [1.33, 28.00] |
| Checkpoint E → fxsight07 E | 63 → 70 | 9 | 2 | +9.33 [−2.67, 25.33] |
| Checkpoint M → fxsight07 M | 63 → 71 | 9 | 1 | +10.67 [0, 25.33] |

The reported 67/75 versus 54/75 holds for A. The fair comparison to the
checkpoint's later 60/75 S uses Fable S because A omits side planes. Comparing
checkpoint S to Fable A changes both planning and perception. Both A and S
have four path refusals on changed-room shelf and rack. In fxsight07, A
collides on plate and bin in each changed-room condition. S gains those
four, loses one mug to slip, and reuses 47 A outcomes where estimated
descriptions were identical. Never pool A and S as independent trials.

Wilson 95% intervals are 80.34–94.50% for 67/75 and 85.32–97.12% for 70/75.
These are descriptive binomial summaries. Paired differences use the 2.5th and
97.5th percentiles from 10,000 resamples of whole task categories with
replacement, preserving each category's five paired conditions. Only two
distinct request seeds occur across the entire panel. Neither interval measures
uncertainty across new homes. All cases have been viewed during development.

## Additional local observations

The following optional audit reads only result JSON and configuration metadata
for the five named batches. No local implementation was imported or copied.
These rows are **local evidence only**. Fable's fxsight07 config lists just the
last 12 requested task categories, while its JSONL covers all 15, matches
all committed control run IDs and credits, and has one source digest.
The subsequent local batches match their intended control subsets in frame,
initial state, room and source identity.

| Batch and option | A, before → after | S, before → after | Median and maximum planning seconds in A |
|---|---:|---:|---:|
| fxsight07 control | 67/75 | 70/75 | 1.422, 72.886 |
| fxsight08 depth field, handle, mass/friction | 67 → 71 of 75 | 70 → 71 of 75 | 9.224, 326.011 |
| fxsight09 depth field, plate/bowl/bin | 11 → 15 of 15 | 15 → 15 of 15 | 6.604, 13.831 |
| fxsight10 mass/friction, plate/bowl/bin | 11 → 11 of 15 | 15 → 15 of 15 | 0.849, 9.631 |
| fxsight11 measured margins, bowl | 5 → 3 of 5 | 5 → 3 of 5 | 94.303, 308.636 |

The owner's 10/10 bowl observation describes **raw** passes. In both modes the
registered support gate excludes nominal (11.124 N) and changed room plus object
(11.275 N). Three of five S rows reused A, including nominal. Thus each mode
scores 3/5, loses two and gains none. The measured margin is rejected for
adoption. The expensive depth field recovers A's four bimanual cases, yet adds
no credits to S on the same tasks. Full fxsight08 gains one over S with no
losses. This experiment combines three changes, so separate the inexpensive
mug correction from the field before adopting either. Historical timings
are wall times from different jobs, worker counts and search paths.

## Limits from source review

- In `fable/sight.py`, `brief` whitelists task, mount, design and machine
  options, resets the planning seed to zero, and restores the true seed for
  the execution channel only. Camera planning uses the estimate. True clearance
  and pose errors are scored after path selection. M and E plan with the scene
  seed, so an E–A difference can include search variation. The true clearance
  diagnostic samples a nominal path at 20 ms with open gap and omits carried
  payload checks. Dynamic scorer events remain essential.
- The checkpoint estimator starts with task and shape priors, nominal mass
  and assumed friction, fits simple outlines near the expected work area, and
  looks for axis-aligned panels. It receives an opaque first-return image.
  Missing, reflected and background depth errors, target recognition, movement
  during image capture and disturbances after capture remain open problems.
- `fable/perception.py` defaults to treating many missing returns as free.
  Its optional field discretizes hidden space at 10 mm and samples robot
  surfaces. The final field check omits the carried article. Measured margins
  use the nearest clearance witness, so a second pair needing a larger margin
  can evade the adjustment. These are useful hypotheses for simulation.
  They provide no clearance guarantee in a kitchen.
- At the frozen Git revision `PickPlace` defaults to `turns=True`. To study
  the earlier control separately, pass `turns=False` to single-arm skills only.
  Keep the committed defaults as their own control. The optional missing
  `fable/safe.py` path is unused by `sight`. No repair is implicit.

## Reproduce the audit

With both Git objects available locally, run from the Codex checkout in its
isolated Python environment.

```sh
python -m unittest discover -s tests -p 'test_cxsense_audit.py' -v
python -m cxsense.audit
```

The second command reproduces the committed evidence section. Where the owner
permits read-only access and `CX_FABLE_DIR` names the independent checkout,
compare the entire report without writing there.

```sh
python -m cxsense.audit --runs "$CX_FABLE_DIR/.local/fable/runs" | diff -u cxsense/audit.json -
```
