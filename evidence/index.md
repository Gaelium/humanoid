# Evidence map

| Claim or shot | Evidence | State |
|---|---|---|
| Baseline facts, opening | [Primary sources and estimates](../design/baseline.md) | literature |
| F1, reversal through return | [Figure and cells](floor.md) | development simulation |
| F2, T1, F3 and T2 | [Coverage](../design/coverage.md) | pending |

Unpublished footage, traces and draft stay in `.local/`. Paths in manifests
are relative to the repository root. No physical evidence. See
[storyboard](../video/storyboard.md) for missing shots.

## F1 · 17dfa6c

[Figure](figures/vacuum.svg) and [full comparison](floor.md) generated with
`python -m scripts.floor_report`. [Source rows](floor.csv) join to
[runs](runs) and [frozen inputs](configs) by ID and batch. Methods and
limitations in [floor model](../design/floor.md). Nominal coordinated pass
`linked-0037-9bd8eea5`, first higher failure `linked-0038-8475e4c1`. Sensitivity
cells 18–29 cover the two low force levels with linked jaws, 30–35 cover 30 N.
The two zero-input exceptions are `zero-0000-026b99ec` and `zero-0012-e3dce696`.

Run `python -m robot.run replay linked-0037-9bd8eea5 --capture` with the locked
environment. [Original clips](clips.json), [timecodes and labels](../video/edit.md)
and [editor](../scripts/reel.py) cover the two 2 N cases, median passing path
error at 5 N, first higher duty failure and upper stress case. No physical
footage or tool retrieval yet. Run `python -m scripts.verify` for evidence
totals and links, add `--media` where the original movies are available.

## F1c–i · dae3e1c

[Force and geometry grids](extension.md) and [figure](figures/extension.svg)
come from `python -m scripts.extension_report`. The table links all 12 input
files. [Named shards](runs) use the same batch name. Recorded cases
`floorfilm-0000-6a496e5a` through `floorfilm-0003-19bb41ce` repeat a slow
15 N vacuum pass, a 2 N mop jam, a 5 N free-swivel flat pass and an assisted
10 N crossing. [Source IDs, local hashes](clips.json) and [timecodes](../video/edit.md)
are explicit. Use `python -m robot.run replay floorfilm-0002-72de9d69 --capture`.
No estimate of whole-chore reliability. Open issues include real shaft
diameter, pad drag, pressure spikes, snag management and swivel stops.

## F2 · 3f836bf

[Architecture matrix](architecture.md) and [paired chart](figures/architecture.svg)
use every row of the architecture, fixture, structure and retimed shards.
Regenerate with `python -m scripts.architecture_report`. Each file covers
tasks in [grid order](../scenes/architecture.json), nominal then stress, then
Aha, Twin, Boom and Serial. Hash equality across designs is tested by the
generator. [Stow check](runs/pack.0000.jsonl), [decision and calculation](../design/comparison.md).
Static and analytical screens only. The footage for this segment remains
a planned diagram plus a future physical stow test.
