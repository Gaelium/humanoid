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
