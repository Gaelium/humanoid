# cxview02 · A recovered mug and a lost plate

**Keep the frozen side-aware S control.** Codex H restored one mug,
lost one plate and tied S at 7/9. It failed the [registered gate](action_protocol.md).
These nine public G8 requests are a deliberately selected diagnostic
panel, including five mugs. No broad capability or hardware claim follows.

The code and protocol were frozen at
`480932442cfe99ade92f6fa56311e5fc28017c57`. The run on 2026-12-16 UTC
used the unchanged checkpoint plant, one right frame and 20 ms delayed
control. All 36 decisions matched room, initial state and frame within
request. S reused four identical A inputs. H reused five identical R
inputs. Twenty distinct executions produced 20 local 20 Hz state tapes,
6,489,761 bytes in total. Tape hashes, continuity and duration were
checked. No interventions or GPU runs. The pilot took 529.25 CPU s and
563.80 s summed group wall time, peaking at 281,020 KiB RSS.

## Results

| Method | Raw pass | Credit, Wilson 95% | Refused | Collisions | Load excesses | Plan median / maximum, s |
|---|---:|---:|---:|---:|---:|---:|
| Frozen A | 6 | 6/9 [35.42%, 87.94%] | 1 | 2 | 1 | 0.641 / 4.673 |
| Frozen S | 7 | 7/9 [45.26%, 93.68%] | 1 | 0 | 0 | 0.730 / 34.086 |
| Codex R, direct handle votes | 5 | 4/9 [18.88%, 73.33%] | 4 | 0 | 1 | 0.343 / 7.918 |
| Codex H, additional sign exclusion | 8 | 7/9 [45.26%, 93.68%] | 1 | 0 | 1 | 0.720 / 7.918 |

Plan times include copied timings and zero planning time for optical
refusals. H median estimation 32 ms. Median simulated action durations
on executed requests were A 18.36 s, S 18.77 s, R 21.83 s and H 19.49 s.
Refusals change the duration mix. The most expensive S plan was mug/room
at 34.086 s versus H at 7.868 s. These are shared-machine measurements,
sensitive to scheduling. The [case table](cxview02.csv) and
[paired summary](cxview02.json) preserve the full comparison.

- **Mug.** A 5/5, S 4/5, R 2/5 and H 5/5. When both room and item
  changed, S estimated an axis with the wrong sign and exceeded the
  8 mm grip drift gate at 11.61 mm. R/H reduced drift to 0.66 mm and
  directed heading error from 178.13° to 1.87°. They also requested
  18.045 N per jaw. The S top grasp uses the 9 N lower bound from
  `fable/skills.py` with nominal mass and friction. Filtering, correction,
  heading and force all changed. Isolate them before attribution.
  No brittle failure model validates these forces.
- **Hidden handles.** R refused nominal, same and room mugs. H gained
  all three through free-space exclusion, using a prior axial heading.
  A synthetic hidden 0.58 rad handle still gets a 0 rad assumption.
  The side test cannot establish exact angle. A and S always carry
  an axial or prior-only estimate on these mugs.
- **Plate.** A collided. S peaked at 1.251 N excess support load on
  release. R/H passed the raw action but peaked at 10.684 N during
  grip at 13.795 s. One 5 ms sample exceeds the registered 10 N limit.
  Relative to S, estimated center moved +0.33 mm in X, −0.58 mm in Y,
  support height +0.18 mm and diameter +0.04 mm. These small changes
  accompanied a large change in contact load. Preserve the failed case.
- **Other controls.** A collided on the bin. S, R and H passed it.
  All four passed nominal bowl. The changed-room shelf remained
  uncredited, with planning refusals in A/S and insufficient optical
  approach evidence in R/H.

## Independent reproduction and provenance

Checkpoint A scored 5/9, checkpoint S 6/9. H gains two with no losses
against checkpoint A and gains two with one loss against checkpoint S.
Against frozen S it gains one and loses one, 0 points with a 95% paired
task-mix interval of [−60.00, 17.65]. Against R it gains three and loses
none. The sample is heavily weighted toward a previously seen mug problem.

The frozen default planner from `9824e719022a6a34198d291a9e92998af14a4aaa`
reproduces all nine fxsight07 decisions in each mode. For each of A
and S, all eight executed path and terminal-state digests match their
audited original JSON records, counting reuse. The separate local-only
fxsight08 setting scored 8/9 in each mode. H loses the plate relative to
both. This comparison uses archived observations only. No local Fable
implementation was imported.

**Path hashes omit controls.** `Program.recipe` stores path segments
and optional carriage linkage, omitting jaw effort, gap, reach and
feedback. Relative to frozen A, fxsight08 A has four identical path
hashes but only one identical terminal state. The archived estimate
also precedes Fable's optional perception changes. Future reuse must
check all command and controller inputs. See the
[independent join](cxview02_check.json) for exact counts.

Run the registered commands, then optionally check the owner's audited
observation logs in read-only mode.

```sh
python -m cxsense.crosscheck --runs "$CX_FABLE_DIR/.local/fable/runs"
```

The next study should preserve S on ordinary tasks, vary mug heading,
effort and optical filtering independently, and challenge the hidden
angle beyond this development panel. No gain is claimed for selecting
a policy after viewing the outcomes.
