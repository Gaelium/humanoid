# cxrooms02 · Matched public motion trials

This is a development test in new layouts. The observation generator,
object model, simulator and task family are familiar. Neither line's
hidden test fixtures or seeds are involved. Use the
[public geometry](../cxbench/development.md) and static audit first.
Retain any invalid geometry and contact findings. Treat input or reset
disagreement as a blocked comparison, never a reason to redraw.

## Freeze before inspecting execution

Use exactly one quartet from the first four public block IDs per rigid
family. Assign block by the original task index modulo four. Cross
baseline layout and changed layout with baseline and changed article.
All four scenes for a task share an observation seed. Scenes across
families share some household dimensions. A nominal family is a
new stochastic draw. Do not equate it with a historical G7 scene.

Use the original delayed E interface, 3.3.7 native, right camera
hardware, outboard arms, and the checkpoint task options for each
of the 15 families. E has the measured delay model and knows the
scene. It does not require perception to infer object state.
Inject the same scene through the original conditions function
for all arms, screens, searches and executions. Reject a request
for a different fixture. Verify room hashes, physical reset hashes,
assets within each same-body pair and independent completion gates.

| Configuration | Machine | Controller |
|---|---|---|
| A | Checkpoint | Checkpoint |
| B | Checkpoint | Fable at 9824e719022a6a34198d291a9e92998af14a4aaa |
| C | Flatmixed | Checkpoint |
| D | Flatmixed | Same frozen Fable |
| J | Forward drive on flatmixed | Checkpoint |

J has the same [mechanical limitations](CASE02.md) as in cxcase02.
Testing J on scenes without historical selection addresses gains
that might disappear, or new losses that the selected panel would
never show. No changes to controller budgets, damping, collision
checks, support forces, timeouts or success thresholds. Vary the
method running first by rotating the method list. All five methods
lead 12 times each in the 60 matched groups.

The diagnostic prefix has cup/same, drawer/room, sink/item and
scrubber/both with all five configurations. The full 300 runs
include these 20. Preserve any execution error and investigate
before dependent claims. Preexisting failures, monitor events,
refusals and preflight exclusions remain in the denominator.
Do not treat repeated camera frames or time steps as cases.

## Scores and analysis

Use the frozen G7 delayed credit gate. Also count only credits
without a recorded interference pair. Show refusal, collision,
noticed touches, plan times, worker wall and CPU costs and expected
motion durations. Flag plans over 120 s as a latency diagnostic
without changing credit. Report paired gains and losses for
A→B, A→C, B→D, C→D, C→J and A→J. Stratify complete comparisons by
room and item cell. The 95% Wilson and discordance intervals assume
independent requests. For a separate family-mix sensitivity resample
15 whole families 10,000 times using the fixed stream in
[the comparison](rooms.py). Shared layouts and a single draw per
task and cell limit inference. No confidence interval here estimates
performance in arbitrary homes.

Use the [single-worker guards](GPU.md) after `cxbench.audit report`.
The following are module arguments for the native `cx.cool` launcher.
Start in a clean result directory. Use the resume flag for interrupted
work, with an optional job limit to bound each invocation.

```text
unittest tests.test_cx_homes tests.test_cx_rooms tests.test_cx_evaluate
cx.launch cxrooms02
cx.evaluate cxrooms02
cx.launch cxrooms02 --resume --panel full
cx.evaluate cxrooms02 --full
```

The launcher exports only the public fixture module and package marker
from cxbench. Results are reproducible from the two committed Git
histories and the installed original environment. Keep workloads
bounded if temperature excursions recur.

## Pilot observations · 16 December 2026 UTC

[Audited summary](results/cxrooms02_diagnostic.json) and
[route and cost records](results/cxrooms02_diagnostic.csv) cover
20/20 scheduled runs. All initial states were valid, reset hashes
matched, all plans executed, and there was no intervention.
The same 20 runs are a prefix of the 300, never independent repeats.

| Controller and hardware | Cup | Drawer | Sink | Scrubber | Credit | Median / max plan s |
|---|---|---|---|---|---:|---:|
| A | Neighbor hit, speed | Pass | Voltage, load split | Work | 1/4 | 0.462 / 1.139 |
| B | Pass | Pass | Pass | Pass | 4/4 | 0.532 / 1.058 |
| C | Pass | Housing gap | Voltage, load split | Work | 1/4 | 0.199 / 0.315 |
| D | Pass | Pass | Pass | Pass | 4/4 | 0.442 / 0.726 |
| J | Pass | Pass | Voltage, load split | Work | 2/4 | 0.123 / 0.314 |

No credited trial reported interference. A hit the cup neighbor
with its right pad on arm A. On the drawer, C tested two candidates
and took arm B while J took the first candidate with arm A. Their
motion hashes differ. Do not infer that repositioning one box clears
an identical motion. The housing monitor compares shafts and hand
volumes. Its event in C is separate from the earlier wall contacts.
Motion-dependent effects and changed inertias require controls.

The single supervised host worker took 553.69 s including 164.79 s
suspended, peaking at 89 °C. Planning times include incidental
cooling holds. Recreate the CSV after the normal panel audit with
`python -B -m cx.room_routes diagnostic`. That reader checks the
completed job digest, all keys, stages, events and planner records.
Blank arm or candidate-count fields mean the controller did not
export those annotations. The path hash refers to the program.
Preserve every refusal in the full comparison.
