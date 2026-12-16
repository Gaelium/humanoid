# cxcase02 · Does the fixed move recover any actual work?

The [cxcase01 screen](CASE.md) met its registered gate. At the
[35 witnesses](results/cxcase01_witnesses.json) the intact forward
box removed all sampled penetrations and cleared 4 mm on 33.
[All 135 screens](results/cxcase01_full.json) retained the 35, added
nine other loss paths and 70 gain paths with walls. No other loss
or gain placement lost clearance. The remaining five loss and 16
gain paths had no applicable side or opposite return. All paths
are retained. The ±10 mm probes cleared 31 and 35 of the 35,
and the high control cleared 34. Use the declared 110 mm move.
There is no selection based on these probes.

Across 147,056 poses or housing-wall pairs and five positions,
the largest CPU versus Warp difference was 6.67 × 10⁻¹⁶ m or less.
No sign or threshold mismatches occurred. Eight alternating warm
pairs measured 19.205 ms CPU and 2.842 ms CUDA medians (6.76×).
The device guard measured 1.937 s including setup and host work,
zero rests, 160 MiB peak worker allocation, at least 7,304 MiB free,
43% peak board activity and 68/46 °C CPU/GPU peaks. Collecting the
35 and remaining 100 input paths separately took 27.08 and 59.77 s,
including supervisor rests. Filtering is a fraction of this cost.

## Motion test registered before execution

Use every original delayed E request in this same outcome-selected
panel. Compare C (frozen flatmixed) and J (Codex forward position)
from [the post-build edits](forward.py) on the checkpoint controller.
Fable supplied the flat beam, slim A hand and broad B, the controller
adapter and validation cases at
`9824e719022a6a34198d291a9e92998af14a4aaa`.
Codex changes only the local x of both yaw housings to 110 mm.
The original audits of inertias and transmission are inherited
without recalculating the consequences of moving a real motor.
This is a rigid collision volume experiment. A verified build would
need a pass-through beam, mass and inertia data, belt geometry,
coupling stiffness, backlash, wiring and thermal clearance.
[Separate drive placement tests](../hardware/cx_cost/harness.md)
have already shown risks on other arm geometries.

Use native 3.3.7, one thermally supervised worker, original geometry
and preflight, two independent controller calls from reset and
unchanged route selection, contact, actuator, delay, safety and load
rules. Replanning a route eligible on different hardware is part
of this test. Keep the inherited ≥0 mm route threshold and the
original contact event policy. Also report credited executions
with no measured interference, and that subset with ≥4 mm sampled
clearance. Record all gains and losses in credit, collision events,
any interference and refusal. Retain motion duration, planning and
worker wall, CPU and process memory. No intervention, task-specific
movement or change of hand roles is allowed.

Alternate C first, J first by pair. Take ascending seeds within
each group in witness, other loss, gain rounds. The first two of
each give six matched pairs to check instrumentation. Continue all
135 pairs even after an adverse task outcome. Source mismatch, a
changed C replay or a failed measurement blocks interpretation.
Preserve every attempt and restart the frozen source only through
the registered launcher. Keep C and J summaries separate. Report
the small diagnostic and full panel as overlapping sets. The latter
contains the former.

For a larger follow-up require all of the following.

- The complete measurement matches the reported Fable C observations
  where fields exist. The independent audit agrees with every reset,
  room and event record.
- Recover at least 18 of 35 C witness losses and lose at most two
  of the 86 historical C gains.
- Improve no-interference credit and add zero collision events.
- Investigate any other regressions and the actuator packaging
  separately before considering a mechanical design.

This selects unusual cases where the old machines disagreed. The
reported Wilson and paired discordance intervals are descriptive
sensitivity calculations under an independent request model.
They cannot estimate general performance, even on all of G7.
Cases where both old machines passed were excluded by construction.
A separate unbiased development panel is required to assess them.
Neither final evaluation reserve is used.

## Reproduce

Use the current [storage and thermal guards](GPU.md) in the native
environment. Keep the Fable checkout read-only. The first launch
requires a new result directory. Use `--resume` after interruption.
Each call below is a separate invocation inside `cx.cool` on CPU 28,
under `robot.storage` on CPU 22.

```bash
python -m unittest tests.test_cx_case tests.test_cx_forward
python -m cx.cool cx.launch cxcase02
python -m cx.cool cx.evaluate cxcase02 --observations "$CX_FABLE_DIR/.local/fable/runs"
python -m cx.cool cx.launch cxcase02 --resume --panel full
python -m cx.cool cx.evaluate cxcase02 --full --observations "$CX_FABLE_DIR/.local/fable/runs"
```

Verify historical agreement with the permitted development
observations when available. A portable run without the optional
last argument reports that check as incomplete and cannot advance.
