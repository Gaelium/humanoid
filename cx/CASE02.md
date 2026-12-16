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
The assigned component masses and drive limits are unchanged.
Moving the 160 g proxy on a 700 g link should move its composite
centroid by 38.17 mm and alter the simulated inertia. Compare
compiled rigid bodies before attributing gains solely to geometry.
No new physical transmission has been qualified. A verified build would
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

## Matched pilot

[Twelve runs](results/cxcase02_diagnostic.json) from
`f5e4f315cfd328958459b258ff1595b470b15049` reproduced all six C
observations on all comparable fields, including the two available
peak forces. Both housing contacts (drawer and handoff, opposite
arms) disappeared and the two requests completed. The cup and one
bowl retained credit. The other bowl and the palm brush still failed
during the action. Credit with no interference rose from 2/6 to
4/6, two gains, no losses. The descriptive paired interval on the
change spans −48.8 to +81.6 points. Both controls executed all six.
Median planning times were 0.298 s for C and 0.198 s for J,
with the same 25.255 s median commanded duration. The guarded
12-job run took 430.23 s including 155.76 s of cooling.

These six selected pairs verify the harness. No new task credit
outside this panel is inferred. The unaltered wider-panel protocol
still applies. Real motor envelopes, pulley engagement and guard
coverage are separate checks.

## Wider guard follow-up

The [cxcase03 model](CHANNEL.md) verified both arm inertias. In
the [replay](results/cxcase03_full.json) six box placements across
147,056 return poses matched on CPU and CUDA to 6.67 × 10⁻¹⁶ m,
with identical decisions, median 35.28 vs 9.90 ms (3.56×).
Total guarded time was 2.757 s including 0.533 s rest, at most
77/48 °C CPU/GPU, peak board activity 50%, worker peak 192 MiB
and at least 7,271 MiB free.

Of 35 witnesses, J cleared 4 mm on 33, K on 30. One J beam already
overlapped a cupboard return by 3.307 mm on 12420335 despite a
positive yaw-box margin. The earlier filter only tested the yaw
box. K added the following three overlaps compared with J.

| Seed | Task | J minimum mm | K minimum mm |
|---:|---|---:|---:|
| 12420735 | Cupboard | 9.302 | −0.168 |
| 12421831 | Drawer | 3.803 | −0.797 |
| 12421930 | Drawer | 5.413 | −0.502 |

A third threshold regression occurred on cupboard 12421234
(7.056 to 1.005 mm), without new penetration. The 70 applicable
gains and nine other losses kept at least 4 mm in all three
variants. K **fails** the no-new-overlap gate. Defer K motion.
Inspect real guard contours and the forward clearance of the beam
before broadening the study. Testing a tapered shroud must retain
coverage of the motors, pinions, wheel and mounting space. Do not
assign new motion credit from a static check.

## Restricting the guard to the drive · cxcase04

[Predeclared cover alternatives](SHROUD.md) and
[all measured separations](results/cxcase04_full.json) used
the same shafts and K beam. Narrowing the guard at its rear
removed all four K overlaps. C, J and K controls reproduced
including the time and identity of the minimum. The primary L
variant missed its ≥33/35 gate by **one**. All four shapes
retained 70/70 applicable gains and 9/9 applicable other losses
above 4 mm on both returns. All 21 inapplicable paths remain so.

| Configuration | ≥4 mm of 35 | Overlaps | Status |
|---|---:|---:|---|
| K original wide | 30 | 4 | Rejected earlier |
| Long | 31 | 0 | Sensitivity |
| L primary | 32 | 0 | Defer |
| Short | 33 | 0 | Sensitivity |
| Stepped top | 34 | 0 | Sensitivity |

The step leaves just the forearm beam on cupboard 12420335 at
1.293 mm, up from −3.307 mm on J. L also leaves the case close
to two returns, cupboard 12421234 and drawer 12421930, at 2.160
and 3.121 mm. Do not replace L with a diagnostic after observing
the result. Pause adjustments to this selected panel. An independent
comparison of a stepped guard should test beam deflection, edge
radii and actual retention of the enclosed parts, and then cover
new trajectories under both controllers.

The RTX evaluated 11 box placements over all 147,056 pairs at
17.727 ms median versus 64.340 ms CPU (3.63×). Maximum disagreement
6.67 × 10⁻¹⁶ m or less and zero decision changes. The complete
invocation took 3.494 s including 0.472 s of rests. Peak package
80 °C, GPU 45 °C, board activity 66%, attributed memory 256 MiB
and at least 7,208 MiB free. This is geometry filtering only.
