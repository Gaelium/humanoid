# G6 · One mobile robot in a household work area

**14/15 nominal and 49/60 varied requests in each mode.** On these development starts the same commands succeed and fail in M and E. The previous routed robot with the same short tips passed 34/60 in M. All 34 survive the command changes. Setup and planning use exact scene state. There is no vision, autonomous recovery or physical validation in this score.

![Same scenes in three conditions](figures/twin.svg)

The free rolling base starts at rest. Both posts, low counterweight returns, remote wrist drives, finite jaw drives, R2 ends and unloaded arm stow remain installed. The controller can change approach, grasp pose and fore–aft stopping point. The route search samples link clearance at phase boundaries and at most 75 ms apart, with simplified jaw closure. It has no view of the dynamic outcome. This trial does not cover turning through a doorway, crossing a house or navigating around people.

## Continuous kitchen trial

A opens a drawer, B removes a loose block from it and A relocates and turns a cup. Check all eight adjacent pairs of action timestamps and state hashes across the four repeats. A final state includes the moving drawer, objects, both arms and chassis. There is no reset between actions. Each row below starts a fresh repeat in the same kitchen. The two step sizes test numerical sensitivity.

| Mode | Physics | Time, s | Drawer at end, mm | Block error, mm | Cup error, mm | Wheel margin, mm | Slip, mm | Wrist, N m | Duty ratio |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| M | 4000 Hz | 62.86 | 153.59 | 2.57 | 0.74 | 78.23 | 0.128 | 1.264 | 0.542 |
| M | 8000 Hz | 62.86 | 153.59 | 2.57 | 0.73 | 84.04 | 0.085 | 1.264 | 0.542 |
| E | 4000 Hz | 62.86 | 153.65 | 2.87 | 1.81 | 82.44 | 0.172 | 1.456 | 0.540 |
| E | 8000 Hz | 62.86 | 153.67 | 2.86 | 1.83 | 81.12 | 0.101 | 1.432 | 0.540 |

**4/4 complete.** The first [uncut recording](twinfilm.json) is E at 4 kHz, `twintray-0002-471482f0`. Replay with `python -m robot.run replay twintray-0002-471482f0`. The selected originals include all fifteen nominal E starts and five varied M starts, 10,568 frames at 20 fps including the missed wipe and clutter strikes. The new-room shelf had no command, so the filmed shelf is the first executable one. The [edit list](twin_cut.json) distinguishes complete runs from excerpts. Files stay local. [Action and boundary data](kitchen_actions.csv).

## Command transfer on the same robot

M uses known scenes and reference feedback. E uses the same scene, stops, duration and pose path with the execution controller. The starts below were inspected during development. Cells change the item, room or both from the base distribution. An individual row contains one of each draw. They are correlated across tasks. Use these as regression counts, without extrapolating to new homes.

The two nominal columns each have one request per task. The last three have four per task. A refusal counts as incomplete. Apply the 10 N excess support screen where audited on spoon, bowl and plate. The earlier G5b baseline has only the original gates. All final G6 passes in these tasks also meet the screen.

| Action | Nominal M | Nominal E | G5b M | G6 M | G6 E | Change in M |
|---|---:|---:|---:|---:|---:|---:|
| Cup | 1 | 1 | 4 | 4 | 4 | +0 |
| Mug | 1 | 1 | 4 | 4 | 4 | +0 |
| Bowl | 1 | 1 | 0 | 3 | 3 | +3 |
| Plate | 1 | 1 | 0 | 3 | 3 | +3 |
| Spoon | 1 | 1 | 2 | 4 | 4 | +2 |
| Small block | 1 | 1 | 4 | 4 | 4 | +0 |
| Sponge | 0 | 0 | 0 | 0 | 0 | +0 |
| Drawer | 1 | 1 | 4 | 4 | 4 | +0 |
| Cupboard | 1 | 1 | 4 | 4 | 4 | +0 |
| Shelf jar | 1 | 1 | 0 | 2 | 2 | +2 |
| Carton handoff | 1 | 1 | 1 | 3 | 3 | +2 |
| Two-hand bin | 1 | 1 | 2 | 4 | 4 | +2 |
| Basin extraction | 1 | 1 | 4 | 4 | 4 | +0 |
| Rack extraction | 1 | 1 | 2 | 3 | 3 | +1 |
| Palm brush | 1 | 1 | 3 | 3 | 3 | +0 |
| Total | 14/15 | 14/15 | 34/60 | 49/60 | 49/60 | +15 |

| Development cell | Scheduled | Ran | Both pass | Only M | Only E | Neither |
|---|---:|---:|---:|---:|---:|---:|
| same | 15 | 15 | 14 | 0 | 0 | 1 |
| item | 15 | 15 | 14 | 0 | 0 | 1 |
| room | 15 | 14 | 10 | 0 | 0 | 5 |
| both | 15 | 14 | 11 | 0 | 0 | 4 |

The solver found in-range paths on 58 requests. Each mode passed 49/58 of these. Three had predicted overlap even at the best stop. All three failed in dynamics. These deliberately simulated conflicts are unsafe to issue to hardware. The other 55 gave 49 passes. Four spoon successes have just 0.4 mm predicted gap. Requiring the full 4 mm sampled margin would leave 45 successes in 51 attempts and 9 refusals out of 60. Even this screen misses hazards during carry.

### Worst observed margins among passing varied requests

| Mode | Reach, mm | Wheel support, mm | Wheel slip, mm | Wrist, N m | Duty ratio | Dock error, mm |
|---|---:|---:|---:|---:|---:|---:|
| M | 0.551 | 78.340 | 0.095 | 1.636 | 0.560 | 0.263 |
| E | 0.551 | 78.991 | 0.115 | 1.633 | 0.559 | 0.185 |

A two-hand bin comes within 0.55 mm of the reach limit. These margins are simulated. They omit build tolerances and unmeasured compliance. A short duty calculation cannot qualify sustained operation.

## What the architectural changes bought

| Stage | Starts | Ran | Original pass | After load screen where available |
|---|---:|---:|---:|---:|
| shortstow | 30 | 30 | 22 | 22 |
| shortrooms | 60 | 55 | 34 | 34 |
| homeclear | 12 | 12 | 10 | 9 |
| roomclear | 24 | 22 | 12 | 12 |
| homecarrier | 10 | 10 | 10 | 9 |
| roomcarrier | 20 | 18 | 13 | 13 |
| homeforce | 4 | 4 | 4 | 4 |
| roomforce | 8 | 8 | 6 | 6 |
| twinhome | 30 | 30 | 28 | 28 |
| twinrooms | 60 | 58 | 49 | 49 |
| twincontrol | 60 | 58 | 49 | 49 |

Successive diagnostic subsets change task mix. Only compare paired starts in the [attempt table](twin.csv).

- **Access.** Moving elbows clear before lateral travel, sliding the jar out before raising it and staggering withdrawal recover confined tasks. Lowering the rack grip alone loses all four varied extractions. The assembled drive leaves 33.6 mm behind the pinch center, versus 49 mm assumed from the guide. Restoring vertical entry when clear and trying steeper approaches recovers three of four racks.
- **Coordination.** A short upward donor release clears the receiver on two tall handoffs. It loses the room-only handoff that passed before. M strikes the surface. E loses grip and exceeds the slider speed limit. Both controllers therefore fail the request by different routes.
- **Load.** A known mass and friction estimate bounds dish closure at 4.5–6 N per face. Nominal E plate excess falls from 10.53 to 9.37 N. The large clutter conflicts persist. The 10 N criterion is an experiment screen. It does not establish safe glass or ceramic handling.
- **Cleaning.** On the nominal starts the free dry sponge travels only 17.65 and 17.11 mm within the force window, compared with 213.98 and 213.95 mm for the palm brush. The tool must also end at the return target. Both controllers miss it with the brush in one changed room.

### All shared misses

| Request | Cell | First M flag | First E flag | M contact | E contact | M end error, mm | E end error, mm |
|---|---|---|---|---|---|---:|---:|
| Bowl | both | collision | collision | alpad neighbor0 | alpad neighbor0 | 1.94 | 3.44 |
| Plate | both | collision | collision | alpad neighbor0 | alpad neighbor0 | 203.80 | 204.63 |
| Sponge | same | work | work | — | — | 0.77 | 1.72 |
| Sponge | item | work | work | — | — | 0.71 | 1.78 |
| Sponge | room | work | work | — | — | 0.76 | 1.01 |
| Sponge | both | work | work | — | — | 0.78 | 0.99 |
| Shelf jar | room | axis_lift | axis_lift | — | — | — | — |
| Shelf jar | both | axis_lift | axis_lift | — | — | — | — |
| Carton handoff | room | wrist_clamp | slip | blpad surface | — | 34.16 | 3.50 |
| Rack extraction | room | collision | collision | blpad draining_board | brpad draining_board | 25.46 | 14.02 |
| Palm brush | room | place | place | — | — | 36.51 | 46.62 |

The same canister blocks one pad in both failed rim grasps. Two high shelves violate the lift and reach envelope before simulation. In the cluttered M plate attempt the excess load reaches 65.04 N before grip and the support margin drops to 27.87 mm. This is a simulated rejection. A draining board strike defeats one rack attempt. Do not assign these failures to recognition. Keep the current machine provisionally. Test on fresh layouts before choosing among more lift, changed wrist access, a second approach direction, or an explicit rearrangement action. Check the free brush and sponge at full rate. Audit pose error and retry using deployable observations separately.

Rebuild with `python -m scripts.twin_report`. Source counts below use the original outcome. Filmed replays and diagnostics add no independent trials.

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [shortstow](configs/shortstow.json) | [1](runs/shortstow.0000.jsonl) | 30 | 22 | 0 | 0 |
| [shortrooms](configs/shortrooms.json) | [1](runs/shortrooms.0000.jsonl) | 60 | 34 | 0 | 0 |
| [homeclear](configs/homeclear.json) | [1](runs/homeclear.0000.jsonl) | 12 | 10 | 0 | 0 |
| [roomclear](configs/roomclear.json) | [1](runs/roomclear.0000.jsonl) | 24 | 12 | 0 | 0 |
| [homecarrier](configs/homecarrier.json) | [1](runs/homecarrier.0000.jsonl) | 10 | 10 | 0 | 0 |
| [roomcarrier](configs/roomcarrier.json) | [1](runs/roomcarrier.0000.jsonl) | 20 | 13 | 0 | 0 |
| [homeforce](configs/homeforce.json) | [1](runs/homeforce.0000.jsonl) | 4 | 4 | 0 | 0 |
| [roomforce](configs/roomforce.json) | [1](runs/roomforce.0000.jsonl) | 8 | 6 | 0 | 0 |
| [twinhome](configs/twinhome.json) | [1](runs/twinhome.0000.jsonl) | 30 | 28 | 0 | 4 |
| [twinrooms](configs/twinrooms.json) | [1](runs/twinrooms.0000.jsonl) | 60 | 49 | 0 | 7 |
| [twincontrol](configs/twincontrol.json) | [1](runs/twincontrol.0000.jsonl) | 60 | 49 | 0 | 0 |
| [twintray](configs/twintray.json) | [1](runs/twintray.0000.jsonl) | 4 | 4 | 0 | 2 |
| [twinfilm](configs/twinfilm.json) | [1](runs/twinfilm.0000.jsonl) | 21 | 18 | 0 | 5 |
