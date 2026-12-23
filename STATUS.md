# Status · integration

One page, rewritten after each merge. The long history that used to be here is
`git show 156f614:STATUS.md`. The plan is the owner's brief of 22 December 2026.
**Everything here is simulated. No result comes from a real arm.**

Owner decisions: all five boxes are checked (branch, compute, effort split,
paused studies, existing arm).

## Score

Package 2's baseline does not exist yet, so no gain is claimed. The owner's error
test (Fable planner, known scene, familiar rooms, 30 requests): none 30/30, tuned
27/30, mid 22/30, firstbuild 15/30 strict.

## What changed

- Both development branches merged at `d71543f`. Shared pieces fixed: robot interface
  (`rig/api.py`), run records (`rig/record.py`), queue (`python -m simq --help`),
  controller factory (`control.make`).
- The simulated robot behind the new interface gives bit-identical metrics to
  `fable.execute.run` on one mug and one two-arm plate request.
- Laptop ramp, run once: 1 worker passed (49 runs in 10 minutes, peak 75 °C). 2 workers
  raised a throttle count after 364 s at a peak of 89 °C. The queue runs 1 worker.
- **Package 1 merged** (22 December). A compiled inner loop, off by default. After the merge, 30 of
  30 familiar-room requests gave the CSV's verdicts and the Python stepper's exact final states.
  Its writer measured 8.4 runs a minute against 5.1; a separate agent is checking that, so it is
  not claimed yet. At that speed 300 runs take about 36 minutes, not the brief's 20. A second
  round is building the GPU lane and faster planning.
- Packages 2 to 6 are being built in parallel in `work/pkg2` to `work/pkg6`.
- Owner answers of 22 December recorded in `CLAUDE.md`: the laptop is the main machine and all
  Mac work is dropped; a second ramp on CPUs 16 to 31 is allowed; the GPU may serve packages 1
  to 6; "delivered with touch" leads; the arm has the stock hinge jaw and comes in one version only (no left or right);
  printer is a Bambu Lab X1 with a 0.4 mm hardened steel nozzle; AhaRobot may be compared as a non-commercial option.
  Packages 3, 4 and 6 apply them in a follow-up as each one finishes.
- The cross-machine check stands at 158 equal verdicts in 159 rows; 284 rows are still queued.

## Until about 1 January 2027 (owner away from the robot)

1. Finish and merge packages 1 to 6, then the second ramp and the combined CPU and GPU test.
2. Package 2's baseline, reproduced by a separate agent. Then gains can be claimed.
3. Package 3's steps scored one at a time against it, each checked by a separate agent.
4. The stock arm and stock jaw in simulation over a wide range of arm errors, to learn which ones
   matter most and should be measured first.
5. Print files for the hand, and the body comparison.

## Blocked

- **Everything physical in packages 4 and 5**, until the owner is back: mounting, calibration, the
  real trials and the printed fit coupons. Nothing else is waiting for the owner.

## For the owner

- **Now:** keep the laptop plugged in with the lid open. It suspends when the lid closes, or after
  20 idle minutes on battery. The queue carries on afterwards, but no work is done meanwhile.
- **On return:** fix the arm's base to the table, flat with nothing under it, then follow package
  4's first-day list. Clamp only the rear part of each side wing (24 to 47 mm behind the pan
  axis): the turning link passes 2.1 mm above the base plate. Leave 650 mm clear in front and to
  both sides. None of our parts need to be printed for that.

## Stock jaw, computed from CAD, not measured

30 and 40 mm blocks fit with 10 mm or more to spare per side at a 10 mm error. A spoon handle fits
sideways, but the hand may be only 1.0 mm too low or 1.6 mm too high, so it must feel for the table.
A plate rim fits with the fixed finger underneath, but one hand probably can't hold the 0.38 kg
scene plate level (about 2.2 N m needed, 1.77 available, both estimates). Numbers:
`work/maps/p4_hinge.json`, to be committed with package 4.

## Uncommitted owner files, listed and left alone

`robotics/humanoid` (second checkout, `codex-development` at `575e323`, behind
origin) has 435 changed or untracked files identical to `156f614` and 27 that exist
only there: `SIM_TO_REAL_AMENDMENT.md`; in `cx/` ACTION_FILMS.md, CADENCE.md, MUG_SEAT.md, ROOM_EFFECTS.md, SOLVER_STOP.md, action.sh, action_evidence.py, action_film.py, action_guard.py, cadence.py, cadence.sh, cadence_read.py, mug_seat.py, mug_seat_warp.py, recovery_sides.py, room_effects.py, solver_stop.py;
in `cxsense/` age.py, age_protocol.md; in `tests/` test_cx_action_film.py, test_cx_cadence.py, test_cx_mug_seat.py, test_cx_mug_seat_warp.py, test_cx_room_effects.py, test_cx_solver_stop.py, test_cxsense_age.py.
`claude/humanoid`, `bimanual-fold` and `robot-sim` are clean.
