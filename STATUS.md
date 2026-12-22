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
- Packages 1 to 6 are being built in parallel in `work/pkg1` to `work/pkg6`.
- Owner answers of 22 December recorded in `CLAUDE.md`: the laptop is the main machine and all
  Mac work is dropped; a second ramp on CPUs 16 to 31 is allowed; the GPU may serve packages 1
  to 6; "delivered with touch" leads; the arm has the stock hinge jaw and comes in one version only (no left or right);
  printer is a Bambu Lab X1 with a 0.4 mm hardened steel nozzle; AhaRobot may be compared as a non-commercial option.
  Packages 1, 2 and 5 are applying them now. Packages 3, 4 and 6 can't be reached while they
  run, so a follow-up applies them as each one finishes. Nothing finished is discarded.

## Blocked

Nothing stops the simulation work. Waiting for its turn: the second ramp, which needs the
agents idle.

## For the owner

1. Fix the arm's base to the table the objects will lie on: flat on the surface, nothing under it.
   Leave it unpowered. Package 4's checklist will say what to do next.

## Uncommitted owner files, listed and left alone

`robotics/humanoid` (second checkout, `codex-development` at `575e323`, behind
origin) has 435 changed or untracked files identical to `156f614` and 27 that exist
only there: `SIM_TO_REAL_AMENDMENT.md`; in `cx/` ACTION_FILMS.md, CADENCE.md, MUG_SEAT.md, ROOM_EFFECTS.md, SOLVER_STOP.md, action.sh, action_evidence.py, action_film.py, action_guard.py, cadence.py, cadence.sh, cadence_read.py, mug_seat.py, mug_seat_warp.py, recovery_sides.py, room_effects.py, solver_stop.py;
in `cxsense/` age.py, age_protocol.md; in `tests/` test_cx_action_film.py, test_cx_cadence.py, test_cx_mug_seat.py, test_cx_mug_seat_warp.py, test_cx_room_effects.py, test_cx_solver_stop.py, test_cxsense_age.py.
`claude/humanoid`, `bimanual-fold` and `robot-sim` are clean.
