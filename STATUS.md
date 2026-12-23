# Status · integration

One page, rewritten after each merge. The long history that used to be here is
`git show 156f614:STATUS.md`. The plan is the owner's brief of 22 December 2026.
**Everything here is simulated. No result comes from a real arm.**

Owner decisions: all five boxes are checked (branch, compute, effort split,
paused studies, existing arm).

## Score

Package 2's baseline is running since 23 December 02:34 UTC (batch `base01`, commit `b816266`: 150 requests,
half in unfamiliar rooms, 4 error conditions, controllers known and camera, 1,200 runs). Until it is finished and
reproduced by a separate agent, no gain is claimed. The owner's error
test (Fable planner, known scene, familiar rooms, 30 requests): none 30/30, tuned
27/30, mid 22/30, firstbuild 15/30 strict.

## What changed

- Both development branches merged at `d71543f`. Shared pieces fixed: robot interface
  (`rig/api.py`), run records (`rig/record.py`), queue (`python -m simq --help`),
  controller factory (`control.make`).
- The simulated robot behind the new interface gives bit-identical metrics to
  `fable.execute.run` on one mug and one two-arm plate request.
- First ramp, performance cores: 1 worker passed (4.9 runs a minute), 2 workers throttled after 364 s.
- **Package 1 merged, two rounds** (22 December). *Same results, faster:* a separate agent found the
  compiled inner loop bit-identical to Python in 48 of 48 pairs (23 familiar, 25 unfamiliar rooms, four
  error conditions). It measured 5.9 runs a minute against 4.0 over 22 mixed pairs on one worker (1.48
  times, 95% interval 1.37 to 1.64), and 7.4 against 4.8 in familiar rooms alone. After each merge 30 of 30 familiar requests kept the CSV's verdicts.
- Not checked by a second agent yet: faster planning (its writer: 76 of 76 same programs or refusals,
  556 s down to 82 s), the GPU lane, and other simulators against CPU MuJoCo 3.3.7. By its writer's
  count, MuJoCo 4.1.0 on the CPU gives 438 of 443 equal strict verdicts, all five differences being extra
  passes, so scores stay on 3.3.7. The GPU path is about 15 times slower than one CPU core for single
  runs and has not met the 98% bar (19 of 20 end states). It helps with reach screens, large
  sweeps of one room and rendered pictures.
- **Second ramp** (compiled, CPUs 16 to 31, queue paused): 4 workers passed 10 minutes at 19.6 runs a minute,
  peak 85 °C, no throttling; 8 workers stopped after 1 s at 92 °C. The queue now runs 4 workers, so 300
  familiar-room runs take about 15 minutes and the brief's 20-minute target is met there.
- **CPU and GPU together** passed 10 minutes (peaks 88 °C package, 67 °C GPU), but a full GPU load halves
  the CPU side to 9.7 runs a minute. GPU jobs run only when they are worth that.
- **Package 2 merged** (23 December): scorer led by delivered with touch (limit 10 N per hand), 150 frozen
  development requests, a final set of 1,500 that stays shut, whole-scene errors, a leak check before every
  run, and the 30-request regression used from now on. After the merge 60 of 60 regression runs had the
  same final state. Two separate agents are now checking for leaks and attacking the scorer.
- Packages 3 to 6 are being built in parallel in `work/pkg3` to `work/pkg6`.
- Owner answers of 22 December recorded in `CLAUDE.md`: the laptop is the main machine and all
  Mac work is dropped; a second ramp on CPUs 16 to 31 is allowed; the GPU may serve packages 1
  to 6; "delivered with touch" leads; the arm has the stock hinge jaw and comes in one version only (no left or right);
  printer is a Bambu Lab X1 with a 0.4 mm hardened steel nozzle; AhaRobot may be compared as a non-commercial option.
  Packages 3, 4 and 6 apply them in a follow-up as each one finishes.
- The cross-machine check stands at 158 equal verdicts in 159 rows; 284 rows are still queued.

## Until about 1 January 2027 (owner away from the robot)

1. Finish and merge packages 3 to 6.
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
- **Open choice, not urgent:** the 10 N limit for a deliberate fingertip touch is package 2's pick. Any table
  can be recomputed for another limit. Also, when may a claim open the final set of 1,500 requests?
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
