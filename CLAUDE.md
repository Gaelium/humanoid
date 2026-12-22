# CLAUDE.md · integration

Branch `integration` of `Gaelium/humanoid`, made on 22 December 2026 from
`origin/codex-development` `156f614` and `origin/fable-development` `9824e71`.
The plan is the owner's ultracode brief of 22 December 2026. Older instructions in
`NEXT_AGENT_HANDOFF.md`, `STATUS.md` history, `FABLE_*.md` and `cx/` are history
wherever they disagree with this file.

**Goal.** One controller moves a real object on a real arm, at about the success
rate the simulator predicted. Work that doesn't move toward that waits.

## Owner decisions (all five boxes checked, 22 December 2026)

- **Branch.** All work goes on `integration`. Push only that branch, with
  `git push origin integration:refs/heads/integration`. Never push to `main`,
  `codex-development` or `fable-development`, move `codex-checkpoint-01`, or
  rewrite history. Track branches `int-pkgN` stay local.
- **Compute.** The ramp test in package 1 replaces "one worker, 1:7 run to rest".
  Simulation on the M5 Pro is allowed.
- **Effort split.** The 20% cap on fidelity and physical work is lifted.
- **Paused.** Cloth solver, cuff series, GPU forecasts and thermal studies. Keep
  their records unchanged.
- **Existing arm.** The built AM-ARM200 may be used for this project. Only the
  owner powers it or starts a motion.

## Standing limits

No purchases, no paid compute, no upload of private data, no hardware motion
started by an agent, no driver or system changes, 80 GB normal storage budget, and
no use of either branch's reserved evaluation scenes. Never describe a simulated
result as a real one. Give counts with denominators, and say which rooms and which
controller.

## Workspace (copy into every agent prompt)

Start the session in the parent folder on the M5 Pro, and keep the Mac awake
with the session open. **Copy this section into every agent's prompt.**

| Folder | Use | Agents may write? |
|---|---|---|
| `humanoid/` | The owner's checkout. Source of both development branches | No, leave its files and current branch alone |
| `bimanual-fold/` | Arm models, calibration, camera, safety loop, gripper | No, read-only |
| `robot-sim/` | Arm bridge and its mock driver, branch `feat/bimanual-fold` at `7ef1a21` or later | No, read-only |
| `work/` | All new work, one git worktree per track | Yes |

**First step, once.** Both development branches merge without conflicts:

```bash
git -C humanoid fetch origin
git -C humanoid worktree add ../work/integration -b integration origin/codex-development
git -C work/integration merge --no-edit origin/fable-development
```

- **Check for unpushed work first.** If a local development branch is ahead of
  `origin`, build from the local one. List any uncommitted files in `humanoid/`
  or `bimanual-fold/` in `STATUS.md` and don't touch them.
- **Replace the merged `CLAUDE.md` straight away.** It comes from Fable's branch
  and says to work only on `fable-development`. Write a short one with this
  section, the checked owner decisions and the standing limits.
- **Give each track its own worktree** after that commit, for example
  `git -C humanoid worktree add ../work/pkg3 -b int-pkg3 integration`. Don't use
  Claude Code's built-in worktree isolation: it starts from `main`, which has
  neither branch's work. Track branches stay local.
- **Reuse from `bimanual-fold` by copying** the needed files into
  `integration`, with the source commit and licence notices kept. Don't commit
  to that repo or change its models, held-out seeds or records.
- **Keep the environments separate.** `humanoid` uses Python 3.10 and MuJoCo
  3.3.7. `bimanual-fold` uses Python 3.12 and MuJoCo 3.7.0. Copied arm models
  must be rechecked in 3.3.7. Don't upgrade `humanoid` to match.
- **Existing work counts.** Before writing something new, search both branches
  and `bimanual-fold` for it, and say in the commit what was reused.
- **The Linux laptop** joins only if the owner has set up SSH to it from the
  Mac. Otherwise skip its ramp test and leave GPU work for later.

**Before starting:** push or copy over anything that exists only on the Linux
laptop, including `SIM_TO_REAL_AMENDMENT.md`. If `robot-sim/` is missing, build
package 4 up to the bridge, note it in `STATUS.md` and carry on.

## Shared pieces (fixed before the tracks split; change only through the lead)

- `rig/api.py`: one robot interface. `reading = robot.step(command)` is the same loop on the
  simulated robot (`rig/g7.py`), the mock arm and the AM-ARM200. Controllers get a
  `RobotSpec`, kinematics and readings, and nothing else.
- `control.make(prog, spec, kin, **options)` builds every controller. Options are off by default.
- `rig/record.py`: `run/1` for one finished trial (what a simq job returns) and
  `robot-run/1` for the time stream of a trial.
- `python -m simq --help`: submit, status, wait, results, cancel, retry, smoke. Jobs run from a
  commit, so commit on your track branch first and submit from there. The lead runs the queue.
- `rig/legacy.py` and `score/reproduce.py` reproduce results older than this interface.
- Scoring reports three numbers side by side: **delivered** (right end state, no collision, drop
  or tip), **strict** (every existing gate) and **delivered with touch** (as delivered, but a
  fingertip on the supporting surface is allowed up to a stated force). The third exists because
  package 3 feels for the surface; whether it may lead is the owner's decision.
- This laptop throttles when agents run wide parallel searches. Limit searches to the folders you
  need, never search `.local/` or `evidence/` recursively, and use `nice` for anything heavy.

## Working rules

- One writing agent per track at a time, in its own worktree. Package 1 owns the
  per-step code in `robot/`, 2 the scoring, 3 the controller and skills, 4 the
  robot interface and arm code, 5 the hand, 6 the body models. Ask the owning track
  for a change elsewhere.
- Simulations go through `simq` once it exists. Until then, one smoke test at a
  time across the whole session.
- One agent merges, one track at a time, and reruns the tests and a 30-request
  regression after each merge.
- No gain is claimed until package 2's baseline exists and a different agent, given
  only the commit and the claim, has reproduced it through `simq`.
- Stop a line of work after two honest attempts without a gain.
- One `STATUS.md` of at most a page. Results are data files. No new markdown file
  per experiment.
- Frozen evidence under `evidence/`, `scenes/`, `fable/evidence/` and
  `cx/results/` is never edited or regenerated.
