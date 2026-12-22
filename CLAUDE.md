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
  The M5 Pro part of this box is withdrawn, see answer 1 below.
- **Effort split.** The 20% cap on fidelity and physical work is lifted.
- **Paused.** Cloth solver, cuff series, thermal studies, and GPU forecasts that don't
  serve packages 1 to 6 (answer 3). Keep their records unchanged.
- **Existing arm.** The built AM-ARM200 may be used for this project. Only the
  owner powers it or starts a motion.

## Owner answers (22 December 2026; they override the brief and the text below)

1. **Machine.** This Linux laptop is the main simulation machine, permanently. All M5 Pro
   work is dropped, including the Mac setup script. The cross-machine check is replaced by
   reproducing `score/error_test_runs.csv` with the same bar: at least 98% equal verdicts
   (435 of 443 rows).
2. **Efficiency cores.** One second ramp is allowed on logical CPUs 16 to 31: 10 minutes per
   step, stop at 90 °C package or any new throttle count, take the highest step that passes.
   Only while the agents are idle. The lead runs it.
3. **GPU.** Use it where it helps packages 1 to 6: batched simulation, planning and reach
   screens, parameter sweeps, rendered wrist-camera images. CPU MuJoCo 3.3.7 stays the
   reference for published scores until a GPU path matches its verdicts on at least 98% of a
   fixed set. One GPU job at a time, stop at 85 °C GPU, keep about 1.3 GB of VRAM free, no
   driver changes. CPU and GPU share cooling: test them together before running both for long.
4. **Table contact.** A deliberate fingertip touch on the supporting surface is not a
   collision. Lead with **delivered with touch**, state the force limit and record the peak
   force. Accidental contact, and contact by any other part, still count. The strict score is
   unchanged.
5. **Real arm.** The AM-ARM200 has the stock hinge jaw, not the 48 mm parallel jaw. It is
   believed to be the right-hand model: unconfirmed, so the owner checklist must check it.
   Mounting is still to be confirmed.
6. **Printer.** Bambu Lab X1, 256 x 256 x 256 mm build volume. Assume a 0.4 mm nozzle until
   the owner confirms it.
7. **Use.** A capstone project with no plan to sell. AhaRobot may be compared as a
   non-commercial option. Keep its files, and anything converted from them, out of this repo,
   and put its licence terms in the decision table.

## Standing limits

No purchases, no paid compute, no upload of private data, no hardware motion
started by an agent, no driver or system changes, 80 GB normal storage budget, and
no use of either branch's reserved evaluation scenes. Never describe a simulated
result as a real one. Give counts with denominators, and say which rooms and which
controller.

## Workspace (copy into every agent prompt)

Start the session in the parent folder on the Linux laptop (owner answer 1).
**Copy this section into every agent's prompt.**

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

**Before starting:** if `robot-sim/` is missing, build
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
- Scoring leads with **delivered with touch**: right end state, no collision, drop or tip, where
  a deliberate fingertip touch on the supporting surface under the stated force limit is not a
  collision. **Delivered** (any touch counts) and **strict** (every existing gate) stand beside it.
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
