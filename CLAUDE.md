# CLAUDE.md · Fable independent development line

This checkout is the **independent Claude ("Fable") engineering line** for the
household robot project. It starts from the immutable Git tag
`codex-checkpoint-01` (commit `0db3004`) and lives on branch
`fable-development`. The inherited Codex work is a researched baseline, not a
constraint. Read this file first in every session, then `FABLE_STATUS.md`.

## Objective

Design one buildable, affordable (under USD 5,000 for the complete two-arm
machine, expected cost; owner decision of 2026-12-14 after reviewing
`FABLE_COST.md`, replacing the earlier target of about USD 2,500)
general-purpose household robot that works in a wide variety of
ordinary, unprepared homes: tool retrieval and use (owner's vacuum and
Swiffer), surface scrubbing, dish washing and dishwasher service, retrieval
from shelves, cupboards and drawers, small/thin/irregular/deformable objects,
two-arm coordination, laundry (separate, spread, fold, stack), failure
detection with autonomous recovery, and safety around people and pets.

Success is measured by whether the robot becomes more capable, adaptable,
affordable and physically buildable than the Codex checkpoint **under
equivalent conditions**.

## Priorities (revise only on evidence, and record why)

1. Generalization to unfamiliar household environments (the baseline fell
   from 681/750 in familiar rooms to 188/750 in changed rooms).
2. Integrated mobile manipulation and dexterity.
3. Reliable manipulation of ordinary objects.
4. Realistic deformable-object (laundry) manipulation.
5. Perception, autonomous execution and recovery.
6. Physical buildability and affordability.

Avoid component-level optimization until an integrated whole-robot result
shows it matters.

## Hard constraints

- Work only in this checkout (the repository root that contains this file).
  **Never modify** the paused Codex checkout, the separate directory listed in
  `.local/external.json` (it is only read for disk accounting).
- Branch `fable-development` only. The only authorized push is
  `git push origin HEAD:refs/heads/fable-development` to
  `https://github.com/Gaelium/humanoid.git`. Verify `git remote get-url --push
  origin` before every push. Never push to or merge into `main`. Never move or
  delete `codex-checkpoint-01`. Never rewrite history, never force-push.
- Simulation and design only. No purchases, no physical hardware operation, no
  paid compute, no uploads of private data, no irreversible external actions
  without explicit owner authorization.
- Preserve the OS: isolated project environments only (`.venv`, `.local/gpu`,
  ...). Ask before touching drivers, kernel settings, global packages or
  system-wide configuration.
- Storage: combined project budget 80 GB normal, 100 GB soft maximum,
  including the paused Codex tree (about 18.8 GB, declared in
  `.local/external.json`). Check `python -m robot.storage` before bulk work.
- Keep private data, videos, numeric dumps, caches and binaries local (see
  `.gitignore`). Git tracks source, tests, designs, locks, compact sanitized
  results and manifests.
- Preserve the historical record byte-for-byte: do not edit or regenerate the
  Codex files under `evidence/`, `scenes/`, `paper/`, `video/`, or the
  historical status documents. New work goes in new, separately named files.

## Experimental rigor

- Keep four evaluations separate and labeled: **M** mechanical capability with
  accurate scene state; **E** control under realistic execution limits
  (delay, loss, quantization, no privileged dynamics); **A** autonomy from
  deployable observations only; **P** physical validation (none exists yet).
- Distinguish completion from partial progress, assisted performance and
  numerical artifacts. A reach check, a contact trial, a complete sequence and
  a physical result are different claims.
- Matched regression first: the 1,500 frozen G7 requests
  (`scenes/homesone.json` .. `homesfive.json`) with the unchanged scorer are
  the public regression set. They have been inspected and are **development
  data** for this line. Any generalization claim needs fresh, previously
  unseen scenarios frozen *after* development (new seeds, new room families),
  at least 100 requests per task.
- Controlled comparisons: change one thing at a time where feasible
  (controller-only, hardware-only, combined). Keep the original controller on
  the original hardware as the control. Report gains *and* losses.
- Record every attempt, including failures, refusals, rejected approaches,
  interventions, compute cost and uncertainty (Wilson or bootstrap intervals).
- Never tune on held-out results. Declare protocol before running.
- Do not accept visual realism as evidence for cloth. Require numerical
  convergence (mesh, timestep) and comparison with physical reference data.

## Naming convention

All new experiment batches, scenes and evidence produced by this line use the
prefix **`fx`** (for example `fxplan01`), and new source lives under
`fable/` (Python package) with documents `FABLE_*.md`. Historical Codex batch
names are never reused or resumed from this line.

## Environments and commands

```bash
# native (CPython 3.10, MuJoCo 3.3.7): run from the repository root
source scripts/env.sh
python -m robot.storage                 # disk budget incl. external tree
python -m scripts.check_cpu --workers 6 # 570 inherited unit tests
python -m scripts.verify --tracked      # audit of the frozen Codex evidence
python -m robot.run replay homesone-0302-004ce36b   # exact historical replay

# accelerated (CPython 3.12, Warp 1.20.1+cu12, MuJoCo Warp 4.1.0, Newton 1.9.0)
source scripts/gpu-env.sh
"$GPU_PYTHON" -m unittest accelerated.checks
bash scripts/gpu-run.sh replay flexhost-0000-0860e7ca
```

```bash
# Fable line (native environment)
python -m unittest discover -s fable/tests -t .          # Fable unit tests
python -m fable.g7 --batch fxNAME --tasks cup,mug --modes M,E --workers 12
python -m fable.compare fxNAME -v                        # paired with frozen Codex rows
python -m fable.compare fxNAME --export                  # compact tracked record in fable/evidence/
python -m fable.report fxNAME                            # markdown tables for FABLE_COMPARISON.md
python -m fable.clip cup room 12420002 E                 # footage to .local/fable/clips/
python -m fable.g7 --batch fxNAME --controller codex --cohort fxpilot01   # unchanged Codex controller, frozen cohort
python -m fable.cost --write                             # regenerate the tables of FABLE_COST.md from fable/design/bom.json
python -m fable.screen fxdev06 fxhw-flatmixed-02         # plan-only screens against an executed reference batch
```

`fable.g7` copies `fable/` beside the batch and runs the copy, so sources may
be edited while a batch runs, but a batch name is never reused after a code
change. `--options '{"variant":"flatfore"}'` selects a hardware variant from
`fable/hardware.py`; `"plan_only":true` screens planning coverage without
dynamics. `--source fxOLD` reuses the frozen source of an earlier batch, so
that the batches of one study share one code digest. `--controller codex`
runs the unchanged checkpoint controller as the matched control (also on a
hardware variant: the hardware-only cell). Rows stay under
`.local/fable/runs/`; only compact summaries are tracked (`fable/evidence/`).
Engineers' working notes stay local in `.local/fable/notes/`.

Baseline reproduction for this line is scripted in
`.local/baseline-repro.sh` (local) and summarized in `FABLE_EXPERIMENTS.md`.
GPU work: one device worker at a time, keep about 1.3 GB VRAM free, abort at
85 °C, record utilization and thermal events with each run.

## Documents maintained by this line

| File | Purpose |
|---|---|
| `CLAUDE.md` | Objectives, constraints, priorities, procedures (this file). |
| `FABLE_STATUS.md` | Chronological progress, current best design, next steps, storage. |
| `FABLE_ARCHITECTURE.md` | Independent architectural review, design decisions and rationale. |
| `FABLE_EXPERIMENTS.md` | Protocols, batches, results, failures, rejected approaches, compute. |
| `FABLE_COMPARISON.md` | Matched comparisons against `codex-checkpoint-01`. |
| `FABLE_COST.md` | Independent cost and buildability review; tables generated from `fable/design/bom.json`. |

Update the first five at every substantial milestone, then commit and push the
tested milestone. Commit messages end with the co-author line required by the
session. Leave a clean, resumable tree whenever stopping.

## Working procedure

1. Reproduce before changing: tests, audits and sampled replays must match.
2. State the hypothesis, the decisive experiment and the stopping rule in
   `FABLE_EXPERIMENTS.md` before a batch.
3. Implement under `fable/` with tests under `fable/tests/`. Reuse the
   inherited scorer (`robot/home.py` `Task`, `robot/monitor.py` `Monitor`)
   unchanged for matched comparisons; document any necessary adaptation.
4. Run development batches, inspect failures individually, keep representative
   continuous footage of successes and failures under `.local/fable/clips/`.
5. Compare with the Codex checkpoint under equivalent conditions and record
   the result in `FABLE_COMPARISON.md`.
6. Commit, verify the push destination, push to `fable-development`.
