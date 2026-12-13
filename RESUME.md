# Resume from codex-checkpoint-01

**Paused by the owner on 13 December 2026.** Do not schedule work
or launch experiments until asked to resume. The owner will prepare
an independent checkout and development branch for another agent.
This handoff created neither. The named Git tag identifies the
verified baseline without guessing where a moving branch points.

## Read first

1. [Engineering specification](Household_Robot_Codex.md), including
   its amendments. The goal is general-purpose manipulation in ordinary
   homes. Chores exercise that capability.
2. [Current status](STATUS.md), starting with the final entry, then
   [engineering handoff](ENGINEERING_HANDOFF.md) for architecture,
   hardware and cost decisions.
3. [Benchmarks](BENCHMARKS.md), [local installation and artifacts](LOCAL_ARTIFACTS.md)
   and [unresolved decisions](OPEN_QUESTIONS.md). The historical
   [protocol](paper/experiments.md), [claims](evidence/index.md)
   and [film plan](video/storyboard.md) are part of the record.

## Checkpoint inventory

- **No active experiments or outstanding started requests.** All
  simulation workers exited. No project reservations, live worker locks,
  pending evidence markers or GPU compute contexts remained at the
  shutdown check. The two final `flexresume` attempts completed. No
  simulation restart is required to finish this development period.
- [The frozen ledger](evidence/checkpoint_01.json) covers **51,606**
  records in 1,140 shards, 631 configurations and 319 distinct controller
  revisions. It includes 41,999 raw passes, 8,823 raw failures and 784
  interruption markers. These totals include controls and repeat films.
  Use study denominators and additional gates in [BENCHMARKS](BENCHMARKS.md).
- Eight snapshots, 105,335,516 bytes, were independently copied into
  `.local/checkpoints/codex-checkpoint-01/` and verified against source
  attempts. All eight are for terminal cases. Keep them archived. The
  [26 unstarted inputs](evidence/paused.json) represent 446 requests
  and have no outcomes. See the list below before selecting any further
  work. Do not replay the entire scheduled history on startup.
- At the checkpoint, 570 native tests passed with none skipped and 49
  isolated checks passed. The selected originals and edits contain
  19,779 fully decoded frames. `python -m scripts.watch_checkpoint`
  builds [the offline viewing guide](LOCAL_ARTIFACTS.md#viewing-and-regenerating-footage)
  at `.local/checkpoint-01.html`. Start with the kitchen sequence and
  the G7 cup hitting an overhead unit at 6.57 seconds. A fresh checkout
  can regenerate individual replays without the private working files.
- The first archival readback exposed a duplicated metadata field during
  comparison. The verifier now reconstructs the linkage from the ledger,
  checks it against the saved record and has a regression test. The
  original frozen metadata and state payloads were unchanged.

## Recover the precise starting point

Use the original full-history checkout for the owner's later Codex
resumption. Leave the other line of work independent. Check that
`origin` still names `https://github.com/Gaelium/humanoid.git` before
communicating with it. Inspect any local changes and preserve them.

```bash
git status --short --branch
git rev-parse --show-toplevel
git remote get-url --push --all origin
git rev-parse --is-shallow-repository
git fsck --connectivity-only --no-dangling
git fetch origin --tags
git ls-remote --symref origin HEAD
git ls-remote origin refs/tags/codex-checkpoint-01 'refs/tags/codex-checkpoint-01^{}'
git show --no-patch --format=fuller codex-checkpoint-01
base=$(git rev-parse --verify 'codex-checkpoint-01^{commit}')
git log -1 --oneline "$base"
git diff --stat "$base" HEAD
git diff --stat "$base" origin/main
```

Match the **peeled** remote commit with `$base`. For a baseline
reproduction the local HEAD should match that commit. If it moved,
preserve newer work, inspect the divergence and isolate the baseline
before running its tests. In a clean original checkout, if a detached
baseline is needed for read-only reproduction, use
`git switch --detach 'codex-checkpoint-01^{commit}'`. Record the
original branch first and return with `git switch -` after checking
that the test left a clean tracked tree. Do not make development
commits in detached state. Never reset a newer branch to the tag.

On the original laptop the environments are under `.venv` and
`.local`. On a fresh installation follow the
[setup procedure](LOCAL_ARTIFACTS.md). Include the other paused
project directory in disk accounting. Run only one scheduler at a
time. The following commands reproduce the **checkpoint**, before
any new work.

```bash
source scripts/env.sh
python -m robot.storage
python -m scripts.history_audit
python -m scripts.paused
python -m scripts.pause_state --idle
python -m scripts.check_cpu --workers 4
python -m scripts.verify --tracked
python -m scripts.compare_homes evidence > .local/resume-self.csv
python -m robot.run replay homesone-0301-af1d10a3
python -m robot.run replay homesone-0302-004ce36b
python -m robot.run replay homesone-0308-51e5c2c9
python -m robot.run replay twintray-0002-471482f0
python -m robot.run replay readback-0025-498e4967
python -m robot.run replay bumpseek-0029-c071635c
```

Only with all originals on the laptop, add

```bash
python -m scripts.pause_state --idle --local
python -m scripts.verify --tracked --media
```

For isolated solver checks, after installing the accelerated lock

```bash
source scripts/gpu-env.sh
"$GPU_PYTHON" -m unittest accelerated.checks
bash scripts/gpu-run.sh replay flexhost-0000-0860e7ca
```

For CUDA checks use the [device procedure](LOCAL_ARTIFACTS.md)
outside a sandbox that hides NVIDIA devices. Known small numeric
differences on unordered GPUs are documented in
[F18](evidence/compute.md). Preserve the refusal or mismatch.
Do not change the archived score.

## Reference machine and immediate risks

The last rigid transfer reference is `outboard155`, a differential
base with two independent lifts, two 365 mm links per side, remote
yaw, three geared wrist axes, lowered return and linked, staged
parallel jaws with R2 ends. The fingers start open and the vehicle
moves to a selected stop. The vision experiments add a depth package
to the right post. The shell comparison retains the entire mobile
machine with R8 and R2 alternatives. Read
[the integrated source map](ENGINEERING_HANDOFF.md) before using
older `twin` or `packed155` inputs.

- [G7](evidence/unseen.md) is complete. All five blocks retain
  exactly 600 terminal attempts and no unresolved request. M reached
  872/1,500, E 869/1,500. The E totals are 345 familiar, 336 with a new
  article, 94 with a new room and 94 with both changes, each per 375.
  E had 73 missing commands, 462 predicted conflicts, 91 action misses
  and five load exclusions. New rooms account for all 535 search and
  clearance failures. All 22 E collisions at nonnegative gaps occurred
  despite the 4 mm screen. Nineteen were handoffs. The 20 ms event
  allows two brief cupboard contacts. Count every disallowed touch
  and E falls to 867. Use these cases for regression only.
- Nominal G6 succeeded on 14/15, varied on 49/60 with known scene.
  Both-arm coordination includes drawer, transfer and bin motions.
  The continuous kitchen sequence is one prepared layout.
- G8 came to 60/75 from a fitted frame with inferred sides versus
  63/75 known E. Adding a 20 ms observation delay raised one peak by
  5.467 N. The cup can fail before an empty-grasp alert. G9 one retry
  gave 7/9. A parked look gave 9/9 in reused disturbances, but two
  computations exceeded the allocated second. New post-park motion
  and an actual stop remain untested.
- [G3b–d](evidence/coupled.md) used real contact in simulation on
  uninterrupted surfaces. The coupled robot held 9/10 nominal singles
  and failed all four pile attempts. The corrected native model failed
  all six, including both completed `flexresume` cases. Both these cases
  have a final saved state at step 71,600 and a terminal result at
  71,720. Do not restart them from those files. The R2 towel decision reversed between
  4 mm and 2 mm local pitch. The two pile films show pad-to-pad contact
  at 11.44 s. Check actual settled surface height, compliance, friction
  and sensor access. Material and force convergence are insufficient for
  selecting a hand. The 1 mm work in G3a uses separate guided controls.
- Station assists and marked handles, a constrained wash, guided
  folds, solver controls and ordinary unsupported actions answer
  different questions. No physical qualification, actual tool
  measurement, safety rating or purchase has occurred.

## First decisions when the owner resumes development

1. Reproduce the paired baseline and inspect both the overhead strike at
   6.57 s in `homesone-0302-004ce36b` and the unpredicted handoff
   contact in `homesone-0401-3d4a1175`. Inspect the [nine continuous
   examples](evidence/unseenfilm.json). The [local guide](LOCAL_ARTIFACTS.md)
   covers unavailable video and the distinction between raw and final credit.
2. Compare a feasible base reorientation and a low approach on the same
   hardware with a change in arm or housing geometry under the same
   scene. Include the full path, other arm, payload and retreat. Keep
   successful actions as controls. Test known geometry before vision,
   then introduce perception, latency and movement after the last view.
   The old clearance check samples selected pairs at up to 75 ms gaps.
   It does not test arm against arm. Preserve its historical scores.
3. Keep the passive [surface kit](hardware/surface.md) ready for an
   owner-authorized contact test. Decide whether height and layer motion
   matter more than radius before another tip study. Maintain separate
   contact and alignment criteria for folding and stacking. Freeze new
   homes and objects only after selecting a candidate on development
   evidence.
4. Keep the end-to-end chores, unassisted use, build cost and protection
   requirements active. The costed camera option is about $2,778 before
   a possible relay, with important parts and installation assumptions
   unverified. No powered hardware, purchases or household use have been
   authorized. Recheck the independent work before choosing new investment.

## Experimental continuity

The [registered input inventory](evidence/paused.json) lists exact
remaining indices for named studies. The [snapshot manifest](evidence/checkpoint_01.json)
binds the frozen ledger and optional **local** numeric files.
The historical baseline check in `scripts.pause_state` intentionally
detects subsequent changes to the experiment record. Use it on the
tagged baseline. Never rewrite that manifest on another branch.

A named run resumes through the locked runner. It reconstructs
the original controller, packs pending markers, retains any completed
cases, and gives a new attempt its parent. Do not add `--dev` to a
real continuation. Use `--dev` for a scratch run under current code.
Do not request a superseded name. The original `flexpickup` keeps
its four previous single-item results. `flexresume` takes responsibility
for the last two indices. `flexplane` separately repeats the singles
with corrected contact dimensions. The same distinction holds for
`joinfilm` and `joinmesh`. The latter retains the first sock film
and supplies the R8 towel film. `sockpair` replaces `socklink`,
and `towelband` replaces `towelfine`. Preserve interrupted takes, including
partial films. Never count interruptions as new requests.

Only after selecting a registered study for a new development period,
review its frozen cases and protocol. For example, the G3e moving-arm
half-fold hypotheses remain registered. The following are the exact
future commands for those two GPU blocks, **not** part of startup.

```bash
source scripts/env.sh
python -m robot.storage
cat scenes/turncloth.json scenes/turnband.json
bash scripts/gpu-run.sh batch turncloth --workers 1
bash scripts/gpu-run.sh batch turnband --workers 1
```

Review all new rows including failures. After intentionally resuming
any batch in `paused.json`, `python -m scripts.paused --refresh`
recomputes **only** those entries, removing completed ones and
retaining exact missing indices. Inspect that diff. For a new revision
use a new name, retain the original protocol and results and reserve
fresh tests. Repeat the audit and update the story, paper and status.
The presence of a frozen scene is never an instruction to run the
entire backlog.

### Frozen backlog at the pause

The 15 scene definitions with no frozen configuration are `catchpilot`,
`contacts`, `fabricmini`, `facepilot`, `fillet`, `halfpilot`, `hangfit`,
`pilot`, `pinchcpu`, `pinchpilot`, `reachpad`, `rollercpu`, `shellpilot`,
`sink` and `slotpreview`. They include prototypes. They are not
evidence of a pending scheduled experiment. Earlier scratch records
remain local and separate.

There are 26 unstarted accelerated inputs covering 446 requests. The
machine-readable list gives the ordered missing indices and digest
of every batch. These are stored proposals, without trial outcomes.
Prefer integrated tests or passive discriminators to reopening old
parameter searches.

| Original focus | Input names |
|---|---|
| Moving-arm half fold and single article | `turncloth`, `turnband`, `towelwide` |
| Shell contact controls | `catchstep`, `hemcheck`, `nosebrake`, `nosedrag`, `phasegrid`, `pressrepeat`, `rackphase`, `shouldergrid` |
| Other pickup and material controls | `hemvbd`, `pinchstep`, `restcuda` |
| Spread, fold, stack or resolution | `bitegrid`, `depthcloth`, `dropchange`, `edgefactor`, `stackpower`, `stackstep`, `widefine` |
| Cut pieces | `cutcheck`, `cutdrag` |
| Proposed captures | `cutfilm`, `stackfilm`, `tipfilm` |

For **one** selected study, substitute its name for `turncloth`
in `bash scripts/gpu-run.sh batch turncloth --workers 1`. For the
originally proposed film rows include `--capture` on the first run
so a finished headless attempt is never mistaken for an original.
Check the relevant protocol, device capacity and storage first.
No automatic batch launch is installed.

## How to evaluate a separate development line later

The independent work is a reference for later evaluation. The owner
chooses where it lives. Do not guess a branch name. When a real
reference is available, review it read-only before executing its code.
The following assumes an already fetched, verified ref named in
`OTHER_REF`. It does not modify the checkout.

```bash
base=$(git rev-parse --verify 'codex-checkpoint-01^{commit}')
other=$(git rev-parse --verify "${OTHER_REF:?set to the actual reviewed ref}^{commit}")
git merge-base "$base" "$other"
git log --oneline "$base..$other"
git diff --stat "$base" "$other"
git diff "$base" "$other" -- requirements.lock accelerated/requirements.lock robot native scenes
```

Start the comparison from the tagged evidence. Establish whether
request identities, assistance, dynamics, controller information,
termination gates, effort and delivered costs changed. Reproduce
the alternative in isolation after reviewing its dependencies.
Use [the paired comparison](BENCHMARKS.md) for compatible G7 records.
If an important assumption changed, run both controls under that new
assumption before attributing a difference. Keep original records
available. Select changes individually with replay and safety regression
checks. Preserve full history for referenced experiments, including
their original commits if they are adopted. A squash or a cherry-pick
of result files alone can leave historical controller IDs unresolved.

Standing Git permission covers only the verified humanoid destination.
Inspect staged content with `python scripts/review.py`, recheck the
default branch and fetch remote changes before any authorized push.
Do not force an update or move this checkpoint tag. Do not publish
footage, raw data, caches, binaries or the unpublished manuscript.
