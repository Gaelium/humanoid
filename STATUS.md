# Project status · 2026-12-12 UTC

Start with [the specification](Household_Robot_Codex.md). Fresh checkout at
c2e448b, verified origin Gaelium/humanoid and live default branch main.
No pre-existing experiments or hardware. Latest milestone below.

## Workbench

Ubuntu 22.04.5, Linux 6.8, i9-14900HX (24 cores, 32 threads), 31 GiB RAM,
RTX 4070 Laptop (driver 560.35.05, 8188 MiB total, 7174 MiB free at probe,
compute capability 8.9). Sandbox has no GPU device. CPU MuJoCo 3.3.7,
CPython 3.10.12. Setup instructions in [README](README.md).

Initial allocated 0.000254 GB. After installation 0.457 GB observed,
peak sampled 0.457 GB, normal room 79.543 GB, soft room 99.543 GB,
315.98 GB free on one drive. Largest category .venv 0.456 GB. No cleanup.
Next pilot reserves 0.05 GB. Four tests passed (ledger and storage), including two
processes and simulated thresholds.

The first milestone covers a headless floor stroke with privileged state.
Record failures and refine the reference before inferring mechanical limits.
See [coverage](design/coverage.md), [protocol](paper/experiments.md) and
[evidence](evidence/index.md). No physical trials or purchases.

## M1 · vacuum contact and reversal

Best provisional motion uses Twin, paired linked fingers and coordinated
drive. No architecture selected. The free-tool stroke runs with 1 ms physics
on the CPU. [Results](evidence/floor.md), [F1](evidence/figures/vacuum.svg),
[model](design/floor.md), [footage](video/edit.md). Synthetic assumptions only.

* In 42 matched cells per jaw mechanism, independent slides passed 0 and
  linked slides passed 8. These counts include deliberately excessive loads.
  With linked slides the Twin single-hand, two-hand and coordinated nominal
  force maxima among tested points were 2, 5 and 10 N. The Aha reconstruction
  only passed at 2 N with two hands. Replacing the grip alone did not fix
  overloads. At 15 N the coordinated roll RMS exceeded its assumed limit
  by 23%. At 40 N wheel slip reached 111 mm and tip reserve fell to 2.5 mm.
* The 10 N pass failed in one of six contact/timestep settings. Even 2 N
  bounced on the stiffest edge. Re-test with controlled downward bias and
  broader hand spacing. Test Swiffer swivel and wet drag next. Still need
  acquisition, switch, whole chores, hardware comparisons and validation.
* 144 scored development runs, 5 separate recorded repeats. No exclusions.
  Three replays exact, five original clips and 48.5 s rough cut verified.
  Six unit tests pass. Eight-worker sweeps ran at 3.88–12.67 attempts/s
  (up to 78 MiB peak per worker). Up to 401 MiB per rendering worker.
* 0.468 GB sampled current and peak, 79.532 GB normal room and 99.532 GB soft
  room. 314.81 GB free. .venv 0.456 GB, .local 0.011 GB. No cleanup.
  Pilot movie 0.64 MB and CSV 24 kB, headless record under 3 kB.
  Next 200-cell sweep budget 0.056 GB including temporary copies.
