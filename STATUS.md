# Project status · 2026-12-12 UTC

Start with [the specification](Household_Robot_Codex.md). Fresh checkout at
c2e448b, verified origin Gaelium/humanoid and live default branch main.
No previous experiments or hardware. No design frozen yet.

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

Next is a headless floor stroke with privileged state and finite contact.
Record failures and refine the reference before inferring mechanical limits.
See [coverage](design/coverage.md), [protocol](paper/experiments.md) and
[evidence](evidence/index.md). No physical trials or purchases.
