# F36s · placing one free sheet on another

The [64.4 second cut](stackmotor.json) keeps all three
recordings, including the direct guide speed failure.
Both powered attempts clear the original checks. Neither
repeats the earlier trajectory exactly. Preserve the recorded
files as distinct attempts on the same prepared starts.

## Setup

Two flat 160 × 280 mm pieces lie 190 mm apart on the same
uninterrupted horizontal surface. Two 155 mm hands approach
from above using the 44 mm stepped end with 36 mm opening.
At contact, finger motion and both sheets respond to forces.
Use the prescribed wrist motion and scene state from
[F36i](twohands.md), 10 mm grid, order two pressure and
48 kHz. The powered versions use Staged and local timing.
The receiving sheet stays on the table. Pile separation,
garment handling and a continuous fold to stack are open.

| Cut (s) | Source | Peak speed (mm/s) | Tracked shift (mm) | Hold clearance (mm) | Final center (mm) | Area (%) | Lower drift (mm) | Result |
|---|---|---:|---:|---:|---:|---:|---:|---|
| 5.0–19.8 | GUIDE | 43.39 | 11.26 | 61.97 | 0.3999 | 99.758 | 0.06019 | Fail |
| 24.8–39.6 | M1 | 22.81 | 7.20 | 65.52 | 0.1444 | 99.950 | 0.00095 | Pass |
| 44.6–59.4 | M6 | 22.44 | 7.22 | 65.36 | 0.0457 | 100.000 | 0.00152 | Pass |

Peak is the faster slide, checked separately from the
powered shaft. Tracked shift is the larger hand's peak
90th percentile material displacement during initial lift.
Area is the common projected area divided by nominal sheet
area. Every overlapping sampled pixel has the placed material
above the receiving surface by at least 1.5 mm. The lower
piece moves upward by at most 1.019 mm. All runs finish
with zero grip force and ≥116 mm retreat. The lower sheet
never registers hand force. The finest overlay grid here
is 0.5 mm. Submillimeter numerical offsets are diagnostic
and cannot predict physical alignment to that precision.

## What repeated

Each input, asset digest, event list and outcome matches
its parent. Code revisions differ. Only the guide matches
all common metrics including the sampled-state hash.
Use the same tolerance check as the earlier stack films.
Maximum changes are 0.139 mm center error, 0.230 percentage
points of area and 0.030 mm tracked motion. Keep the
pending mesh, pressure, drive and timing comparison separate.

| Recording | Original | Common fields changed | Trace equal | Within tolerance |
|---|---|---:|---|---|
| `stackmotor-0000-55257119` | `twohands-0018-0d6ddf82` | 0 | True | True |
| `stackmotor-0001-233591b8` | `twohands-0019-2b440fdf` | 41 | False | True |
| `stackmotor-0002-409bddd1` | `twohands-0020-09a9a887` | 36 | False | True |

## Footage

The original 20 Hz view shows the relative center distance.
The cut adds lower center displacement and the greatest
vertical change on the receiving sheet at the indicated
10 Hz sample. Negative heights show settling. The added
status refers to each completed run. The last image is at
14.75 s. The final metrics use 14.78 s. The manifest lists
the original clips, timing, traces, hashes and cut path.
All videos stay local. If the recordings are available,
use `python -m scripts.motor_cut` to reconstruct the cut
and `python -m scripts.stack_records` for these tables.
An exact-source simulation replay is a new measurement.
Keep it separate from the original film.

## Device measurements

3 CUDA trials on NVIDIA GeForce RTX 4070 Laptop GPU, each with device-resident
states, nonzero compute-process allocation and CUDA event timing.
Across 3,529 readings the device averaged 66.3% utilization.
Maxima were 99%, 62 °C, 31.5 W and 469 MiB for the process.
The whole device used up to 1115 MiB. Host worker peak was
851.6 MiB. The driver reported
3 software and 0 hardware thermal samples.
Recorded guard waits totaled 0.1 s.
Process and board peaks are sampled. Utilization includes other clients.
Timing excludes setup and includes synchronization and pacing.
CPU evaluations ran concurrently on this laptop. Rates are
indicative of this workload. [Environment and limits](../accelerated/README.md).

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [stackmotor](configs/stackmotor.json) | [1](runs/stackmotor.0000.jsonl) | 3 | 2 | 0 | 0 |
