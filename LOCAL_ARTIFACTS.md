# Local artifacts and installation

This inventory applies to `codex-checkpoint-01`. Run commands in Bash at
the root of a full checkout of `Gaelium/humanoid`. The tracked results,
scripts, scenes and **Git objects** are the inputs to an offline audit.
Historical replay imports code from those objects. Use a trusted checkout.
Both audits check ancestry. Every historical controller and graphics
revision needed by the record must be reachable from the tested HEAD.
An archive, a shallow history or a copy of just the current Python files
loses that capability. No real household images, measurements, learned
weights or saved robot state are required for the synthetic benchmark.

[Native setup](#first-session-on-another-installation) ·
[Accelerated setup](#complete-simulator-stack) ·
[Data and CAD](#additional-inputs-by-experiment) ·
[Viewing footage](#viewing-and-regenerating-footage) ·
[Disk budget](#disk-accounting-for-independent-work) ·
[Snapshot recovery](#what-travels-with-the-checkpoint)

## First session on another installation

The reference platform is Linux x86-64, Ubuntu 22.04.5, kernel 6.8,
CPython 3.10.12, i9-14900HX and about 31 GiB RAM. The native setup needs
Git, Bash, util-linux `flock`, Python 3.10 with `venv` and a working
distribution pip, a C++17 compiler and the usual Linux runtime libraries.
EGL and OpenGL matter for image generation. CPU physics needs no display.
The setup scripts download public wheels. Keep the interpreter versions
and locks fixed for this checkpoint. Obtain permission before changing
drivers, kernel settings or system packages.

```bash
git status --short --branch
git remote get-url --push --all origin
git rev-parse --is-shallow-repository
git rev-parse HEAD 'codex-checkpoint-01^{commit}'
git fsck --connectivity-only --no-dangling
df -h .
bash scripts/setup.sh
source scripts/env.sh
python -m pip check
python -m robot.storage
python -m scripts.history_audit
python -m scripts.paused
python -m scripts.check_cpu --workers 4
python -m scripts.verify --tracked
python -m robot.run replay watchdog-0278-804ec00d
python -m robot.run replay bumpseek-0029-c071635c
```

For a baseline checkout the shallow test returns `false` and the two
commit IDs match. A branch based on that tag can of course advance.
Check ancestry with `git merge-base --is-ancestor 'codex-checkpoint-01^{commit}' HEAD`.
Fetch full history and tags from the verified upstream if missing. A
different push destination needs separate authorization. The commands
above leave the working branch in place. The two replays check an older
control run and a recent failed cup recovery. A failed task can have an
exact replay. The expected final line is `Replay matches assets, outcome, events and metrics.`
Allow several minutes for the complete evidence scan. Run checks without
`-O` or `PYTHONOPTIMIZE` since they use assertions.

[setup.sh](scripts/setup.sh) seeds pip 25.2 in `.venv` and installs the
hash-locked [native stack](requirements.lock), including MuJoCo 3.3.7 and
NumPy 2.2.6. Source [env.sh](scripts/env.sh) again in each shell. It
removes Python path overrides, bounds BLAS and OpenMP threads, and
redirects caches and temporary files. The parallel runner discovers the
same native tests as `python -m unittest discover`. If a check fails,
keep the first error, the command, `git rev-parse HEAD`, lock digests and
the reported interpreter version. Never edit a frozen digest to make a
check pass.

## Complete simulator stack

The second environment supports CPU controls and CUDA. It can coexist
with the native installation. [GPU setup](scripts/gpu-setup.sh) uses the
[uv bootstrap](accelerated/bootstrap.lock), a managed CPython 3.12.16
and the [accelerated lock](accelerated/requirements.lock). Its specific
versions include MuJoCo Core and MuJoCo Warp 4.1.0, Newton 1.9.0,
Warp 1.20.1+cu12, NumPy 2.2.6 and SciPy 1.15.3. Keep the explicit CUDA 12
wheel. The scripts' `--lock` switches are for intentional dependency changes.

```bash
bash scripts/gpu-setup.sh
source scripts/gpu-env.sh
"$GPU_PYTHON" -m unittest accelerated.checks
bash scripts/gpu-run.sh replay flexhost-0000-0860e7ca
```

These checks can use CPU. A Warp startup message about a missing driver
inside a sandbox is possible. The accelerated environment must match the
entire recorded version dictionary for replay. Native replay compares the
lock and result fields. A newly resumed named batch also checks the saved
platform and package versions. Compare against the `environment` key in
its `evidence/configs` file if anything differs.

For **device** evidence, use a local shell that can access the NVIDIA
devices, driver libraries and NVML. The reference laptop has an RTX 4070
Laptop, 8,188 MiB, compute capability 8.9, driver 560.35.05 and CUDA driver
API 12.6. Local nvcc was 12.6.85. The restricted sandbox hid the device
nodes. On that host, authorized execution outside it worked without
changing the driver. A successful package import alone proves little.

```bash
source scripts/gpu-env.sh
export PYOPENGL_PLATFORM=egl
nvidia-smi --query-gpu=name,driver_version,memory.total,memory.free,temperature.gpu --format=csv
if test -f /usr/share/glvnd/egl_vendor.d/10_nvidia.json && test -c /dev/nvidia0
then
  export __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
fi
python -m robot.storage --gb 0.5 "$GPU_PYTHON" -m accelerated.probe
bash scripts/gpu-run.sh replay flexorder-0000-b6d00f03
```

Check the kernel result, device allocation and EGL renderer separately.
[F18](evidence/compute.md) recorded an exact repeat for the ordered GPU
example. Both `flexhost` and the accelerated cases can fail the physical
rest screen. For a known numerical sensitivity control, replay
`bash scripts/gpu-run.sh replay flexgpu1-0000-de5a9df1`. The faster
unordered run previously diverged by 0.0001 mm and failed the strict
metric comparison. A changed GPU, execution order, driver or compiler
can change a contact trajectory. Keep discrepancies as new evidence. [Device notes](accelerated/README.md)
explain timing and thermal event flags. Keep the single device worker,
1,280 MiB free reserve, cooling pauses and 85 °C abort. An EGL renderer
can draw CPU physics. Only a device run with CUDA evidence establishes
GPU computation. Use `python -m robot.run replay flexlegacy-0000-510f2105`
for the separate 3.3.7 baseline. Never silently substitute backends.

## Additional inputs by experiment

| Scope | Acquisition from the checkout root | Local payload and limits |
|---|---|---|
| Integrated room, perception, recovery, floor tools | Read the named scene and replay command in the run row | Synthetic geometries, images and loads are generated from code and inputs. No mesh pack or sensor bag required. |
| Cloth motion capture comparisons | `bash scripts/fabric-data.sh` | `.local/data/mocap.zip`, about 27 MiB. [Data provenance and license](accelerated/README.md#physical-reference). The script checks the whole SHA-256. Local noncommercial use under CC BY-NC-SA 4.0. Keep the archive and license together. |
| Jaw pendulum logs | `source scripts/env.sh` then `python -m robot.motor_data` | `.local/references/feetech_sts3215_12V_raw.zip`. [Source, 97 logs and fit limitations](design/pendulum.md). [Loader](robot/motor_data.py) verifies an exact 3,804,200 bytes on download and the digest on reuse. |
| Motor outline and horn | After CAD setup, `.local/cad/bin/python -m hardware.cad.vendor --fetch` | The [importer](hardware/cad/vendor.py) checks servo2 and servo3 archives under `.local/references`. Preserve the manufacturer's geometry, including its invalid solid. |
| Optional passive parts | [Surface pair](hardware/surface.md), [rack and pads](hardware/cad/README.md), [seated ends](hardware/seat.md), [strip](hardware/cad/strip.md) | Parametric code, dimensions, manifests and test templates are tracked. Regenerate local solids and drawings as needed. |
| Optional bracket calculations | [Reproduction loops](hardware/fea/README.md) | Separate Gmsh/SciPy and PyMetis environments. Run sequentially with the specified mesh sizes. Material and support assumptions remain unverified. |

The following files passed SHA-256 and ZIP integrity checks on the
source laptop. The last two are manufacturer's references. None of the
four archives belongs in Git.

| Local archive under `.local` | Bytes | SHA-256 |
|---|---:|---|
| `data/mocap.zip` | 27,372,695 | `8fa9684e75535d13816b9e1eb6496ac9dd6b428df03a6697b5ca9e0018488942` |
| `references/feetech_sts3215_12V_raw.zip` | 3,804,200 | `435ddbcbb91d98009b7cc06f41b0f87f5fef2b9aa2fffb853d2cd660744876a3` |
| `references/servo2.zip` | 172,516 | `bd034f5301ec271a77a87e8bf5f6bb9995bb3348ba728b97ae3c58dffa79dc1b` |
| `references/servo3.zip` | 566,939 | `2735561e0c1dc899b35d4740273e5340f15967028d2dd4014feed03d8175562c` |

The checksum in the tracked loader or script is authoritative. If a
download disappears, use an authorized local copy with the matching
digest or mark that replay unavailable. Do not silently substitute a
new sample. No measurements of the owner's tools or fabrics were used.
Public data agreement covers those samples only.

For the passive hand kit, after native setup run

```bash
source scripts/env.sh
bash scripts/cad-setup.sh
.local/cad/bin/python -m hardware.cad.surface_pair
python -m scripts.surface_kit
```

This uses [CadQuery 2.6.1](hardware/cad/requirements.lock). The local
archive is `.local/fit/surface/surface-kit.zip`. During the handoff
rehearsal a fresh build reproduced its 89,834 bytes and SHA-256
`6806064f1403b239095081a1c3d9f0814d4f63978bff7108cca5cdc232353845`. Inspect generated file
hashes and any manifest diff. Keep the original evidence if geometry,
timestamps or library output differ. This is a digital export. Printing,
purchases and use of physical hardware require separate permission.
All five installed environments passed their dependency consistency
checks. Only the native, accelerated and CAD environments were
installed afresh for this rehearsal. The optional analysis installation uses `bash scripts/fea-setup.sh`
and `bash scripts/fea-order.sh` with [the standard](hardware/fea/requirements.lock)
and [ordering](hardware/fea/order.lock) locks. Keep the CAD and solver
requirements separate from simulated contact packages.

## Evidence and local files

| Paths | Role | Recovery policy |
|---|---|---|
| `scenes/`, `evidence/configs/`, `evidence/runs/`, `evidence/paused.json` | Frozen inputs, ordered grids, source and lock hashes, attempt shards and unfinished index | Tracked. Use full-precision configuration through `robot.run.exact_case`. Preserve JSON key order in old scenes. |
| `evidence/*.csv`, `evidence/*.md`, `evidence/figures/` and `evidence/*.json` | Tables, interpretations, plots, manifests and edit lists | Tracked. Check [benchmark procedures](BENCHMARKS.md) for generators. A manifest is an index into originals. |
| `.local/source/` and native build cache | Historical modules reconstructed by [snapshot.py](robot/snapshot.py) and compiled helpers | Rebuilt on demand from trusted Git objects and local compiler. Never patch the cache to fix a result. |
| `.local/development/`, `.local/replays/` | Independent scratch records from `--dev` and `replay` | Ignored. Keep discrepancies with their exact source and conditions. A local run does not update a published score. |
| `evidence/pending/` | One in-flight marker per attempt, replaced atomically on completion | Ignored. Resume a stopped named batch so [ledger.py](robot/ledger.py) packs markers into bounded JSONL shards. Never erase markers or pack under a live writer. |
| `.local/progress/*.npz` | [Native flex](robot/flex_resume.py) or [coupled shell](robot/shell_resume.py) numeric checkpoint with signature, source and case identity | Local acceleration of an interrupted attempt. Preserve the file and exact name. No unpickling. Without a matching file, restart the unfinished case from its registered initial state. A leftover snapshot can belong to a finished row. The ledger decides. |
| `.local/clips/`, `.local/*.mp4` | Original movies, telemetry, sidecars, edits and clearly labeled replays | Ignored, irreplaceable as originals. Preserve partial captures separately. A replay may differ in dynamics, timing, rasterization or encoding. |
| `.local/fit/`, `.local/references/`, `.local/data/` | Generated geometry, solver files, public vendor and dataset archives | Rebuild from the corresponding guide where possible. Respect licensing. |
| `.local/draft.md`, private measurements, raw logs | Local working paper and private inputs | Keep local. Use the tracked [paper outline](paper/outline.md) and [evidence map](evidence/index.md) as the portable account. |
| `.venv/`, `.local/{bootstrap,python,gpu,cad,fea,fea-order,cache,tmp,rehearsal}/` | Per-checkout dependencies, caches and installation checks | Reinstall from locks. Never copy a live Python environment or transplant its leases to another checkout. |

### Viewing and regenerating footage

Build the offline viewing guide with `python -m scripts.watch_checkpoint`.
Open `.local/checkpoint-01.html` in a local browser. It uses only relative
paths. It shows an original when its digest matches, or a labeled replay
with matching trace and frame count when an original is absent. Otherwise
it gives the replay command for a single take or the manifest for an edit.
Run the generator again after making a replay. On the source laptop
`python -m scripts.watch_checkpoint --originals` requires the full selection.

The original guide includes 23 files and 19,779 decoded frames, with
uninterrupted trials and three edited reels. Filenames below are relative
to `.local/`. Playback starts at frame zero. Use the indicated time to
inspect the event. Align paired videos by their local clocks.

| Filename | What it shows |
|---|---|
| `clips/twinfilm-0000.mp4` | A continuous drawer, block and cup sequence. No intervening state reset. |
| `clips/unseenfilm-0000.mp4` and `clips/unseenfilm-0003.mp4` | Two independent cups. One completes and the other meets cabinetry at 6.57 s. |
| `clips/unseenfilm-0006.mp4` | The bowl appears to transfer but exceeds the measured gate during grip at 12.245 s. |
| `sight.mp4` and `retry.mp4` | Edited, matched perception and recovery comparisons. Cue the cup failure at 116.97 s in the second reel. |
| `clips/loosefilm-0000.mp4` and `clips/joinfilm-0000.mp4` | R2 floor sock, native and coupled models. Lift starts at 20.60 s. |
| `clips/joinmesh-0001.mp4` and `clips/tipmesh-0000.mp4` | R8 versus R2 on a table towel at 4 mm. The R2 case fails drift. |
| `clips/pileview-0000.mp4` and `clips/pileview-0001.mp4` | R2 then R8 on three articles. Pads meet at 11.44 s. Both fail. |

For direct playback start with `.local/twin.mp4`, `.local/sight.mp4` and
`.local/retry.mp4`. For a continuous run see
`.local/clips/twinfilm-0000.mp4`. Use the [storyboard](video/storyboard.md)
for scope and timecodes. [Twin](evidence/twinfilm.json),
[depth](evidence/sightfilm.json), [recovery](evidence/retryfilm.json)
[parked views](evidence/parkview.json), [G7](evidence/unseenfilm.json)
and [moving-arm textiles](evidence/contactfilm.json) bind the exact originals to
source runs. With all original media **and** local hardware exports
available, run `python -m scripts.verify --tracked --media`. Use the
regular `--tracked` check in a clean installation.

If originals are absent, regenerate a **replay** on an EGL-capable host.
The locked imageio-ffmpeg wheel supplies an encoder. For example

```bash
source scripts/env.sh
python -m robot.run replay twinfilm-0000-b9433445 --capture
python -m robot.run replay parkview-0000-c349bd42 --capture
python -m robot.run replay unseenfilm-0003-98ac092e --capture
```

Use a fresh local output name by checking first for existing files at
`.local/clips/<full-run-id>.{mp4,csv,json}`. A second capture of the same
ID can overwrite that replay. Original filenames use just batch and case, e.g.
`.local/clips/unseenfilm-0003.mp4`. For a CUDA take, use the
`bash scripts/gpu-run.sh replay <id> --capture` form with the
**recording** ID from the manifest. An individual source run can
have a different ID. Preserve the mode and backend. A 20 Hz frame trace and sidecar accompany the movie. Original
[edit lists](evidence/twin_cut.json) count frames with exclusive end
indices. `python -m scripts.twin_cut`, `python -m scripts.sight_cut` and
`python -m scripts.retry_cut` render the corresponding edits from original
inputs. Use them only in an isolated output area with those originals
available. Keep edited replays in a separate manifest. Preserve timing,
scope, failed attempts and replay labels.

## Disk accounting for independent work

All sizes use decimal GB unless explicitly marked. Count both project
trees and their histories, environments, downloads, caches, temporary
copies and outputs under **one** 80 GB working target and 100 GB soft
limit. In the active checkout list the absolute path of the other
paused project tree and any other disjoint project-only directories as
a JSON array in ignored `.local/external.json`. Do not add parent
directories containing unrelated files, nest two roots, or follow links
as a substitute for counting files. Check `python -m robot.storage` and
free bytes on each drive. Each checkout has its own writer lock. Keep
only one checkout actively scheduling jobs, and recheck when switching.

For custom operations reserve projected peak growth, including temporary
copies, with `python -m robot.storage --gb 0.25 --kind optional command args`
or [Budget.reserve](robot/storage.py). Size it from a pilot. The named
runner reserves its own storage. At 80 GB reduce optional output, at
90 GB keep essential evidence only and at 100 GB pause heavy writes.
Keep the extra 1 GB per writing drive required by the guard. Preserve
originals, logs behind claims, checkpoints, private files and all existing
evidence. Never run blanket cleanup commands on these directories.

## What travels with the checkpoint

The checkpoint has 631 frozen configurations, 435 classic and 196
accelerated. `scripts.history_audit` resolves 319 distinct source
revisions with 683 unique blobs in the simulation source trees.
The recorded SHA-256 values of the native and accelerated package
locks are respectively
`2dc477df532886c63efe9698d10e840c9a8512123063e69a06f7919c71590c9c`
and `07bb62f6399509f47c5cc4017c0b88ba29fd0ca89c6fbbd1b8933c1f3abf64fa`.

The [pause manifest](evidence/checkpoint_01.json) contains a SHA-256
over a canonical mapping of evidence config, attempt-shard and pause
inventory paths to their individual file hashes. It also records files
in `scenes` with **no frozen config**. They are prototypes or development
inputs. Several have scratch runs on the laptop. These are separate
from the 26 frozen inputs without scored attempts. Neither group adds
a pass or a miss.

The ledger digest is
`932ab0b476de8f7599629f2ddd967b888f51e5c3735aba2e2eac93d1fdd744e2`.
Check the tagged file itself with `sha256sum evidence/checkpoint_01.json`.
Its separate byte digest is
`3ebad4fa92d0ae39206cb16406b562360227887d4daccf3e579e6c2c7ebdf33f`.

The manifest records the solver snapshots in
`.local/checkpoints/codex-checkpoint-01/`. On the baseline, run
`python -m scripts.pause_state` without needing the local payloads.
Add `--local` only where the archived NPZs exist, and `--idle` after
workers stop. The script checks the container, inner array signature,
token, source attempt, final case identity where available and
unfinished status. Shell step counts are relative to the activation
tick. Native step counts are absolute. A null `completed` field marks
an unfinished case. All eight snapshots here have a completion ID.
The files total 105,335,516 bytes. A non-null ID means a later or matching terminal
record exists. **Do not rerun it to consume an old snapshot.**

For a genuinely unfinished case, keep the current local progress file
where it is. If recovering an archived snapshot after a loss, copy
only its verified named file into the active tree's `.local/progress/`
without overwriting a newer file. Preserve the old archive. If no
authorized copy is present, the frozen runner starts the unfinished
case from its initial state. The archive is optional for a full-history
installation. Recreate results with the published runner. Never move
credential, measurement or private directories between checkouts as
part of a software handoff.

### Installation rehearsal on the reference laptop

The handoff used plain Git exports under the ignored rehearsal directory.
They read the existing checkout's history for historical source resolution.
No independent branch, clone or alternative development checkout was
created. Public downloads were allowed for fresh isolated installations.
The native and isolated solver test collections passed, as did a new
passive CAD export. The four cost scripts recovered the stated totals.
A generator regression that dropped the G2 frame note from the base BOM
was corrected and covered by a repeatability test.

Native replays of `watchdog-0278-804ec00d`, `twintray-0002-471482f0`,
`twinrooms-0015-b6b149db`, `sightmove-0179-e4c73564`,
`sidescan-0029-c1b59e13`, `readback-0025-498e4967`, `bumpseek-0029-c071635c`
and `parkcup-0000-4acb6df0` and the v4 CPU
replay `flexhost-0000-0860e7ca` matched the original checks.
The five [G7 sample replays](BENCHMARKS.md) matched in the source checkout.
A separate clean export of `e5df93b` regenerated all five G7 detail
CSVs, the 160-row summary, report and figure byte for byte. Capturing
`unseenfilm-0003-98ac092e` there produced all 390 frames and the same
telemetry digest with no original present. The guide correctly labeled
it a replay.
A freshly rendered `parkview-0000-c349bd42` replay produced all
480 frames and the same trace SHA-256 as the original, with the replay
flag set. Keep the original film checksum distinct. This is a sample
across source generations. Replaying every published motion, measuring
the actual household or physically verifying the parts was outside
the checkpoint exercise.

The freshly installed accelerated environment also verified 4,194,304
kernel values on `cuda:0` and identified the RTX 4070 Laptop EGL
renderer. NVML showed 160 MiB for the probe. The ordered GPU replay
`flexorder-0000-b6d00f03` matched its original outcome, events, assets
and metrics. On this installation the cold setup took 306.7 s, the
timed computation 9.83 s, and the entire worker about 318 s. The CUDA
interval was 9,828 ms. Sampled utilization averaged 97.2%, peak process
memory was 1,294 MiB and peak temperature was 60 °C. Two software
thermal samples and no hardware thermal samples were recorded. Those
numbers describe this replay, including the cold compilation cost.
For the primary 14 coupled trials use [their own measurements](evidence/coupled.md).
