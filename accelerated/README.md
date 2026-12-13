# Local device experiments

Use from the checkout root after setting up the normal CPU runtime.
The default venv remains independent. Keep the notebook on its normal
firmware and cooling profile. Use a local session with permission to
access the NVIDIA compute devices. In this session the sandbox hid
the device nodes. The authorized host context worked without changing
a system package, boot setting, clock, power cap or driver.

```sh
nvidia-smi
bash scripts/gpu-setup.sh
source scripts/gpu-env.sh
python -m robot.storage --gb .5 "$GPU_PYTHON" -m accelerated.probe
bash scripts/gpu-run.sh batch flexhost --dev
bash scripts/gpu-run.sh batch flexgpu1 --dev
python -m robot.run batch flexlegacy --dev
```

The host has a single GeForce RTX 4070 Laptop GPU, compute capability
8.9 with 8,188 MiB reported. The initial query found 7,506 MiB free.
The NVIDIA driver is 560.35.05, the driver API is 12.6 and the local
nvcc is 12.6.85. The compiled smoke test evaluates and checks every
element, verifies the process allocation and asks EGL for its renderer.
If a hybrid system selects Mesa for the probe, run
`export __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json`
only in the local shell, provided the file exists.

The setup uses [uv managed Python](https://docs.astral.sh/uv/guides/install-python/)
3.12.16 and the explicit [Warp CUDA 12 wheel](https://github.com/NVIDIA/warp/releases/tag/v1.20.1)
with toolkit 12.9. This avoids the newer driver requirement of the
CUDA 13 package. The 12.6 driver executed the compiled kernels used
here. Future kernels and optional libraries still need a test on this
machine. See [Warp installation](https://nvidia.github.io/warp/stable/user_guide/installation.html).
Use `--lock` on the setup script only to deliberately regenerate the
dependency lock. The bootstrap, managed interpreter, caches and all
heavy results live under the ignored .local directory. The script
checks space, hashes wheels and checks installed requirements.

## Evidence and operating limits

Start the accelerated runner with `bash scripts/gpu-run.sh`. Run IDs
include a replay command for the appropriate environment. As in the
regular runner a published batch already present is skipped. Add
`--dev` to collect new local replicates without revising originals.
GPU simulations expect one worker with many worlds. If the device
is busy the runner exits. Keep the CPU environment for the published
3.3.7 results. The v4 CPU control runs under the accelerated lock.
Neither CPU path requires a device for numerical integration.

The runner accounts for 2 GB of JIT and temporary builds per accelerated
job. The first Warp compilation can take several minutes. Reserve
1,280 MiB of free video memory after expected growth. Pause at 82 °C,
resume at or below 77 °C and abort on readings of 85 °C or on failure
to cool. Check at bounded graph boundaries. Device samples and a CUDA
event interval include synchronization and potential idle gaps.
Power and utilization cover the whole device and may include the
desktop. Process memory uses NVML's compute list. Peaks are sampled
lower bounds. Neither the CUDA event interval nor sampled utilization
is a profiler's per-kernel active time.

[MuJoCo Warp](https://github.com/google-deepmind/mujoco_warp) and
[Newton VBD](https://newton-physics.github.io/newton/latest/solvers/vbd.html)
use [Warp](https://github.com/NVIDIA/warp) as the execution layer.
Check separate contact, convergence and performance results before
using a backend for a specific experiment.

## Physical reference

`bash scripts/fabric-data.sh` downloads and verifies the authors'
archive for local noncommercial research. Franco Coltraro, Júlia Borràs,
Maria Alberich-Carramiñana and Carme Torras, [Tracking cloth deformation](https://fcoltraro.github.io/projects/dataset/),
[dataset DOI](https://doi.org/10.5281/zenodo.14644526),
[CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/).
Keep the original archive local with its license. These recordings
cover particular flat samples. They do not describe the user's towels,
garments, laundry condition or contact surfaces.

The monitor logs [NVIDIA clocks event reasons](https://docs.nvidia.com/deploy/archive/R550/nvml-api/group__nvmlClocksEventReasons.html).
The driver reported software thermal limiting even during idle
intervals at 52 °C with about 11 W draw. Memory temperature is
unavailable. Do not infer that the thermal event is spurious or that
there is unused power headroom. Keep the driver in control. At this
flag below 70 °C, pace graph submissions to approximately 80% duty
by resting one quarter of the previous interval. At 70 °C with the
flag or when hardware thermal limiting is reported, pause. Log the
wait separately and include it in throughput. The 82/85 °C rules
apply independently. Collect device events, temperature, power and
allocation together. Never extrapolate to desktop GPUs.

After the F19e capacity batch, the monitor also carries transient
thermal, memory and telemetry faults to the next graph boundary.
The device remains under firmware control during each graph. A brief
warning between two 10 Hz reads can still escape sampling. A guard
cannot replace the manufacturer's own limits.

For clothed surfaces with the external solver, `robot.sheetfilm`
uses a headless EGL OpenGL context. The CUDA capture checks the GL
renderer before accepting frames. No external image assets, skinned
meshes or vertex interpolation are used. The shaded triangles use
area-weighted vertex normals. The fine grid, edge stripe and
front/back tint follow material coordinates. Thin lines reveal the
underlying mesh. The images represent the sheet mid-surface. Collision
radius and material thickness need separate clearance checks. CPU
graphics use Mesa when a headless EGL implementation is available.

## Material and solver verification

Run from this checkout. `bash scripts/gpu-run.sh batch facecheck`
resumes the board contact study. For marker calibration get the
verified reference above, then run the same command with
`hangerpilot`, `hangertune`, `hangergrid`, `hangerstep` and
`motioncheck` in that order. Preserve the original data split.
`fabriclab` exercises the physical coupons. `shellgrid` and
`shellcpu` exercise [independent shell checks](../evidence/coupons.md).
Use the published batch replay command for one recorded attempt.
Existing complete batches do not overwrite evidence. In the main
CPU environment run `python -m scripts.face_report` and
`python -m scripts.material_report` to regenerate the tables and figures.

The independent Warp implementation uses homogeneous flat pattern
coordinates, directional strains, a per-hinge bending energy, finite
tractions and a dissipative contact law. Background on directional
stretch and shear is in [Baraff and Witkin](https://people.csail.mit.edu/bmcutler/gaudi/baraff_witkin.pdf).
For the later layer and hand studies, the contact search considers
nonincident point–triangle and edge–edge features. See [Bridson,
Fedkiw and Anderson](https://graphics.stanford.edu/papers/cloth-sig02/).
This project uses sampled penalty contact with measured guard
distances. It does not implement their collision-free guarantee.
Use the tests and the declared displacement bounds before any
physical interpretation. All CUDA and CPU cases use the same
isolated lock. No system package or driver edits.

## Plain-table tests

After setting up the environments, use these commands for a
registered two-sheet edge acquisition and a CPU reference.
The reference repeats a single-sheet wheel case.

```sh
source scripts/env.sh
bash scripts/gpu-run.sh replay $(python -c "from robot.ledger import records;print(next(r['id'] for r in records(batch='singulate') if r['case']==9))")
bash scripts/gpu-run.sh replay catchrepeat-0000-845b877c
python -m scripts.layer_report
python -m scripts.grip_report
```

See [single and double pieces](../evidence/grip.md) and the
[layer-only calibration](../evidence/layer.md). Replays load the
recorded revision. The GPU and CPU can disagree on full triangle
clearance even with similar gross displacement.

The [guided half-fold](../evidence/free.md) uses four dynamic
fingertips and two opposed jaw drives. Programmed Cartesian palms
are screened at 200 Hz. Inspect the full contact and final state
flags. Replays are new integrations. The five filmed repeats have
a [separate agreement audit](../evidence/barefilm.json).

```sh
source scripts/env.sh
bash scripts/gpu-run.sh replay barefeed-0001-1df2e750
python -m scripts.free_report
```

### Monitored graphics with CPU rigid physics

After both environments are installed, use
`bash scripts/egl-run.sh targetfilm --workers 2` with GPU
access to generate the two original recordings of assisted
plate unload. This selects the installed NVIDIA EGL vendor
for that invocation. It does not alter the driver or global
environment. The wrapper imports only the digest-checked,
pure Python NVML binding from the GPU lock. It checks the
renderer string and process graphics allocation and uses the
project's thermal and memory limits at frame boundaries.
Require one visible NVIDIA board, one or two workers and
a CPU rigid batch with capture. Board metrics include
other clients such as simultaneous Warp cloth evaluation.
A graphics allocation does not establish CUDA physics.
The graphics record includes the active render revision.
Solver, assets and inputs still use the batch snapshot.
Omit `--nvidia` with `python -m robot.run batch … --capture`
for software EGL on a host without NVIDIA access.

For a registered `cpu_rigid` batch using MuJoCo 4.1.0 use
`bash scripts/egl-run.sh --isolated valvefilm --workers 2`.
This selects the isolated interpreter and retains the GPU
guards. For CPU fallback run `source scripts/gpu-env.sh`
then `"$GPU_PYTHON" -m robot.run batch valvefilm --workers 2 --capture`.
The original film index validates monitored graphics.
