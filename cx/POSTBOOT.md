# cxthermal22 · Isolated requalification after the 17 December restart

## Stopped 17 December at 20:28 UTC

The first ten-minute screen passed. The original J sink pilot completed
once. **Do not run that pilot again.** The next isolated 14-request
launch ended on the 87 °C sample during scheduled rest. Its worker
read 48 °C. Physical throttle counts also advanced between admission
and the post-stop observation. Their precise timing and cause are
unknown. The entire trial failed. The interrupted D mug has a start
only. Preserve 172 of 300 terminal results and the original queue.

Review the [interruption record](results/cxthermal22_stop.json) against
the preserved local files, using the native interpreter and light guard.

```bash
(
  source .local/cx-env.sh
  taskset -c 22 python -B -s -m robot.storage --gb .8 \
    taskset -c 28 nice -n 15 python -B -s -m cx.verify_epoch cx.epoch_receipt
)
```

Before a new trial inspect host activity, sensors, counter changes and
leases outside the restricted environment. Obtain a fresh idle screen.
The stopped directory can never supply admission. Preserve the D start
and verify its original request on continuation. The pilot is tied to
this boot. A subsequent boot requires a fresh admission design that
keeps all completed requests intact. No CUDA or EGL work ran here.
Keep [integrated transfers](ISOLATED_JOIN.md) first after CPU clearance.
Keep concurrency off pending separate sustained CPU and GPU evidence.

Use the [incident record](REBOOT.md) and the private restart instructions
in the owner checkout. The previous public controller, workers, clocks,
pace promotions and thermal clearance ended. Keep each observation,
including rejected runs, on its own timeline. A pilot, a passive sample,
a GPU allocation or a minute borrowed from another launch cannot qualify
concurrent work.

## Admission and native procedure

1. Inspect both projects' locks, storage, workers, service activity,
   package and per-core sensors, throttle counters, topology and actual
   device availability. Keep all original stops. Record any limitations
   in host visibility. Run the 600 s idle probe in the reboot handoff.
   Inspect its original summary and `python -B -s -m cx.thermal_epoch TRACE.jsonl`.
   The latter also checks coverage, topology, sibling counts, all reported
   sensors, observer cost and other CPU load. A later counter change
   invalidates this admission. Use only a current-boot trace.
2. For the single pending sink request run the pilot below once. This adds
   a witness on CPU 22 and holds both accelerator and companion locks.
   The child is the original one-request `cx.cool --light` command on
   CPU 28, nice 15, MuJoCo 3.3.7. Inspect its log, new launch UUID,
   saved start, same request, result and all previous hashes. No
   sustained claim. Never repeat a terminal take.
3. After reviewing the pilot, run a bounded continuation under the same
   light guard. The first longer step is 14 pending requests, completing
   three matched groups including the pilot if uninterrupted. Keep the
   frozen room source, single writer, order, storage, 1:7 duty, CPU 28,
   load, maintenance, counter checks and warm/hold thresholds. A separate
   meter observes every poll and ends the attempt for review at 85 °C
   package or 76 °C worker. Every launch holds the CPU, accelerator and
   companion leases exclusively. No companion can attach.

```bash
source .local/cx-env.sh
# Use the fresh idle file basename printed by cx.heat_probe.
taskset -c 22 python -B -s -m robot.storage --gb 2.2 \
  taskset -c 22 python -B -s -m cx.epoch_pilot "$trace"
# Review first. The next command requires a separate admission.
taskset -c 22 python -B -s -m robot.storage --gb 2.2 \
  taskset -c 28 nice -n 15 python -B -s -m cx.epoch_native "$trace" 14
```

Store original records and UUIDs in `.local/cxjobs/cxthermal22`. Primary
qualification needs at least 30 contiguous minutes between the first
actual request start and final finish. Check the elapsed clock against
UTC, gaps ≤1 s, useful work throughout, and full-run peaks including
setup. Integrate measured time at each reading until its successor,
splitting intervals at minute boundaries. Include scheduled rests.
Use the preceding state for elapsed run time. Never count transitions
as equal observations. Check each complete minute and the final rolling
five minutes, with p95 ≤65 °C, package peak <85 °C, worker peak ≤68 °C
and mean other load ≤1.25 cores. Inspect all interruptions.

## Device and control

Use a fresh shell for the NVIDIA preflight. Require a real CUDA and EGL
probe, stable counters and exclusive guarded GPU physics with measured
activity. Sustain a separate ≥30 min and retain the additional ≤67 °C
and ≥3,072 MiB requirements. Keep the full [device safeguards](GPU.md).
If device nodes or NVML are absent, leave GPU operation and all
concurrency disabled.

The [mixed reader](garment_epoch.py) retains the old clock only for
the three historical attempts. It checks each additional isolated
header against its own device CSV, replay count and blocking wait.
Use `prefix` for an independent numerical verification of the 22 blocks
before any continuation, and `long0 grip` for the attempt ledger.
The former adds a separate local receipt after the chain and historical
launches agree. Both leave the originals in place. Run the following
commands in the original root and inspect each result separately.

```bash
# A native supervisor invokes the original device launcher in a fresh shell.
taskset -c 22 nice -n 19 .venv/bin/python -B -s -m cx.epoch_probe "$trace"
# Numerical readback in the existing modern interpreter, with CUDA off.
(
  source scripts/gpu-env.sh
  export CUDA_VISIBLE_DEVICES="" MUJOCO_GL=disable TMPDIR="$PWD/.local/cxcloth"
  taskset -c 22 python -B -s -m robot.storage --gb .8 \
    taskset -c 28 nice -n 15 "$GPU_PYTHON" -B -s -m cx.verify_epoch cx.garment_epoch prefix
)
# Only with a verified probe ID and the matching prefix receipt.
bash cx/isolated_device.sh "$probe" grip long0
```

The [isolated guard](isolated_device.py) acquires all three exclusive
locks. It requires the named probe on this boot, identical throttle
counts, preflight at ≤60 °C with ≥5,376 MiB free, five cool minutes,
CPU 24 and 26, 1:7 wall **and** measured feeder budgets, the same
blocking wait and all prior service, load, device and host stops.
Stop also for hardware thermal slowdown, a measurement gap, a lost
lease, package ≥85 °C, either CPU lane ≥76 °C, GPU ≥74 °C, or free
memory <2,304 MiB. Preserve the absolute device limits and stage
timeouts. Keep the original numerical registration and all prior
attempt costs. Review every interruption before a new decision.

Run the same CPU-only readback with `cx.device_evidence "$physics"`
in place of `cx.garment_epoch prefix` after the worker exits. Match
the supervisor and device clocks poll for poll. Require utilization,
device allocation, unsuspended time and continuous fresh exchanges.
Time the first new step through the final milestone. Count repeated
setup and reconstruction only in total time and thermal exposure.
Keep stages separate even if the first duration falls short. Verify
the original CPU frame, score and chain audit against the matching
mixed jobs and numerical report using `cxcloth.transfer_table.check`
before advancing. Follow the immutable order in [the motion
protocol](../cxcloth/protocol15.md). No higher pace, carry result,
concurrent admission or physical qualification follows from a probe,
a short interval or a partial Grip result.
