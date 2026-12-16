"""Independent outer GPU guard. Operate on our private child group only."""
import argparse
from contextlib import ExitStack
import csv
from datetime import datetime, timezone
import fcntl
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
from uuid import uuid4

from . import cool, thermal, core_watch
from .reference import ROOT

MIB = 2**20
FREE = 1332
START_FREE = 3328
MAX_GPU = 85
TASKS = {"probe": ("accelerated.probe",),
         "depth-smoke": ("cxsense.depthbench", "smoke"),
         "depth": ("cxsense.depthbench", "run"),
         "depth-resume": ("cxsense.depthbench", "resume"),
         "ray-smoke": ("cxsense.raysmoke",),
         "ray": ("cxsense.raybench", "run"),
         "ray-resume": ("cxsense.raybench", "resume"),
         "ray-cross": ("cxsense.raycross", "modern"),
         "pair-rays-smoke": ("cxsense.paircast", "smoke"),
         "pair-rays": ("cxsense.paircast", "run"),
         "pair-rays-resume": ("cxsense.paircast", "resume"),
         "still-smoke": ("cxsense.still_study", "smoke"),
         "still": ("cxsense.still_study", "run"),
         "still-resume": ("cxsense.still_study", "resume"),
         "span-smoke": ("cxsense.span", "smoke"),
         "span": ("cxsense.span", "run"),
         "span-resume": ("cxsense.span", "resume"),
         "rolling-smoke": ("cxsense.rolling", "smoke"),
         "rolling": ("cxsense.rolling", "run"),
         "rolling-resume": ("cxsense.rolling", "resume"),
         "motion": ("cxsense.motionbench", "run"),
         "motion-resume": ("cxsense.motionbench", "resume"),
         "ik": ("cx.ik_bench", "run"),
         "ik-smoke": ("cx.ik_bench", "smoke"),
         "visibility": ("cxsense.visibility", "run"),
         "visibility-resume": ("cxsense.visibility", "resume"),
         "front-smoke": ("cxsense.front_smoke",),
         "front": ("cxsense.frontbench", "run"),
         "front-resume": ("cxsense.frontbench", "resume"),
         "blind": ("cxsense.blind", "run"),
         "blind-resume": ("cxsense.blind", "resume"),
         "reach-smoke": ("cx.reach_launch", "smoke"),
         "reach": ("cx.reach_launch", "run"),
         "reach-resume": ("cx.reach_launch", "resume"),
         "case-witnesses": ("cx.case_screen", "witnesses"),
         "case-full": ("cx.case_screen", "full"),
         "channel": ("cx.channel_screen",),
         "shroud": ("cx.shroud",),
         "edge": ("cxcloth.edge_study",),
         "rigid": ("cx.rigid", "warp"),
         "cloth-kernel": ("cxcloth.coupled_speed", "cuda"),
         "cloth-view-smoke": ("cxcloth.coupled_view", "smoke"),
         "cloth-view-angles": ("cxcloth.coupled_view", "angles"),
         "ordered": ("robot.run", "replay", "flexorder-0000-b6d00f03"),
         "parallel": ("robot.run", "replay", "flexgpu128-0000-e5c55de1")}


def cloth_tasks():
    """Expose only fixed physics cells, audited stages and exact continuation flags."""
    for cell in ("nodes2", "stagger2", "aim2", "deep2", "both2",
                 "nodes8", "stagger8", "aim8", "deep8", "both8"):
        stages = {"grip": ("--through", "grip"), "full": ("--through", "full")}
        if cell == "nodes2":
            stages["pilot"] = ("--max-blocks", "2")
        for stage, args in stages.items():
            name = f"cloth-{cell}-{stage}"
            command = ("cxcloth.coupled_study", "--cell", cell, *args)
            yield name, command
            yield name+"-resume", command+("--resume",)


TASKS.update(cloth_tasks())
TASKS["cloth-pace"] = ("cx.pace_work","cloth")
for key, command in cloth_tasks():
    if "--through" in command:
        TASKS[key.replace("cloth-", "cloth-block-")] = ("cx.cloth_wait", *command[1:])
        if not key.endswith("-resume"):
            view = key.replace("cloth-", "cloth-view-")
            TASKS[view] = ("cxcloth.coupled_view", "render", command[2], command[4], "--view", "tight")
for cell in ("coarse2", "aligned2", "dense2"):
    for stage in ("grip", "full"):
        label = f"cloth-q-{cell}-{stage}"
        command = ("cxcloth.quadrature", stage, cell)
        if stage == "grip":
            TASKS[label] = command
        TASKS[label+"-resume"] = (*command,"--resume")
for stage in ("auto1", "block1", "block2", "auto2"):
    TASKS["wait-"+stage] = ("cx.waitbench", stage)


def exclusive(path):
    if path.resolve() != path:
        raise ValueError("Redirected device lock")
    fd = path.open("a")
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BaseException:
        fd.close()
        raise
    return fd


def external_busy():
    """Inspect other project accelerator lock inodes without opening their files."""
    other = ROOT.parent/"claude"/"humanoid"/".local"
    keys = set()
    for folder in (other, other/"fable"):
        for name in ("accelerator.lock", "gpu.lock", "cuda.lock"):
            path = folder/name
            if path.is_file() and not path.is_symlink():
                s = path.stat()
                keys.add((os.major(s.st_dev), os.minor(s.st_dev), s.st_ino))
    if not keys:
        return False
    for row in Path("/proc/locks").read_text().splitlines():
        parts = row.replace("-> ", "").split()
        major, minor, inode = parts[5].split(":")
        if (int(major, 16), int(minor, 16), int(inode)) in keys:
            return True
    return False


def read(nv, dev, pid=None, *, rendering=False):
    processes = nv.nvmlDeviceGetComputeRunningProcesses(dev)
    own = [p for p in processes if p.pid == pid]
    # A graphics client can also appear in the compute process list.
    # NVML reports total process allocation on each list. Never sum both.
    worker = sum(p.usedGpuMemory for p in own)
    if rendering and pid is not None:
        graphics = nv.nvmlDeviceGetGraphicsRunningProcesses(dev)
        worker = max(worker, sum(p.usedGpuMemory for p in graphics if p.pid == pid))
    memory = nv.nvmlDeviceGetMemoryInfo(dev)
    rates = nv.nvmlDeviceGetUtilizationRates(dev)
    return dict(temp=nv.nvmlDeviceGetTemperature(dev, nv.NVML_TEMPERATURE_GPU),
                free=memory.free//MIB, worker=round(worker/MIB, 2),
                util=rates.gpu, bandwidth=rates.memory,
                power=round(nv.nvmlDeviceGetPowerUsage(dev)/1000., 2),
                foreign=len(processes)-len(own), locked=int(external_busy()))


def guard(r, initial=False):
    if r["foreign"] or r["locked"]:
        raise RuntimeError("Another GPU worker or a project GPU lock is active")
    if not 0 < r["temp"] < MAX_GPU:
        raise RuntimeError("GPU temperature guard")
    if r["free"] < (START_FREE if initial else FREE):
        raise RuntimeError("GPU memory guard")
    if initial and r["temp"] > 70:
        raise RuntimeError("Start only with a cool GPU")


def prepare():
    if len(os.sched_getaffinity(0)) != 2:
        raise RuntimeError("Pin monitor and worker to two distinct CPU lanes")
    if Path(sys.prefix) != ROOT/".local/gpu":
        raise RuntimeError("Use the isolated GPU interpreter")
    if not Path("/dev/nvidia0").is_char_device():
        raise RuntimeError("NVIDIA device nodes unavailable, use authorized host access")
    from robot.egl_guard import binding
    nv = binding()
    nv.nvmlInit()
    if nv.nvmlDeviceGetCount() != 1:
        nv.nvmlShutdown()
        raise RuntimeError("A unique physical device is required")
    return nv


def supervise(proc, nv, dev, paths, marker, out, *, rendering=False, lanes=None, paced=False, light=False,
              counters=None, load=None, meter=None):
    t0 = time.monotonic()
    cpu = cool.Control(t0)
    paced = paced or light
    pace = cool.Pace(light=light) if paced else None
    service = cool.Maintenance() if pace else None
    paused = cooling = False
    last = t0
    elapsed_rest = 0.
    n = 0
    stats = dict(peak_gpu_C=0, peak_cpu_C=0, min_free_MiB=10**6,
                 peak_worker_MiB=0, peak_activity_pct=0, peak_W=0,
                 observed_worker_samples=0, max_interval_ms=0)
    fields = ("utc", "s", "cpu", "state", "temp", "free", "worker", "util", "bandwidth",
              "power", "foreign", "locked", "core_guard", "core_worker", "throttle_guard",
              "throttle_worker", "hold")
    writer = csv.DictWriter(out, fields, lineterminator="\n")
    writer.writeheader()
    try:
        if meter is not None and (not light or counters is None or lanes is None or load is None):
            raise ValueError("Pacing experiments require all light-mode safeguards")
        while proc.poll() is None:
            r = read(nv, dev, proc.pid, rendering=rendering)
            value = thermal.read(paths)
            lane = lanes.read() if lanes else {}
            now = time.monotonic()
            dt = now-last
            elapsed_rest += dt*paused
            last = now
            stats["peak_gpu_C"] = max(r["temp"], stats["peak_gpu_C"])
            stats["peak_cpu_C"] = max(value, stats["peak_cpu_C"])
            stats["min_free_MiB"] = min(r["free"], stats["min_free_MiB"])
            stats["peak_worker_MiB"] = max(r["worker"], stats["peak_worker_MiB"])
            stats["peak_activity_pct"] = max(r["util"], stats["peak_activity_pct"])
            stats["peak_W"] = max(r["power"], stats["peak_W"])
            stats["max_interval_ms"] = max(round(dt*1.e3, 2), stats["max_interval_ms"])
            stats["observed_worker_samples"] += int(r["worker"] > 0)
            n += 1
            action = "abort"
            try:
                guard(r)
                if marker.exists() or dt > 1.:
                    raise RuntimeError("Local pause or monitoring gap")
                if lanes:
                    lanes.check(lane)
                deferred = (not paced and paused and lanes is not None and cool.ABORT <= value <= 96.
                            and dt <= .15 and max(lane["core_guard"], lane["core_worker"]) <= cool.WARM
                            and core_watch.stopped(proc.pid))
                change = cpu.update(now, max(value, lane.get("core_guard", 0.), lane.get("core_worker", 0.)),
                                    suspended_spike=deferred)
                if change == "abort":
                    raise RuntimeError("CPU temperature guard")
                if counters is not None:
                    counters.check(now)
                cooling = r["temp"] >= 81 or (cooling and r["temp"] > 74)
                if meter:
                    pace.ratio = meter.ratio
                pace_hold = pace.hold(dt, paused, value, maintenance=service.busy(now)) if pace else False
                load_hold = load.hold(now) if load is not None else False
                if meter:
                    meter.observe(now,value,lane["core_worker"],paused,load,r)
                next_pause = cooling or change == "rest" or pace_hold or load_hold
                if next_pause != paused:
                    thermal.notify(proc, signal.SIGSTOP if next_pause else signal.SIGCONT)
                    paused = next_pause
                action = "rest" if paused else "run"
            finally:
                if action == "abort":
                    thermal.notify(proc, signal.SIGKILL)
                writer.writerow(dict(r, **lane, hold=int(cpu.recheck), cpu=value, s=round(now-t0, 4), state=action,
                                     utc=datetime.now(timezone.utc).isoformat(timespec="milliseconds")))
                out.flush()
            try:
                proc.wait(timeout=.05)
            except subprocess.TimeoutExpired:
                pass
        if counters is not None:
            counters.check(last,final=True)
    finally:
        if proc.poll() is None:
            thermal.notify(proc, signal.SIGKILL)
            proc.wait(timeout=8)
        stats.update(samples=n, paced=paced, light=light, service_intervals=service.hits if pace else 0,
                     busy_intervals=load.load.hits if load is not None else 0,
                     rest_s=round(elapsed_rest, 3), elapsed_s=round(time.monotonic()-t0, 3),
                     exit=proc.returncode)
        print("Device measurements", json.dumps(stats, sort_keys=True), flush=True, file=sys.stderr)
    if proc.returncode == 0 and stats["observed_worker_samples"] == 0:
        raise RuntimeError("No observed GPU worker allocation")
    return proc.returncode


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--paced", action="store_true", help="Additional 1:3 child work/rest limit")
    cli.add_argument("--light", action="store_true", help="Stricter 1:7 pacing for low-load work")
    cli.add_argument("--ladder", action="store_true", help="Next adjacent cloth timing control only")
    cli.add_argument("--qualified", action="store_true", help="Use verified cloth pacing")
    cli.add_argument("job", choices=TASKS)
    args = cli.parse_args()
    if args.ladder != (args.job=="cloth-pace"):
        cli.error("Only the registered cloth timing worker accepts --ladder")
    if args.qualified and not (args.job.startswith("cloth-block-") and args.job.endswith("8-full-resume")):
        cli.error("Qualified device pacing is specific to R8 continuation")
    if args.qualified or args.ladder:
        if args.light or args.paced:
            cli.error("Select one pacing mode")
        args.light = True
    folder = ROOT/".local/cxjobs"
    logs = folder/"device"
    if logs.resolve() != logs:
        raise RuntimeError("Unexpected directory redirection")
    logs.mkdir(parents=True, exist_ok=True)
    path = logs/f"{args.job}-{uuid4().hex}.csv"
    marker = folder/"pause"
    def stop(*_):
        raise KeyboardInterrupt()
    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGHUP, stop)
    with ExitStack() as resources:
        locks = [resources.enter_context(exclusive(p))
                 for p in (ROOT/".local/accelerator.lock", folder/"cpu.lock")]
        guard_cpu, worker_cpu = sorted(os.sched_getaffinity(0))
        nv = prepare()
        os.sched_setaffinity(0, {guard_cpu})
        resources.callback(nv.nvmlShutdown)
        dev = nv.nvmlDeviceGetHandleByIndex(0)
        sensors = thermal.sensors()
        lanes = core_watch.Lanes(guard_cpu, worker_cpu)
        meter = None
        if args.qualified or args.ladder:
            from .pace_trial import Meter
            meter = Meter("cloth",path,args.ladder)
        load = cool.quiet.Reader(anchor=cool.quiet.anchor_for(folder)) if args.light else None
        cool.wait_for_start(sensors, marker,load=load)
        if args.paced or args.light:
            cool.Maintenance.preflight()
        counters = core_watch.ThrottleWatch() if args.paced or args.light else None
        initial = read(nv, dev)
        guard(initial, True)
        cloth = args.job.startswith("cloth-")
        rendering = args.job.startswith("cloth-view-")
        if (args.job in ("parallel", "rigid") or cloth or args.job.startswith("wait-")) and initial["free"] < 5376:
            raise RuntimeError("Require 5376 MiB free to start a large simulation")
        print("Preflight", args.job, path.name, nv.nvmlDeviceGetName(dev),
              nv.nvmlSystemGetDriverVersion(), json.dumps(initial), file=sys.stderr, flush=True)
        env = dict(os.environ, CUDA_VISIBLE_DEVICES="0", CX_GPU_GUARDED="1", OMP_NUM_THREADS="1",
                   OPENBLAS_NUM_THREADS="1", MKL_NUM_THREADS="1", NUMEXPR_NUM_THREADS="1",
                   PYTHONDONTWRITEBYTECODE="1", PYOPENGL_PLATFORM="egl")
        env.pop("LIBGL_ALWAYS_SOFTWARE", None)
        if cloth:
            folder = ROOT/".local/cxcloth"
            if folder.resolve() != folder:
                raise ValueError("Redirected cloth directory")
            folder.mkdir(exist_ok=True)
            env.update(MUJOCO_GL="egl" if rendering else "disable", TMPDIR=str(folder),
                       MUJOCO_LOG_FILE=str(folder/"MUJOCO_LOG.TXT"))
        with path.open("x") as log:
            if meter:
                meter.begin(env)
            proc = subprocess.Popen(["taskset", "-c", str(worker_cpu), "nice", "-n", "15",
                                     sys.executable, "-u", "-B", "-s", "-m", *TASKS[args.job]],
                                    env=env, cwd=ROOT, start_new_session=True,
                                    pass_fds=tuple(f.fileno() for f in locks))
            status = supervise(proc, nv, dev, sensors, marker, log, rendering=rendering,
                               lanes=lanes, paced=args.paced, light=args.light, counters=counters,
                               load=load, meter=meter)
        raise SystemExit(meter.finish(status) if meter else status)


if __name__ == "__main__":
    main()
