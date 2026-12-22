"""Run one CPU-only development module on one allowed CPU with thermal logging.

Use the outer storage guard. This never changes kernel, driver, power or
cooling settings. The isolated child is the only group receiving signals.
"""
import argparse
import csv
from datetime import datetime, timezone
import fcntl
import os
import signal
import subprocess
import sys
import time
from pathlib import Path
from uuid import uuid4

from . import core_watch, quiet, thermal

MODULES = ("cx.launch", "cx.replay", "cx.motion_check", "cxcloth.reaction", "cxcloth.shear",
           "cxcloth.site_replay", "cxcloth.strip_study", "cx.comparison", "cx.evaluate",
           "cxsense.ablate", "cxsense.angles", "cxsense.plate", "cxsense.axis", "cxsense.transfer",
           "cxsense.plate_panel", "cxsense.refresh", "cx.check_films", "scripts.verify", "unittest",
           "robot.run", "cxsense.depthbench", "cx.rigid", "cxcloth.coupled_study",
           "hardware.cx_cost.harness_fit", "cxsense.raybench", "cx.device_report",
           "cxcloth.coupled_speed", "cxsense.raycross", "cxcloth.coupled_view", "hardware.cx_cost.harness",
           "cxsense.motionbench", "hardware.cx_cost.harness_witness", "cx.wait_report", "cx.ik_panel",
           "hardware.cx_cost.loom_guard", "hardware.cx_cost.loom_motion", "cxcloth.gather",
           "cxsense.visibility", "cxcloth.coupled_audit", "hardware.cx_cost.loom_room", "cx.ik_report",
           "cxcloth.support", "hardware.cx_cost.rollup", "hardware.cx_cost.loom_reach", "cxsense.frontbench",
           "cx.reach_report", "cxsense.blind", "cx.film_audit", "cx.case_panel", "cxbench.audit",
           "cx.storage_lane", "cxcloth.carry", "cxcloth.quadrature", "cx.channel_build", "cx.reach_follow",
           "hardware.cx_cost.tandem", "hardware.cx_cost.tandem_web", "hardware.cx_cost.tandem_elastic",
           "cxsense.pairs", "cxsense.paircast", "cxsense.steps", "cxcloth.pad_clock",
           "cxsense.still_study", "cxsense.span", "cxsense.wheels", "cx.fast_rooms",
           "cxsense.rolling", "cxsense.clock_study", "cxsense.drive_study",
           "cxsense.response_study", "cx.heat_runtime_report", "cx.heat_incident", "cxcloth.grip_compare",
           "cxcloth.run_records", "cxcloth.pile_table", "cx.heat_service", "cx.heat_contention",
           "cx.heat_focus_report", "cxsense.relief_study", "cx.heat_birth_report",
           "cx.pace_work", "cx.pace_trial", "cx.heat_desktop")
START, WARM, STOP, ABORT = 65., 70., 76., 94.
INTERVAL = .05


def watched(command):
    """Arm the Linux parent-death signal before entering a supervised Python worker.

    Execute in the child after pinning. Keep its PID, inherited descriptors and
    process group across exec. Check the parent *after* arming to close the
    startup race. SIGKILL reaches a stopped worker without a SIGCONT.
    """
    if sys.platform != "linux" or not command or not os.path.isabs(command[0]):
        raise RuntimeError("Expected an absolute Python executable on Linux")
    arm = """
import ctypes, os, signal, sys
prctl = ctypes.CDLL(None, use_errno=True).prctl
armed = ctypes.c_int()
if (prctl(1, int(signal.SIGKILL), 0, 0, 0) or
        prctl(2, ctypes.byref(armed), 0, 0, 0) or armed.value != signal.SIGKILL or
        os.getppid() != int(sys.argv[1])):
    sys.exit("Missing thermal supervisor or parent-death signal")
os.execv(sys.argv[2],sys.argv[2:])
"""
    return [sys.executable,"-I","-B","-S","-c",arm,str(os.getpid()),*command]


class Control:
    """Suspend on heat, add short rests under sustained load, abort on high peaks."""
    def __init__(self, now):
        self.last = now
        self.total = 0.
        self.paused = False
        self.until = self.next_rest = now
        self.cooling = None
        self.peak = 0.
        self.deferred = None
        self.stable = None
        self.recheck = False

    def update(self, t, temp, *, suspended_spike=False):
        if t < self.last or not (0. < temp <= 130.):
            raise ValueError("Invalid temperature or time")
        if self.paused:
            self.total += t-self.last
        self.last = t
        self.peak = max(self.peak, temp)
        if temp >= ABORT:
            if (not self.paused or not suspended_spike or temp > 96.
                    or (self.deferred is not None and t-self.deferred < 60.)):
                return "abort"
            self.deferred = t
            self.recheck = True
            self.until = max(self.until, t + 12.)
        if temp >= STOP:
            if self.cooling is None:
                self.cooling = t
            self.until = max(self.until, t + (5. if temp >= 85. else .45))
        if self.cooling is not None:
            if t-self.cooling > 120.:
                return "abort"
            if self.recheck:
                if temp > START:
                    self.stable = None
                elif self.stable is None:
                    self.stable = t
                if self.stable is not None and t-self.stable >= 2. and t >= self.until:
                    self.recheck = False
            if temp <= START and t >= self.until and not self.recheck:
                self.cooling = None
        if self.cooling is None and not self.paused and t >= self.next_rest and temp >= WARM:
            self.until = t+.05
        self.paused = self.cooling is not None or t < self.until
        if self.paused:
            self.next_rest = t+.20
        return "rest" if self.paused else "run"


class Pace:
    """Optional lower load for the supervised child only. No credit for idle time."""
    def __init__(self, *, light=False):
        self.remaining = 0.
        self.ratio = 7. if light else 3.
        self.quiet = 0.

    def hold(self, dt, stopped, temp=0., *, maintenance=False):
        # Require at least three intervals of rest per interval of work.
        # Sample actual elapsed time so a late poll cannot shorten the next pause.
        if not 0. <= dt <= 1.:
            raise RuntimeError("Pacing clock interrupted")
        self.remaining = max(0., self.remaining + (-dt if stopped else self.ratio*dt))
        self.quiet = 60. if temp>=85. or maintenance else max(0.,self.quiet-dt)
        return max(self.remaining,self.quiet) > 1.e-9


class Maintenance:
    """Observe automatic updates without activating or controlling any host service."""
    root = Path("/sys/fs/cgroup/system.slice")
    path = root/"packagekit.service/cpu.stat"
    transient = ("apt-daily","apt-daily-upgrade","apt-news","esm-cache")

    def __init__(self):
        self.next = 0.
        self.usage = None
        self.hits = 0

    @classmethod
    def running(cls):
        active = []
        for name in cls.transient:
            path = cls.root/(name+".service")/"cgroup.events"
            try:
                data = dict(line.split() for line in path.read_text().splitlines())
            except FileNotFoundError:
                continue
            if data.get("populated")=="1":
                active.append(name)
        return active

    @classmethod
    def preflight(cls):
        active = cls.running()
        if active:
            raise RuntimeError(f"Defer worker during system maintenance {active}")

    def busy(self, now):
        if now < self.next:
            return False
        self.next = now+.25
        active = self.running()
        try:
            record = dict(line.split() for line in self.path.read_text().splitlines())
            usage = int(record["usage_usec"])
        except (KeyError, OSError, ValueError):
            # Optional on hosts without this service. Temperature stops remain independent.
            usage = None
        last,self.usage = self.usage,usage
        if active or (last is not None and usage is not None and usage-last>=5000):
            self.hits += 1
            if self.hits==1:
                print("Additional rest for service activity",active or ["packagekit"],
                      file=sys.stderr,flush=True)
            return True
        return False


def supervise(proc, sensors, stream, *, paced=False, light=False, counters=None, load=None, meter=None):
    start = time.monotonic()
    c = Control(start)
    w = csv.writer(stream, lineterminator="\n")
    w.writerow(("utc", "elapsed_s", "sample_C", "state", "rest_s", "peak_C"))
    last = "run"
    record = start-10.
    pace = Pace(light=light) if paced or light else None
    service = Maintenance() if pace else None
    total_rest = 0.
    try:
        if meter is not None and (not light or counters is None or load is None):
            raise ValueError("Pacing experiments require all light-mode safeguards")
        while proc.poll() is None:
            temp = thermal.read(sensors)
            worker = meter.temperature() if meter else 0.
            now = time.monotonic()
            dt = now-c.last
            if last == "rest":
                total_rest += dt
            action = c.update(now, max(temp,worker))
            counter_error = None
            if action != "abort" and counters is not None:
                try:
                    counters.check(now)
                except (RuntimeError, OSError, ValueError) as exc:
                    action,counter_error = "abort",exc
            if meter:
                pace.ratio = meter.ratio
            if pace and action != "abort" and pace.hold(dt, last == "rest", max(temp,worker),
                                                        maintenance=service.busy(now)):
                action = "rest"
            if load is not None and action != "abort" and load.hold(now):
                action = "rest"
            if last != action and action != "abort":
                thermal.notify(proc, signal.SIGSTOP if action == "rest" else signal.SIGCONT)
            if meter and action != "abort":
                meter.observe(now,temp,worker,last=="rest",load)
            # Retain high samples even when the worker was already suspended.
            if last != action or temp >= STOP or now-record >= 5.:
                w.writerow([datetime.now(timezone.utc).isoformat(timespec="milliseconds"),
                            round(now-start, 3), temp, action, round(total_rest,3), c.peak])
                stream.flush()
                record = now
            if action == "abort":
                if counter_error is not None:
                    raise counter_error
                raise RuntimeError("CPU temperature abort. Inspect the local log before resuming")
            last = action
            try:
                proc.wait(timeout=INTERVAL)
            except subprocess.TimeoutExpired:
                pass
        if counters is not None:
            counters.check(c.last,final=True)
    finally:
        if proc.poll() is None:
            thermal.notify(proc, signal.SIGTERM)
            thermal.notify(proc, signal.SIGCONT)
            proc.wait(timeout=10.)
        print(f"Elapsed {time.monotonic()-start:.2f} s, suspended {total_rest:.2f} s, "
              f"peak CPU package {c.peak:.1f} C", flush=True, file=sys.stderr)
    return proc.returncode


def wait_for_start(paths, marker, deadline=90., *, load=None):
    """Require a cool, unpaused host after acquiring both the lease and CPU lock."""
    t = time.monotonic()
    stable = 0
    while True:
        if marker.exists():
            raise RuntimeError("Global pause present")
        temp = thermal.read(paths)
        if temp >= ABORT or time.monotonic()-t > deadline:
            raise RuntimeError(f"CPU package at {temp:.1f} C. No worker started")
        busy = load.hold(time.monotonic()) if load is not None else False
        stable = stable+1 if temp <= START and not busy else 0
        if stable == 3:
            return temp
        time.sleep(.15)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--paced", action="store_true", help="Additional 1:3 child work/rest limit")
    p.add_argument("--light", action="store_true", help="Stricter 1:7 pacing for low-load work")
    p.add_argument("--ladder", action="store_true", help="Next adjacent pacing control only")
    p.add_argument("--qualified", action="store_true", help="Use verified native room pacing")
    p.add_argument("module", choices=MODULES)
    p.add_argument("args", nargs=argparse.REMAINDER)
    args = p.parse_args()
    if args.ladder != (args.module=="cx.pace_work") or (args.ladder and args.args!=["cpu"]):
        p.error("Only the registered native timing worker accepts --ladder")
    if args.qualified and (args.module!="cx.launch" or args.args[:1]!=["cxrooms02"]):
        p.error("Qualified native pacing is specific to cxrooms02")
    if args.qualified or args.ladder:
        if args.light or args.paced:
            p.error("Select one pacing mode")
        args.light = True
    if len(os.sched_getaffinity(0)) != 1:
        p.error("Use taskset to select a single available CPU")
    if args.module == "cx.launch" and any(a.startswith("--work") for a in args.args):
        p.error("Leave the launcher at one worker")
    if args.module == "cx.fast_rooms" and not args.light:
        p.error("Use the matched light guard on both members of each pair")
    if args.module == "robot.run" and args.args != ["replay", "flexhost-0000-0860e7ca"]:
        p.error("Only the pinned single-thread CPU control is registered")
    if (args.module in ("cxsense.depthbench", "cxsense.raybench", "cxsense.motionbench",
                        "cxsense.frontbench", "cxsense.paircast", "cxsense.still_study", "cxsense.span")
            and args.args not in (["report"], ["csv"])):
        p.error("Launch CUDA tests only through cx.device")
    if args.module == "cxcloth.coupled_study" and args.args not in (["--check"], ["--kernel-check"]):
        p.error("Launch cloth simulations only through cx.device")
    if args.module == "cxsense.rolling" and args.args not in (["native"], ["native-resume"], ["report"]):
        p.error("Launch CUDA tests only through cx.device")
    if args.module == "cxcloth.coupled_speed" and args.args != ["cpu"]:
        p.error("Use cx.device for CUDA contact benchmarks")
    if args.module == "cxcloth.quadrature" and args.args[:1] not in (["check"], ["audit"]):
        p.error("Use cx.device for coupled dynamics")
    if args.module == "cxsense.raycross" and args.args not in (["legacy"], ["report"]):
        p.error("Use cx.device for the modern crossover")
    if args.module == "cxsense.visibility" and args.args not in (["legacy"], ["report"], ["csv"]):
        p.error("Use cx.device for paired optics")
    if args.module == "cxsense.blind" and args.args not in (["score"], ["score-resume"], ["report"], ["csv"]):
        p.error("Use cx.device for paired optics")
    if args.module == "cxcloth.coupled_view" and args.args != ["check", "nodes2", "profile"]:
        p.error("Use cx.device for EGL rendering")
    if args.module in ("hardware.cx_cost.harness", "hardware.cx_cost.harness_fit",
                        "hardware.cx_cost.harness_witness", "hardware.cx_cost.loom_guard",
                        "cx.ik_panel") and args.args:
        p.error("Use only the pinned simulation tapes for this study")
    if args.module == "cx.rigid" and args.args not in (["native"], ["host"]):
        p.error("Use cx.device for the batched Warp solver")
    folder = thermal.ROOT/".local/cxjobs"
    (folder/"thermals").mkdir(exist_ok=True, parents=True)
    if folder.resolve() != folder:
        p.error("Unexpected redirected job directory")
    log = folder/"thermals"/(args.module+"-"+uuid4().hex+".csv")
    paths = thermal.sensors()
    cmd = [sys.executable, "-B", "-s", "-m", args.module, *args.args]
    env = dict(os.environ, CUDA_VISIBLE_DEVICES="", OPENBLAS_NUM_THREADS="1",
               OMP_NUM_THREADS="1", NUMEXPR_NUM_THREADS="1", MKL_NUM_THREADS="1",
               PYTHONDONTWRITEBYTECODE="1", LIBGL_ALWAYS_SOFTWARE="1", LP_NUM_THREADS="1")
    def interrupt(*_):
        raise KeyboardInterrupt()
    signal.signal(signal.SIGTERM, interrupt)
    signal.signal(signal.SIGHUP, interrupt)
    with (folder/"cpu.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        meter = None
        if args.qualified or args.ladder:
            from .pace_trial import Meter
            meter = Meter("cpu",log,args.ladder)
        load = quiet.Reader(anchor=quiet.anchor_for(folder)) if args.light else None
        initial = wait_for_start(paths, folder/"pause",load=load)
        if args.paced or args.light:
            Maintenance.preflight()
        counters = core_watch.ThrottleWatch() if args.paced or args.light else None
        print(f"CPU {sorted(os.sched_getaffinity(0))}, start {initial:.1f} C, "
              f"paced {args.paced or args.light}, light {args.light}, log {log.name}",
              flush=True, file=sys.stderr)
        with log.open("x", newline="") as out:
            if meter:
                meter.begin(env)
            proc = subprocess.Popen(watched(cmd), cwd=thermal.ROOT, env=env, start_new_session=True,
                                    pass_fds=(lock.fileno(),))
            status = supervise(proc, paths, out, paced=args.paced, light=args.light,
                               counters=counters, load=load, meter=meter)
        raise SystemExit(meter.finish(status) if meter else status)


if __name__ == "__main__":
    main()
