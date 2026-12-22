"""One isolated cxrooms02 continuation under the original light guard with a fresh clock."""
from contextlib import ExitStack
import csv
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

from . import cool, core_watch, device, epoch_lease, heat_probe, quiet, room_epoch, thermal
from .co_run import GPU_LOCK, JOBS, SECOND, require
from .feed import save
from .reference import ROOT, git, sha
from .thermal_epoch import BASE, admit_idle, boot, counters, sustained, utc

FILES = ("cool.py", "thermal.py", "quiet.py", "core_watch.py", "launch.py",
         "epoch_native.py", "thermal_epoch.py", "room_epoch.py", "epoch_lease.py")


def preflight():
    require(Path.cwd() == ROOT and git("branch", "--show-current").strip() == b"codex-development")
    require(not any(p.exists() or p.is_symlink() for p in (JOBS/"pause", JOBS/"cxrooms02/pause"))
            and not device.external_busy(), "Paused or external GPU job")
    # Shared nonblocking checks require a pre-existing regular file. Never create
    # a path, write, or launch anything in the independent checkout.
    import fcntl
    other = ROOT.parent/"claude/humanoid/.local"
    require(other.is_dir() and other.resolve() == other)
    for folder in (other, other/"fable"):
        for path in folder.glob("*.lock"):
            require(path.resolve() == path and path.is_file())
            with path.open("rb") as stream:
                fcntl.flock(stream, fcntl.LOCK_SH | fcntl.LOCK_NB)
    for p in (JOBS/"scheduler.lock", JOBS.parent/"cxsense/worker.lock"):
        if p.exists():
            require(p.resolve() == p)
            with p.open("rb") as stream:
                fcntl.flock(stream, fcntl.LOCK_SH | fcntl.LOCK_NB)


class Meter:
    """Record every supervision poll. Never borrow an earlier invocation's minute."""
    ratio = 7.

    def __init__(self, stream, lane, *, verify=None):
        mapping, sensors = heat_probe.topology()
        self.lane = lane
        self.sensor = sensors[mapping[lane]]
        self.writer = csv.writer(stream, lineterminator="\n")
        self.writer.writerow(("monotonic", "utc", "package", "worker", "paused", "off"))
        self.previous = self.last = None
        self.other = 0.
        self.verify = verify
        self.next_check = 0.

    def temperature(self):
        t = int(self.sensor.read_text())/1000.
        require(0 < t < 130, "Invalid worker temperature")
        return t

    def observe(self, now, temp, worker, paused, load):
        if self.last != load.last:
            current = load.previous
            if self.last is not None:
                dt = load.last-self.last
                require(0 < dt <= 1. and self.previous.keys() == current.keys())
                ticks = sum(sum(v)-sum(self.previous[k]) for k, v in current.items() if k != self.lane)
                require(ticks >= 0, "Invalid external load")
                self.other = ticks/(dt*heat_probe.HZ)
            self.last, self.previous = load.last, current
        self.writer.writerow((now, time.time(), temp, worker, int(paused), self.other))
        require(temp < 85. and worker < 76., "End isolation test for thermal review")
        require(not (JOBS/"pause").exists(), "Global pause")
        if self.verify is not None and now >= self.next_check:
            self.verify()
            self.next_check = now+.9


def samples(path):
    with path.open() as stream:
        raw = list(csv.DictReader(stream))
    rows = []
    offset = float(raw[0]["utc"])-float(raw[0]["monotonic"])
    for r in raw:
        mono = float(r["monotonic"])
        require(abs(float(r["utc"])-offset-mono) < .1, "Clock discontinuity")
        rows.append(dict(t=mono+offset, package=float(r["package"]), worker=float(r["worker"]),
                         paused=int(r["paused"]), off=float(r["off"])))
    return rows


def exposure(folder, evidence):
    data = samples(folder/"samples.csv")
    a, b = evidence["start"], evidence["stop"]
    return sustained(data, a, b, work=evidence["count"] > 0 and evidence["cpu_s"] > 0.)


def check_pilot(idle, *, room=None):
    from . import epoch_pilot
    complete = list(BASE.glob("pilot-*/end.json"))
    require(len(complete) == 1, "Need one completed single-request pilot")
    end, = complete
    fresh = room_epoch.load(end.parent/"start.json")["idle"]["boot_sha256"] != idle["boot_sha256"]
    if fresh:
        end = epoch_pilot.RETURN/"end.json"
        require(not (end.parent/"stopped.json").exists())
    require(end.resolve() == end)
    info = json.loads(end.read_bytes())
    require(set(info["files"]) == {"start.json", "before.json", "stdout.log", "stderr.log", "samples.csv"})
    for p, digest in info["files"].items():
        require(sha(room_epoch.read(end.parent/p)) == digest, "Changed pilot evidence")
    start = room_epoch.load(end.parent/"start.json")
    proof = info["proof"]
    work = proof["work"]
    if fresh:
        before = room_epoch.load(end.parent/"before.json")
        epoch_pilot.window(before)
        require(start["command"] == epoch_pilot.COMMAND and start["idle"] == idle
                and info["counters"] == idle["last_counters"] and proof["observer_max_gap_s"] <= 1.
                and start["source"] == sha(room_epoch.read(ROOT/"cx/epoch_pilot.py"))
                and (room is None or room == start["room"])
                and start["gpu"]["stop"] < work["start"] < work["stop"]
                and proof["sustained_qualification"] is False
                and work["prior_results_sha256"] == room_epoch.fingerprint(before["completed"])
                and start["gpu"]["proof"]["trace"] == idle["trace"]
                and start["gpu"]["proof"]["boot_sha256"] == idle["boot_sha256"]
                and start["gpu"]["proof"]["counters"] == idle["last_counters"])
        gpu = start["gpu"]["grip"]
        require(gpu["end"] == sha(room_epoch.read(BASE/gpu["audit"]/"end.json"))
                and gpu["receipt"] == sha(room_epoch.read(BASE/gpu["device"]/"review.json")))
    expected = (205,206,epoch_pilot.FIRST) if fresh else (160,161,"J-5902727713605902-same")
    require(start["idle"]["boot_sha256"] == idle["boot_sha256"] and
            proof["passed"] and proof["peak_C"] < 85 and proof["worker_C"] <= 68 and
            work["count"] == 1 and (work["before"],work["after"],work["first"]) == expected
            and 0 <= info["observer_cpu_pct"] <= 1.2)
    require(sha(room_epoch.read(JOBS/"thermals"/proof["guard"])) == proof["guard_sha256"])
    saved = room_epoch.read(room_epoch.ROOMS/"completed"/(work["first"]+".json"))
    require(json.loads(saved)["execution"] == work["launch"] and
            room_epoch.fingerprint({work["first"]:sha(saved)}) == work["results_sha256"])
    return sha(end.read_bytes())


def launch(name, limit):
    from . import epoch_pilot
    require(os.sched_getaffinity(0) == {28} and os.getpriority(os.PRIO_PROCESS, 0) == 15
            and os.environ.get("CUDA_VISIBLE_DEVICES") == "" and Path(sys.prefix) == ROOT/".venv")
    require(BASE.resolve() == BASE)
    before = room_epoch.ledger()
    require(limit == 14 and len(before["completed"]) == 206,
            "Only the one approved continuation after the new pilot is eligible")
    idle = admit_idle(name)
    pilot = check_pilot(idle)
    check_caps = core_watch.capped_policies()
    def interrupt(*_):
        raise KeyboardInterrupt()
    for sig in (signal.SIGHUP, signal.SIGTERM):
        signal.signal(sig, interrupt)
    with ExitStack() as stack:
        leases = (JOBS/"cpu.lock", GPU_LOCK, SECOND)
        locks = [stack.enter_context(device.exclusive(p)) for p in leases]
        preflight()
        require(before == room_epoch.ledger())
        room = epoch_pilot.continuation(before,limit,idle)
        require(pilot == check_pilot(idle,room=room))
        paths = thermal.sensors()
        load = quiet.Reader(anchor=quiet.anchor_for(JOBS))
        cool.wait_for_start(paths, JOBS/"pause", load=load)
        cool.Maintenance.preflight()
        watch, counts = counters()
        require(idle["last_counters"] == counts and idle["boot_sha256"] == boot())
        check_caps()
        folder = BASE/room
        folder.mkdir(parents=True, mode=0o700)
        cmd = [sys.executable, "-B", "-s", "-m", "cx.launch", "cxrooms02",
               "--resume", "--panel", "full", "--limit", str(limit)]
        save(folder/"before.json", before)
        env = dict(os.environ, CUDA_VISIBLE_DEVICES="", OPENBLAS_NUM_THREADS="1",
                   OMP_NUM_THREADS="1", NUMEXPR_NUM_THREADS="1", MKL_NUM_THREADS="1",
                   PYTHONDONTWRITEBYTECODE="1", LIBGL_ALWAYS_SOFTWARE="1", LP_NUM_THREADS="1")
        try:
            with (folder/"samples.csv").open("x", buffering=1) as stream, (folder/"thermal.csv").open("x") as out:
                lease = epoch_lease.bind(locks, stream)
                supervisor = ["python", "-B", "-s", "-m", "cx.epoch_native", name, str(limit)]
                def verify():
                    epoch_lease.check(lease, supervisor, 28, 15, leases, folder/"samples.csv", parent=os.getpid())
                    check_caps()
                    require(not device.external_busy())
                verify()
                save(folder/"start.json", dict(mode="isolated", idle=idle["sha256"], trace=name,
                     limit=limit, pilot=pilot, first=before["pending"][0], command=cmd, lease=lease,
                     supervisor=supervisor, start=time.time(), counters=counts,
                     files={p: sha((ROOT/"cx"/p).read_bytes()) for p in (*FILES,"epoch_pilot.py")}))
                print("Isolated native", folder.name, "first", before["pending"][0], flush=True)
                meter = Meter(stream, 28, verify=verify)
                proc = subprocess.Popen(cool.watched(cmd), cwd=ROOT, env=env, start_new_session=True,
                                        pass_fds=tuple(f.fileno() for f in locks))
                try:
                    status = cool.supervise(proc, paths, out, light=True, counters=watch, load=load, meter=meter)
                    verify()
                finally:
                    if proc.poll() is None:
                        thermal.notify(proc, signal.SIGKILL)
                        proc.wait(timeout=8.)
            watch.check(time.monotonic(), final=True)
            require(status == 0 and counters()[1] == counts and idle["boot_sha256"] == boot())
            stop = time.time()
            proof = room_epoch.verify(before, room_epoch.ledger(), limit)
            require(proof["stop"] <= stop)
            result = exposure(folder, proof)
        except BaseException as exc:
            save(folder/"stopped.json", dict(utc=utc(time.time()), error=str(exc),
                 files={p.name: sha(p.read_bytes()) for p in folder.iterdir() if p.is_file()}))
            raise
        save(folder/"end.json", dict(stop=stop, counters=counts, work=proof, summary=result,
             files={p.name: sha(p.read_bytes()) for p in folder.iterdir() if p.is_file()}))
        print(json.dumps(dict(work=proof, qualified=result["qualified"], full=result["full"],
                              minutes=result["complete_minutes"], failed=result["failed_minutes"])))


if __name__ == "__main__":
    name, limit = sys.argv[1:]
    launch(name, int(limit))
