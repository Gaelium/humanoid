"""Serialize registered integrated actions on an exclusively leased and observed host."""
from collections import deque
from contextlib import ExitStack
from hashlib import sha256
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
from uuid import uuid4

from . import cool, core_watch, device, epoch_lease, epoch_native, epoch_read, heat_probe
from . import quiet, thermal, thermal_epoch, twin
from .co_run import JOBS, SECOND, require
from .feed import save
from .reference import ROOT, sha

BASE = thermal_epoch.BASE
LOCKS = epoch_read.LOCKS
TIMEOUT = 1800.
SOURCES = ("isolated_join.py", "isolated_join.sh", "ISOLATED_JOIN.md", "isolated_read.py",
           "epoch_read.py", "epoch_lease.py", "epoch_native.py", "thermal_epoch.py",
           "cool.py", "thermal.py", "quiet.py", "core_watch.py", "twin.py", "twin_read.py")


def groups():
    """Small ordered panels. An operator selects a single group, never a retry loop."""
    for i in range(8):
        for code in ("ksiumf" if i < 4 else "ksi"):
            if i == 0:
                part = "table" if code in "ksi" else "stem" if code == "u" else "wrist"
            else:
                part = "view"+str(i)
            yield part, "join"+str(i)+code, "cx.join"
    for i in range(13):
        for code in ("ksivrmf" if i in (0, 1, 9, 10) else "ksi"):
            yield "watch"+str(i), "joinwatch"+str(i)+code, "cx.join_recovery"
    for panel, cases in (("view", (0, 1, 2, 3)), ("watch", (0, 1, 9, 10))):
        for i in cases:
            for code in "xy":
                yield "cross"+panel+str(i), "cross"+panel+str(i)+code, "cx.interactions"
    for i in (0, 1):
        for code in "dbft":
            yield "spoon"+str(i), "spoont"+str(i)+code, "cx.spoon_trial"


def requested(group):
    if group == "heelbar":
        return [(group,"cx.heel_witness")]
    if group in ("mugboth","mugitem"):
        return [(group,"cx.mug_return")]
    if group in ("heel0","heel6","heel7"):
        return [(group,"cx.heel")]
    if group == "barplace":
        return [("barplace","cx.bar_transfer")]
    if group == "gpuplace":
        return [("gpuplace","cx.place")]
    return [(n,m) for g,n,m in groups() if g == group]


def condition(name):
    """Attach the separately authenticated observer only to registered side camera cases."""
    if not any(name == n and (g in ("watch9","watch10","watch11","watch12","crosswatch9","crosswatch10"))
               and not n.endswith("k") for g,n,_ in groups()):
        return None
    expected = {
        "cx/side_action.py":"a2123bd31c3e3764dd4d33b01f7b1a4d9cf0684f3f040d3c1c8b0e538c5feac8",
        "cx/side_condition.py":"5b651600081f4b92bed5d7d97b4d356fa8abf6b7bedd7b950d7748ec0e785194",
        "cx/SIDE_CONDITION.md":"860866716989213efda72e53a0137823ad59dc3cdb74585e09386bb5a0f31df6",
        "cx/results/cxjoin02_side_conditions.json":"c3dd9ef5886d00437ada20c5000ec0fd0404380c9f1a77c6d4a1b7204f48eda3",
        "cx/results/cxjoin02_side_stop.json":"29579a769dc475bdeb74ebac628f8e099e82f9bf23d7f814c5e740c68fc6197d",
    }
    for k,h in expected.items():
        p = ROOT/k
        require(p.resolve() == p and sha(p.read_bytes()) == h)
    review = twin.BASE/"joinwatch9s-b044230c3bb24f4786711157832572d1"/"review-stop.json"
    require(review.resolve() == review and sha(review.read_bytes()) == expected["cx/results/cxjoin02_side_stop.json"])
    return dict(observer="cx.side_action",files=expected)


def source_names(group):
    if group == "heelbar":
        from .heel_witness import FILES
        return SOURCES+FILES
    if group in ("mugboth","mugitem"):
        from .mug_return import FILES
        return SOURCES+FILES
    if group in ("heel0","heel6","heel7"):
        from .heel import FILES
        return SOURCES+FILES
    if group == "barplace":
        from .bar_transfer import FILES
        return SOURCES+FILES
    if group == "gpuplace":
        from .place import FILES
        return SOURCES+FILES
    return SOURCES


def pending(group, complete):
    plan = list(groups())
    names = [name for _, name, _ in plan]
    require(len(complete) == len(set(complete)) and set(names[:len(complete)]) == set(complete),
            "Duplicate or out-of-order prior results")
    if group == "gpuplace":
        require(all(n in complete for _,n,m in plan if m == "cx.join"),"Require the complete G8 panel")
        return requested(group)
    if group in ("heel0","heel6","heel7","heelbar","barplace","mugboth","mugitem"):
        require(all(n in complete for _,n,m in plan if m != "cx.spoon_trial"),
                "Require the original G8, G9 and wrist comparisons")
        return requested(group)
    tail = plan[len(complete):]
    require(tail and tail[0][0] == group and group != "table",
            "Require the next registered group and the original table triplet")
    return [(name, module) for key, name, module in tail if key == group]


def history():
    completed = []
    for _, name, _ in groups():
        for folder in twin.BASE.glob(name+"-*"):
            require(folder.resolve() == folder and folder.is_dir())
            if (folder/"end.json").exists():
                completed.append(name)
                continue
            # The original failed i start was independently adjudicated at the checkpoint.
            if folder.name == "join0i-de8eec6828204f03b88cf4ca3a8858a1":
                from .overlap import stopped_cpu
                stopped_cpu(folder, json.loads((folder/"start.json").read_bytes())["start"])
                continue
            from .isolated_read import reviewed_stop
            reviewed_stop(folder)
    return completed


def command(room, group):
    return ["python", "-B", "-s", "-m", "cx.isolated_join", room, group]


class Clock:
    """The guard samples the same physical lanes during admission, work and rest."""
    ratio = 7.

    def __init__(self, stream, paths, check, watch):
        self.stream, self.paths = stream, paths
        self.check, self.watch = check, watch
        self.lanes = core_watch.Lanes(24, 26)
        self.load = quiet.Reader(anchor=quiet.anchor_for(JOBS))
        self.service = cool.Maintenance()
        self.next_check = 0.
        self.deadline = float("inf")
        self.last = self.previous = None
        self.other = 0.
        self.recent = deque()
        self.digest = sha256()
        self.anchor = time.time()-time.monotonic()
        self.count = 0

    def temperature(self):
        self.r = self.lanes.read()
        self.lanes.check(self.r)
        return max(self.r["core_worker"], self.r["core_guard"])

    def observe(self, now, temp, worker, paused, load):
        require(load is self.load and worker == max(self.r["core_worker"], self.r["core_guard"]))
        if load.last != self.last:
            if self.last is not None:
                duration = load.last-self.last
                require(0 < duration <= 1. and self.previous.keys() == load.previous.keys())
                busy = sum(sum(v)-sum(self.previous[k]) for k, v in load.previous.items() if k != 26)
                require(busy >= 0)
                self.other = busy/(duration*heat_probe.HZ)
            self.last, self.previous = load.last, load.previous
        wall = time.time()
        line = (f"{now},{wall},{temp},{self.r['core_worker']},{self.r['core_guard']},"
                f"{int(paused)},{self.other}\n").encode()
        require(self.stream.write(line) == len(line), "Short thermal log write")
        self.digest.update(line)
        self.count += 1
        require(not self.recent or 0 < now-self.recent[-1]["t"] <= 1., "Clock gap")
        require(abs(wall-self.anchor-now) < .1, "Discontinuous UTC clock")
        require(temp < 85. and worker < 76. and now < self.deadline and not (JOBS/"pause").exists(),
                "Thermal stop, timeout or manual pause")
        if now >= self.next_check:
            self.check()
            require(not device.external_busy(), "External GPU lease")
            self.next_check = now+.9
        self.recent.append(dict(t=now, package=temp, worker=worker, paused=int(paused), off=self.other))
        # Keep the reading at the boundary, or its immediate predecessor
        # when two samples straddle the start of the rolling window.
        while len(self.recent) > 2 and self.recent[1]["t"] <= now-300:
            self.recent.popleft()

    def idle(self):
        worker = self.temperature()
        temp = thermal.read(self.paths)
        now = time.monotonic()
        self.watch.check(now)
        busy = self.load.hold(now)
        service = self.service.busy(now)
        self.observe(now, temp, worker, True, self.load)
        return now, not busy and not service and max(temp, worker) <= cool.START

    def admission(self):
        """Five complete minutes from this clock. No credit for another process or boot."""
        start, cpu, stable = time.monotonic(), time.process_time(), 0
        while True:
            now, ready = self.idle()
            elapsed = now-start
            if elapsed >= 30.:
                require(time.process_time()-cpu <= .012*elapsed, "Passive monitor exceeded 1.2% CPU")
            stable = stable+1 if ready else 0
            if elapsed >= 300 and now-self.recent[0]["t"] >= 300 and stable >= 3:
                cool.Maintenance.preflight()
                return epoch_lease.recent(list(self.recent), now)
            require(elapsed <= 390., "No cool admission")
            time.sleep(.2)

    def seal(self):
        return dict(bytes=self.stream.tell(), sha256=self.digest.hexdigest(), samples=self.count)


def one(name, module, session, clock, locks, proof, files):
    require(not any((p/"end.json").exists() for p in twin.BASE.glob(name+"-*")), "Already complete")
    epoch_native.preflight()
    minutes = clock.admission()
    clock.watch.check(time.monotonic(), final=True)
    clock.check()
    folder = twin.BASE/(name+"-"+uuid4().hex)
    require(folder.resolve() == folder)
    folder.mkdir(mode=0o700)
    stamp = time.time()
    start = dict(name=name, schedule="cxthermal22", start=stamp, session=session.name,
                 session_sha256=sha((session/"start.json").read_bytes()), admission=minutes,
                 prefix=clock.seal(), parent=os.getpid(), timeout=TIMEOUT,
                 lock_fd=locks[LOCKS.index(SECOND)].fileno(), files=files, proof=proof["proof"])
    entry = condition(name)
    if entry is not None:
        require(module in ("cx.join_recovery","cx.interactions"))
        start["condition"] = entry
        module = entry["observer"]
    save(folder/"start.json", start)
    print("Isolated", folder.name, "entry", thermal_epoch.utc(stamp), flush=True)
    clock.deadline = time.monotonic()+TIMEOUT
    env = dict(os.environ, CUDA_VISIBLE_DEVICES="", OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1",
               NUMEXPR_NUM_THREADS="1", MKL_NUM_THREADS="1", PYTHONDONTWRITEBYTECODE="1",
               LIBGL_ALWAYS_SOFTWARE="1", LP_NUM_THREADS="1")
    cmd = ["taskset", "-c", "26", "nice", "-n", "15",
           *cool.watched([sys.executable, "-B", "-s", "-m", module, folder.name])]
    try:
        with (folder/"thermal.csv").open("x") as out, (folder/"stderr.log").open("x") as err, \
                (folder/"stdout.log").open("x") as output:
            proc = subprocess.Popen(cmd, env=env, cwd=ROOT, start_new_session=True, stdout=output,
                                    stderr=err, pass_fds=tuple(x.fileno() for x in locks))
            try:
                code = cool.supervise(proc, clock.paths, out, light=True, counters=clock.watch,
                                      load=clock.load, meter=clock)
            finally:
                if proc.poll() is None:
                    thermal.notify(proc, signal.SIGKILL)
                    proc.wait(timeout=8.)
        clock.idle()
        clock.watch.check(time.monotonic(), final=True)
        clock.check()
        require(code == 0, "Failed integrated worker, inspect preserved start")
        stop = time.time()
        data = json.loads((folder/"result.json").read_bytes())
        require(data["name"] == name and data["human_interventions"] == 0 and
                stamp <= data["started"] < stop and 0 < data["cpu_s"] <= data["wall_s"] <= stop-stamp)
        seal = dict(stop=stop, clock=clock.seal(), status=code,
                    files={p:sha((folder/p).read_bytes()) for p in
                           ("start.json", "thermal.csv", "result.json", "stderr.log", "stdout.log")})
        save(folder/"end.json", seal)
    except BaseException as exc:
        save(folder/"stopped.json", dict(stop=time.time(), clock=clock.seal(), error=str(exc),
             files={p.name:sha(p.read_bytes()) for p in folder.iterdir() if p.is_file()}))
        raise
    clock.deadline = float("inf")
    print("Completed", name, "wall", round(stop-stamp, 2), "CPU", round(data["cpu_s"], 2),
          "s, score pending independent readback", flush=True)
    return folder.name


def launch(room, group):
    require(os.sched_getaffinity(0) == {24, 26} and Path(sys.prefix) == ROOT/".venv" and
            os.environ.get("CUDA_VISIBLE_DEVICES") == "" and os.getpriority(os.PRIO_PROCESS, 0) == 0)
    def interrupt(*_):
        raise KeyboardInterrupt()
    for sig in (signal.SIGHUP, signal.SIGTERM):
        signal.signal(sig, interrupt)
    with ExitStack() as stack:
        locks = [stack.enter_context(device.exclusive(p)) for p in LOCKS]
        epoch_native.preflight()
        proof = epoch_read.admit(room)
        names = pending(group, history())
        if group == "heelbar":
            from .heel_witness import predecessors
            require(not any(twin.BASE.glob("heelbar-*")), "The high bar witness is single use")
            predecessors()
        if group in ("mugboth","mugitem"):
            from .mug_return import OUT as mugs
            permit = mugs/group[3:]/"decision.json"
            require(permit.resolve()==permit and json.loads(permit.read_bytes())["eligible"] is True
                    and not any(twin.BASE.glob(group+"-*")),"Require an eligible, untried mug")
            if group=="mugitem":
                first = mugs/"both"/"control.json"
                choice = mugs/"both"/"decision.json"
                require(first.resolve()==first and choice.resolve()==choice and
                        (json.loads(first.read_bytes())["refused"]
                         or json.loads(choice.read_bytes())["eligible"] is False
                         or len(list(twin.BASE.glob("mugboth-*/end.json")))==1),
                        "Finish or veto the first mug before executing the second")
        if group in ("heel0","heel6","heel7"):
            order = ("heel0","heel6","heel7")
            for i,key in enumerate(order):
                found = list(twin.BASE.glob(key+"-*"))
                require((len(found)==1 and (found[0]/"end.json").is_file())
                        if i<order.index(group) else not found,"Require the ordered heel trials")
        if group == "barplace":
            from .bar_transfer import DIGEST,APPROVAL
            from .grasp_scan import OUT
            require(not any(twin.BASE.glob("barplace-*")) and
                    APPROVAL.is_file() and APPROVAL.resolve()==APPROVAL and
                    sha((OUT/"comparison.json").read_bytes()) == DIGEST,
                    "Require one new bar transaction and the exact approved comparison")
        if group == "gpuplace":
            from .place import OUT
            require((OUT/"decision.json").is_file() and not any(twin.BASE.glob("gpuplace-*")),
                    "One independent GPU-driven transfer with an approved proposal")
        os.sched_setaffinity(0, {24})
        watch, counts = thermal_epoch.counters()
        require(proof["counters"] == counts and twin.BASE.resolve() == twin.BASE)
        session = BASE/("series-"+uuid4().hex)
        require(session.resolve() == session)
        session.mkdir(mode=0o700)
        path = session/"clock.csv"
        stream = stack.enter_context(path.open("xb", buffering=0))
        binding = epoch_lease.bind(locks, stream)
        def check():
            epoch_lease.check(binding, command(room, group), 24, 0, LOCKS, path, parent=os.getpid())
        check()
        files = {p:sha((ROOT/"cx"/p).read_bytes()) for p in source_names(group)}
        save(session/"start.json", dict(command=command(room, group), registration="cxthermal22",
             mode="isolated", binding=binding, qualification=proof, names=names, group=group, files=files))
        print("Exclusive CPU session", session.name, group, "measuring five cool minutes", flush=True)
        clock = Clock(stream, thermal.sensors(), check, watch)
        completed = []
        try:
            for name, module in names:
                completed.append(one(name, module, session, clock, locks, proof, files))
            watch.check(time.monotonic(), final=True)
            check()
            require(thermal_epoch.counters()[1] == counts)
        except BaseException as exc:
            save(session/"stopped.json", dict(stop=time.time(), error=str(exc), clock=clock.seal(),
                                              completed=completed))
            raise
        save(session/"end.json", dict(stop=time.time(), clock=clock.seal(), completed=completed, counters=counts))


if __name__ == "__main__":
    room, group = sys.argv[1:]
    launch(room, group)
