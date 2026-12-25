"""Fixed set of worker slots, each pinned to its own CPU, each running one child process."""
import contextlib
import json
import os
from pathlib import Path
import select
import signal
import subprocess
import sys
import threading
import time

from . import memory, store

RECYCLE = 25        # jobs per child process
GRACE = 3.          # s to learn that a child went down because the queue itself is being stopped


def package_c():
    """Hottest CPU package reading in Celsius (Linux coretemp), or None."""
    for name in Path("/sys/class/hwmon").glob("hwmon*/name"):
        if name.read_text().strip() == "coretemp":
            for label in name.parent.glob("temp*_label"):
                if label.read_text().startswith("Package"):
                    return int(Path(str(label).replace("_label", "_input")).read_text()) / 1000
    return None


def ending(child, body, stop, log, start):
    """Close the child of a job without an answer. -> what to write for the job. Stopping the queue often ends the children
    first, and then the job is not at fault: it goes back to the queue. Otherwise say how the child ended, with what it printed
    since ``start`` of the log."""
    code = None
    if child:
        if body == "died":
            with contextlib.suppress(subprocess.TimeoutExpired):
                code = child.p.wait(.5)
        child.close()                               # before the wait below: nothing may run on without its monitor
    if body in ("stopped", "timeout") or body.startswith(("GPU limit", "memory limit")):
        return body
    if stop.wait(GRACE):
        return "stopped"
    if body != "died":
        return body
    how = "closed its pipe but went on" if code is None else f"signal {signal.Signals(-code).name}" if code < 0 else f"exit code {code}"
    if code == -signal.SIGKILL:
        how += ", which the kernel sends when memory runs out"
    with open(log.name, errors="replace") as f:
        f.seek(start)
        return f"died: {how}\n{f.read()[-3000:].strip()}"


class Child:
    """``command``, ``env`` and ``wrap`` are for the GPU lane, which has its own interpreter."""
    def __init__(self, sha, cpu, log, command=(sys.executable, "-s"), env=None, wrap=None):
        self.sha, self.jobs = sha, 0
        cwd = store.export(sha)
        r, w = os.pipe()
        cmd = [*command, str(Path(__file__).with_name("child.py")), str(w)]
        if cpu is not None and os.path.exists("/usr/bin/taskset"):
            cmd = ["/usr/bin/taskset", "-c", str(cpu), *cmd]
        if wrap:
            cmd = wrap(cmd)
        self.p = subprocess.Popen(cmd, cwd=cwd, env=env or store.environment(cwd), stdin=subprocess.PIPE, stdout=log,
                                  stderr=log, pass_fds=(w,), start_new_session=True, text=True)
        os.close(w)
        self.fd, self.buf = r, b""

    def line(self, deadline, stop, watch):
        while b"\n" not in self.buf:
            if stop.is_set():
                return "stopped"
            if why := watch.due():
                return why
            left = deadline - time.time()
            if left <= 0:
                return "timeout"
            if select.select([self.fd], [], [], min(left, memory.EVERY))[0]:
                data = os.read(self.fd, 1 << 20)
                if not data:
                    return "died"
                self.buf += data
        text, self.buf = self.buf.split(b"\n", 1)
        return json.loads(text)

    def close(self):
        memory.stop(self.p.pid)
        self.p.wait()
        os.close(self.fd)
        with contextlib.suppress(OSError):
            self.p.stdin.close()


def slot(n, conf, stop, until_empty, floor):
    db = store.connect()
    cpus = conf.get("cpus") or []
    cpu = cpus[n] if n < len(cpus) else None
    logs = store.HOME / "logs"
    logs.mkdir(exist_ok=True)
    child = None
    with open(logs / f"worker{n}.log", "a") as log:
        while not stop.is_set():
            hot = package_c()
            if hot is not None and hot >= conf.get("hold_c", 90):
                time.sleep(2)
                continue
            row = why = None
            try:
                row = store.claim(db, conf["name"], n, floor=floor.floor, pid=child and child.p.pid)
            except memory.Short as short:
                why = str(short)
            floor.hold(n, why)
            if row is None:
                if until_empty and not why:
                    break
                if child:                           # an idle one keeps the memory of its last job
                    child.close()
                    child = None
                time.sleep(1)
                continue
            t0, start, limit, watch = time.time(), os.path.getsize(log.name), store.limit(row), None
            try:
                # what the jobs before this one left behind may take at most a third of its memory
                if child and (child.sha != row["commit_sha"] or child.jobs >= RECYCLE or memory.used(memory.tree(child.p.pid)) > limit / 3):
                    child.close()
                    child = None
                if child is None:
                    child = Child(row["commit_sha"], cpu, log)
                    store.runs_in(db, row, child.p.pid)
                child.jobs += 1
                watch = memory.Watch(child.p.pid, limit)
                child.p.stdin.write(json.dumps(dict(id=row["id"], entry=row["entry"], params=json.loads(row["params"]),
                                                    out=str(store.HOME / "runs" / row["batch"] / row["key"]))) + "\n")
                child.p.stdin.flush()
                head = child.line(t0 + row["timeout"], stop, watch)
                body = child.line(time.time() + 60, stop, watch) if isinstance(head, dict) else head
            except Exception as error:
                body = f"worker failure: {error!r}"
            wall = round(time.time() - t0, 2)
            if isinstance(body, dict):
                status = body.pop("status")
                store.finish(db, row, conf["name"], n, status, wall, body, watch.last())
                continue
            body, child = ending(child, body, stop, log, start), None
            if body == "stopped":
                db.execute("update jobs set status='queued' where id=?", (row["id"],))
                break
            store.finish(db, row, conf["name"], n, "timeout" if body == "timeout" else "error", wall,
                         dict(record=None, error=str(body)), watch and watch.peak)
    if child:
        child.close()


def cpu_list(text):
    """'16-31' or '0,2,16-19' -> logical CPUs, reordered so that the first N of them share no core or L2 cache if they can."""
    cpus = []
    for part in text.split(","):
        a, _, b = part.partition("-")
        cpus += range(int(a), int(b or a) + 1)
    groups = {}
    for n in dict.fromkeys(cpus):
        shared = Path(f"/sys/devices/system/cpu/cpu{n}/cache/index2/shared_cpu_list")
        groups.setdefault(shared.read_text().strip() if shared.exists() else n, []).append(n)
    groups = list(groups.values())
    return [g[k] for k in range(max(map(len, groups))) for g in groups if k < len(g)]


def run(workers=None, until_empty=False, cpus=None):
    conf = store.machine()
    if cpus:
        conf = dict(conf, cpus=cpus, workers=workers or min(conf["workers"], len(cpus)))
    if workers:
        conf = dict(conf, workers=workers)
    cpus = conf.get("cpus") or []
    if cpus and len(cpus) < conf["workers"]:
        raise SystemExit("Fewer CPUs than workers")
    with store.lock("run.lock"):
        memory.yield_first()
        db = store.connect()
        store.upgrade(db)
        floor = memory.Floor(store.HOME, conf.get("mem_floor_mib", memory.FLOOR))
        db.execute("update jobs set status='queued' where status='running' and machine=?", (conf["name"],))
        (store.HOME / "run.pid").write_text(str(os.getpid()))
        stop = threading.Event()
        for s in (signal.SIGTERM, signal.SIGINT):
            signal.signal(s, lambda *_: stop.set())
        slots = [threading.Thread(target=slot, args=(i, conf, stop, until_empty, floor)) for i in range(conf["workers"])]
        for t in slots:
            t.start()
        print(f"simq: {conf['workers']} workers on {conf['name']}, CPUs {cpus[:conf['workers']] or 'any'}, home {store.HOME}", flush=True)
        print(f"simq: {memory.LIMIT} MiB for a job unless its batch says otherwise; {floor.floor} MiB stay available when all jobs are at their limits", flush=True)
        for t in slots:
            while t.is_alive():
                t.join(.5)
                floor.settle()
        floor.close()
