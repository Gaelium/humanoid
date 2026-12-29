"""Queue state: one SQLite file and one append-only JSONL per batch under SIMQ_HOME."""
import contextlib
import fcntl
import hashlib
import json
import os
from pathlib import Path
import sqlite3
import subprocess
import sys
import time

from . import memory
from .parts import kept

ROOT = Path(__file__).resolve().parents[1]
HOME = Path(os.environ.get("SIMQ_HOME") or ROOT.parent / "simq")
# The queue itself may run from an exported copy, which has no .git: then name a worktree here.
REPO = Path(os.environ.get("SIMQ_REPO") or ROOT)
LOG = ".local/native/build.log"     # in each export
GPU = "-gpu"        # the GPU lane is machine NAME-gpu, and its jobs wait as 'queued-gpu', which no CPU worker ever claims
# Order agreed in the brief: package 1 checks, 2 baseline, 3 scoring, then 5 and 6.
PRIORITY = {"pkg1": 10, "pkg2": 20, "pkg3": 30, "pkg4": 35, "pkg5": 40, "pkg6": 50, "merge": 5, "film": 45}
SCHEMA = """
create table if not exists batches(name text primary key, track text, commit_sha text, entry text, priority int,
  timeout real, created real, note text, held int default 0, exclusive int default 0);
create table if not exists jobs(id integer primary key, batch text, key text, params text, status text default 'queued',
  attempts int default 0, machine text, worker int, started real, ended real, unique(batch, key));
create index if not exists open_jobs on jobs(status, batch);
"""
# Columns since 25 December: MiB a job may use (null: memory.LIMIT), and the peak and the process of its last attempt.
ADDED = (("batches", "mem_mib"), ("jobs", "peak_mib"), ("jobs", "pid"))


def connect():
    HOME.mkdir(parents=True, exist_ok=True)
    db = sqlite3.connect(HOME / "queue.sqlite", timeout=60, isolation_level=None)
    db.row_factory = sqlite3.Row
    new = not db.execute("select 1 from sqlite_master where name='jobs'").fetchone()
    db.executescript(SCHEMA)
    try:                # MiB of free VRAM a GPU batch needs at its start; 0 is a CPU batch. Queues made before 22 Dec lack it
        db.execute("select gpu from batches limit 1")
    except sqlite3.OperationalError:
        with contextlib.suppress(sqlite3.OperationalError):     # another process may have added it just now
            db.execute("alter table batches add column gpu int default 0")
    if new:
        upgrade(db)
    return db


def has(db, table, column):
    return any(r["name"] == column for r in db.execute(f"pragma table_info({table})"))


def upgrade(db):
    """Add the newer columns to the file of an older queue. Only the queue itself does this, at its start. Every other command works without
    them, so that a worktree with newer code never changes the file under a queue that still runs older code."""
    for table, column in ADDED:
        if not has(db, table, column):
            with contextlib.suppress(sqlite3.OperationalError):     # another process may have added it just now
                db.execute(f"alter table {table} add column {column} int")


def differs(old, timeout, note, exclusive):
    """-> [(option, what the batch has)] for everything that is asked for (not None) and that the batch ``old`` has otherwise."""
    out = []
    if timeout is not None and timeout != old["timeout"]:
        out.append(("--timeout", f"with a timeout of {old['timeout']:g} s"))
    if note is not None and note != (old["note"] or ""):
        out.append(("--note", f'with the note "{old["note"]}"' if old["note"] else "without a note"))
    if exclusive is not None and bool(exclusive) != bool(old["exclusive"]):
        out.append(("--exclusive", "to run with no other job beside it" if old["exclusive"] else "to run beside other jobs, not exclusively"))
    return out


def limit(row):
    """MiB that a claimed job and everything it starts may use together."""
    return ("mem_mib" in row.keys() and row["mem_mib"]) or memory.LIMIT


PAUSED = 2          # batches.held while the queue is paused; 1 is a batch that failed five times at its start, or that somebody held by hand


def hold(db, name, held):
    """Why no job of this batch starts and how it is let go, in words, or None. Only finish() holds a batch for its failures. Whoever writes a 1 into the file by hand
    leaves no reason there, so the results have to tell the two apart."""
    if held == PAUSED:
        return "HELD with the whole queue, which is paused. It goes on after python -m simq resume, which only the owner or the lead types"
    if not held:
        return None
    ended = [r["status"] != "done" for r in db.execute("select status from jobs where batch=? and status in ('done','error','timeout') order by ended, id", (name,))]     # True: it failed
    if len(ended) >= 5 and all(ended[:5]):
        return (f"HELD: its first five results were all failures, so no job of it starts any more. First look why: python -m simq results {name}. Then python -m simq retry {name} lets it go, "
                "and runs its failed and its cancelled jobs again. If the code has to change, use a new name")
    dropped = db.execute("select count(*) from jobs where batch=? and status='cancelled'", (name,)).fetchone()[0]
    again = " and ".join(f"its {n} {what} job{'s' * (n > 1)}" for n, what in ((sum(ended), "failed"), (dropped, "cancelled")) if n)
    why = f"{sum(ended)} of its {len(ended)} results are failures, and the queue itself holds a batch only when the first five all are" if any(ended) else "nothing of it has failed"
    return f"HELD by hand: {why}. The queue file does not say who did it or why, so ask the lead first. python -m simq retry {name} lets it go" + f", and also queues {again} again" * bool(again)


def paused():
    return (HOME / "paused").exists()


def pause(db):
    """No job starts from now on, in this queue or in one that was started from an older commit: every batch with open jobs is held in a way that resume can
    tell from a real hold. Jobs that run go on to their end. -> batches held"""
    HOME.joinpath("paused").write_text(f"{time.time()}\n")
    return db.execute("update batches set held=? where held=0 and exists(select 1 from jobs j where j.batch=batches.name and j.status in ('queued','queued-gpu','running'))", (PAUSED,)).rowcount


def resume(db):
    """-> batches let go. What was held for its failures before the pause stays held."""
    n = db.execute("update batches set held=0 where held=?", (PAUSED,)).rowcount
    (HOME / "paused").unlink(missing_ok=True)
    return n


def at_work():
    """Why this queue is not at rest, in plain words; an empty list if nothing runs and nothing can start. Looks only: arm/setup.py asks before it lets anybody near a servo."""
    from .gpu import held
    if not (HOME / "queue.sqlite").exists():
        return []
    db = sqlite3.connect(f"file:{HOME / 'queue.sqlite'}?mode=ro", uri=True, timeout=10)
    try:
        n = db.execute("select count(*) from jobs where status='running'").fetchone()[0]
        new = db.execute("select count(*) from jobs j join batches b on b.name=j.batch where j.status in ('queued','queued-gpu') and b.held=0").fetchone()[0]
    finally:
        db.close()
    alive = held([HOME / "run.lock", HOME / "gpu.lock"])
    return [f"{n} of its jobs still run"] * bool(n and alive) + ["it is not paused"] * bool(alive and not paused()) + [f"{new} jobs were added past the pause"] * bool(alive and paused() and new) + ["a smoke run is going on"] * held([HOME / "smoke.lock"])


@contextlib.contextmanager
def lock(name, wait=False):
    """Kernel file lock; released when the process ends, however it ends."""
    HOME.mkdir(parents=True, exist_ok=True)
    with open(HOME / name, "a") as fd:
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | (0 if wait else fcntl.LOCK_NB))
        except BlockingIOError:
            raise SystemExit(f"{name} is held by another process")
        yield


def machine():
    """Local, untracked machine settings: name, workers, cpus (one logical CPU per worker)."""
    path = HOME / "machine.json"
    if not path.exists():
        raise SystemExit(f"Write {path} first, e.g. "
                         '{"name": "laptop", "workers": 1, "cpus": [0], "hold_c": 90}')
    return json.loads(path.read_text())


def commit(rev):
    return subprocess.run(["git", "rev-parse", "--verify", rev + "^{commit}"], cwd=REPO, check=True,
                          capture_output=True, text=True).stdout.strip()


def export(sha):
    """Check a commit out once into SIMQ_HOME/src/<sha>, without evidence/ (frozen, linked)."""
    target = HOME / "src" / sha
    if target.exists():
        return target
    with lock("export.lock", wait=True):
        if target.exists():
            return target
        tmp = target.with_suffix(".part")
        subprocess.run(["rm", "-rf", str(tmp)], check=True)
        tmp.mkdir(parents=True)
        names = subprocess.run(["git", "ls-tree", "--name-only", sha], cwd=REPO, check=True,
                               capture_output=True, text=True).stdout.split("\n")
        names = [n for n in names if n and n not in ("evidence", "video", "paper")]
        tar = subprocess.Popen(["git", "archive", sha, "--", *names], cwd=REPO, stdout=subprocess.PIPE)
        subprocess.run(["tar", "-x", "-C", str(tmp)], stdin=tar.stdout, check=True)
        tar.stdout.close()
        if tar.wait():
            raise RuntimeError("git archive failed")
        frozen = HOME.parent / "integration" / "evidence"       # a private SIMQ_HOME may lie elsewhere
        (tmp / "evidence").symlink_to(frozen if frozen.exists() else REPO / "evidence")
        (tmp / ".local").mkdir()
        # A commit may ship compiled per-step code. It is built from that commit's own source.
        if (tmp / "native" / "build.sh").exists():
            log = tmp / LOG
            log.parent.mkdir(parents=True)
            with open(log, "w") as f:
                subprocess.run(["bash", "native/build.sh"], cwd=tmp, check=True, env=dict(environment(tmp), PYTHON=sys.executable), stdout=f, stderr=f)
        tmp.rename(target)
    if native(sha) not in (None, "ok"):
        print(f"simq: {sha[:9]}, {native(sha)}", flush=True)
    return target


def native(sha):
    """Did the compiled files of an export get built? "ok", or what is missing and why, or None for a commit that has none or
    isn't exported yet. The Python code stands in for a missing file and gives the same results at about half the speed."""
    home = HOME / "src" / sha
    files = sorted((home / "rig").glob("*.c")) if (home / "native/build.sh").exists() else []
    missing = [p.stem for p in files if not next((home / ".local/native").rglob(p.stem + ".so"), None)]
    if not missing:
        return "ok" if files else None
    lines = (home / LOG).read_text(errors="replace").splitlines() if (home / LOG).exists() else []
    why = next((x for x in lines if "error" in x), lines[-1] if lines else "no log")
    return f"NOT BUILT: {', '.join(missing)}, so these runs are on slow Python code; {why[:300]}"


def environment(cwd):
    env = {k: v for k, v in os.environ.items() if k not in ("PYTHONPATH", "PYTHONHOME", "DISPLAY")}
    local = Path(cwd) / ".local"
    for sub in ("tmp", "cache"):
        (local / sub).mkdir(parents=True, exist_ok=True)
    env.update(TMPDIR=str(local / "tmp"), XDG_CACHE_HOME=str(local / "cache"), PYTHONNOUSERSITE="1",
               MPLCONFIGDIR=str(local / "cache"), OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1",
               VECLIB_MAXIMUM_THREADS="1", MUJOCO_LOG_FILE=str(local / "MUJOCO_LOG.TXT"), SIMQ_HOME=str(HOME))
    if os.uname().sysname == "Linux":
        env["MUJOCO_GL"] = "egl"
    return env


def key_of(params):
    return hashlib.sha256(json.dumps(params, sort_keys=True).encode()).hexdigest()[:16]


TIMEOUT = 900.      # seconds a job may take when nothing else is asked for


def submit(db, name, track, rev, entry, jobs, timeout=None, priority=None, note=None, exclusive=None, gpu=0, mem=None):
    """Add jobs. The same name may be submitted again with the same commit: only new jobs are added, and a ``mem`` given then is the limit
    of every job of the batch that starts from now on. Another ``priority`` than the batch has is refused and nothing is added: it would move jobs that
    somebody else queued, past lists of a third, and only the lead sees all of them. Another ``timeout``, ``note`` or ``exclusive`` is refused as well: each
    belongs to the whole batch and would have been ignored. None: not asked for, so a new batch gets the usual value and an old one keeps its own.
    All of it is one transaction, so that of two agents who submit the same new name at once the second one finds the batch of the first."""
    if mem is not None and not 0 < mem <= memory.MOST:
        raise SystemExit(f"A job may use at most {memory.MOST} MiB")
    if mem is not None and not has(db, "batches", "mem_mib"):
        raise SystemExit("The running queue is older than --mem and has no memory limit. The lead starts it again with newer code")
    sha = commit(rev)
    db.execute("begin immediate")
    try:
        old = db.execute("select * from batches where name=?", (name,)).fetchone()
        if old and (old["commit_sha"], old["entry"], bool(old["gpu"])) != (sha, entry, bool(gpu)):
            raise SystemExit(f"Batch {name} exists with commit {old['commit_sha'][:9]}, entry {old['entry']} and "
                             f"{'the GPU' if old['gpu'] else 'the CPU'}. Use a new name.")
        if old and priority is not None and priority != old["priority"]:
            raise SystemExit(f"Batch {name} exists with priority {old['priority']}, and submit does not move a batch: only the lead does. Nothing was added. "
                             f"Without --priority the new jobs join it at {old['priority']}; for another place in the queue use a new name.")
        if old and (other := differs(old, timeout, note, exclusive)):
            raise SystemExit(f"Batch {name} exists {' and '.join(has for _, has in other)}, and submit does not change that. Nothing was added. "
                             f"Without {' and '.join(option for option, _ in other)} the new jobs join it as it is; for something else use a new name.")
        if not old:
            db.execute("insert into batches(name,track,commit_sha,entry,priority,timeout,created,note,held,exclusive,gpu) values(?,?,?,?,?,?,?,?,?,?,?)",
                       (name, track, sha, entry, PRIORITY.get(track, 60) if priority is None else priority, TIMEOUT if timeout is None else timeout, time.time(), note or "", PAUSED * paused(), bool(exclusive), gpu))
        if mem is not None:
            if old and mem < limit(old) and db.execute("select 1 from jobs where batch=? and status='running' limit 1", (name,)).fetchone():
                # they keep the limit they started with, and claim counts on the one of the batch
                raise SystemExit(f"Jobs of {name} are running with a limit of {limit(old)} MiB. It can be raised now, and lowered when they have ended")
            db.execute("update batches set mem_mib=? where name=?", (mem, name))
        n = 0
        for p in jobs:
            n += db.execute("insert or ignore into jobs(batch,key,params,status) values(?,?,?,?)",
                            (name, key_of(p), json.dumps(p, sort_keys=True), "queued-gpu" if gpu else "queued")).rowcount
        db.execute("commit")
    except BaseException:
        if db.in_transaction:
            db.execute("rollback")
        raise
    return n, sha


def next_gpu(db):
    """MiB of free VRAM the next GPU job needs, or None when none is queued."""
    row = db.execute("select b.gpu from jobs j join batches b on b.name=j.batch where j.status='queued-gpu' and b.held=0 "
                     "order by b.priority, b.created, j.id limit 1").fetchone()
    return row and row["gpu"]


def claim(db, who, slot, gpu=False, floor=None, pid=None):
    """Next job for a CPU worker, or for the GPU lane. ``who`` is the machine; the lane's own name gets GPU added. ``pid`` is the process that
    will run it, if there is one already. Raises memory.Short when the job, beside those that run on the CPU and the GPU, could take the
    memory of the machine below ``floor``. All of it is one transaction, so that no two workers count on the same free memory."""
    if paused():
        return None
    db.execute("begin immediate")
    try:
        row = db.execute("select b.*, j.* from jobs j join batches b on b.name=j.batch "
                         "where j.status=? and b.held=0 order by b.priority, b.created, j.id limit 1",
                         ("queued-gpu" if gpu else "queued",)).fetchone()
        running = db.execute("select b.*, j.* from jobs j join batches b on b.name=j.batch "
                             "where j.status='running' and j.machine in (?,?)", (who, who + GPU)).fetchall()
        if row and running and (row["exclusive"] or any(r["exclusive"] for r in running)):
            row = None          # an exclusive job (timing, wall-clock faults) runs with no other job beside it
        if row and floor is not None:
            others = sum(memory.growth(r["pid"] if "pid" in r.keys() else None, limit(r)) for r in running)
            memory.room(floor, memory.growth(pid, limit(row)), others)
        if row:
            db.execute("update jobs set status='running', attempts=attempts+1, machine=?, worker=?, started=?, ended=null where id=?",
                       (who + GPU if gpu else who, slot, time.time(), row["id"]))
            runs_in(db, row, pid)
        return row
    finally:
        db.execute("commit")


def runs_in(db, row, pid):
    """Note the process of a claimed job: whoever claims the next one looks there how much of its limit this one has taken."""
    if "pid" in row.keys():
        db.execute("update jobs set pid=? where id=?", (pid, row["id"]))


def finish(db, row, who, slot, status, wall, answer, peak=None):
    """Append the result line first, then mark the job, so a crash can only repeat work, not lose it. ``peak``: MiB, see memory.Watch."""
    if status != "done":
        answer = dict(answer, parts=kept(HOME / "runs" / row["batch"] / row["key"]))
    line = dict(v=1, batch=row["batch"], key=row["key"], job=row["id"], attempt=row["attempts"] + 1, status=status,
                commit=row["commit_sha"], entry=row["entry"], machine=who, worker=slot, ended=round(time.time(), 1),
                wall_s=wall, peak_mib=peak, params=json.loads(row["params"]), native=native(row["commit_sha"]), **answer)
    folder = HOME / "results"
    folder.mkdir(exist_ok=True)
    with open(folder / (row["batch"] + ".jsonl"), "a") as f:
        fcntl.flock(f, fcntl.LOCK_EX)
        f.write(json.dumps(line) + "\n")
    db.execute("update jobs set status=?, ended=? where id=?", (status, time.time(), row["id"]))
    if "peak_mib" in row.keys():
        db.execute("update jobs set peak_mib=? where id=?", (peak, row["id"]))
    # A batch whose first five results are all failures is broken: hold it instead of burning the queue.
    c = db.execute("select sum(status='done') ok, sum(status in ('error','timeout')) bad from jobs where batch=?",
                   (row["batch"],)).fetchone()
    if not c["ok"] and c["bad"] == 5:
        db.execute("update batches set held=1 where name=?", (row["batch"],))


def results(name):
    """Latest result line per job, in submission order."""
    path = HOME / "results" / (name + ".jsonl")
    last = {}
    if path.exists():
        for line in path.read_text().splitlines():
            r = json.loads(line)
            last[r["job"]] = r
    return [last[k] for k in sorted(last)]
