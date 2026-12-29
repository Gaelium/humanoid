"""Simulation queue. Agents submit jobs here and never start simulations themselves.

  python -m simq submit --batch pkg2-base01 --track pkg2 --entry score.run:one --jobs jobs.jsonl [--commit HEAD]
  python -m simq status [BATCH]            counts per batch
  python -m simq wait BATCH [--timeout S]  block until the batch has no open jobs; exit 3 on timeout, 4 if held
  python -m simq results BATCH             latest result line per job, JSONL on stdout
  python -m simq cancel BATCH              drop queued jobs
  python -m simq retry BATCH               requeue error, timeout and cancelled jobs and lift a hold
  python -m simq compare A B               verdict agreement and every disagreement; a batch, a JSONL or a CSV each
  python -m simq submit --gpu [MIB] ...    the same on the GPU lane, one job at a time (rules: simq/gpu.py)
  python -m simq gpu [--until-empty]       the GPU lane, beside the queue; started by the lead only
  python -m simq pause [--timeout S]       no job starts any more; waits until those that run have ended. For the owner, before the arm's cable goes in
  python -m simq resume                    goes on where it was
  python -m simq smoke --entry M:F --params JSON   ONE run from the working tree, one at a time machine-wide
  python -m simq run [--workers N] [--cpus 16-31] [--until-empty] the queue itself; started by the lead only

A job is one JSON object passed to MODULE:FUNCTION, which returns one JSON object (see rig/record.py).
A job that cannot reach or plan something RETURNS a refusal; it does not raise. Five failures in a row at the
start hold the batch. status and submit say when a batch is held, for its failures or by hand, and how it is let go ("hold").
Files a job wants to keep go to the folder in $SIMQ_OUT (one per job, not tracked).
Undo every patch before returning: one process runs many jobs. An export has no .git and an empty .local.
Jobs always run from an export of a COMMIT, never from a working tree. Commit first, then submit.
A job with several runs keeps each finished one with simq.parts.keep, so that a crash later in the job doesn't lose it.
A job and everything it starts share one memory limit, submit --mem. Above it the job is stopped, and its row is an error that names the
limit and the peak. "peak_mib" in status is the largest peak of the batch, and in every result line that of the job.
A job starts only if the rest of the machine keeps enough memory even when all jobs take what they may, so a batch with a large --mem may wait
until others have ended; "waiting" in status then says so (limits and reasons: simq/memory.py).
"native" in status, wait and every result line says NOT BUILT when a commit runs on slow Python code instead of rig/*.c.
A batch name is never reused after a code change. A batch that exists keeps its priority, timeout, note and --exclusive: submit refuses another one instead of ignoring it.
"""
import argparse
import importlib
import json
import os
import subprocess
import sys
import time

from . import gpu, memory, store
from .worker import cpu_list


def counts(db, name=None):
    q = ("select b.name, b.track, b.commit_sha, b.priority, b.held, b.gpu, sum(j.status in ('queued','queued-gpu')) queued, sum(j.status='running') running, "
         "sum(j.status='done') done, sum(j.status='error') error, sum(j.status='timeout') timeout, sum(j.status='cancelled') cancelled, "
         "min(j.started) first, max(j.ended) last")
    q += ", b.mem_mib, max(j.peak_mib) peak_mib" if store.has(db, "batches", "mem_mib") and store.has(db, "jobs", "peak_mib") else ""
    q += " from batches b left join jobs j on j.batch=b.name"
    q += " where b.name=?" if name else ""
    out = [dict(r) for r in db.execute(q + " group by b.name order by b.priority, b.created", (name,) if name else ())]
    waiting = memory.waiting(store.HOME)
    for c in out:
        for k in ("mem_mib", "peak_mib"):           # only where there is something to say
            if c.get(k, 0) is None:
                del c[k]
        if waiting and c["queued"]:
            c["waiting"] = f"{waiting['why']}, since {waiting['since']}"
        if why := store.hold(db, c["name"], c["held"]):
            c["hold"] = why
        native = store.native(c["commit_sha"])
        if native not in (None, "ok"):
            c["native"] = native
        if not c.pop("gpu"):
            continue
        c["gpu"] = gpu.state() if c["queued"] or c["running"] else "done"
    return out


def main():
    ap = argparse.ArgumentParser(prog="simq", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="do", required=True)
    s = sub.add_parser("submit")
    s.add_argument("--batch", required=True)
    s.add_argument("--track", required=True, choices=sorted(store.PRIORITY))
    s.add_argument("--entry", required=True, help="module:function taking and returning one dict")
    s.add_argument("--jobs", required=True, help="JSONL file, one parameter object per line; - for stdin")
    s.add_argument("--commit", default="HEAD")
    s.add_argument("--timeout", type=float, help=f"seconds a job may take, default {store.TIMEOUT:g}. A batch that exists keeps its own, and its note and --exclusive: anything else is refused, and nothing is added")
    s.add_argument("--priority", type=int, help="lower runs first; default by track. A batch that exists keeps the one it has: another one is refused, and nothing is added")
    s.add_argument("--note")
    s.add_argument("--gpu", nargs="?", type=int, const=3328, default=0, metavar="MIB",
                   help="run on the GPU lane, under its Python 3.12 and MuJoCo 4.1.0; free VRAM needed at the start, at least 3328")
    s.add_argument("--mem", type=int, metavar="MIB", help=f"memory limit of a job and everything it starts, default {memory.LIMIT}, at most {memory.MOST}. "
                   "For a batch that exists: of the jobs that start from now on; then retry those that were stopped")
    s.add_argument("--exclusive", action="store_true", default=None, help="run these jobs with no other job beside them (timing)")
    for name in ("status", "wait", "results", "cancel", "retry"):
        p = sub.add_parser(name)
        p.add_argument("batch", nargs="?" if name == "status" else None)
        if name == "wait":
            p.add_argument("--timeout", type=float, default=0.)
    z = sub.add_parser("pause")
    z.add_argument("--timeout", type=float, default=3600.)
    sub.add_parser("resume")
    c = sub.add_parser("compare")
    c.add_argument("a")
    c.add_argument("b")
    c.add_argument("--verdict", help="field to compare; default strict, or passed in older records")
    c.add_argument("--need", type=float, default=98., help="percent")
    r = sub.add_parser("run")
    r.add_argument("--workers", type=int)
    r.add_argument("--cpus", type=cpu_list, help="logical CPUs instead of those in machine.json, e.g. 16-31")
    r.add_argument("--until-empty", action="store_true")
    g = sub.add_parser("gpu")
    g.add_argument("--cpus", type=lambda x: tuple(map(int, x.split(","))), help="monitor,job; default 26,28")
    g.add_argument("--until-empty", action="store_true")
    k = sub.add_parser("smoke")
    k.add_argument("--entry", required=True)
    k.add_argument("--params", required=True)
    a = ap.parse_args()
    if a.do == "run":
        from .worker import run
        return run(a.workers, a.until_empty, a.cpus)
    if a.do == "gpu":
        return gpu.run(a.until_empty, a.cpus)
    if a.do == "compare":
        from .compare import main as compare
        return compare(a.a, a.b, a.verdict, a.need)
    if a.do == "smoke":
        if store.paused():
            raise SystemExit("The queue is paused, and so are smoke runs: the owner may be at the arm. Only the owner resumes it.")
        memory.yield_first()
        with store.lock("smoke.lock", wait=True):
            env = store.environment(store.ROOT)
            if not os.environ.get("SIMQ_SMOKE"):
                cmd = [sys.executable, "-s", "-m", "simq", *sys.argv[1:]]
                cpu = store.machine().get("smoke_cpu")
                if cpu is not None and os.path.exists("/usr/bin/taskset"):
                    cmd = ["/usr/bin/taskset", "-c", str(cpu), *cmd]
                sys.exit(subprocess.call(cmd, cwd=store.ROOT, env=dict(env, SIMQ_SMOKE="1", SIMQ_HOME=str(store.HOME / "smoke"))))
        module, name = a.entry.split(":")
        t = time.perf_counter()
        record = getattr(importlib.import_module(module), name)(json.loads(a.params))
        print(json.dumps(dict(wall_s=round(time.perf_counter() - t, 2), record=record)))
        return None
    db = store.connect()
    if a.do == "submit":
        text = sys.stdin.read() if a.jobs == "-" else open(a.jobs).read()
        n, sha = store.submit(db, a.batch, a.track, a.commit, a.entry, [json.loads(x) for x in text.splitlines() if x.strip()],
                              a.timeout, a.priority, a.note, a.exclusive, max(a.gpu, 3328) if a.gpu else 0, a.mem)
        b = db.execute("select track, priority, held from batches where name=?", (a.batch,)).fetchone()
        print(f"{a.batch}: {n} jobs added at {sha[:9]}, priority {b['priority']}" + f". The batch belongs to track {b['track']}, not to {a.track}" * (b["track"] != a.track))
        if why := store.hold(db, a.batch, b["held"]):
            print(f"{a.batch} is {why}")
    elif a.do == "status":
        for c in counts(db, a.batch):
            print(json.dumps(c))
    elif a.do == "wait":
        end = time.time() + a.timeout if a.timeout else None
        while True:
            c = counts(db, a.batch)
            if not c:
                raise SystemExit("No such batch")
            if c[0]["held"] and c[0]["held"] != store.PAUSED:
                print(json.dumps(c[0]))
                sys.exit(4)
            if not (c[0]["queued"] or c[0]["running"]):
                print(json.dumps(c[0]))
                return None
            if end and time.time() > end:
                print(json.dumps(c[0]))
                sys.exit(3)
            time.sleep(2)
    elif a.do == "results":
        for line in store.results(a.batch):
            print(json.dumps(line))
    elif a.do == "cancel":
        print(db.execute("update jobs set status='cancelled' where batch=? and status in ('queued','queued-gpu')",
                         (a.batch,)).rowcount, "cancelled")
    elif a.do == "retry":
        lane = db.execute("select gpu from batches where name=?", (a.batch,)).fetchone()
        n = db.execute("update jobs set status=? where batch=? and status in ('error','timeout','cancelled')",
                       ("queued-gpu" if lane and lane["gpu"] else "queued", a.batch)).rowcount
        db.execute("update batches set held=? where name=?", (store.PAUSED * store.paused(), a.batch))
        print(n, "requeued")
    elif a.do == "pause":
        store.pause(db)
        end, told = time.time() + a.timeout, None
        while why := store.at_work():
            if why != told:
                print(f"Paused: nothing new starts. Not at rest yet: {' and '.join(why)}. Waiting; you may leave this window and ask again with the same command.", flush=True)
                told = why
            if time.time() > end:
                sys.exit(3)
            time.sleep(1)
        print("The queue is at rest and stays so until: python -m simq resume")
    elif a.do == "resume":
        store.resume(db)
        print("The queue goes on.")
