"""Single writer, atomic per-job results and explicit interruption history."""
from concurrent.futures import FIRST_COMPLETED, ProcessPoolExecutor, wait
from dataclasses import asdict
from datetime import datetime, timezone
import json
import multiprocessing
import os
from pathlib import Path
import platform
import resource
import sys
import time
import traceback
from uuid import uuid4

from .dynamics import trial
from .frozen import activate
from .studies import jobs
from .reference import ROOT, sha

TARGET = ROOT.parent


def compact(rec):
    return json.dumps(rec, sort_keys=True, allow_nan=False, separators=(",", ":"))


def store(path, item):
    # Publish a complete file without ever overwriting an older attempt.
    data = compact(item)+"\n"
    temp = path.with_suffix("."+uuid4().hex+".pending")
    with temp.open("x") as f:
        f.write(data)
        f.flush()
        os.fsync(f.fileno())
    os.link(temp, path)
    temp.unlink()


def now():
    return datetime.now(timezone.utc).isoformat()


def perform(job, batch):
    started = now()
    t, cpu = time.monotonic(), time.process_time()
    try:
        rows = trial(job, batch)
        result = dict(rows=rows)
    except Exception:
        result = dict(error=traceback.format_exc())
    result.update(started=started, finished=now(), wall_s=time.monotonic()-t,
                  cpu_s=time.process_time()-cpu, peak_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,
                  job=job.key, request=asdict(job), human_interventions=0)
    return result


def schedule(plan, batch, workers, limit):
    for name in ("starts", "completed", "launches"):
        (TARGET/name).mkdir(exist_ok=True)
    done = TARGET/"completed"
    seen = {p.stem for p in done.glob("*.json")}
    todo = [j for j in plan if j.key not in seen]
    if limit:
        todo = todo[:limit]
    execution = uuid4().hex
    store(TARGET/"launches"/(execution+".json"),
          dict(utc=now(), workers=workers, limit=limit, jobs=[j.key for j in todo],
               affinity=sorted(os.sched_getaffinity(0)), load=os.getloadavg()))
    total, count = len(todo), 0
    print(f"{batch} scheduling {total} jobs with {workers} CPU workers", flush=True)
    pending = {}
    faults = []
    # All modules are from the checked snapshot. Fork before initializing any simulation or GL.
    with ProcessPoolExecutor(max_workers=workers, mp_context=multiprocessing.get_context("fork")) as pool:
        while pending or todo:
            paused = (TARGET.parent/"pause").exists() or (TARGET/"pause").exists()
            while todo and len(pending) < workers and not paused and not faults:
                job = todo.pop(0)
                attempt = job.key+"-"+execution
                store(TARGET/"starts"/(attempt+".json"), dict(utc=now(), request=asdict(job)))
                pending[pool.submit(perform, job, batch)] = job
            if not pending:
                break
            finished, _ = wait(pending, return_when=FIRST_COMPLETED)
            for future in finished:
                job = pending.pop(future)
                item = future.result()
                item["execution"] = execution
                store(done/(job.key+".json"), item)
                count += 1
                if "error" in item:
                    faults.append(job.key)
                    print(item["error"], flush=True)
                print(f"{count}/{total} {job.key} {item['wall_s']:.2f}s", flush=True)
    if faults:
        raise RuntimeError(f"Blocked jobs retained for diagnosis {faults}")
    if todo:
        print(f"Paused with {len(todo)} jobs pending in this invocation", flush=True)


def main():
    import numpy
    import scipy
    import mujoco
    if TARGET.name == ".local" or not (TARGET/"source.json").is_file():
        raise RuntimeError("Use python -m cx.launch")
    src = json.loads((TARGET/"source.json").read_text())
    batch = src["batch"]
    if batch != TARGET.name or os.environ.get("CUDA_VISIBLE_DEVICES") != "":
        raise ValueError("CPU runner expects an isolated experiment folder")
    fable_subset = activate()
    plan, sample = jobs(batch)
    digest = sha(compact([asdict(job) for job in plan]).encode())
    report = dict(**src, jobs_sha256=digest, fable_subset=fable_subset, n=len(plan), diagnostic=sample,
                  python=platform.python_version(), numpy=numpy.__version__, scipy=scipy.__version__,
                  mujoco=mujoco.__version__, processor=platform.machine(), gpu=False, split="development")
    path = TARGET/"manifest.json"
    if path.exists():
        if json.loads(path.read_text()) != report:
            raise ValueError("Resume requires identical source, versions and requests")
    else:
        store(path, report)
    known = {job.key:job for job in plan}
    for p in (TARGET/"completed").glob("*.json"):
        result = json.loads(p.read_text())
        if (p.stem not in known or result["job"] != p.stem or "error" in result or
                compact(result["request"]) != compact(asdict(known[p.stem]))):
            raise ValueError(f"Review the blocked or mismatched job {p.stem}")
    panel, workers, limit = sys.argv[1:]
    schedule(plan[:sample] if panel == "diagnostic" else plan, batch, int(workers), int(limit))


if __name__ == "__main__":
    main()
