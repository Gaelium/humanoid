"""Passive worker-specific NVML readings. Never use board activity as a process metric."""
import json
import os
from pathlib import Path
import re
import sys
import time

from .co_run import birth, require
from .reference import ROOT
from .thermal_epoch import BASE


def worker(folder, start):
    # Identify the actual supervised Python child. No attribution via the desktop's load.
    owner = start["binding"]
    parent = Path("/proc")/str(owner["pid"])
    require(birth(parent) == owner["birth"])
    expected = "cx.isolated_device" if folder.name.startswith("physics-") else "cx.warp_run"
    for pid in (parent/"task"/parent.name/"children").read_text().split():
        proc = Path("/proc")/pid
        try:
            tail = (proc/"cmdline").read_bytes().split(b"\x00")[-4:]
            if tail == [b"-m",expected.encode(),folder.name.encode(),b""]:
                return int(pid), birth(proc)
        except FileNotFoundError:
            continue


def process_samples(samples, pid, last):
    by_time = {r.timeStamp:(r.smUtil,r.memUtil) for r in samples if r.pid == pid and r.timeStamp > last}
    require(all(0 <= sm <= 100 and 0 <= mem <= 100 for sm,mem in by_time.values()))
    return [[stamp,*by_time[stamp]] for stamp in sorted(by_time)]


def observe(key):
    import pynvml as nv
    require(re.fullmatch("(physics|warp)-[0-9a-f]{32}",key) and os.sched_getaffinity(0) == {22}
            and os.getpriority(os.PRIO_PROCESS,0) == 19 and os.environ.get("CUDA_VISIBLE_DEVICES") == "")
    folder = BASE/key
    dest = ROOT/".local/review"/(key+"-worker.jsonl")
    require(folder.resolve() == folder and folder.is_dir() and dest.resolve() == dest)
    def done():
        return any((folder/n).exists() for n in ("stopped.json","end.json"))
    t0 = time.monotonic()
    while not (folder/"start.json").exists():
        require(not done() and time.monotonic()-t0 < 420.)
        time.sleep(.5)
    meta = json.loads((folder/"start.json").read_bytes())
    who = None
    while who is None:
        require(not done() and time.time()-meta["start"] < 30.)
        who = worker(folder,meta)
        if who is None:
            time.sleep(.2)
    pid, tick = who
    last = int(meta["start"]*1.e6)
    nv.nvmlInit()
    try:
        dev = nv.nvmlDeviceGetHandleByIndex(0)
        with dest.open("x",buffering=1) as log:
            print(json.dumps(dict(guard=key,pid=pid,birth=tick,start=meta["start"])),file=log)
            while True:
                require(time.time()-meta["start"] < meta["timeout"]+15.)
                try:
                    samples = nv.nvmlDeviceGetProcessUtilization(dev,0)
                except nv.NVMLError_NotFound:
                    samples = []
                for row in process_samples(samples,pid,last):
                    print(json.dumps(row),file=log)
                    last = row[0]
                if done():
                    break
                if Path("/proc",str(pid)).exists():
                    try:
                        require(birth(Path("/proc",str(pid))) == tick, "Worker PID changed")
                    except FileNotFoundError:
                        pass
                time.sleep(.6)
    finally:
        nv.nvmlShutdown()


def stats(rows, begin, end):
    """Only average samples the driver actually returned. Absent periods are unmeasured."""
    require(end > begin and all(a[0] < b[0] for a,b in zip(rows,rows[1:])))
    readings = [(t*1.e-6,x) for t,x,_ in rows if begin <= t*1.e-6 <= end]
    times = [begin]+[t for t,x in readings]+[end]
    sm = [x for t,x in readings]
    require(all(0 <= x <= 100 for x in sm))
    return dict(samples=len(sm),mean_reported_sm_pct=sum(sm)/len(sm) if sm else None,
                peak_sm_pct=max(sm,default=None),max_gap_s=max(b-a for a,b in zip(times,times[1:])))


def coverage(rows, begin, end):
    """A busy desktop or an allocated context alone cannot establish useful minutes."""
    from bisect import bisect_left
    summary = stats(rows,begin,end)
    active = [stamp*1.e-6 for stamp,sm,_ in rows if sm > 0]
    n = int((end-begin)//60)
    def missing(left):
        return bisect_left(active,left) == bisect_left(active,left+60)
    return dict(**summary, missing_minutes=[i+1 for i in range(n) if missing(begin+60*i)],
                missing_last_five=[i for i in range(1,min(n,5)+1) if missing(end-60*i)])


def samples_for(key,start):
    from .co_report import read
    from .reference import sha
    require(re.fullmatch("(physics|warp)-[0-9a-f]{32}",key))
    raw = read(ROOT/".local/review"/(key+"-worker.jsonl"))
    meta,*rows = map(json.loads,raw.splitlines())
    require(meta["guard"] == key and meta["start"] == start["start"] and meta["birth"] > 0
            and meta["pid"] > 0 and all(0 <= sm <= 100 and 0 <= mem <= 100 for t,sm,mem in rows))
    return sha(raw), rows


def measure(key):
    """Use the verified fresh window and charge reconstruction and cool entry separately."""
    from .co_report import read
    from .reference import sha
    require(re.fullmatch("(physics|warp)-[0-9a-f]{32}",key))
    folder = BASE/key
    start,end = [json.loads(read(folder/(name+".json"))) for name in ("start","end")]
    digest, rows = samples_for(key,start)
    require(not (folder/"stopped.json").exists())
    for name in ("start.json","result.json"):
        require(sha(read(folder/name)) == end["files"][name])
    result = json.loads(read(folder/"result.json"))
    if key.startswith("physics-"):
        review = json.loads(read(folder/"review.json"))
        require(review["end_sha256"] == sha(read(folder/"end.json")) and review["guard"] == key
                and review["result"] == result["report_sha256"] and review["worker_sha256"] == digest)
        begin = json.loads(read(folder/"fresh.json"))["utc"]
        stop = max(json.loads(read(p))["utc"] for p in folder.glob("tick-*.json"))
        require(abs(stop-begin-review["seconds"]) < .001)
        exchanges = review["work"]["timed"]
        steps = exchanges*60
        unit = "new shell substeps"
        useful = stop-begin
        peak = review["full"]["peak_allocation"]
    else:
        from cxcloth.run_records import reconcile
        device = read(folder/"device.csv")
        log = read(folder/"worker.log")
        require(sha(device) == end["files"]["device.csv"] and sha(log) == end["files"]["worker.log"]
                and end["status"] == 0 and start["proof"]["counters"] == end["counters"])
        line, = re.findall(rb"^Device measurements (.+)$",log,re.M)
        metrics = json.loads(line)
        reconcile(device,metrics)
        require(metrics["exit"] == 0 and metrics["light"] and metrics["peak_worker_MiB"] > 0)
        peak = metrics["peak_worker_MiB"]
        work = result["work"]
        begin,stop,steps = work["start"],work["stop"],work["steps"]
        useful = work.get("gpu_work_s",stop-begin)
        unit = work.get("unit","timed world steps")
        exchanges = None
    a,b = start["start"],end["stop"]
    gross = b-start["binding"]["utc"]
    require(gross > b-a and a <= begin < stop <= b and steps > 0 and 0 < useful <= stop-begin+.001)
    return dict(guard=key,source_sha256=digest,unit=unit,steps=steps,exchanges=exchanges,
                peak_worker_MiB=peak,useful_s=useful,measured_span_s=stop-begin,elapsed_s=b-a,
                including_cool_s=gross,useful_per_s=steps/useful,gross_per_s=steps/(b-a),
                including_cool_per_s=steps/gross,worker=stats(rows,a,b),span_worker=stats(rows,begin,stop))


if __name__ == "__main__":
    if len(sys.argv) == 2:
        observe(sys.argv[1])
    else:
        action,name = sys.argv[1:]
        require(action == "report" and os.environ.get("CUDA_VISIBLE_DEVICES") == "")
        print(json.dumps(measure(name),indent=2,sort_keys=True,allow_nan=False))
