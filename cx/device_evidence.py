"""Audit sustained isolated device operation using one launch, its own clock and fresh physics."""
from datetime import datetime
import json
import re
import sys

from . import epoch_lease, epoch_read, garment_epoch, garment_read, gpu_usage
from . import isolated_device as run, isolated_read, thermal_epoch
from .co_report import parse, read
from .co_run import JOBS, require
from .feed import save
from .garment_load import table
from .reference import sha


def sync(recorded, samples):
    """NVML records the delivered state. The extra clock records the preceding state."""
    require(len(recorded) == len(samples) > 1)
    state = False
    elapsed = recorded[0]["t"]-samples[0]["s"]
    result = []
    for r, d in zip(recorded, samples, strict=True):
        require(r["paused"] == state and d["state"] in ("rest","run") and
                r["package"] == d["cpu"] and r["lane"] == d["core_worker"]
                and r["guard"] == d["core_guard"] and abs(d["utc"]-r["utc"]) <= .05
                and abs(r["t"]-elapsed-d["s"]) <= .001 and not d["hold"] and
                0 < d["temp"] < 74 and d["free"] >= 2304, "Mismatched device poll")
        result.append(dict(r,t=r["utc"],gpu=d["temp"],util=d["util"],allocation=d["worker"],free=d["free"]))
        state = d["state"] == "rest"
    return result


def measured(rows, start, stop, cost, elapsed, *, exchanges):
    """Include setup in the peaks and charge it in the rate. Measure duration only while loaded."""
    require(0 < cost <= elapsed and exchanges > 0)
    summary = thermal_epoch.sustained(rows, start, stop, work=True, device=True)
    summary.update(observed_cpu_pct=100.*cost/elapsed, gross_exchanges_s=exchanges/elapsed,
                   fresh_exchanges_s=exchanges/(stop-start), elapsed_s=elapsed)
    summary["qualified"] &= summary["observed_cpu_pct"] <= 12.5
    return summary


def verify(key):
    require(re.fullmatch("physics-[a-f0-9]{32}", key))
    folder = run.BASE/key
    require(folder.resolve() == folder and not (folder/"stopped.json").exists())
    end = garment_epoch.load(folder/"end.json")
    require({"start.json","fresh.json","result.json"} <= end["files"].keys())
    meta = garment_epoch.load(folder/"start.json")
    audit = run.registration(meta)
    for name, digest in end["files"].items():
        require(re.fullmatch(r"(start|fresh|result|tick-\d+)\.json", name)
                or (audit is not None and re.fullmatch(r"window-\d{4}\.json",name)))
        epoch_read.checked(folder, name, digest)
    for prefix in ("tick-","window-"):
        require({p.name for p in folder.glob(prefix+"*.json")} == {k for k in end["files"] if k.startswith(prefix)})
    proof, stage, cell = meta["proof"], meta["stage"], meta["cell"]
    require(re.fullmatch("probe-[a-f0-9]{32}", proof["probe"]))
    probe = json.loads(epoch_read.checked(run.BASE/proof["probe"], "end.json", proof["receipt"]))
    probe_start = json.loads(epoch_read.checked(run.BASE/proof["probe"], "start.json", probe["start_sha256"]))
    require(probe["exit"] == 0 and probe["report"]["values"] == 4194304 and probe["report"]["driver_EGL"]
            and probe["stop"] < meta["binding"]["utc"] < meta["start"] and
            probe_start["boot_sha256"] == proof["boot_sha256"] and
            probe_start["counters"] == probe["counters"] == proof["counters"] == end["counters"]
            and 0 < end["stop"]-meta["start"] <= meta["timeout"] == run.LIMIT[stage])
    label = f"cloth-garment-{cell}-{stage}-resume"
    require(meta["guard"] == label+"-"+key[8:]+".csv" and
            re.fullmatch("gpu-"+label+r"-[0-9]{8}T[0-9]{6}-[0-9]+\.log", meta["log"]))
    epoch_read.checked(run.LOGS, meta["log"], end["log_sha256"])
    source = epoch_read.checked(JOBS/"device", meta["guard"], end["guard_sha256"])
    device = parse(source)
    path = folder/"clock.csv"
    epoch_read.validate_binding(meta["binding"], path, run.LOCKS, proof["boot_sha256"])
    raw = isolated_read.clock_prefix(path, end["clock"])
    require(len(raw) == path.stat().st_size and meta["prefix"]["bytes"] < len(raw))
    prefix = isolated_read.clock_prefix(path, meta["prefix"])
    require(raw.startswith(prefix))
    clock = isolated_read.decode(raw)
    n = meta["prefix"]["samples"]
    prior = clock[:n]
    require(epoch_lease.recent(prior, prior[-1]["t"]) == meta["admission"])
    rows = sync(clock[n:], device)
    require(prior[-1]["utc"] <= meta["start"] <= rows[0]["utc"] and
            0 <= end["stop"]-rows[-1]["utc"] <= 1.)
    trial = garment_epoch.jobs(cell,stage)[-1]
    result = garment_epoch.load(folder/"result.json")
    report = read(garment_epoch.directory(cell)/(stage+".json"))
    require(trial["stage"] == result["stage"] == stage and trial["cell"] == result["cell"] == cell and
            trial["run"] == result["run"] and trial["guard_sha256"] == end["guard_sha256"]
            and trial["schedule"]["log_sha256"] == end["log_sha256"]
            and result["report_sha256"] == sha(report)
            and meta["start"] <= result["start"] < datetime.fromisoformat(trial["utc"]).timestamp()
            < result["stop"] <= end["stop"])
    boundary = garment_read.START+table.END[stage]
    work = garment_read.activity_window(folder, device, trial["restored"], boundary, False)
    start = garment_epoch.load(folder/"fresh.json")["utc"]
    stop = garment_epoch.load(folder/f"tick-{boundary-1}.json")["utc"]
    require(work["timed"] == json.loads(report)["progress"]["fresh"] and
            result["start"] <= start < stop <= result["stop"] and work["allocated_s"] > 0 and
            work["mean_GPU_pct"] > 0 and 0 < result["cpu_s"] <= end["cpu_ns"]*1.e-9+.1)
    summary = measured(rows, start, stop, max(result["cpu_s"],end["cpu_ns"]*1.e-9),
                       end["stop"]-meta["start"], exchanges=work["timed"])
    digest, samples = gpu_usage.samples_for(key,meta)
    worker = gpu_usage.coverage(samples,start,stop)
    summary["qualified"] &= bool(worker["peak_sm_pct"] and not worker["missing_minutes"]
                                 and not worker["missing_last_five"])
    require(("marks" in result) == ("wall" in trial["schedule"]) == (audit is not None))
    if audit is not None:
        from . import device_pacing
        summary["pacing"] = device_pacing.verify(folder,clock[n:],device,meta,result)
    return dict(batch="cxthermal22", mode="device", guard=key, end_sha256=sha(read(folder/"end.json")),
                worker_sha256=digest, process=worker,
                boot_sha256=proof["boot_sha256"], work=work, whole_guard=trial["schedule"],
                cell=cell, stage=stage, result=sha(report), native=None, **summary)


if __name__ == "__main__":
    key, = sys.argv[1:]
    answer = verify(key)
    receipt = run.BASE/key/"review.json"
    if receipt.exists():
        require(garment_epoch.load(receipt) == answer)
    else:
        save(receipt, answer)
    print(json.dumps(answer, sort_keys=True, indent=2, allow_nan=False))
