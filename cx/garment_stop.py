"""Authenticate cutoff checkpoints, the sealed travel pause and the zero-work launch."""
import csv
from datetime import datetime
from io import StringIO
import json
from math import isfinite
import os
from pathlib import Path
import re
import sys
import tarfile

from . import cool, device_evidence, epoch_lease, epoch_probe, epoch_read, gpu_usage
from . import garment_epoch as g, garment_read, isolated_device as run, isolated_read, thermal_epoch
from .co_report import parse, read
from .co_run import JOBS, require
from .feed import save
from .garment_load import FOLDER, table
from .reference import ROOT, sha
from cxcloth.run_records import reconcile

EMPTY = "physics-43941c250c014e90b27df10bf3121204"
EMPTY_LOG = "gpu-cloth-garment-reachlong-grip-resume-20261218T184546-690487.log"
EMPTY_REVIEW = "df2fc1df78f9ea06b24a7503fdc923a9f35f319171b628a6ff44925faef2d1e9"
TRAVEL = "physics-678528a08f024b6c9e92ba3a73bb9746"
TRAVEL_DIR = ROOT/".local/cx01/travel-20261219"
TRAVEL_INVENTORY = "5109442a8d05b2d29d9d487a0efb994360d8d71c353a6efecd8989ae300243a2"
TRAVEL_MANIFEST = "f8685b7537cd3ee7a7a50c76b1554c63120defc2876b0b16cf10eefd5f5b1591"


def travel_record():
    """Only the original pause marker, moved intact at the owner's return, is evidence."""
    record = json.loads(epoch_read.checked(TRAVEL_DIR,"stop-inventory.json",TRAVEL_INVENTORY))
    archived = TRAVEL_DIR/"owner.pause"
    marker = record["marker"]
    st = archived.lstat()
    require(archived.resolve() == archived and archived.is_file() and st.st_nlink == 1
            and st.st_ino == marker["inode"] and st.st_mtime_ns == marker["mtime_ns"]
            and st.st_size == marker["bytes"] == 0 and ROOT/marker["path"] == JOBS/"pause"
            and record["guard"] == TRAVEL and record["qualified"] is False
            and record["sampler_complete"] is False and record["sampler_exit"] == 143,
            "Travel marker does not match the owner pause")
    return record


def travel_files():
    raw = epoch_read.checked(TRAVEL_DIR,"long.sha256",TRAVEL_MANIFEST)
    return {ROOT/name:digest for digest,name in (line.split("  ",1) for line in raw.decode().splitlines())}


def travel_history(path,meta,record,idle):
    """Replay the retired probe only as history. Admission always uses the new idle screen."""
    proof = meta["proof"]
    old, end = epoch_probe._recorded(proof["probe"])
    prior = thermal_epoch.idle(old["trace"])
    require(path == run.BASE/TRAVEL and proof["receipt"] == sha(read(run.BASE/proof["probe"]/"end.json"))
            and prior["screened"] and old["trace"] == proof["trace"] and prior["sha256"] == old["idle_sha256"]
            and prior["end"] <= old["start"] < end["stop"] < meta["binding"]["utc"]
            and proof["boot_sha256"] == old["boot_sha256"] == record["old_boot_sha256"] != idle["boot_sha256"]
            and prior["last_counters"] == old["counters"] == end["counters"] == proof["counters"]
            == record["counters_after"] and record["counters_unchanged"] is True
            and record["logical_limits_kHz"] == [4500000]*16+[4100000]*16)
    manifest = travel_files()
    source = TRAVEL_DIR.parent/"host-20261217"/(TRAVEL+"-sources.tar")
    # The original launch used the pre-reboot source tree. Verify the archived bytes separately.
    require(sha(read(source)) == manifest[source])
    with tarfile.open(source,"r") as archive:
        require(sorted(archive.getnames()) == sorted("cx/"+name for name in meta["files"]))
        for name,digest in meta["files"].items():
            item = archive.getmember("cx/"+name)
            require(item.isfile() and sha(archive.extractfile(item).read()) == digest)
    files = g.directory("friclong")
    for p,digest in manifest.items():
        if p.is_relative_to(files.parent) or p.is_relative_to(run.LOGS) or p.is_relative_to(path):
            require(sha(read(p)) == digest, "Changed pre-travel evidence")


def travel_prefix(record):
    return dict(blocks=record["blocks"], exchanges=record["exchanges"], rewind=record["next_tick"],
                cell="friclong", chain=record["chain_sha256"], root=record["root_sha256"])


def check_travel_receipt(review):
    record = travel_record()
    manifest = travel_files()
    sampler = ROOT/".local/review"/(TRAVEL+"-worker.jsonl")
    require(re.fullmatch("[0-9a-f]{64}", review["review_boot"])
            and review["review_boot"] != record["old_boot_sha256"]
            and review["cell"] == "friclong" and review["stage"] == "full"
            and review["folder"] == TRAVEL and review["run"] == record["worker_run"]
            and review["stopped_sha256"] == record["stop_sha256"] and review["reason"] == "owner travel pause"
            and review["prefix"] == travel_prefix(record) and review["restored"] == table.END["grip"]
            and review["steps"] == record["fresh_saved_substeps"] == 48000
            and review["marked_exchanges"] == 800 and review["qualified"] is False
            and review["resume"] is True and review["sampler_complete"] is False
            and review["worker_sha256"] == manifest[sampler] == sha(read(sampler))
            and review["inventory_sha256"] == TRAVEL_INVENTORY
            and not {"fresh_steps_s","gross_steps_s","including_cool_steps_s"}.intersection(review))


def no_journal(path):
    """Validate the exact reviewed supervisor failure. It has no worker progress or rewind."""
    require(path == run.BASE/EMPTY and path.resolve() == path and
            {p.name for p in path.iterdir()} == {"start.json","stopped.json","clock.csv"})
    raw = read(ROOT/"cxcloth/results/cxcloth17_reachlong_grip_launch_stop.json")
    require(sha(raw) == EMPTY_REVIEW)
    review = json.loads(raw)
    start = json.loads(epoch_read.checked(path,"start.json",review["start_sha256"]))
    end = json.loads(epoch_read.checked(path,"stopped.json",review["stopped_sha256"]))
    require(review["folder"] == path.name and start["stage"] == "grip" and start["cell"] == "reachlong"
            and start["log"] == end["log"] == review["log"] == EMPTY_LOG
            and start["guard"] == end["guard"] == review["guard"] and folder(start["guard"]) == path
            and end["error"] == "Unexpected supervisor command" and run.registration(start) is None
            and end["files"] == {"start.json":review["start_sha256"]} and
            review["steps"] == review["sm_samples"] == review["peak_worker_MiB"] == 0
            and review["work_started"] is False and review["qualification"] is False)
    epoch_read.checked(run.LOGS,EMPTY_LOG,review["log_sha256"])
    epoch_read.checked(JOBS/"device",review["guard"],review["guard_sha256"])
    epoch_read.checked(ROOT/".local/review",EMPTY+"-worker.jsonl",review["sampler_sha256"])
    clock = path/"clock.csv"
    epoch_read.validate_binding(start["binding"],clock,run.LOCKS,start["proof"]["boot_sha256"])
    stream = isolated_read.clock_prefix(clock,end["clock"])
    require(len(stream) == clock.stat().st_size and sha(stream) == review["clock_sha256"] and
            stream.startswith(isolated_read.clock_prefix(clock,start["prefix"])))
    prior = isolated_read.decode(stream)[:start["prefix"]["samples"]]
    require(epoch_lease.recent(prior,prior[-1]["t"]) == start["admission"])
    parent = receipt(run.BASE/review["prior"])
    require(parent["prefix"] == start["checkpoint"]["prefix"] == review["prefix"]
            and start["checkpoint"]["stops"] == [parent["stopped_sha256"]])
    for header in g.directory("reachlong").glob("*.start.json"):
        stamp = datetime.fromisoformat(g.load(header)["utc"]).timestamp()
        require(not start["start"] <= stamp <= end["stop"],"Unexpected journal for a rejected launch")
    return review


def folder(guard):
    match = re.fullmatch(r"cloth-garment-(?:(?:(?:short|long)[01]|(?:(?:reach|open|fric)(?:long|short)|(?:soft|wrap)short))-(?:grip|full)|lift44-full|combinedlong-grip)-resume-([a-f0-9]{32})\.csv",guard)
    require(match)
    return run.BASE/("physics-"+match[1])


def abort_rows(raw, data, *, key=None):
    """Retain the final abort. The extra CPU clock ends immediately before it."""
    reconcile(raw,data)
    lines = raw.splitlines(keepends=True)
    rows = parse(b"".join(lines[:-1]))
    last, = csv.DictReader(StringIO((lines[0]+lines[-1]).decode()))
    for name in last.keys()-{"utc","state"}:
        last[name] = float(last[name])
        require(isfinite(last[name]))
    last["utc"] = datetime.fromisoformat(last["utc"]).timestamp()
    dt = last["s"]-rows[-1]["s"]
    require(data["exit"] == -9 and data["light"] and last["state"] == "abort"
            and 0 < dt <= 1. and 0 < last["utc"]-rows[-1]["utc"] <= 1.
            and abs(last["utc"]-rows[-1]["utc"]-dt) < .05
            and last["hold"] == last["foreign"] == last["locked"] == 0
            and last["throttle_guard"] == last["throttle_worker"] == 0
            and 0 < last["core_guard"] < 76 and 0 < last["core_worker"] < 76
            and 0 < last["temp"] < 74 and last["free"] >= 2304 and 0 <= last["util"] <= 100,
            "Incomplete or unsafe terminal observation")
    if key == TRAVEL:
        record = travel_record()
        guard = JOBS/"device"/("cloth-garment-friclong-full-resume-"+TRAVEL[8:]+".csv")
        require(sha(raw) == travel_files()[guard] and len(rows)+1 == record["guard_rows"]
                and rows[-1]["utc"] < record["marker"]["mtime_ns"]*1.e-9 <= last["utc"]
                and rows[-1]["state"] == "rest" and 0 < last["cpu"] < 85
                and all(0 < r["core_guard"] < 76 and not r["hold"] for r in rows),
                "Unverified owner stop or monitoring gap")
    else:
        require(85 <= last["cpu"] < 94, "Only a verified package cutoff is covered")
    return rows+[last]


def stopped(path):
    require(path.parent == run.BASE and path.resolve() == path and
            re.fullmatch(r"physics-[a-f0-9]{32}",path.name) and
            not any((path/p).exists() for p in ("end.json","result.json","review.json")))
    stop = g.load(path/"stopped.json")
    require(folder(stop["guard"]) == path and {"start.json","fresh.json"} <= stop["files"].keys())
    if path.name == TRAVEL:
        record = travel_record()
        require(stop["error"] == "Local pause or monitoring gap"
                and sha(read(path/"stopped.json")) == record["stop_sha256"]
                and stop["clock"]["samples"] == 9604)
    else:
        require(stop["error"] == "End complementary work at the extra thermal or memory threshold")
    meta = g.load(path/"start.json")
    for name,digest in stop["files"].items():
        require(re.fullmatch(r"(start|fresh|tick-\d+)\.json",name)
                or ("pacing" in meta and re.fullmatch(r"window-\d{4}\.json",name)))
        epoch_read.checked(path,name,digest)
    for prefix in ("tick-","window-"):
        require({p.name for p in path.glob(prefix+"*.json")} == {k for k in stop["files"] if k.startswith(prefix)})
    cell,stage = meta["cell"],meta["stage"]
    label = f"cloth-garment-{cell}-{stage}-resume"
    require(((cell in table.ORDER and stage in table.END) or (stage,cell) in g.PAIR_ORDER)
            and meta["guard"] == stop["guard"] == label+"-"+path.name[8:]+".csv"
            and meta["log"] == stop["log"] and re.fullmatch("gpu-"+label+r"-[0-9]{8}T[0-9]{6}-[0-9]+\.log",meta["log"]))
    return stop,meta


def receipt(path):
    stop,meta = stopped(path)
    review = g.load(path/"review-stop.json")
    require(review["folder"] == path.name and review["stopped_sha256"] == sha(read(path/"stopped.json"))
            and review["qualified"] is False and review["resume"] is True and review["stop"] == stop["stop"]
            and review["cell"] == meta["cell"] and review["stage"] == meta["stage"]
            and re.fullmatch("[a-f0-9]{32}",review["run"]) and re.fullmatch(r"[a-f0-9]{32}\.jsonl",review["trace"]))
    epoch_read.checked(g.directory(meta["cell"]),review["run"]+".start.json",review["header_sha256"])
    epoch_read.checked(JOBS/"device",meta["guard"],review["guard_sha256"])
    epoch_read.checked(run.LOGS,meta["log"],review["log_sha256"])
    epoch_read.checked(JOBS/"heat",review["trace"],review["idle_sha256"])
    require(stop["clock"]["bytes"] == (path/"clock.csv").stat().st_size)
    isolated_read.clock_prefix(path/"clock.csv",stop["clock"])
    if path.name == TRAVEL:
        check_travel_receipt(review)
    return review


def review(key,trace):
    path = run.BASE/key
    stop,meta = stopped(path)
    proof,cell,stage = meta["proof"],meta["cell"],meta["stage"]
    audit = run.registration(meta)
    idle = thermal_epoch.admit_idle(trace)
    require(stop["stop"] < idle["start"] and 0 < stop["stop"]-meta["start"] <= meta["timeout"] == run.LIMIT[stage])
    if key == TRAVEL:
        record = travel_record()
        travel_history(path,meta,record,idle)
    else:
        require(proof == epoch_probe.verified(proof["probe"]) and proof["boot_sha256"] == idle["boot_sha256"]
                and proof["counters"] == idle["last_counters"])
    guard = read(JOBS/"device"/meta["guard"])
    log = read(run.LOGS/meta["log"])
    line, = re.findall(rb"^Device measurements (.+)$",log,re.M)
    data = json.loads(line)
    rows = abort_rows(guard,data,key=key)
    clock = path/"clock.csv"
    epoch_read.validate_binding(meta["binding"],clock,run.LOCKS,proof["boot_sha256"])
    raw = isolated_read.clock_prefix(clock,stop["clock"])
    require(len(raw) == clock.stat().st_size and raw.startswith(isolated_read.clock_prefix(clock,meta["prefix"])))
    n = meta["prefix"]["samples"]
    records = isolated_read.decode(raw)
    prior = records[:n]
    require(epoch_lease.recent(prior,prior[-1]["t"]) == meta["admission"])
    device_evidence.sync(records[n:],rows[:-1])
    if audit is not None:
        from . import device_pacing
        device_pacing.caps()
        device_pacing.verify(path,records[n:],rows[:-1],meta,None)
    require(prior[-1]["utc"] <= meta["start"] <= rows[0]["utc"] and 0 <= stop["stop"]-rows[-1]["utc"] <= 1.)
    files = g.directory(cell)
    require(not any((files/name).exists() for name in ("failed.json",stage+".json","full.json")))
    headers = [(g.load(p),sha(read(p))) for p in files.glob("*.start.json")]
    (header,digest), = [(h,s) for h,s in headers if
                        rows[0]["utc"] <= datetime.fromisoformat(h["utc"]).timestamp() <= rows[-1]["utc"]]
    fresh = g.load(path/"fresh.json")
    restored = fresh["tick"]-garment_read.START
    start = meta.get("checkpoint") or (g.load(run.BASE/"long0-prefix.json") if stage == "grip"
                                       else dict(exchanges=table.END["grip"]))
    if cell in g.PAIR_CELLS:
        require(start["registration"] == sha(read(files/"registration.json"))
                and start["setup"] == sha(read(g.pair_for(cell).SETUP)))
        start = start.get("prefix",dict(exchanges=0 if stage == "grip" else table.END["grip"]))
    prefix = g.verify_chain(cell=cell)
    require(header["root_sha256"] == prefix["root"] and header["through"] == stage
            and header["resume"] and header["max_blocks"] is None and
            meta["start"] < fresh["utc"] < rows[-1]["utc"] and
            restored == start["exchanges"] < prefix["exchanges"] < table.END[stage]
            and (prefix["exchanges"]-(restored or 82))%200 == 0)
    boundary = garment_read.START+table.END[stage]
    markers = garment_read.activity_window(path,rows,restored,boundary,True)
    require(f"{cell} replay {restored} active ticks, stop before {boundary}" in log.decode())
    worker_digest,samples = gpu_usage.samples_for(key,meta)
    steps = 60*(prefix["exchanges"]-restored)
    gross = stop["stop"]-meta["binding"]["utc"]
    elapsed = stop["stop"]-meta["start"]
    useful = stop["stop"]-fresh["utc"]
    result = dict(folder=key,cell=cell,stage=stage,run=header["run"],trace=trace,idle_sha256=idle["sha256"],
                  stopped_sha256=sha(read(path/"stopped.json")),stop=stop["stop"],qualified=False,resume=True,
                  guard_sha256=sha(guard),log_sha256=sha(log),header_sha256=digest,restored=restored,prefix=prefix,
                  worker_sha256=worker_digest,worker=gpu_usage.stats(samples,meta["start"],stop["stop"]),
                  fresh_worker=gpu_usage.stats(samples,fresh["utc"],stop["stop"]),peak_MiB=data["peak_worker_MiB"],
                  steps=steps,elapsed_s=elapsed,including_cool_s=gross,fresh_to_abort_s=useful,
                  marked_exchanges=markers["timed"] if markers else 0)
    if key == TRAVEL:
        from cxcloth.coupled_log import read_block
        require(prefix == travel_prefix(record) and samples and samples[-1][0]*1.e-6 < rows[-1]["utc"]
                and all(x[0] < y[0] for x,y in zip(samples,samples[1:]))
                and all(w["before"] == w["after"] == 7. for w in
                        (g.load(p) for p in path.glob("window-*.json"))))
        last, arrays, chain = read_block(files/"block-0052.npz",record["block_signatures"][-2],47801,48001)
        require(last["rigid_sha256"] == record["rigid_sha256"] and chain == prefix["chain"]
                and arrays["clock"].tolist() == [record["saved_substeps"]] == [prefix["exchanges"]*60])
        result.update(reason="owner travel pause",sampler_complete=False,inventory_sha256=TRAVEL_INVENTORY,
                      observed_tail_gap_s=rows[-1]["utc"]-samples[-1][0]*1.e-6,review_boot=idle["boot_sha256"])
        check_travel_receipt(result)
    else:
        result.update(gross_steps_s=steps/elapsed,including_cool_steps_s=steps/gross,fresh_steps_s=steps/useful)
    file = path/"review-stop.json"
    require(g.jobs(cell,stage,reviewing=result)[-1]["run"] == header["run"])
    if not file.exists():
        save(file,result)
    require(receipt(path) == result)
    print(json.dumps(result,sort_keys=True,indent=2,allow_nan=False))


if __name__ == "__main__":
    args = sys.argv[1:]
    key,trace = args[-2:]
    require(re.fullmatch("physics-[a-f0-9]{32}",key) and re.fullmatch(r"[a-f0-9]{32}\.jsonl",trace)
            and os.sched_getaffinity(0) == {28} and os.getpriority(os.PRIO_PROCESS,0) == 15
            and os.environ.get("CUDA_VISIBLE_DEVICES") == "" and Path(sys.prefix) == ROOT/".local/gpu")
    if len(args) == 2:
        cool.MODULES += ("cx.garment_stop",)
        sys.argv[1:] = ["--light","cx.garment_stop","review",key,trace]
        cool.main()
    else:
        require(args == ["review",key,trace])
        review(key,trace)
