"""Read-only receipt for the 17 December interruption. No worker or device imports."""
from collections import Counter
from datetime import datetime, timezone
from hashlib import sha256
import csv
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
LOCAL = ROOT/".local"
ROOMS = LOCAL/"cxjobs/cxrooms02"
LAUNCH = "bba3550527a14eabb19a23f49a254c8c"
LOG = LOCAL/"cxjobs/thermals"/"cx.launch-2cc4d99837dc4b3594206ab8d7fb452b.csv"
OUTPUT = LOCAL/"cx01/jobs/cxpace02-public-a.log"
CELL = LOCAL/"cxcloth/cxcloth15/long0"


def check(condition):
    if not condition:
        raise ValueError("Interruption record mismatch")


def read(path):
    check(path.resolve()==path)
    return path.read_bytes()


def load(path):
    return json.loads(read(path))


def fingerprint(records):
    return sha256(json.dumps(records,sort_keys=True).encode()).hexdigest()


def prefix():
    manifest = load(ROOMS/"manifest.json")
    launches = {p.stem:load(p) for p in (ROOMS/"launches").glob("*.json")
                if p.stem in (LAUNCH,"35ed12beb6e945c592ae2213ccdde068","90c91a957b5e4708b3df132256955987")}
    check(len(launches)==3 and manifest["n"]==300 and manifest["split"]=="development")
    expected,rows = {},{}
    for name,entry in launches.items():
        check(entry["workers"]==1 and entry["affinity"]==[28])
        for i,key in enumerate(entry["jobs"]):
            check(key not in expected)
            expected[key] = name
            if name==LAUNCH and i>=110:
                continue
            raw = read(ROOMS/"completed"/(key+".json"))
            d = json.loads(raw)
            start = load(ROOMS/"starts"/(key+"-"+name+".json"))
            check(d["execution"]==name and d["job"]==key and d["request"]==start["request"]
                  and d["human_interventions"]==0 and "error" not in d)
            rows[key+".json"] = sha256(raw).hexdigest()
    check(len(expected)==300 and len(rows)==160)
    pending = launches[LAUNCH]["jobs"][110:]
    check(len(pending)==140 and pending[0]=="J-5902727713605902-same")
    started = load(ROOMS/"starts"/(pending[0]+"-"+LAUNCH+".json"))
    check(started["request"]["case"]["task"]=="sink")
    return dict(saved_at_stop=len(rows),remaining_at_stop=len(pending),scheduled=len(expected),
        by_variant=dict(Counter(k.split("-")[0] for k in rows)),completed_sha256=fingerprint(rows),
        pending_order_sha256=fingerprint(pending),interrupted=pending[0],started=started["utc"],
        task="sink",launch=LAUNCH,source=load(ROOMS/"source.json"),
        manifest_sha256=sha256(read(ROOMS/"manifest.json")).hexdigest())


def native():
    log = read(LOG)
    tail = log.splitlines()[-6:]
    records = [s.decode().split(",") for s in tail]
    check([r[3] for r in records]==["rest"]*5+["abort"])
    check([float(r[2]) for r in records]==[63.,87.,93.,93.,86.,66.])
    text = read(OUTPUT)
    check(text.endswith(b"Host throttle counters changed (logical CPU, core, delta) [(11, 20, 4), (10, 20, 4)]\n"))
    s,rest = float(records[-1][1]),float(records[-1][4])
    return dict(elapsed_s=s,suspended_s=rest,unsuspended_pct=100.*(s-rest)/s,
        rest_before_high_utc=records[0][0],first_high_utc=records[1][0],first_peak_utc=records[2][0],
        peak_C=max(float(r[2]) for r in records),end_utc=records[-1][0],
        stop_reason="hardware throttle counter increment",logical_cpus=[10,11],
        physical_core=20,increment_per_sibling=4,thermal_sha256=sha256(log).hexdigest(),
        output_sha256=sha256(text).hexdigest())


def after_stop():
    """Use the first complete throttle bracket, even if the passive record continues."""
    trace = LOCAL/"cxjobs/heat/d9335e0d5cda4223ad4a060536fc0379.jsonl"
    def utc(stamp):
        return datetime.fromtimestamp(stamp,timezone.utc).isoformat(timespec="milliseconds")
    check(trace.resolve()==trace)
    prefix = sha256()
    rows,previous = [],None
    with trace.open("rb") as stream:
        for raw in stream:
            prefix.update(raw)
            d = json.loads(raw)
            if "cores" in d:
                check(d["cores"]["10"]==d["cores"]["11"]==20 and d["sparse"])
            if "t" not in d:
                continue
            rows.append(d)
            if "throttle" not in d:
                continue
            value = d["throttle"]["20"]
            if previous and previous["throttle"]["20"]!=value:
                check(previous["throttle"]["20"]==109709 and value==109710)
                return dict(physical_core=20,increment=1,first_utc=utc(previous["t"]),
                    last_utc=utc(d["t"]),prefix_sha256=prefix.hexdigest(),samples=len(rows),
                    peak_sampled_package_C=max(r["p"] for r in rows),
                    simulator_active=False,cause_identified=False)
            previous,rows = d,[d]
    raise ValueError("Missing passive throttle bracket")


def garment():
    review = LOCAL/"review"
    data = load(review/"cxdual02_long0_grip_jobs-c.json")
    check(len(data)==3)
    saved = [load(review/f"cxdual02-long0-prefix-{tag}.json") for tag in "abc"]
    rows = []
    for record,p in zip(data,saved,strict=True):
        guard,device = record["schedule"],record["device"]
        folder = LOCAL/"cxjobs/cxdual01"/guard["folder"]
        raw = read(folder/"device.csv")
        check(record["guard_sha256"]==sha256(raw).hexdigest() and device["exit"]!=0)
        samples = list(csv.DictReader(raw.decode().splitlines()))
        last = samples[-1]
        check(samples[-2]["state"]=="rest" and last["state"]=="abort"
              and last["utc"]==guard["end_utc"] and float(last["cpu"])==device["peak_cpu_C"]
              and not (folder/"end.json").exists())
        check(record["restored"]==(rows[-1]["saved"] if rows else 0))
        rows.append(dict(id=folder.name,guard_sha256=record["guard_sha256"],restored=record["restored"],
            saved=p["exchanges"],additional=p["exchanges"]-record["restored"],end_utc=last["utc"],
            elapsed_s=device["elapsed_s"],mean_GPU_pct=guard["mean_GPU_pct"],peak_GPU_C=device["peak_gpu_C"],
            min_free_MiB=device["min_free_MiB"],peak_worker_MiB=device["peak_worker_MiB"],
            peak_package_C=device["peak_cpu_C"],terminal_GPU_C=float(last["temp"]),
            terminal_worker_C=float(last["core_worker"]),terminal_guard_C=float(last["core_guard"])))
    check([r["additional"] for r in rows]==[1882,2200,200] and saved[-1]["rewind"]==41801)
    blocks = {f"{i:04d}":sha256(read(CELL/f"block-{i:04d}.npz")).hexdigest()
              for i in range(saved[-1]["blocks"])}
    check(len(blocks)==22)
    elapsed = sum(r["elapsed_s"] for r in rows)
    wall = (datetime.fromisoformat(rows[-1]["end_utc"])-
            datetime.fromisoformat(data[0]["schedule"]["begin_utc"])).total_seconds()
    return dict(attempts=rows,prefix=saved[-1],blocks_sha256=fingerprint(blocks),elapsed_s=elapsed,
        time_weighted_GPU_pct=sum(r["elapsed_s"]*r["mean_GPU_pct"] for r in rows)/elapsed,
        exchanges_per_guard_s=saved[-1]["exchanges"]/elapsed,
        exchanges_per_span_s=saved[-1]["exchanges"]/wall,first_to_last_guard_s=wall,
        complete_at_stop=False)


def report():
    return dict(batch="cxthermal21",rooms=prefix(),native=native(),after_stop=after_stop(),long0=garment(),
                additional_task_rows=0)


if __name__=="__main__":
    print(json.dumps(report(),sort_keys=True,indent=2,allow_nan=False))
