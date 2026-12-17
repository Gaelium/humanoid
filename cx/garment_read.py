"""Tie every instrumented transfer and independent CPU readback to actual overlap records."""
from collections import Counter
import csv
from datetime import datetime
from io import StringIO
import json
import re
import sys

from .co_report import activity,native,NATIVE,parse,read
from .coupled_read import log
from .garment_load import key,decode,JOBS,ROOT,FOLDER,table,require,sha,twin
from .twin_read import measured
from cxcloth.run_records import reconcile

START = 37519


def load(p):
    return json.loads(read(p))


def checkpoint(data,stage,cell,begin,run):
    require(data["batch"]=="cxdual02" and data["cell"]==cell and data["stage"]==stage
            and data["run"]==run and data["begin"]>=begin and data["end"]>data["begin"]
            and data["report_sha256"]==sha(read(FOLDER/cell/(stage+".json"))))


def activity_window(folder,rows,order,stop,aborted):
    begin = load(folder/"fresh.json")
    require(begin["tick"]==START+order and begin["tick"]<stop)
    markers = sorted((load(f) for f in folder.glob("tick-*.json")),key=lambda r:r["tick"])
    expected = [t for t in range(begin["tick"],stop) if t%2000==0 or t==stop-1]
    require([r["tick"] for r in markers]==expected[:len(markers)] and
            (aborted or len(markers)==len(expected)))
    if not markers:
        require(aborted)
        return
    last = markers[-1]
    for a,b in zip([begin]+markers,markers):
        require(0<b["utc"]-a["utc"] and b["cpu"]>=a["cpu"])
    duration = last["utc"]-begin["utc"]
    n = 1+last["tick"]-begin["tick"]
    return dict(timed=n,markers=len(markers),wall_s=duration,exchanges_s=n/duration,
                cpu_pct=100.*(last["cpu"]-begin["cpu"])/duration,
                **activity(rows,begin["utc"],last["utc"]))


def windows(folder):
    items = [load(p) for p in sorted(folder.glob("window-*.json"))]
    counts = Counter()
    policy = load(folder/"policy.json") if (folder/"policy.json").exists() else None
    steady = bool(policy and policy["name"]=="steady01")
    last = 2. if steady else 1.
    changes = []
    for i,r in enumerate(items,1):
        require(r["minute"]==i and r["before"]==last and r["after"] in (1.,2.,3.,5.,7.)
                and (not steady or r["after"]>=2.) and
                60.<=r["end"]-r["begin"]<=61. and 0.<=r["run_s"]<=61.
                and r["package"]<85 and r["worker"]<76 and r["gpu"]<74 and r["free"]>=2304)
        counts[str(int(last))] += 1
        if last!=r["after"] or r["hot"]:
            changes.append([i,last,r["after"],r["hot"]])
        last = r["after"]
    info = dict(windows=len(items),opening_ratios=dict(counts),changes=changes,
                window_hash=sha(json.dumps(items,sort_keys=True).encode()))
    if steady:
        from .garment_live import SOURCES
        require(set(policy["files"])==set(SOURCES) and all(
                r["rising"]==(r["median"]>55 or r["p95"]>63) for r in items))
        info.update(policy=policy,rising_windows=[r["minute"] for r in items if r["rising"]])
    elif policy:
        from .garment_active import SOURCES
        require(policy["name"]=="isolated01" and set(policy["files"])==set(SOURCES) and
                all("isolated" in r and "checking" in r for r in items))
        info.update(policy=policy,isolated_windows=[r["minute"] for r in items if r["isolated"]])
    else:
        require(all("isolated" not in r for r in items))
    return info


def attempt(folder,cell,stage,headers):
    start = load(folder/"start.json")
    code = folder.name.split("-")[0]
    action,phase,item,resume = decode(code)
    require(start["task"]==code and action=="run" and phase==stage and item==cell)
    text,d = log(folder)
    raw = read(folder/"device.csv")
    begin,finish = reconcile(raw,d)
    t0,t1 = (datetime.fromisoformat(t).timestamp() for t in (begin,finish))
    (h,sig), = [(r,s) for r,s in headers if t0<=datetime.fromisoformat(r["utc"]).timestamp()<=t1]
    replay, = re.findall(r"^"+cell+r" replay (\d+) active ticks, stop before "+
                         str(START+table.END[stage])+"$",text.decode(),re.M)
    require(bool(h["resume"])==resume and h["max_blocks"] is None and d["light"] and
            b"Verified worker wait policy {'policy': 'block'" in text)
    stopped = d["exit"]!=0
    schedule = dict(registration="cxdual02",folder=folder.name,first=start["first"],ratio=start["ratio"],
                    begin_utc=begin,end_utc=finish,files=start["files"],log_sha256=sha(text),
                    **windows(folder))
    steady = schedule.get("policy",{}).get("name")=="steady01"
    require(start["ratio"]==(2. if steady else 1.))
    if stopped:
        # Only a CPU overlap cutoff or the individually reviewed lease interruption is supported.
        # No modification of raw evidence. Include the last sample in peak and stop accounting.
        lines = raw.splitlines(keepends=True)
        final = list(csv.DictReader(StringIO((lines[0]+lines[-1]).decode())))[0]
        lease = (folder.name=="gshort0gripr-92aae3060073408484017adb5d9534ec" and
                 b"RuntimeError: Require the active native CPU lease" in text and
                 float(final["cpu"])==54. and finish=="2026-12-17T00:03:39.273+00:00")
        require(final["state"]=="abort" and (85<=float(final["cpu"])<94 or lease) and
                float(final["temp"])<74 and float(final["free"])>=2304 and
                float(final["core_worker"])<76 and float(final["core_guard"])<94 and
                float(final["throttle_worker"])==float(final["throttle_guard"])==0. and
                not (folder/"end.json").exists(),"Review the specific interrupted guard")
        rows = parse(b"".join(lines[:-1]))
        require(0<t1-rows[-1]["utc"]<=1.1)
        rows.append(dict(utc=t1))
        schedule.update(stop="native lease unconfirmed" if lease else "package overlap cutoff",
                        observed_process_pct=None)
    else:
        rows = parse(raw)
        end,data = load(folder/"end.json"),load(folder/"result.json")
        checkpoint(data,stage,cell,start["start"],h["run"])
        require(data["task"]==code and data["mode"]=="run" and end["guard"]==sha(raw)
                and end["result"]==sha(read(folder/"result.json")) and data["end"]<=end["stop"])
        schedule.update(stop=None,observed_process_pct=100.*end["cpu_ns"]*1.e-9/(end["stop"]-start["start"]),
                        additional_sources=data["files"],result_sha256=end["result"])
        if steady:
            schedule["p95_C"] = sorted(r["cpu"] for r in rows)[(95*len(rows)-1)//100]
            schedule["peak_worker_C"] = max(r["core_worker"] for r in rows)
    schedule.update(native=native(NATIVE,t0,t1,monotonic=True),**activity(rows,t0,t1),
                    loaded=activity_window(folder,rows,int(replay),START+table.END[stage],stopped))
    if steady:
        schedule["qualified"] = bool(not stopped and schedule["p95_C"]<=65 and
            schedule["peak_worker_C"]<=68 and d["peak_gpu_C"]<=67 and d["min_free_MiB"]>=3072 and
            0.<schedule["observed_process_pct"]<=12.5 and schedule["native"]["change_pp"]>=-2. and
            schedule["loaded"] and schedule["loaded"]["exchanges_s"]>=5.)
    return dict(cell=cell,stage=stage,run=h["run"],utc=h["utc"],restored=int(replay),
                start_sha256=sig,guard_sha256=sha(raw),device=d,schedule=schedule)


def jobs(cell,stage):
    prefix = key("run",stage,cell,stage=="full").removesuffix("r")
    headers = []
    for p in (FOLDER/cell).glob("*.start.json"):
        data = read(p)
        h = json.loads(data)
        if h["through"]==stage:
            headers.append((h,sha(data)))
    folders = list((JOBS/"cxdual01").glob(prefix+"*"))
    trials = sorted((attempt(f,cell,stage,headers) for f in folders),key=lambda x:x["utc"])
    require(len(headers)==len(trials)>0 and len({r["run"] for r in trials})==len(headers))
    result = FOLDER/cell/(stage+".json")
    if result.exists():
        table.work(trials,cell,stage,load(result))
    return trials


def audit(cell,stage,receipt):
    code = key("audit",stage,cell)
    require(re.fullmatch(code+"-[a-f0-9]{32}",receipt))
    folder = twin.BASE/receipt
    data,answer = measured(folder)
    raw = read(folder/"audit.json")
    check = json.loads(raw)
    require(answer["task"]==data["name"]==code and answer["audit_sha256"]==sha(raw))
    trial = load(FOLDER/cell/(stage+".json"))
    checkpoint(answer,stage,cell,load(folder/"start.json")["start"],trial["run"])
    return check,dict(**data,report_sha256=answer["report_sha256"],audit_sha256=sha(raw),
                      cpu_s=answer["cpu_s"],additional_sources=answer["files"])


def complete(cell,stage,receipt):
    trials = jobs(cell,stage)
    check,review = audit(cell,stage,receipt)
    raw = read(FOLDER/cell/(stage+".json"))
    proof = load(ROOT/"cxcloth/results/cxcloth15_setup.json")
    result = table.check(proof,cell,stage,raw,check,trials)
    n = table.END[stage]-(table.END["grip"] if stage=="full" else 0)
    seconds = result["work"]["elapsed_s"]
    require(trials[-1]["schedule"]["loaded"]["timed"]==json.loads(raw)["progress"]["fresh"])
    flags = []
    def mean(key):
        return sum(r["schedule"][key]*r["device"]["elapsed_s"] for r in trials)/seconds
    for i,r in enumerate(trials):
        s = r["schedule"]
        if s["native"]["change_pp"] < -2.:
            flags.append([i,"primary duty"])
        if s["observed_process_pct"] is not None and s["observed_process_pct"]>12.5:
            flags.append([i,"feeder CPU"])
    if review["native"]["change_pp"] < -2.:
        flags.append(["audit","primary duty"])
    return dict(batch="cxdual02",cell=cell,stage=stage,attempts=trials,reader=review,
                unique_exchanges=n,gross_exchanges_s=n/seconds,seconds=seconds,
                mean_GPU_pct=mean("mean_GPU_pct"),mean_W=mean("mean_W"),review=flags,
                frames=check["frames"],events=check["events"],margin_mm=check["margin_mm"])


if __name__=="__main__":
    cell,stage,*receipt = sys.argv[1:]
    if not receipt:
        report = jobs(cell,stage)
    else:
        job, = receipt
        report = complete(cell,stage,job)
    print(json.dumps(report,indent=2,sort_keys=True,allow_nan=False))
