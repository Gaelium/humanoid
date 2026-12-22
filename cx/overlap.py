"""Attribute concurrent scheduling exposure without editing a single room result."""
from collections import Counter,defaultdict
from datetime import datetime,timezone
import json
from pathlib import Path
import sys

from .co_report import read
from .co_run import JOBS,require,sha

LAUNCH = "bba3550527a14eabb19a23f49a254c8c"


def iso(t):
    return datetime.fromtimestamp(t,timezone.utc).isoformat()


def stopped_cpu(folder,origin):
    """Only a reviewed nonzero process exit can close an absent CPU terminal."""
    require(folder.parent==JOBS/"cxtwin01" and not (folder/"end.json").exists())
    proof = read(JOBS/("incomplete-"+folder.name+".json"))
    event = json.loads(proof)
    require(event["job"]==folder.name and event["returned"]!=0 and event["description"])
    files = event["files"]
    require({"samples.csv","thermal.csv","start.json"}<=set(files)<=
            {"samples.csv","thermal.csv","start.json","observation.json","result.json"})
    require(all(sha(read(folder/p))==value for p,value in files.items()))
    rows = read(folder/"samples.csv").splitlines()
    last = float(rows[-1].split(b",")[0])
    end = event["upper_utc"]
    require(last>0 and origin+last<=end<=origin+last+120.,"Review unbounded CPU exposure")
    return end,sha(proof),end-origin-last


def interval(folder):
    start = json.loads(read(folder/"start.json"))
    origin = start["start"]
    bounds = {}
    exclusive = start.get("schedule")=="cxthermal22" or folder.parent.name=="cxthermal22"
    if exclusive:
        require(folder.parent.name in ("cxtwin01","cxthermal22"))
        bounds["isolated"] = True
    if (folder/"end.json").exists():
        entry = json.loads(read(folder/"end.json"))
        if exclusive:
            require(not (folder/"stopped.json").exists() and
                    entry["files"]["start.json"]==sha(read(folder/"start.json")))
        end = entry["stop"]
        complete = True
    elif exclusive:
        raw = read(folder/"stopped.json")
        stop = json.loads(raw)
        require(stop["files"]["start.json"]==sha(read(folder/"start.json")))
        end = stop["stop"]
        bounds.update(upper_bound=True,exit_receipt=sha(raw))
        complete = False
    elif folder.parent.name=="cxtwin01":
        end,receipt,extra = stopped_cpu(folder,origin)
        bounds = dict(upper_bound=True,exit_receipt=receipt,max_tail_s=extra)
        complete = False
    else:
        csv = folder/"device.csv"
        require(csv.exists(),"CPU job unfinished or missing clock")
        with csv.open("rb") as f:
            f.seek(max(0,f.seek(0,2)-8192))
            tail = f.read().decode().strip().splitlines()[-1].split(",")
        require(tail[3]=="abort","Wait for companion completion")
        end = datetime.fromisoformat(tail[0]).timestamp()
        complete = False
    require(0.<end-origin<=start["timeout"]+2.)
    return dict(id=folder.name,kind="gpu" if folder.parent.name in ("cxdual01","cxthermal22") else "cpu",
                start=origin,end=end,complete=complete,**bounds)


def attach(rows,companions):
    require(len({v["id"] for v in companions})==len(companions))
    require(all(v["kind"] in {"gpu","cpu"} and v["start"]<v["end"] for v in companions))
    require(all(x["end"]<=y["start"] for x,y in zip(companions,companions[1:])),
            "Concurrent companion exposure needs a union calculation")
    total = defaultdict(float)
    counts = Counter()
    records = []
    for d in rows:
        a,b = (datetime.fromisoformat(d[k]).timestamp() for k in ("started","finished"))
        require(a<b and abs(b-a-d["wall_s"])<1. and 0.<=d["cpu_s"]<=d["wall_s"]+.05)
        slices = []
        for v in companions:
            dt = min(b,v["end"])-max(a,v["start"])
            if dt>0:
                require(not v.get("isolated") and d["execution"]==LAUNCH,
                        "An isolated job intersects a room trial or uses the wrong clock")
                total[v["kind"]] += dt
                slices.append(dict(id=v["id"],kind=v["kind"],seconds=round(dt,5)))
        kinds = sorted({m["kind"] for m in slices})
        label = "+".join(kinds) if kinds else "none"
        counts[label] += 1
        records.append(dict(job=d["job"],task=d["request"]["case"]["task"],exposure=label,
                            wall_s=d["wall_s"],cpu_s=d["cpu_s"],slices=slices))
    return dict(seconds=dict(total),counts=dict(counts),rows=records)


def report(final):
    records = []
    digest = {}
    for p in sorted((JOBS/"cxrooms02/completed").glob("*.json")):
        raw = read(p)
        data = json.loads(raw)
        require(data["job"]==p.stem)
        records.append(data)
        digest[p.name] = sha(raw)
    if final:
        require(len(records)==300)
    end = max(datetime.fromisoformat(d["finished"]).timestamp() for d in records)
    jobs = []
    for base in ("cxdual01","cxtwin01","cxthermal22"):
        pattern = "physics-*/start.json" if base=="cxthermal22" else "*/start.json"
        for p in (JOBS/base).glob(pattern):
            if json.loads(read(p))["start"]<end:
                jobs.append(interval(p.parent))
    jobs.sort(key=lambda r:r["start"])
    observation = attach(sorted(records,key=lambda r:r["started"]),jobs)
    isolated = [j for j in jobs if j.get("isolated")]
    if isolated:
        observation["isolated"] = [dict(id=j["id"],kind=j["kind"],complete=j["complete"],
             begin=iso(j["start"]),stop=iso(j["end"]),
             **{k:j[k] for k in ("upper_bound","exit_receipt") if k in j}) for j in isolated]
    return dict(batch="cxrooms02",final=final,n=len(records),last=iso(end),
         provenance=sha(json.dumps(digest,sort_keys=True).encode()),
         companions=[dict(id=j["id"],kind=j["kind"],complete=j["complete"],
                           begin=iso(j["start"]),stop=iso(j["end"]),
                           **{k:j[k] for k in ("upper_bound","exit_receipt","max_tail_s") if k in j})
                     for j in jobs if not j.get("isolated")],**observation)


if __name__=="__main__":
    op, = sys.argv[1:]
    require(op in ("progress","final"))
    print(json.dumps(report(op=="final"),sort_keys=True,indent=2,allow_nan=False))
