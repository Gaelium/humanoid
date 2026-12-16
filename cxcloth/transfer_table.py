"""Reconcile all four cxcloth15 pattern motions. The public reader needs no simulator."""
from datetime import datetime
import json
import re
import sys

from .pile_table import digest, validate, HERE, FOLDER
from .run_records import reconcile

BATCH = "cxcloth15"
ORDER = ("short0","short1","long1","long0")
END = {"grip":9682,"full":34201}
LOCAL = HERE.parent/".local"


def read(folder,name):
    p = folder/name
    validate(p.resolve()==p,"Redirected evidence")
    return p.read_bytes()


def fixed(proof):
    original = proof["records"]
    validate(proof["source"]["batch"]==BATCH and set(original)==set(ORDER),
             "Unregistered panel")
    for shape,values in (("short",(168,70,18,-10,-21,.04)),("long",(228,80,32,12,4,.21))):
        pattern = dict(zip(("length_mm","width_mm","mass_g","x_mm","y_mm","yaw"),values,strict=True))
        a,b = [original[shape+i] for i in "01"]
        validate(a["pattern"]==b["pattern"]==pattern and all(a[k]==b[k] for k in
                 ("assets_sha256","mesh_sha256","sites_sha256","initial_sha256",
                  "initial_mesh_sha256","room_sha256","top_sha256"))
                 and a["xyzt_sha256"]!=b["xyzt_sha256"] and
                 a["inputs"]==dict(end=2,rule="stagger12",aim_mm=1.,deeper_mm=0.) and
                 b["inputs"]==dict(end=2,rule="stagger12",aim_mm=5.5,deeper_mm=.25),
                 "Unmatched patterns or intervention")
    validate(original["short0"]["top_sha256"]!=original["long0"]["top_sha256"],"Repeated shape")


def records(cell,stage):
    validate(cell in ORDER and stage in END,"Unknown run")
    folder = LOCAL/"cxcloth"/BATCH/cell
    label = f"cloth-garment-{cell}-{stage}"
    headers = [read(folder,p.name) for p in folder.glob("*.start.json")]
    headers = [(json.loads(b),digest(b)) for b in headers if json.loads(b)["through"]==stage]
    result = []
    for p in (LOCAL/"cx01/jobs").glob("gpu-"+label+"-*.log"):
        validate(p.resolve()==p,"Redirected log")
        text = p.read_text()
        (job,guard), = re.findall(r"^Preflight ("+label+r"(?:-resume)?) ([a-z0-9-]+\.csv) ",text,re.M)
        validate(guard.startswith(job+"-"),"Mismatched guard")
        data = read(LOCAL/"cxjobs/device",guard)
        receipt, = re.findall(r"^Device measurements (.+)$",text,re.M)
        m = json.loads(receipt)
        start,stop = reconcile(data,m)
        (h,ident), = [(r,s) for r,s in headers if start<=r["utc"]<=stop]
        replay, = re.findall(r"^"+cell+r" replay (\d+) active ticks, stop before "+
                             str(37519+END[stage])+"$",text,re.M)
        validate(bool(h["resume"])==job.endswith("-resume") and h["max_blocks"] is None
                 and m["light"] and datetime.fromisoformat(h["utc"]).utcoffset().total_seconds()==0,
                 "Different task or guard")
        result.append(dict(cell=cell,stage=stage,run=h["run"],utc=h["utc"],restored=int(replay),
                           start_sha256=ident,guard_sha256=digest(data),device=m))
    validate(len(result)==len(headers)>0 and len({r["run"] for r in result})==len(result),
             "Missing attempts")
    return sorted(result,key=lambda r:r["utc"])


def work(items,cell,stage,report):
    validate(bool(items) and items[-1]["run"]==report["run"] and
             items[0]["restored"]==(0 if stage=="grip" else END["grip"]) and
             items[-1]["restored"]==report["progress"]["restored"],"Replay mismatch")
    for j,r in enumerate(items):
        count = r["restored"]
        d = r["device"]
        validate(r["cell"]==cell and r["stage"]==stage and
                 0<=count<END[stage] and (not count or (count-82)%200==0)
                 and (not j or (items[j-1]["utc"]<r["utc"] and items[j-1]["restored"]<=count))
                 and (d["exit"]==0)==(j==len(items)-1) and d["light"] and d["paced"]
                 and d["min_free_MiB"]>=1332 and d["peak_gpu_C"]<85 and d["max_interval_ms"]<=1000
                 and d["observed_worker_samples"]>0 and 0<=d["rest_s"]<d["elapsed_s"],
                 "Incomplete coverage or inconsistent restart")
    return dict(launches=len(items),elapsed_s=round(sum(r["device"]["elapsed_s"] for r in items),3),
                suspended_s=round(sum(r["device"]["rest_s"] for r in items),3),
                peak_cpu_C=max(r["device"]["peak_cpu_C"] for r in items),
                peak_gpu_C=max(r["device"]["peak_gpu_C"] for r in items),
                peak_activity_pct=max(r["device"]["peak_activity_pct"] for r in items),
                peak_worker_MiB=max(r["device"]["peak_worker_MiB"] for r in items),
                min_free_MiB=min(r["device"]["min_free_MiB"] for r in items))


def check(proof,cell,stage,raw,a,jobs):
    r = json.loads(raw)
    p = r["progress"]
    n = END[stage]
    validate(r["cell"]==proof["records"][cell] and r["source"]==proof["source"]
             and not r["cell"]["reference_faults"] and not r["cell"]["archived_geometry_matches"]
             and proof["kernel"][cell]["separated"] and r["cell"]["cell"]==cell==a["cell"]
             and r["phase"]==a["stage"]==stage and a["batch"]==BATCH and a["matching_scores"]
             and a["report_sha256"]==digest(raw) and p["chain_sha256"]==a["chain_sha256"]
             and p["reactions_sha256"]==a["reactions_sha256"] and p["margin_mm"]==a["margin_mm"]>0.
             and r["clock"]==60*n and p["fresh"]+p["restored"]==n
             and p["blocks"]==(49 if stage=="grip" else 172)
             and p["end"]-p["begin"]==n and a["frames"]==(296 if stage=="grip" else 449)
             and a["fps"]==25 and a["acquisition"]==r["grip"]["acquisition_50mN"]
             and a["lower_N"]==r["grip"]["lower_peak_N"] and a["events"]==r["monitor_events"],
             "Mismatch with setup, film or CPU reader")
    return dict(margin_mm=a["margin_mm"],frames=a["frames"],sha256=digest(raw),
                work=work(jobs,cell,stage,r))


def readout(cell,stage,proof):
    def parts(phase):
        label = BATCH+"_"+cell+"_"+phase
        raw = read(FOLDER,label+".json")
        audit = json.loads(read(FOLDER,label+"_audit.json"))
        jobs = json.loads(read(FOLDER,label+"_jobs.json"))
        return json.loads(raw),audit,jobs,check(proof,cell,phase,raw,audit,jobs)
    grip,a,jobs,g = parts("grip")
    validate(grip["outcome"]=="diagnostic","Unexpected acquisition score")
    result = dict(grip=g,grip_flags=a["events"],paired_of_480=a["acquisition"],
                  initial_dropouts=grip["grip"]["preimpact"]["dropouts"][0],lower_N=a["lower_N"],
                  first_grip_utc=jobs[0]["utc"],last_grip_utc=jobs[-1]["utc"])
    if stage=="full":
        r,v,jobs,f = parts("full")
        c = v["carry"]
        validate(c["cell"]==cell and c["batch"]==BATCH and c["stage"]=="full"
                 and all(grip[k]==r[k] for k in ("root_sha256","journal","grip","probe"))
                 and c["full_sha256"]==f["sha256"] and c["grip_sha256"]==g["sha256"]
                 and c["reader_sha256"]==digest(read(HERE,"carry.py"))
                 and c["chain_sha256"]==v["chain_sha256"] and c["exchanges"]==END["full"]
                 and c["hold_samples"]==70 and c["hold_mesh_checks"]==7
                 and c["carry"]["exchanges"]==6120 and c["hold"]["exchanges"]==1400
                 and not c["archive_exact"] and not c["nominal_same_geometry"]
                 and c["outcome"]==r["outcome"] and c["events"]==r["events"] and
                 (not c["events"])==(r["outcome"]=="pass"),"Full-motion disagreement")
        result.update(full=f,outcome=r["outcome"],failures=r["events"],first_full_utc=jobs[0]["utc"],
                      last_full_utc=jobs[-1]["utc"],carry_of_6120=c["carry"]["paired"],
                      hold_of_1400=c["hold"]["paired"],max_lower_N=c["all_lower_peak_N"],
                      metrics={k:r["metrics"][k] for k in ("hold_mm","raised","slip_mm","lower_lift_mm",
                                                          "lower_drag_mm","retreat_mm","peak_contact_N")})
    return result


def decision(rows):
    validate(tuple(rows)==ORDER,"Incomplete panel")
    gains,losses = [],[]
    cases = ("short","long")
    for name in cases:
        a,b = (rows[name+i]["outcome"] for i in "01")
        validate(a in ("pass","fail") and b in ("pass","fail"),"Unknown outcome")
        if a!=b:
            (gains if b=="pass" else losses).append(name)
    counts = [sum(rows[name+i]["outcome"]=="pass" for name in cases) for i in "01"]
    return dict(pairs=2,control=counts[0],combined=counts[1],gains=gains,losses=losses,
                advance=bool(counts[1]==2 and gains and not losses))


def panel(stage):
    validate(stage in END,"Unknown stage")
    proof = json.loads(read(FOLDER,"cxcloth15_setup.json"))
    fixed(proof)
    rows = {k:readout(k,stage,proof) for k in ORDER}
    phases = ("grip",) if stage=="grip" else ("grip","full")
    times = [(r["first_"+p+"_utc"],r["last_"+p+"_utc"]) for p in phases for r in rows.values()]
    validate(all(a[1]<b[0] for a,b in zip(times,times[1:])),"Different registered order")
    return dict(batch=BATCH,stage=stage,order=list(rows),rows=rows,
                paired=decision(rows) if stage=="full" else None)


def main():
    op,*args = sys.argv[1:]
    if op=="guard":
        from cx import cool
        cool.MODULES += ("cxcloth.transfer_table",)
        sys.argv[1:] = ["--light","cxcloth.transfer_table",*args]
        cool.main()
        return
    if op=="records":
        result = records(*args)
    else:
        validate(op=="panel" and len(args)==1,"Choose records or panel")
        result = panel(*args)
    print(json.dumps(result,sort_keys=True,indent=2,allow_nan=False))


if __name__=="__main__":
    main()
