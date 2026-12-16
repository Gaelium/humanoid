"""Reconcile R8 continuations by verified replay boundary, independent of file mtimes."""
import argparse
import csv
from datetime import datetime
from io import StringIO
import json
import re

from .pile_table import HERE, check, digest, validate

BASE = HERE.parent/".local"
CELLS = ("nodes8","stagger8","aim8","deep8","both8")
FIELDS = ("started_utc,job,run,checkpoint_blocks,prefix_end_tick_inclusive,restored_exchanges,"
          "new_saved_exchanges,worker_exit,elapsed_s,rest_s,cpu_peak_C,gpu_peak_C,activity_peak_pct,"
          "worker_peak_MiB,min_free_MiB,power_peak_W,telemetry_samples,max_interval_ms,start_sha256,"
          "telemetry_sha256")


def blocks(count):
    if count==34201:
        return 172
    validate(9682<=count<=34082 and (count-82)%200==0,"Unexpected replay boundary")
    return 1+(count-82)//200


def reconcile(raw,measurement):
    rows = csv.DictReader(StringIO(raw.decode()))
    previous = None
    n = 0
    rest = 0.
    metrics = dict(peak_cpu_C=0.,peak_gpu_C=0.,peak_activity_pct=0.,peak_worker_MiB=0.,
                   min_free_MiB=float("inf"),peak_W=0.)
    for r in rows:
        if previous is None:
            start = r["utc"]
        else:
            dt = float(r["s"])-float(previous["s"])
            validate(0<dt<=1. and previous["state"]!="abort" and r["utc"]>previous["utc"],
                     "Monitor gap or continued execution after abort")
            if previous["state"]=="rest":
                rest += dt
        validate(r["state"] in ("abort","run","rest") and int(r["foreign"])==int(r["locked"])==0,
                 "Invalid state, foreign worker or external lock")
        for metric,key in (("peak_cpu_C","cpu"),("peak_gpu_C","temp"),("peak_activity_pct","util"),
                           ("peak_worker_MiB","worker"),("min_free_MiB","free"),("peak_W","power")):
            op = min if key=="free" else max
            metrics[metric] = op(metrics[metric],float(r[key]))
        if float(r["cpu"])>=94:
            validate(r["state"]=="abort","Missing CPU shutdown")
        previous = r
        n += 1
    validate(n==measurement["samples"] and n>1 and measurement["paced"]
             and all(v==measurement[k] for k,v in metrics.items())
             and abs(rest-measurement["rest_s"])<.015 and measurement["max_interval_ms"]<=1000
             and measurement["observed_worker_samples"]>0 and metrics["peak_gpu_C"]<85
             and metrics["min_free_MiB"]>=1332
             and (previous["state"]=="abort")==(measurement["exit"]!=0),"Guard summary mismatch")
    return start,previous["utc"]


def extract(cell):
    folder = BASE/"cxcloth/cxcloth09"/cell
    header = [(json.loads(p.read_bytes()),digest(p.read_bytes())) for p in folder.glob("*.start.json")]
    batch = "cloth-block-"+cell+"-full-resume"
    attempts = []
    for log in (BASE/"cx01/jobs").glob("gpu-"+batch+"-*.log"):
        text = log.read_text()
        control, = re.findall(r"^Preflight "+batch+r" ("+batch+r"-[0-9a-f]{32}\.csv) ",text,re.M)
        guard = BASE/"cxjobs/device"/control
        validate(guard.resolve()==guard,"Redirected monitor")
        raw = guard.read_bytes()
        payload, = re.findall(r"^Device measurements (.+)$",text,re.M)
        measured = json.loads(payload)
        start,end = reconcile(raw,measured)
        (info,sha), = [(h,s) for h,s in header if h["through"]=="full" and start<=h["utc"]<=end]
        replayed, = re.findall(r"^"+cell+r" replay (\d+) active ticks, stop before 71720$",text,re.M)
        validate(info["resume"] and info["max_blocks"] is None and
                 datetime.fromisoformat(info["utc"]).utcoffset().total_seconds()==0,
                 "Not an unrestricted UTC continuation")
        attempts.append((info["utc"],info,sha,digest(raw),int(replayed),measured))
    attempts.sort(key=lambda item:item[0])
    full_raw = (folder/"full.json").read_bytes()
    full = json.loads(full_raw)
    validate(bool(attempts) and attempts[0][4]==9682
             and len(attempts)==sum(r["through"]=="full" for r,_ in header)
             and len({a[1]["run"] for a in attempts})==len(attempts)
             and attempts[-1][1]["run"]==full["run"]
             and attempts[-1][4]==full["progress"]["restored"],"Incomplete attempts")
    stream = StringIO()
    writer = csv.writer(stream,lineterminator="\n")
    writer.writerow(FIELDS.split(","))
    for i,(utc,info,sha,guard,prior,m) in enumerate(attempts):
        final = i+1==len(attempts)
        end = 34201 if final else attempts[i+1][4]
        validate(blocks(prior)<=blocks(end) and (m["exit"]==0)==final,
                 "Unexpected termination or lost blocks")
        writer.writerow([utc.replace("+00:00","Z"),batch,info["run"],blocks(end),37519+end-1,prior,end-prior,
                         m["exit"],m["elapsed_s"],m["rest_s"],int(m["peak_cpu_C"]),m["peak_gpu_C"],
                         m["peak_activity_pct"],int(m["peak_worker_MiB"]),m["min_free_MiB"],m["peak_W"],
                         m["samples"],m["max_interval_ms"],sha,guard])
    audit = json.loads((HERE/"results"/f"cxcloth09_{cell}_full_audit.json").read_bytes())
    check(cell,"cxcloth09",(folder/"grip.json").read_bytes(),full_raw,audit,
          list(csv.DictReader(StringIO(stream.getvalue()))))
    return stream.getvalue()


if __name__=="__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("cell",choices=CELLS)
    print(extract(parser.parse_args().cell),end="")
