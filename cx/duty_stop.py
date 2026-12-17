"""Audit a cxduty01 interruption. This receipt cannot promote any setting."""
import csv
from datetime import datetime
import json
from io import StringIO
import sys

from .co_report import NATIVE,activity,native,parse,read
from .coupled_read import clocks,log
from .duty import CONTROLS,JOBS,ROOT,START,STRIDE,require,sha
from .duty_read import load
from cxcloth.run_records import reconcile

ATTEMPT = "duty-c61392361f5e4cd2b32c419b04108428"


def report():
    from robot.shell_resume import unpack
    folder = JOBS/"cxdual01"/ATTEMPT
    text,device = log(folder)
    raw = read(folder/"device.csv")
    begin,end = reconcile(raw,device)
    start,stop = (datetime.fromisoformat(s).timestamp() for s in (begin,end))
    records = raw.splitlines(keepends=True)
    last, = csv.DictReader(StringIO((records[0]+records[-1]).decode()))
    require(last["state"]=="abort" and last["utc"]==end and float(last["cpu"])==92. and
            all(float(last[k])==0. for k in ("foreign","locked","throttle_guard","throttle_worker"))
            and float(last["core_worker"])<76 and float(last["temp"])<74 and float(last["free"])>=2304
            and device["exit"]!=0 and device["light"] and device["paced"] and
            b"End complementary work at the extra thermal or memory threshold" in text)
    require(not any((folder/p).exists() for p in ("phase-1.json","end.json","result.json")))
    rows = parse(b"".join(records[:-1]))
    require(0<stop-rows[-1]["utc"]<=1.001)
    meta,p,left,right = (load(folder/(k+".json")) for k in ("start","phase-0","reply-0","reply-1"))
    require(meta["task"]=="duty" and meta["ratio"]==p["ratio"]==left["ratio"]==1. and
            p["index"]==0 and p["first"]==START and p["n"]==STRIDE and
            left["applied"]<=p["start"]<p["stop"]<=right["applied"] and
            right["stage"]==1 and right["ratio"]==.5 and right["previous"]["valid"] and
            start<=p["begin"]<p["end"]<rows[-1]["utc"] and
            abs(p["wall_s"]-p["end"]+p["begin"])<.05)
    name,digest = CONTROLS["deep8"]
    control = ROOT/".local/cxcloth/cxcloth09"/name
    require(sha(read(ROOT/"cxcloth/results/cxcloth09_deep8_grip.json"))==digest)
    signatures = []
    replay = folder/"replay"
    require(len(list(replay.glob("block-*.npz")))==33)
    for i in range(33):
        file = f"block-{i:04d}.npz"
        if i<29:
            require(sha(read(replay/file))==sha(read(control/file)))
            continue
        _,original = unpack(control/file)
        _,actual = unpack(replay/file)
        require(actual==original)
        signatures.append(actual)
    in_rest = [r for r in rows[-3:] if r["state"]=="rest"]
    require(len(in_rest)==3)
    complete = clocks(rows,p["begin"],p["end"])
    require(abs(complete["samples"]-right["previous"]["count"])<=3)
    return dict(batch="cxduty01",folder=ATTEMPT,advance=False,eligible=False,
                stop="package overlap cutoff",begin_utc=begin,end_utc=end,source=meta["files"],
                log_sha256=sha(text),guard_sha256=sha(raw),control_sha256=digest,
                observed_process_pct=None,peak_worker_C=max(r["core_worker"] for r in rows),
                device=device,terminal_sample=last,native=native(NATIVE,start,stop,monotonic=True),
                final_rest_s_lower_bound=stop-in_rest[0]["utc"],
                s_after_first_group=stop-p["end"],elapsed_activity=activity(rows+[dict(utc=stop)],start,stop),
                groups_finished=1,planned=5,verified_blocks=signatures,additional_task_rows=0,
                first_group=dict(**complete,n=STRIDE,ratio=1.,first=START,gate=right["previous"],
                      CPU_pct=100.*p["cpu_s"]/p["wall_s"],exchanges_s=STRIDE/p["wall_s"]))


if __name__=="__main__":
    require(len(sys.argv)==1)
    print(json.dumps(report(),sort_keys=True,indent=2,allow_nan=False))
