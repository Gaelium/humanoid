"""Preserve an interrupted co-run without treating partial work as a timed trial."""
import csv
from datetime import datetime
from io import StringIO
import json
import re
import sys

from .co_report import activity,native,NATIVE,parse,read
from .co_run import JOBS,require,sha
from .coupled_read import log
from cxcloth.run_records import reconcile


def interrupted(name):
    require(re.fullmatch("[a-z0-9]+-[0-9a-f]{32}",name))
    folder = JOBS/"cxdual01"/name
    text,device = log(folder)
    raw = read(folder/"device.csv")
    begin,end = reconcile(raw,device)
    a,b = (datetime.fromisoformat(s).timestamp() for s in (begin,end))
    records = raw.splitlines(keepends=True)
    final, = csv.DictReader(StringIO((records[0]+records[-1]).decode()))
    start = json.loads(read(folder/"start.json"))
    require(final["state"]=="abort" and final["utc"]==end and 85<=float(final["cpu"])<94 and
            all(float(final[k])==0. for k in ("foreign","locked","throttle_guard","throttle_worker"))
            and float(final["core_worker"])<76 and float(final["temp"])<74 and float(final["free"])>=2304
            and device["exit"]==-9 and device["light"] and device["paced"] and
            b"End complementary work at the extra thermal or memory threshold" in text and
            start["task"]==name.split("-")[0] and 0<=b-start["start"]<=start["timeout"]+1. and
            not (folder/"end.json").exists())
    rows = parse(b"".join(records[:-1]))
    require(0<b-rows[-1]["utc"]<=1.001)
    return dict(eligible=False,folder=name,stop="package overlap cutoff",begin_utc=begin,end_utc=end,
                task=start["task"],source=start["files"],ratio=start["ratio"],
                log_sha256=sha(text),guard_sha256=sha(raw),peak_worker_C=max(r["core_worker"] for r in rows),
                device=device,terminal_sample=final,native=native(NATIVE,a,b,monotonic=True),
                previous_state=rows[-1]["state"],observed_process_pct=None,
                elapsed_activity=activity(rows+[dict(utc=b)],a,b),additional_task_rows=0)


if __name__=="__main__":
    name, = sys.argv[1:]
    print(json.dumps(interrupted(name),sort_keys=True,indent=2,allow_nan=False))
