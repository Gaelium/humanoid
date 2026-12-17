"""Read counters strictly before each hot sample. Never extrapolate activity after a stop."""
from collections import Counter
from datetime import datetime,timezone
import json
import sys

from .co_report import read,NATIVE
from .co_run import JOBS,require,sha
from .heat_runtime_report import summarize
from .peer_report import segment

TRACE = JOBS/"heat/runtime/ecc755181c554162b722cfdbebf25f25.jsonl"
STOP = JOBS/"cxdual01/glong1grip-b7e1e7efccca4f35ac4851fe5a51dc2c/device.csv"


def preceding(samples,time,cores):
    candidates = [row for row in samples if row["t3"]<time-.001]
    if not candidates or time-candidates[-1]["t3"]>.26:
        return None
    r = candidates[-1]
    groups,lanes,durations = Counter(),Counter(),Counter()
    for name,pid,n in r["ticks"]:
        groups[name] += n
    for k,v in r["lanes"].items():
        lanes[int(k)] += sum(v)
    for name,pid,tid,role,cpu,moved,ns in r["used"]:
        if name=="code":
            durations[role,cpu] += ns
    return dict(before_ms=round(1000.*(time-r["t3"]),3),interval_ms=round(1000.*(r["t2"]-r["t0"]),3),
         ticks=dict(sorted(groups.items())),lanes=[dict(cpu=k,core=cores[str(k)],ticks=v)
                                                 for k,v in lanes.most_common(5)],
         editor=[dict(role=role,cpu=k,core=cores[str(k)],ms=round(n/1.e6,3))
                 for (role,k),n in durations.most_common(5)])


def rest_before(rows,i):
    j = i-1
    while j>=0 and rows[j][2]=="rest":
        j -= 1
    return rows[i][0]-rows[j+1][0]


def report():
    raw = read(TRACE)
    data = [json.loads(line) for line in raw.splitlines()]
    start,end = data[1]["refresh"],data[-2]["t3"]
    rows,digest = segment(NATIVE,start,end)
    summary = summarize(data,rows)
    samples = [r for r in data if "t3" in r]
    device = read(STOP)
    last = device.splitlines()[-1].decode().split(",")
    cutoff = datetime.fromisoformat(last[0]).timestamp()
    require(last[3]=="abort" and float(last[2])==85. and
            any(t==cutoff and temp==85. for t,temp,_ in rows))
    events = []
    for i,(t,temp,state) in enumerate(rows):
        if temp<85. or not start<t<=end:
            continue
        events.append(dict(utc=datetime.fromtimestamp(t,timezone.utc).isoformat(),package_C=temp,
             state=state,preceding_native_rest_s=round(rest_before(rows,i),3),
             from_device_stop_s=round(t-cutoff,3),prior=preceding(samples,t,data[0]["cores"])))
    return dict(trace_sha256=sha(raw),guard_sha256=digest,device_sha256=sha(device),
                batch="cxdual02",runtime=summary,events=events)


if __name__=="__main__":
    require(len(sys.argv)==1)
    print(json.dumps(report(),sort_keys=True,indent=2,allow_nan=False))
