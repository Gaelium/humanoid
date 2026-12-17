"""Read the capped thread sample spanning the fourth long-cuff pickup invocation."""
from io import StringIO
import json
from datetime import datetime
from unittest.mock import patch

from . import heat_runtime_report as meter
from .co_report import NATIVE,read
from .co_run import JOBS,require,sha
from .heat_link import guard

TRACE = "6e17d002768544298fa477051fe09838.jsonl"
JOB = "glong1gripr-a822a9c5a4614bdc8d2a658047825800"


def native_part(lo,hi):
    """Close the growing record at the first row after the observer ends."""
    lines = []
    before = None
    with NATIVE.open("rb") as f:
        require(f.readline().startswith(b"utc,elapsed_s,sample_C,state,"))
        for row in f:
            if not row.endswith(b"\n"):
                break
            t = datetime.fromisoformat(row.split(b",",1)[0].decode()).timestamp()
            if t<lo:
                before = row
                continue
            if not lines:
                require(before is not None)
                lines.append(before)
            lines.append(row)
            if t>hi:
                break
    require(lines and t>hi)
    buf = b"".join(lines)
    return sha(buf),[(datetime.fromisoformat(d[0]).timestamp(),float(d[2]),d[3])
                     for d in (line.split(",") for line in StringIO(buf.decode()))]


def report():
    trace = read(meter.OUT/"runtime"/TRACE)
    state = list(map(json.loads,trace.splitlines()))
    require(state[0]["seconds"]==1200 and state[0]["affinity"]==[20])
    rows = [r for r in state if "t2" in r]
    lo,hi = rows[0]["t0"],rows[-1]["t3"]
    native_hash,first = native_part(lo,hi)
    folder = JOBS/"cxdual01"/JOB
    path = folder/"device.csv"
    dev = guard(path)
    require((folder/"end.json").is_file() and lo<dev[0][0]<dev[-1][0]<hi)
    def review(entries):
        with patch.object(meter,"ALERT",83):
            d = meter.summarize(state,entries)
        events = d.pop("events")
        # Publish only roles, CPU numbers and time accounting, never raw thread IDs.
        for event in events:
            for k in ("leading_ticks","threads"):
                for p in event[k]:
                    if p["process"] not in {"code","codex","python","python3","python3.12","Xorg"}:
                        p["process"] = "other"
        return dict(**d,events=events,samples_at_stop=sum(t>=85 for _,t,_ in entries))
    return dict(batch="cxthermal20",sample=TRACE,job=JOB,alert_C=83,trace_sha256=sha(trace),
                native_slice_sha256=native_hash,device_sha256=sha(read(path)),
                primary=review(first),device=review(dev),additional_task_rows=0)


if __name__=="__main__":
    print(json.dumps(report(),sort_keys=True,allow_nan=False,indent=2))
