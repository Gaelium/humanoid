"""Summarize the completed task-counter observation up to a verified historical prefix."""
from datetime import datetime
from hashlib import sha256
import json
import sys
from unittest.mock import patch

from . import heat_runtime_report as runtime
from .co_report import NATIVE,read
from .co_run import JOBS,ROOT,require,sha

TRACE = JOBS/"heat/runtime/603312043c1e43dd88cf32503e5a5409.jsonl"
GPU = JOBS/"cxdual01/gshort0gripr-92aae3060073408484017adb5d9534ec/device.csv"


def segment(path,start,end):
    """Include every complete line through the first heartbeat beyond the observation."""
    require(path.resolve()==path and start<end)
    digest = sha256()
    records = []
    with path.open("rb") as f:
        fields = f.readline()
        labels = fields.decode().strip().split(",")
        i = labels.index("cpu" if "cpu" in labels else "sample_C")
        j = labels.index("state")
        digest.update(fields)
        for line in f:
            require(line.endswith(b"\n"))
            digest.update(line)
            data = line.decode().strip().split(",")
            t = datetime.fromisoformat(data[0]).timestamp()
            if t>start-7:
                records.append((t,float(data[i]),data[j]))
            if t>end:
                break
    require(records and records[-1][0]>end)
    return records,digest.hexdigest()


def report():
    raw = read(TRACE)
    data = [json.loads(line) for line in raw.splitlines()]
    require(data[0]["seconds"]==1200 and data[-1]["samples"]==5968)
    result = dict(batch="cxdual02",trace_sha256=sha(raw),target="largest editor by total ticks",
                  threshold=83,source_sha256=sha(read(ROOT/"cx/heat_runtime_report.py")))
    for name,path in (("native",NATIVE),("device",GPU)):
        rows,identity = segment(path,data[1]["refresh"],data[-2]["t3"])
        # Use 83 for this exploratory readback only. No contact with either guard.
        with patch.object(runtime,"ALERT",83):
            summary = runtime.summarize(data,rows)
        summary.update(guard_prefix_sha256=identity)
        result[name] = summary
    return result


if __name__=="__main__":
    require(len(sys.argv)==1)
    print(json.dumps(report(),indent=2,sort_keys=True,allow_nan=False))
