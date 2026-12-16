"""Estimate the additional hold fraction on pre-existing independent scheduler readings."""
import argparse
from datetime import datetime
from hashlib import sha256
import json
import re

from .heat_probe import OUT
from .heat_service import T0,T1
from .quiet import Load

LAUNCH = datetime.fromisoformat("2026-12-16T12:51:52.265+00:00").timestamp()


def assess(rows,hz,windows):
    result = {}
    for name,(start,end) in windows.items():
        load = Load(hz)
        covered = withheld = 0.
        first,delay = None,None
        n = 0
        for r in rows:
            t0,t2 = r["t0"],r["t2"]
            if t2<start-4 or t0>=end:
                continue
            if not t0<t2<=r["t3"] or t2-t0>1.:
                raise ValueError("Bad scheduler clock")
            lo,hi = max(t0,start),min(t2,end)
            if lo<hi:
                # Hold decisions are made at the end of the measurement.
                duration = max(0.,min(load.until,hi)-lo)
                covered += hi-lo
                withheld += duration
                n += 1
                if first is None:
                    first = duration>0
            prior = load.hits
            load.sample(t2,t2-t0,r["lanes"])
            if prior!=load.hits and delay is None and start<=t2<end:
                delay = round(1000*(t2-start),2)
        if covered<.90*(end-start) or end<=start:
            raise ValueError("Insufficient coverage")
        result[name] = dict(seconds=round(end-start,4),measured_s=round(covered,4),
                            intervals=n,first_held=first,first_trigger_ms=delay,
                            held_s=round(withheld,4),held_fraction=round(withheld/covered,5))
    return result


def compare(name,current):
    path = OUT/"runtime"/name
    if not re.fullmatch("[a-f0-9]{32}[.]jsonl",name) or path.resolve()!=path:
        raise ValueError("Use a local runtime basename")
    rows = []
    digest = sha256()
    with path.open("rb") as f:
        raw = f.readline()
        digest.update(raw)
        head = json.loads(raw)
        for raw in f:
            digest.update(raw)
            r = json.loads(raw)
            if "t2" not in r:
                continue
            rows.append(r)
            if current and r["t2"]>LAUNCH+60:
                break
    if not rows or any(a["t2"]>b["t0"] for a,b in zip(rows,rows[1:])):
        raise ValueError("Unordered evidence")
    windows = ({"pre_service":(T0-(T1-T0),T0),"maintenance":(T0,T1),
                "analysis_start":(LAUNCH,LAUNCH+2.),"subsequent":(LAUNCH+2.,LAUNCH+60.)}
               if current else {"baseline":(rows[0]["t0"]+4.,rows[-1]["t2"])})
    return dict(prefix_sha256=digest.hexdigest(),windows=assess(rows,head["hz"],windows))


if __name__=="__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("prior")
    cli.add_argument("incident")
    args = cli.parse_args()
    print(json.dumps(dict(prior=compare(args.prior,False),incident=compare(args.incident,True)),
                     sort_keys=True,allow_nan=False,indent=2))
