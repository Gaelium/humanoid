"""Exposure-corrected evaluation of the owner's independent browser shutdown."""
from bisect import bisect_left,bisect_right
from collections import defaultdict
import csv
from datetime import datetime,timezone
import io
import json
import sys
from statistics import median

from . import cool
from .heat_focus_report import read,TARGET
from .quiet import PERIOD_S
from .reference import ROOT,sha

CHANGE = datetime(2026,12,16,16,tzinfo=timezone.utc).timestamp()
TICKS = tuple(TARGET+i*PERIOD_S for i in range(-3,9))
GAPS = {"native":5.6,"device":1.,"direct":.55}


def utc(t):
    return datetime.fromtimestamp(t,timezone.utc).isoformat(timespec="milliseconds")


class Recording:
    def __init__(self,kind,identity,rows):
        self.kind,self.identity,self.rows = kind,identity,rows
        self.times = [r[0] for r in rows]
        if (any(b<=a for a,b in zip(self.times,self.times[1:])) or
                any(not 0.<p<130. or state not in ("run","rest","abort","idle") for _,p,state in rows)):
            raise ValueError("Invalid supervisor series")

    def window(self,t):
        a,b = bisect_right(self.times,t-2.)-1,bisect_left(self.times,t+2.)
        if a<0 or b>=len(self.rows):
            return None
        section = self.rows[a:b+1]
        if any(y[0]-x[0]>GAPS[self.kind] for x,y in zip(section,section[1:])):
            return None
        sample = [p for s,p,_ in section if abs(s-t)<=2.]
        peak = max(sample,default=0.)
        censored = self.kind=="native" and peak<76.
        # A full-rate device trace can supply an exact peak below 76 °C.
        return dict(peak_C=None if censored else peak,below_76=peak<76.,high=peak>=85.,
                    requested_rest=all(state in ("rest","idle") for _,_,state in section[:-1]))

    def off(self,start,stop,ticks=TICKS):
        duration,events,highs = 0.,0,0
        last = None
        for old,new in zip(self.times,self.rows[1:]):
            stamp,temp,_ = new
            if old>=stop:
                break
            if stamp<=start:
                continue
            if stamp-old>GAPS[self.kind]:
                last = None
                continue
            lo,hi = max(start,old),min(stamp,stop)
            length = hi-lo
            i = bisect_left(ticks,lo-2.)
            if i<len(ticks):
                target = ticks[i]
                length -= max(0.,min(hi,target+2.)-max(lo,target-2.))
            duration += max(0.,length)
            if (stamp<=stop and temp>=85. and
                    (i>=len(ticks) or abs(stamp-ticks[i])>2.)):
                highs += 1
                events += int(last is None or stamp-last>1.)
                last = stamp
        return duration,events,highs


def guards(until,since=CHANGE-10800.):
    root = ROOT/".local"/"cxjobs"
    for name,kind in (("thermals","native"),("device","device")):
        for path in sorted((root/name).glob("*.csv")):
            if path.stat().st_mtime<since-1:
                continue
            if path.resolve()!=path:
                raise ValueError("Unexpected redirected log")
            with path.open("rb") as f:
                header,first = f.readline(),f.readline()
            if not header.startswith(b"utc,") or not first or path.name.startswith("cx.heat_change-"):
                continue
            if datetime.fromisoformat(first.split(b",")[0].decode()).timestamp()>=until:
                continue
            raw = path.read_bytes()
            records = csv.DictReader(io.StringIO(raw.decode()))
            key = "sample_C" if kind=="native" else "cpu"
            if key not in records.fieldnames or "state" not in records.fieldnames:
                raise ValueError("Unrecognized thermal format")
            rows = [(datetime.fromisoformat(r["utc"]).timestamp(),float(r[key]),r["state"])
                    for r in records]
            if len(rows)>1 and rows[-1][0]>=since:
                yield Recording(kind,sha(raw),rows)


def target_window(records,t):
    series = [r for r in records if r.window(t) is not None]
    if not series:
        return dict(target=utc(t),covered=False)
    item, = series
    return dict(target=utc(t),kind=item.kind,covered=True,trace_sha256=item.identity,
                before=item.window(t-20.),after=item.window(t+20.),**item.window(t))


def exposure(records,start,stop,ticks=TICKS):
    totals = defaultdict(lambda:[0.,0,0])
    parts = []
    for r in records:
        if r.kind=="direct" or r.times[0]>=stop or r.times[-1]<=start:
            continue
        n,k,m = r.off(start,stop,ticks)
        parts.append((max(start,r.times[0]),min(stop,r.times[-1]),r.identity))
        for label in (r.kind,"all"):
            totals[label][0] += n
            totals[label][1] += k
            totals[label][2] += m
    parts.sort()
    if any(a[1]>b[0] for a,b in zip(parts,parts[1:])):
        raise ValueError("Cannot add overlapping guards")
    table = {k:dict(seconds=round(n,3),episodes=count,samples=meet,
                    per_hour=round(count*3600/n,3) if n else None)
             for k,(n,count,meet) in totals.items()}
    return dict(begin=utc(start),end=utc(stop),guards=len(parts),rates=table,
                sources_sha256=sha("".join(v[2] for v in parts).encode()))


def summarize(rows):
    observed = [r for r in rows if r["covered"]]
    side = [r[k] for r in observed for k in ("before","after") if r[k] is not None]
    peaks = [r["peak_C"] for r in observed if r["peak_C"] is not None]
    return dict(planned=len(rows),covered=len(observed),hot=sum(r["high"] for r in observed),
                fully_resting=sum(r["requested_rest"] for r in observed),
                above_or_at_76=sum(not r["below_76"] for r in observed),
                median_C=median(peaks) if peaks and len(peaks)==len(observed) else None,
                sides=len(side),hot_sides=sum(x["high"] for x in side))


def report(basename,number):
    if number not in range(1,7):
        raise ValueError("Expected one to six post-change opportunities")
    traces,digest = read("focus",basename)
    if (traces[-1]["throttle_delta"] or traces[-1]["cpu_pct"]>1.2 or
            digest!=json.loads((ROOT/"cx/results/cxthermal14_period.json").read_bytes())["focus_sha256"]):
        raise ValueError("Different direct control")
    until = CHANGE+10800. if number==6 else TICKS[number+5]+25.
    if datetime.now(timezone.utc).timestamp()<until:
        raise ValueError("Wait for the complete time horizon")
    recordings = list(guards(until))
    recordings.append(Recording("direct",digest,[(r["t"],r["p"],"idle") for r in traces[1:-1]]))
    rows = [target_window(recordings,t) for t in TICKS[:6+number]]
    return dict(batch="cxthermal16",approximate_change=utc(CHANGE),observations=rows,
                pre=summarize(rows[:6]),calibration=summarize(rows[:3]),
                pre_confirmation=summarize(rows[3:6]),post=summarize(rows[6:]),
                post_prospective=summarize(rows[7:]),
                other_pre=exposure(recordings,CHANGE-10800.,CHANGE-300.),
                other_post=exposure(recordings,CHANGE+300.,until))


def followup(number):
    """An independent six-hour block. Leave the primary observation horizon fixed."""
    if number not in (1,2,3):
        raise ValueError("Use overnight block 1, 2 or 3")
    lo = CHANGE+10800.+21600.*(number-1)
    hi = lo+21600.
    if datetime.now(timezone.utc).timestamp()<hi:
        raise ValueError("Incomplete interval")
    ticks = tuple(TARGET+(9+12*(number-1)+j)*PERIOD_S for j in range(12))
    recordings = list(guards(hi,since=lo))
    rows = [target_window(recordings,t) for t in ticks]
    return dict(batch="cxthermal16_follow",block=number,observations=rows,
                total=summarize(rows),outside=exposure(recordings,lo,hi,ticks))


if __name__=="__main__":
    mode,basename,n = sys.argv[1:]
    if mode=="report":
        cool.MODULES += ("cx.heat_change",)
        sys.argv[1:] = ["--light","cx.heat_change","read",basename,n]
        cool.main()
    elif mode=="read":
        data = followup(int(n)) if basename=="overnight" else report(basename,int(n))
        print(json.dumps(data,sort_keys=True,indent=2))
    else:
        raise ValueError("Use report with the local reference and opportunity count")
