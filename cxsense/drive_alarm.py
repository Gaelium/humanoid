"""Causal hypotheses on synchronized held digital arm words and encoder samples."""
from collections import Counter

import numpy as np

from . import alarm_clock, overload

TICK = alarm_clock.TICK_MS/1000.
AXES = ("a lift","a shoulder","a elbow","b lift","b shoulder","b elbow")
METHODS = ("Proxy","Word","Slow","Braked","Lift")


def first(mask):
    i, = np.nonzero(mask)
    return int(i[0])*alarm_clock.TICK_MS if len(i) else None


def demand(q,u,step,kp,peak,kd,velocity):
    """Convert the same static demand to a speed-screened and a braked decision."""
    arrays = [np.asarray(v,float) for v in (q,u,step,kp,peak,kd,velocity)]
    q,u,step,kp,peak,kd,velocity = arrays
    if (q.ndim!=2 or q.shape!=u.shape or q.shape[1]!=6 or len(q)<9
            or not all(a.shape==(6,) and np.all(a>0.) for a in arrays[2:])
            or not all(np.isfinite(a).all() for a in arrays)):
        raise ValueError("Expected complete finite drive evidence")
    effort = kp*(u-q)
    signed = np.sign(effort)*(np.abs(effort)>=peak)
    fast = np.zeros(q.shape,bool)
    slow = np.zeros(q.shape,bool)
    upper = (np.abs(q[2:]-q[:-2])+step)/(2*TICK)
    slow[2:] = ((signed[2:]*signed[1:-1]>0) & (upper<=.1*velocity)
                & (np.abs(effort[2:])-kd*upper>=peak))
    earlier = ((q[4:-4]-q[:-8])*signed[8:]-step)/(4*TICK)
    fast[8:] = slow[8:] & (earlier>.25*velocity)
    return slow,fast


def observe(q,u,step,kp,peak,kd,velocity):
    slow,braked = demand(q,u,step,kp,peak,kd,velocity)
    held = overload.saturated(q,u,step,kp,peak)
    return dict(Word=first(held),Slow=first(slow.any(axis=1)),
                Braked=first(braked.any(axis=1)),Lift=first(braked[:,[0,3]].any(axis=1))), {
                    name:first(braked[:,j]) for j,name in enumerate(AXES)}


def contacts(disallowed):
    """Check the first archival collision clock separately from the sensor decisions."""
    flags = np.asarray(disallowed)
    if flags.ndim!=1 or flags.dtype!=np.bool_ or len(flags)<4:
        raise ValueError("Contact rows must be complete")
    series = flags[:-3] & flags[1:-2] & flags[2:-1] & flags[3:]
    start = first(series)
    return dict(first=first(flags), sustained=start, confirmed=None if start is None else start+15,
                reported=None if start is None else max(0,start-5))


def score(ticks,events):
    hit = events["collision"]
    delta = None if ticks is None or hit is None else ticks-hit
    status = ("absent" if ticks is None else "false") if hit is None else (
        "missed" if delta is None else "early" if delta<0 else "late" if delta>250 else "timely")
    lead = {}
    if delta is not None:
        for name,delay in alarm_clock.BUDGETS.items():
            lead[name] = {k:events[k]-ticks-delay for k in ("tip","traction")}
    return dict(alarm_ms=ticks,delay_ms=delta,outcome=status,lead_ms=lead)


def summarize(records):
    if not records or len(set(r["id"] for r in records))!=len(records):
        raise ValueError("Empty or repeated tapes")
    results = {}
    for name in METHODS:
        cases = [r["methods"][name] for r in records]
        count = Counter(r["outcome"] for r in cases)
        paired = [r for r in cases if r["lead_ms"]]
        balanced = count["timely"]>0 and set(count)<={"timely","absent"}
        budgets = {}
        for budget in alarm_clock.BUDGETS:
            margins = [min(r["lead_ms"][budget].values()) for r in paired]
            budgets[budget] = dict(minimum_ms=min(margins,default=None),
                advance=balanced and len(margins)==count["timely"] and min(margins)>0)
        def correct(row,key):
            return row["methods"][key]["outcome"] in ("absent","timely")
        results[name] = dict(counts=dict(count),budgets=budgets,
                             gains=sum(correct(r,name) and not correct(r,"Proxy") for r in records),
                             losses=sum(correct(r,"Proxy") and not correct(r,name) for r in records))
    return results
