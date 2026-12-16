"""All sample phases of the fixed overload test. No task information reaches the latch."""
from collections import Counter

import numpy as np

from .overload import saturated

STRIDES = (10,5,4,2,1)
BUDGETS = {"local":5, "remote":45}
TICK_MS = 5


def observe(q, u, step, kp, peak):
    decisions = {}
    for width in STRIDES:
        for offset in range(width):
            idx = slice(offset,None,width)
            active = saturated(q[idx],u[idx],step,kp,peak)
            ticks = int(offset+width*np.argmax(active)) if active.any() else None
            decisions[width,offset] = None if ticks is None else ticks*TICK_MS
    return decisions


def millis(times, name):
    if times.get(name) is None:
        return None
    value = 1000.*times[name]
    if not np.isfinite(value) or value < 0 or abs(value-round(value))>1.e-5:
        raise ValueError("Invalid event clock")
    return round(value)


def score(decisions, times):
    reference = {(s,i) for s in STRIDES for i in range(s)}
    if set(decisions)!=reference:
        raise ValueError("Missing phase")
    contact = millis(times,"collision")
    tip,traction = (millis(times,k) for k in ("tip","traction"))
    if contact is not None and (tip is None or traction is None):
        raise ValueError("Expected both time comparisons on contact recordings")
    details = []
    for (width,offset),now in decisions.items():
        if now is not None and (now%TICK_MS or now<0 or (now//TICK_MS)%width!=offset):
            raise ValueError("Alarm outside its observation phase")
        diff = None
        margins = {}
        if contact is None:
            outcome = "absent" if now is None else "false"
        elif now is None:
            outcome = "missed"
        else:
            diff = now-contact
            outcome = "early" if diff<0 else "timely" if diff<=250 else "late"
            margins = {name:dict(tip=tip-now-delay,traction=traction-now-delay)
                       for name,delay in BUDGETS.items()}
        details.append(dict(hz=200//width,offset_ms=TICK_MS*offset,alarm_ms=now,outcome=outcome,
                            delay_ms=diff,lead_ms=margins))
    return details


def summary(rows):
    if not rows or len(set(r["id"] for r in rows))!=len(rows):
        raise ValueError("Missing or repeated recording")
    totals = {}
    for stride in STRIDES:
        hz = 200//stride
        cases = []
        for row in rows:
            part = [v for v in row["phases"] if v["hz"]==hz]
            if sorted(v["offset_ms"] for v in part)!=[TICK_MS*i for i in range(stride)]:
                raise ValueError("Repeated or missing phase")
            cases.extend(part)
        counts = Counter(v["outcome"] for v in cases)
        times = [v["delay_ms"] for v in cases if v["delay_ms"] is not None]
        good = counts["timely"]>0 and set(counts)<= {"timely","absent"}
        budgets = {}
        for name in BUDGETS:
            led = [v["lead_ms"][name] for v in cases if v["lead_ms"]]
            prior = sum(min(a.values())>0 for a in led)
            budgets[name] = dict(advance=good and prior==len(led)==counts["timely"],before=prior,
                                 min_lead_ms={k:min((a[k] for a in led),default=None)
                                              for k in ("tip","traction")})
        totals[str(hz)] = dict(counts=dict(counts), budgets=budgets,
                               min_delay_ms=min(times,default=None),max_delay_ms=max(times,default=None))
    choices = {b:min((int(hz) for hz,v in totals.items() if v["budgets"][b]["advance"]),default=None)
               for b in BUDGETS}
    return dict(hz=totals, slowest_eligible_hz=choices)
