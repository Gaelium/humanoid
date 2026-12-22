"""Checks on the same recovery request, including what actually happened to the article."""
from collections import Counter

from .archive import KINDS, require, recovery_score
from .evaluate import clocks, recovery_measurements
from .stats import paired

ROOTS = (2,201,0,200)
SCENARIOS = ("none",*KINDS)
EVENTS = ("removed","push_reach","push_wait")


def selection(jobs):
    """Two exact recording controls, followed by the crossed intervention."""
    cases = {(j.case["index"],j.disturbance):j for j in jobs
             if j.variant=="watch" and j.case["index"] in ROOTS}
    ordered = {}
    for idx in ROOTS[:2]:
        j = cases[idx,"none"]
        ordered["repeat-"+j.key] = (False,j)
    for kind in SCENARIOS:
        for idx in ROOTS:
            j = cases[idx,kind]
            ordered["sides-"+j.key] = (True,j)
    require(len(ordered)==22 and len(cases)==20,"Incomplete request selection")
    return ordered


def views(r):
    data = recovery_measurements(r)
    require(r["decisions"]==recovery_score(r) and r["looks"]==len(data["images"]) and
            len(r["plan_s"])==len(data["plans"]) and r["looks"]>0 and
            len(r["fired"])==int(r["kind"] in EVENTS) and
            r["physical"]["delay_ms"]>0,"Unexpected observer clock or outcomes")
    return data


def matches(a,b,repeat):
    va,vb = views(a),views(b)
    require(all(a[k]==b[k] for k in ("task","cell","index","seed","mode","room","kind","set","policy",
                                      "condition","source","assets_sha256","code"))
            and all(va[k]==vb[k] for k in ("start","condition","assets"))
            and a["physical"]["delay_ms"]==b["physical"]["delay_ms"]
            and va["images"][0]==vb["images"][0],"Different initial recovery session")
    if repeat:
        require(va==vb and all(a[k]==b[k] for k in ("fired","first_collision","alarms","physical",
                                                     "monitor_events","declared","session_events")),
                "Instrumented control drift")


def snapshot(r):
    d = recovery_score(r)
    hits = r["physical"].get("interference") or r["first_collision"]
    schedule = r["kind"] in EVENTS
    attempted = bool(schedule and r["fired"][0] is not None)
    timing = clocks(r)
    return dict(**d,strict_clear=bool(d["strict"] and not hits),
                placed_clear=bool(d["placed"] and not hits),collision="collision" in r["monitor_events"],
                interference=bool(hits),tip="tip" in r["monitor_events"],
                missed=bool(schedule and not attempted),fired=r["fired"],removed=r["removed"],
                confirmed_absence=bool(r["kind"]=="removed" and attempted and r["removed"] and
                                       r["declared"]=="absent" and d["declared"]),
                outcome=r["declared"] or ("placed" if d["placed"] else "silent"),
                first_pair=r["first_collision"],alarms=r["alarms"],looks=r["looks"],
                peak_excess_N=r["physical"].get("peak_excess_N"),
                strict_events=r["strict_events"],plan_s=r["plan_s"],retries=r["retries"],
                sim_s=r["sim_s"],clocks=timing,deadline=not timing["extra_s"],
                command_delay_ms=r["physical"]["delay_ms"],
                observed_moves=sum(e["what"]=="compare" and bool(e["moved"]) for e in r["log"]))


def compare(items):
    """Do not transfer success credit across monitor, delivery and placement gates."""
    measured = [r for r in items if r["sides"]]
    labels = [(i,k) for k in SCENARIOS for i in ROOTS]
    require([(r["index"],r["kind"]) for r in measured]==labels and len(items)==22 and
            [(r["index"],r["kind"]) for r in items if not r["sides"]]==labels[:2],
            "Expected every matched attempt and both unchanged controls")
    def stats(rows):
        result = {}
        for name in ("right","silent","placed","delivered","strict","placed_clear","strict_clear",
                     "confirmed_absence","missed","collision","tip","interference","deadline"):
            a,b = ([int(r[t][name]) for r in rows] for t in ("prior","new"))
            result[name] = paired(a,b)
        return result
    kept = [r for r in measured if r["kind"] not in ("none","removed")]
    groups = {group:stats(rows) for group,rows in (
        ("all",measured), ("disturbed",[r for r in measured if r["kind"]!="none"]),
        ("kept",kept),("removed",[r for r in measured if r["kind"]=="removed"]),
        ("none",[r for r in measured if r["kind"]=="none"]))}
    all_trials = groups["all"]
    veto = {k:all_trials[k]["losses"] for k in ("strict","right","placed")}
    veto.update({k:all_trials[k]["gains"] for k in ("missed","collision","tip")})
    veto.update(no_gain=int(not groups["kept"]["strict"]["gains"]),silent=all_trials["silent"]["new"])
    roots = {str(idx):{side:dict(Counter(name for r in measured if r["index"]==idx
                                  for name in ("placed","strict","silent","right","collision","tip")
                                  if r[side][name])) for side in ("prior","new")} for idx in ROOTS}
    return dict(pairs=len(measured),groups=groups,roots=roots,veto=veto,advance=not any(veto.values()))
