"""F38d. Test rate and resolution independently on the slower fixed reference."""
from scripts.challenges import store
from scripts.wrist_timing import trials as timed,challenge

SETTINGS=((.00025,"exact"),(.001,"exact"),(.001,"counts"),(.005,"counts"))


def controls():
    return list(timed())[12:]


def apply(c,key):
    period,feedback=SETTINGS[key]
    return dict(c,wrist_clock=dict(period=period,feedback=feedback))


def trials():
    for k in range(len(SETTINGS)):
        for c in controls():
            yield apply(c,k)


def compare(m,old):
    checks=m["wrist_audit"]["axes"]
    ref=old["wrist_audit"]["axes"]
    return (max(abs(checks[k]["applied_Nm"]-a["applied_Nm"]) for k,a in ref.items()),
            abs(m["slip_mm"]-old["slip_mm"]))


def choose(g):
    z=g["wristpwm"]
    assert [r["initial"] for r in z]==list(trials())
    for a,b in zip(z[:12],g["wristtime"][12:],strict=True):
        t,d=compare(a["metrics"],b["metrics"])
        if t>.05 or d>.5 or a["events"]!=b["events"]:
            raise ValueError("Recheck the ideal control")
    for k in (3,2):
        if all(r["outcome"]=="pass" for r in z[k*12:(k+1)*12]):
            return k
    raise ValueError("No rounded clock passes")


def repeats(key):
    for c in challenge(1.4):
        yield apply(c,key)
    for c in controls():
        yield apply(dict(c,dt=.000125),key)


if __name__=="__main__":
    import sys
    if sys.argv[1:]==["select"]:
        from scripts.cloth_report import groups
        k=choose(groups("wristtime wristpwm"))
        print(SETTINGS[k])
        store("pwmsense",dict(common={},cases=list(repeats(k))))
    else:
        store("wristpwm",dict(common={},cases=list(trials())))
