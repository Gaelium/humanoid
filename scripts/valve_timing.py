"""F38f. Give the free arm more time without changing the loaded arm's reference."""
from scripts.challenges import store
from scripts.drive_transfer import trials as transfer

LEADS=(.10,.25)


def starts():
    s=transfer()[2]
    assert len(s)==24 and all(c["sidebar"] and c["valve"] and "valve_lead" not in c for c in s)
    return s


def trials():
    return [dict(c,valve_lead=t) for t in LEADS for c in starts() if c["mode"]=="M"]


def choose(rows):
    assert [r["initial"] for r in rows]==trials()
    ranked=[]
    for t in LEADS:
        group=[r for r in rows if r["initial"]["valve_lead"]==t]
        if all(r["outcome"]=="pass" for r in group):
            peak=max(a["peak_command"] for r in group for a in r["metrics"]["wrist_pwm"]["axes"].values())
            ranked.append((peak>.75,t if peak<=.75 else peak,t))
    if not ranked:
        raise ValueError("Diagnose the valve approach first")
    return min(ranked)[-1]


def repeats(t):
    return [dict(c,valve_lead=t,dt=.000125 if c["mode"]=="M" else .00025) for c in starts()]


def register(name,cases):
    store(name,dict(common={},cases=cases,runtime="accelerated",cpu_rigid=True))


if __name__=="__main__":
    import sys
    if sys.argv[1:]==["select"]:
        from scripts.cloth_report import groups
        t=choose(groups("valvelead")["valvelead"])
        print("Selected lead",t)
        register("valvecheck",repeats(t))
    else:
        register("valvelead",trials())
