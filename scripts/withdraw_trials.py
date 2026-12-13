"""Develop on two sets of wash motions and freeze the selected hardware before refinement."""
import json
from scripts.challenges import store,SCENES

STARTS=tuple(range(156,160))+tuple(range(172,176))
HARDWARE=(("staged",0.),("damped",0.),("staged",80000.),("damped",80000.))


def controls():
    base=json.loads((SCENES/"reachsink.json").read_text())
    assert base["common"]=={}
    for arm in base["cases"]:
        if arm["matched_case"] not in STARTS:
            continue
        for spring,face in HARDWARE:
            c=dict(arm,withdrawal=True)
            if face or spring!="staged":
                c["series"]=dict(arm["series"],spring=spring)
                if face:
                    c["series"].update(face=face)
            yield c


def hardware(c):
    h=c["series"]
    return HARDWARE.index((h["spring"],h.get("face",0.)))


def screening(rows):
    def summary(index):
        section=[r for r in rows if hardware(r["initial"])==index]
        assert len(section)==8 and {r["initial"]["matched_case"] for r in section}==set(STARTS)
        m=[r["metrics"] for r in section]
        js=[a["jaw_drive"]["b"] for a in m]
        return dict(index=index,passed=sum(r["outcome"]=="pass" for r in section),
                    peak=max(a["withdrawal"]["maximum_N"] for a in m),
                    impulse=max(a["withdrawal"]["later_impulse_Ns"] for a in m),
                    slip=max(a["slip_mm"] for a in m),slide=max(j["slider_mm_s"] for j in js),
                    face=max(j.get("face_mm_s",j["slider_mm_s"]) for j in js))
    return [summary(i) for i in range(len(HARDWARE))]


def choose(table):
    base=table[0]
    eligible=[h for h in table[1:] if h["passed"]==8 and h["peak"]<base["peak"]
              and h["impulse"]<base["impulse"] and h["slip"]<=base["slip"]+1.
              and h["slide"]<=base["slide"]+2. and h["face"]<=base["face"]+2.]
    return min(eligible,default=base,key=lambda h:(h["impulse"],h["peak"],
                                                HARDWARE[h["index"]][1]))["index"]


def refine(rows):
    selected=choose(screening(rows))
    active={r["initial"]["matched_case"]:r for r in rows if hardware(r["initial"])==selected}
    extreme=max(STARTS[4:],key=lambda k:active[k]["metrics"]["withdrawal"]["maximum_N"])
    for i in (*STARTS[:4],extreme):
        c=active[i]["initial"]
        assert c["dt"]==.00025
        for hz in (8000,16000):
            yield dict(c,dt=1./hz)


if __name__=="__main__":
    import argparse
    args=argparse.ArgumentParser()
    args.add_argument("stage",choices=("controls","select"),nargs="?",default="controls")
    if args.parse_args().stage=="select":
        from scripts.cloth_report import groups
        rows=groups("letgo")["letgo"]
        print(screening(rows))
        name,cases="letgostep",list(refine(rows))
    else:
        name,cases="letgo",list(controls())
    store(name,dict(common={},cases=cases,runtime="accelerated",cpu_rigid=True))
