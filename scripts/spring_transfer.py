"""F36l and F38j. Transfer a force change without retuning trajectories."""
from scripts.grasp_trials import save
from scripts.challenges import store
from scripts.knee_trials import choose,verify_cases,cases
from scripts.patch_trials import cases as lifts,SELECTED
from scripts.wire_transfer import starts

CHOICE=("middle",100)
NAMES=("midrack","midwash","midtools","midfine","midfinewash")


def revised(c):
    assert c["series"]["spring"]=="staged" and c["series"].get("scale_um",100)==100
    return dict(c,series=dict(c["series"],spring=CHOICE[0]))


def stops():
    yield from cases(CHOICE)
    for c in verify_cases(CHOICE):
        if c["series"]["spring"]==CHOICE[0]:
            yield c


def pinch():
    for i,c in enumerate(lifts()):
        a=dict(c,design="packed155",jaw_wire="three",jaw_tags="a")
        assert c["design"]=="packed" and "mass" not in c and c["dt"]==1./96000
        yield a
        yield revised(a)
        if i//len(SELECTED)==1:
            yield dict(revised(a),jaw_tags="b")


def tasks():
    data={k:[] for k in NAMES}
    for i,c in starts("three",.25).items():
        assert c["matched_case"]==i
        item=revised(c)
        key={"cycle":"midrack","sink":"midwash"}.get(c["model"],"midtools")
        data[key].append(item)
        if c["mode"]=="M":
            data["midfinewash" if key=="midwash" else "midfine"].append(dict(item,dt=.000125))
    assert list(map(len,data.values()))==[48,24,168,72,8]
    return data


if __name__=="__main__":
    from scripts.cloth_report import groups
    from scripts.wire_trials import select
    from scripts.valve_timing import choose as lead
    g=groups("kneeprobe kneefine wiretime wristpwm drivetools valvelead")
    assert choose(g["kneeprobe"])==CHOICE
    assert select(g)=="three" and lead(g["valvelead"])==.25
    assert sum(r["outcome"]=="pass" and r["initial"]["series"]["spring"]==CHOICE[0]
               for r in g["kneefine"])==40
    save("kneegear",dict(model="axis_check",task="shaft",design="packed155",device="cuda:0",
                         backend="Warp and native MuJoCo"),list(stops()))
    save("midcloth",{},list(pinch()))
    for name,items in tasks().items():
        isolated=dict(runtime="accelerated",cpu_rigid=True) if name.endswith("wash") else {}
        store(name,dict(common={},cases=items,**isolated))
