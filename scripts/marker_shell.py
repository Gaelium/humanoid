"""Deterministic calibration groups. Only the first 600 source steps inform the fit."""
from itertools import product

from robot.run import exact_case
from scripts.grasp_trials import save
from scripts.shell_trials import common,tests


def woven(shear=800.):
    return dict(modulus=4.903325/(.420*.008),weft=4.903325/(.297*.006),shear=shear)


def directions():
    return [dict(woven(g),mesh=[2*n+1,3*n+1],dt=1/(3000*n),**p)
            for n in (8,16) for g in (100.,400.,800.,1600.) for p in tests() if p["task"]=="pull"]


def moving():
    base=common()
    for key in ("duration","friction","ramp_s"):
        base.pop(key)
    return dict(base,model="driven_sheet",task="free-hanging",size=[.283,.4125],
                self_collision=True,layer_mu=.35,refit=5,skin=.0025,
                trial="cotton_A3_shake_slow_hanger",frames=600)


def develop():
    return [dict(m,bend=b,pressure=p,air=a)
            for m,b,p,a in product(({},woven()),(.00004,.00016,.00064),(.75,0.),(0.,1.))]


def refine(top):
    chosen=[exact_case(r) for r in top]
    out=[]
    for r,c in zip(top,chosen):
        for mesh in ([17,25],[33,49]):
            out.append(dict(c,mesh=mesh,dt=1/48000,fit_id=r["id"]))
    best=dict(chosen[0],fit_id=top[0]["id"])
    return out+[dict(best,mesh=[65,97],dt=1/96000),dict(best,mesh=[33,49],dt=1/48000,diagonal="forward"),
                dict(best,self_collision=False)]


def transfer(best):
    base=dict(exact_case(best),fit_id=best["id"])
    out=[]
    for size,driver in product(("A3","A2"),("hanger","hands")):
        for motion in ("shake_fast","twist_fast","twist_slow","shake_slow"):
            trial=f"cotton_{size}_{motion}_{driver}"
            if trial==base["trial"]:
                continue
            c=dict(base,trial=trial,frames=1381 if trial=="cotton_A2_twist_slow_hands" else None)
            if size=="A2":
                c.update(size=[.408,.551],mesh=[25,33])
            out.append(c)
    return out


def select():
    from scripts.cloth_report import groups,NUMERICAL
    stable=[r for r in groups("hangwide")["hangwide"] if not NUMERICAL.intersection(r["events"])]
    top=sorted(stable,key=lambda r:(r["metrics"]["rmse_mm"],r["case"]))[:2]
    assert len(top)==2
    print([r["id"] for r in top])
    save("hangstep",{},refine(top))
    save("hangtest",{},transfer(top[0]))


if __name__=="__main__":
    import sys
    if sys.argv[1:]==["select"]:
        select()
    else:
        save("biaspull",common(),directions())
        save("hangfit",moving(),develop())
        save("hangcpu",dict(moving(),device="cpu"),develop()[:1])
