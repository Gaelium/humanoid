"""F35j. Matched substitutions at the two free drops with hard slide friction."""
from scripts.lift_trials import cases as previous
from scripts.grasp_trials import save
from robot import spread

STEPS=("soft","grip","both")
ROUND=("plain","fillet","plain_soft","fillet_soft","fillet_grip")
CYLINDER=("wide_drum","cap")
NAMES=(*STEPS,*ROUND,*CYLINDER,"narrow")
STARTS=(8,10)


def change(c,k):
    assert (c["gripper"],c["strip_span"],c["cutback"],c["face_mu"])==("stepped",.064,.014,.78)
    if k=="narrow":
        return dict(c,strip_span=.044)
    if k in STEPS:
        out=dict(c)
        if k in ("soft","both"):
            out["nose_N_m"]=950.
        if k in ("grip","both"):
            out["face_mu"]=1.10
        return out
    out={f:v for f,v in c.items() if f not in ("strip_span","cutback")}
    if k in ROUND:
        return dict(out,gripper="fillet" if k.startswith("fillet") else "round",
                    nose_N_m=950. if "_" in k else 6500.,shoe_span=.064,
                    face_mu=1.10 if k=="fillet_grip" else .78)
    if k not in CYLINDER:
        raise ValueError(k)
    del out["face_mu"]
    return dict(out,gripper="fixed" if k=="wide_drum" else "capsule",span=.064,roll_r=.008)


def controls():
    source=list(previous())
    for k in NAMES:
        for i in STARTS:
            c=source[i]
            assert c["friction_model"]=="hard" and c["mesh"]==[25,33]
            yield k,i,change(c,k)


if __name__=="__main__":
    z=list(controls())
    for name,i,c in z[::2]:
        t=spread.check(c)
        print(name,t["feasible"],round(t["reach_mm"],2),max(t["speed_ratios"]))
    save("dropchange",{},[c for _,_,c in z])
