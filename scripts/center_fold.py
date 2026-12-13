"""F36t. Lift from the material center with no cloth guidance."""
from scripts import two_drives
from scripts.grasp_trials import save
from robot import crease


def cases():
    for style in ("line","arc"):
        for i,c in enumerate(list(two_drives.cases())[:6]):
            assert c["task"]=="half" and c["inset"]==.001
            yield dict(c,model="crease",crease=style,two_case=i,
                       inset=.120,exit_offset=-.120,splay=0.,feed=0.,
                       travel=6.,height=.068,release_height=.068,release_shift=0.)


if __name__=="__main__":
    rows=list(cases())
    for c in rows[::3]:
        d=crease.check(c)
        print(c["crease"],c["opening"],d["feasible"],d["reach_mm"],d["down_m_s"],max(d["speed_ratios"]))
        if not d["feasible"]:
            raise ValueError("Resolve the reference first")
    save("midfold",{},rows)
