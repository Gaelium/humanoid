"""F37g. Rebuild all remaining cases with the shortest passing stem per face."""
from scripts.stem_trials import HANDS
from scripts.cloth_report import groups
from scripts.challenges import store


def candidates(g):
    rows=g["stempilot"]
    assert len(rows)==36
    selected={}
    for face in (None,.014):
        for name in HANDS:
            arm=[r for r in rows if r["design"]==name and r["initial"].get("cutback")==face]
            assert len(arm)==6
            if all(r["outcome"]=="pass" and r["metrics"]["guide_sweep"]["lower_mm"]>=2. and
                   r["metrics"]["guide_sweep"]["uncertainty_um"]<=10. for r in arm):
                selected[face]=name
                break
    if len(selected)!=2:
        raise ValueError("Unqualified face in stem pilot")
    return selected


def suite(g,run):
    choices=candidates(g)
    rows=[]
    for i,r in enumerate(g["loadedhand"]):
        c=r["initial"]
        task=c["task"]
        if c["seed"]==24000:
            continue
        group="rack" if task in ("load","unload") else "sink" if task=="sink" else "tools"
        if group!=run:
            continue
        changes={"guide_sweep":True} if group=="rack" else {}
        if group=="sink":
            changes.update(direction_check=True,signed_center=True,rail_only=True)
        rows.append(dict(c,design=choices[c.get("cutback")],matched_case=i,**changes))
    assert len(rows)==dict(rack=36,sink=24,tools=168)[run]
    plan=dict(common={},cases=rows)
    if run=="sink":
        plan.update(runtime="accelerated",cpu_rigid=True)
    return plan


if __name__=="__main__":
    g=groups("stempilot loadedhand")
    print(candidates(g))
    for key in ("rack","tools","sink"):
        store("reach"+key,suite(g,key))
