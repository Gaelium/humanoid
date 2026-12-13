"""F38h. Serial sample phases at two mechanical steps, matching the revised valve."""
from scripts.challenges import store
from scripts.drive_transfer import bases,command
from scripts.valve_timing import choose
from scripts.wire_trials import select,modify,CASES


def starts(tag,lead):
    data={}
    for i,c in sorted(bases().items()):
        d=modify(command(c),tag)
        if d["task"]=="sink":
            d=dict(d,valve_lead=lead)
        data[i]=d
    return data


def batches(tag,lead):
    cases=starts(tag,lead)
    groups={"wiretools":[],"wirerack":[],"wirewash":[],"wirefine":[],"washfine":[]}
    for i,c in cases.items():
        if i not in CASES:
            group={"cycle":"wirerack","sink":"wirewash"}.get(c["model"],"wiretools")
            groups[group].append(c)
        if c["mode"]=="M":
            groups["washfine" if c["model"]=="sink" else "wirefine"].append(dict(c,dt=.000125))
    assert list(map(len,groups.values()))==[154,48,24,72,8]
    return groups


if __name__=="__main__":
    from scripts.cloth_report import groups
    g=groups("wiretime wristpwm drivetools valvelead")
    name=select(g)
    advance=choose(g["valvelead"])
    print(name,advance)
    for batch,rows in batches(name,advance).items():
        opts=dict(runtime="accelerated",cpu_rigid=True) if rows[0]["task"]=="sink" else {}
        store(batch,dict(common={},cases=rows,**opts))
