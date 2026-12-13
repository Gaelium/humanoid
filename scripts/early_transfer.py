"""F38o–p. Hold spring and reach across tools and isolate short projections."""
from scripts.challenges import store
from scripts.press_broad import choose,PAIRS
from scripts.wire_transfer import starts

NAMES=("earlytools","earlyrack","earlywash")
LENGTHS=(.012,.010)


def cohorts(setting):
    if setting not in PAIRS:
        raise ValueError("Set the spring from the release experiment")
    inputs=starts("three",.25)
    out={name:[] for name in NAMES}
    for dt in (.00025,.000125):
        for i,c in sorted(inputs.items()):
            if c.get("tool")=="stick" or (dt==.000125 and c["mode"]!="M"):
                continue
            d=dict(c["series"],spring=setting[0])
            assert d["opening"]==.021 and i==c["matched_case"]
            name={"cycle":"earlyrack","sink":"earlywash"}.get(c["model"],"earlytools")
            if name=="earlyrack":
                c=dict(c,carry_ratio=8)
            out[name].append(dict(c,series=d,dt=dt))
    assert [len(out[k]) for k in NAMES]==[96,64,32]
    return out


def projections(setting):
    for c in cohorts(setting)["earlyrack"]:
        if c["mode"]!="M" or c["shoe"]!="stepped":
            continue
        assert c["cutback"]==.014 and c["lip"]==.028
        for shape in LENGTHS:
            yield dict(c,cutback=shape)


if __name__=="__main__":
    from scripts.cloth_report import groups
    selection=choose(groups("lastpress pressmargin"))
    assert selection==("early",.024)
    for k,cases in cohorts(selection).items():
        option=dict(runtime="accelerated",cpu_rigid=True) if k=="earlywash" else {}
        store(k,dict(common={},cases=cases,**option))
    store("heelspan",dict(common={},cases=list(projections(selection))))
