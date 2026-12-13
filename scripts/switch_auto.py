"""F38x. Exercise the diameter mark in the actual synthetic station detector."""
from scripts import park_request,switch_corners
from scripts.challenges import store
from scripts.cloth_report import groups
from robot.ledger import canonical


def marks(rows):
    pairs={}
    for r in rows:
        c=r["initial"]
        key=canonical({k:v for k,v in c.items() if k!="marked_diameter"})
        pairs.setdefault(key,[]).append(r)
    for pair in pairs.values():
        a,b=sorted(pair,key=lambda r:r["initial"]["marked_diameter"])
        assert abs(b["initial"]["marked_diameter"]-a["initial"]["marked_diameter"]-.0008)<1.e-12
        yield a,b


def exact(g):
    for batch,size in (("switchcorners",32),("switchref",8)):
        pairs=list(marks(g[batch]))
        assert len(pairs)==size
        for a,b in pairs:
            for k in ("assets_sha256","metrics","events","event_s","retries","outcome","interventions"):
                assert a.get(k)==b.get(k)


def cases():
    by={(c["dt"],c["matched_case"]):c for c in park_request.repeat(24)}
    for c in switch_corners.cases():
        base=by[c["dt"],c["matched_case"]]
        auto=by[c["dt"],c["matched_case"]+4]
        delta={k:v for k,v in auto.items() if v!=base.get(k)}
        assert set(delta)=={"wrist_case","origin_case","matched_case","mode"} and delta["mode"]=="A"
        assert dict(base,**delta)==auto
        yield dict(c,**delta)


if __name__=="__main__":
    exact(groups("switchcorners switchref"))
    store("switchauto",dict(common={},cases=list(cases())))
