"""F40b. Reuse every non-plate wide-end start and fill the missing clock controls."""
from robot.ledger import canonical
from robot.cad_load import validate
from scripts import common_nose,switch_wide
from scripts.challenges import store
from scripts.cloth_report import groups
from scripts.plate_guard import BUILD

INPUTS={"guardwash":"widewash","guardtools":"widetools","guardstick":"widestick","guardsense":"wideswitch"}
SIZES=(80,240,288,117)


def key(c):
    return canonical({k:v for k,v in c.items() if k not in ("dt","build_mass")})


def complete(base):
    known={(key(c),c["dt"]) for c in base}
    assert len(known)==len(base)
    out=[]
    for c in base:
        if c["dt"]==.00025 and (key(c),.000125) not in known:
            assert c["mode"]!="M" and c["model"] in ("counter","stand","sink")
            out.append(dict(c,dt=.000125))
    return out


def controls():
    z=common_nose.cohorts()
    z["wideswitch"]=list(switch_wide.cases())
    return {k:z[k] for k in INPUTS.values()}


def tests(base):
    additional=complete(base)
    yield from additional
    for c in base+additional:
        assert "build_mass" not in c
        for k in BUILD:
            d=dict(c,build_mass=k)
            assert validate(d)==k
            yield d


def settings():
    prior=controls()
    for n,k in INPUTS.items():
        extra=dict(runtime="accelerated",cpu_rigid=True) if k=="widewash" else {}
        yield n,dict(common={},cases=list(tests(prior[k])),**extra)


if __name__=="__main__":
    old=controls()
    data=groups(" ".join(INPUTS.values()))
    for k,v in old.items():
        assert [r["initial"] for r in data[k]]==v
    for (name,setup),count in zip(settings(),SIZES,strict=True):
        assert len(setup["cases"])==count
        store(name,setup)
