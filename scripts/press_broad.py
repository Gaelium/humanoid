"""F38n. Retest the selected positive stick slew against all 96 matched starts."""
from scripts.challenges import store
from scripts.wire_transfer import starts
from scripts.trigger_margin import cases as margin
from scripts.release_return import sticks

PAIRS=(("middle",.027),("early",.024))


def key(r):
    d=r["initial"]["series"]
    return d["spring"],d["opening"]


def max_button(r):
    m=r["metrics"]
    return max(m[k] for k in ("early_fast_mm","late_fast_mm","early_mm","late_mm"))


def max_speed(r):
    return max(v[k] for v in r["metrics"]["jaw_drive"].values() for k in ("speed_mm_s","slider_mm_s"))


def choose(g):
    original=g["lastpress"]
    new=g["pressmargin"]
    assert [r["initial"] for r in original]==list(sticks())
    assert [r["initial"] for r in new]==list(margin())
    for k in (("early",.021),("middle",.024)):
        z=[r for r in original if key(r)==k]
        assert len(z)==12 and max(map(max_button,z))>1.60
    for setting in PAIRS:
        z=[r for r in new if key(r)==setting]
        assert len(z)==12
        if all(not r["events"] and max_button(r)<=1.60 and max_speed(r)<=36. for r in z):
            return setting
    return None


def cases(setting):
    if setting not in PAIRS:
        raise ValueError("No approved development candidate")
    for i,c in sorted(starts("three",.25).items()):
        if c.get("tool")!="stick":
            continue
        assert c["model"]=="stand" and c["fast_switch"] and c["local_gap"]
        assert i==c["matched_case"] and c["dt"]==.00025 and "release_trace" not in c
        d=dict(c["series"],spring=setting[0],opening=setting[1])
        yield dict(c,series=d)


if __name__=="__main__":
    from scripts.cloth_report import groups
    selection=choose(groups("lastpress pressmargin"))
    print("Selected",selection)
    entries=list(cases(selection))
    assert len(entries)==96
    # Grids are applied before explicit cases, so strip dt here.
    store("pressbroad",dict(common={},grid=dict(dt=[.00025,.000125]),
                            cases=[{k:v for k,v in c.items() if k!="dt"} for c in entries]))
