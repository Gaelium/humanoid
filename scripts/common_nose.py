"""F38v. One shared profile chosen with the registered wet-transfer checks."""
from scripts import nose_area,heel_report,early_transfer,park_request
from scripts.cloth_report import groups
from scripts.challenges import store

SHAPES=(*heel_report.BASE,"8.5 × 44","14 × 64","14 × 80")
CHOSEN=(.014,.064)
NAMES={"earlytools":"widetools","earlyrack":"widerack","earlywash":"widewash","parkall":"widestick"}


def results(g):
    a=g["nosearea"]
    assert [r["initial"] for r in a]==list(nose_area.cases())
    return heel_report.compare(g,a,SHAPES)


def choose(rows):
    for label,pair in zip(SHAPES[2:],nose_area.SHAPES,strict=True):
        z=[r for r in rows if r["face"]==label]
        if len(z)!=16 or len({(r["index"],r["rate_khz"]) for r in z})!=16:
            raise ValueError("Missing transfer")
        if all(r["both_pass"] for r in z):
            return pair
    return None


def update(c):
    assert c["shoe"]=="stepped" and c["cutback"]==.014 and "strip_span" not in c
    return dict(c,strip_span=CHOSEN[1])


def cohorts():
    base=early_transfer.cohorts(("early",.024))
    base["parkall"]=list(park_request.repeat(24))
    return {NAMES[n]:[update(c) for c in z if c["shoe"]=="stepped" and
                        (n!="earlyrack" or c["mode"]!="M")] for n,z in base.items()}


if __name__=="__main__":
    assert choose(results(groups("earlyrack nosearea")))==CHOSEN
    grid=cohorts()
    assert list(map(len,grid.values()))==[48,16,16,96]
    for n,cases in grid.items():
        runtime=dict(runtime="accelerated",cpu_rigid=True) if n=="widewash" else {}
        store(n,dict(common={},cases=cases,**runtime))
