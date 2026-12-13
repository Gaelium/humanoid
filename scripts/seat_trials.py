"""F39n. Compare measured passive seating with the original contact law."""
from robot.seat_slack import FITS,LENGTH
from scripts.challenges import store
from scripts.cell_trials import cases as previous,pick
from scripts.cloth_report import groups


def cases():
    chosen=previous()[7]
    assert chosen["parent_case"]==14 and chosen["schedule"]=="wide"
    for name in FITS:
        for e in LENGTH:
            yield dict(chosen,model="seat_slack",fit=name,free_um=e)


def preferred(rows):
    good=[]
    for k,(low,high) in FITS.items():
        group=[r for r in rows if r["initial"]["fit"]==k]
        assert len(group)==len(LENGTH)
        if low>=0. and all(r["metrics"]["four"]==r["metrics"]["corners"] for r in group):
            good.append((-(high-low),high,k))
    return min(good)[2] if good else None


if __name__=="__main__":
    assert pick(groups("cellscale")["cellscale"])["case"]==7
    store("seats",dict(common={},cases=list(cases())))
